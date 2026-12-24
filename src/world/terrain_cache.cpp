#include "world/terrain_cache.hpp"
#include <cstdio>
#include <cstdlib>
#include <future>
#ifdef _WIN32
#include <winsqlite/winsqlite3.h>
#else
#include <sqlite3.h>
#endif

namespace world {
namespace {
namespace fs=std::filesystem;
using Id=sqlite3_int64;
constexpr int page=4096;

std::size_t byteLimit(TileKey key) {
    if(key.zoom<TerrainCache::zoom-2 || key.zoom>TerrainCache::zoom ||
       key.x<0 || key.y<0 || key.x>=tileSide(key.zoom) || key.y>=tileSide(key.zoom)) return 0;
    return key.zoom==TerrainCache::zoom ? 2*1024*1024 : maxVectorBytes;
}
Id id(TileKey key) {
    return (Id(key.zoom)<<32)|(Id(key.x)<<16)|key.y;
}

// Detect accidental damage and records returned under the wrong coordinates.
// Never deserialize native structs, pointers or unbounded size fields.
Id checksum(Id key,std::string_view bytes) {
    std::uint32_t h=2166136261u;
    for(int i=0;i<5;++i) h=(h^std::uint8_t(key>>(8*i)))*16777619u;
    for(unsigned char c:bytes) h=(h^c)*16777619u;
    return h;
}

struct Failure { int code; };
void check(int result) {
    if(result!=SQLITE_OK) throw Failure{result};
}
void execute(sqlite3* db,const char* sql) {
    check(sqlite3_exec(db,sql,nullptr,nullptr,nullptr));
}
class Statement {
    sqlite3_stmt* stmt=nullptr;
public:
    Statement(sqlite3* db,const char* sql) {
        check(sqlite3_prepare_v2(db,sql,-1,&stmt,nullptr));
    }
    Statement(const Statement&)=delete;
    ~Statement() { sqlite3_finalize(stmt); }
    void bind(int index,Id value) { check(sqlite3_bind_int64(stmt,index,value)); }
    void bind(int index,const std::string& value) {
        check(sqlite3_bind_blob(stmt,index,value.data(),int(value.size()),SQLITE_STATIC));
    }
    bool step() {
        const int result=sqlite3_step(stmt);
        if(result==SQLITE_ROW) return true;
        if(result!=SQLITE_DONE) throw Failure{result};
        return false;
    }
    Id number(int column=0) const { return sqlite3_column_int64(stmt,column); }
    std::string_view blob(int column) const {
        const auto* p=static_cast<const char*>(sqlite3_column_blob(stmt,column));
        return p ? std::string_view(p,sqlite3_column_bytes(stmt,column)) : std::string_view{};
    }
};
Id scalar(sqlite3* db,const char* sql) {
    Statement query(db,sql);
    if(!query.step()) throw Failure{SQLITE_ERROR};
    return query.number();
}
struct Transaction {
    sqlite3* db;
    explicit Transaction(sqlite3* db):db(db) { execute(db,"BEGIN IMMEDIATE"); }
    ~Transaction() { if(db) sqlite3_exec(db,"ROLLBACK",nullptr,nullptr,nullptr); }
    void commit() { execute(db,"COMMIT"); db=nullptr; }
};

// The connection, journal, checksums, and LRU are owned by one worker.
// Each area is a transaction. Larger vector tiles are shared with adjacent
// DEMs, not duplicated up to sixteen times in the cache.
class Store {
    std::unique_ptr<sqlite3,decltype(&sqlite3_close)> connection{nullptr,sqlite3_close};
    sqlite3* db=nullptr;
    Id pages;

    void evict(Id keep) {
        Id dem,ground,detail;
        {
            Statement oldest(db,"SELECT dem,ground,detail FROM area WHERE dem<>? ORDER BY used,dem LIMIT 1");
            oldest.bind(1,keep);
            if(!oldest.step()) throw Failure{SQLITE_FULL};
            dem=oldest.number(); ground=oldest.number(1); detail=oldest.number(2);
        }
        Statement drop(db,"DELETE FROM area WHERE dem=?");
        drop.bind(1,dem);
        drop.step();
        Statement prune(db,"DELETE FROM tile WHERE id=?1 OR "
                           "(id=?2 AND NOT EXISTS(SELECT 1 FROM area WHERE ground=?2)) OR "
                           "(id=?3 AND NOT EXISTS(SELECT 1 FROM area WHERE detail=?3))");
        prune.bind(1,dem); prune.bind(2,ground); prune.bind(3,detail);
        prune.step();
    }

public:
    Store(const fs::path& path,std::uint64_t limit):pages(Id(std::min(limit,TerrainCache::capacity)/page)) {
        if(pages<32) throw Failure{SQLITE_FULL};
        const auto name=path.u8string();
        int status=sqlite3_open_v2(reinterpret_cast<const char*>(name.c_str()),&db,
                                   SQLITE_OPEN_READWRITE|SQLITE_OPEN_CREATE,nullptr);
        connection.reset(db);
        check(status);
        sqlite3_busy_timeout(db,250);
        sqlite3_limit(db,SQLITE_LIMIT_LENGTH,int(maxVectorBytes)+1024);
        execute(db,"PRAGMA page_size=4096;PRAGMA journal_mode=DELETE;PRAGMA synchronous=FULL;"
                   "PRAGMA trusted_schema=OFF;PRAGMA cache_size=-4096;");
        if(scalar(db,"PRAGMA page_size")!=page ||
           scalar(db,("PRAGMA max_page_count="+std::to_string(pages)).c_str())!=pages)
            throw Failure{SQLITE_FULL};
        execute(db,"CREATE TABLE IF NOT EXISTS tile(id INTEGER PRIMARY KEY,hash INTEGER,data BLOB);"
                   "CREATE TABLE IF NOT EXISTS area(dem INTEGER PRIMARY KEY,ground INTEGER,detail INTEGER,used INTEGER);"
                   "CREATE INDEX IF NOT EXISTS lru ON area(used);"
                   "CREATE INDEX IF NOT EXISTS surface ON area(ground);"
                   "CREATE INDEX IF NOT EXISTS fine ON area(detail);");
    }
    std::string read(TileKey key) {
        std::string bytes;
        {
            Statement get(db,"SELECT hash,data FROM tile WHERE id=?");
            get.bind(1,id(key));
            if(!get.step()) return {};
            const auto view=get.blob(1);
            if(view.empty() || view.size()>byteLimit(key) || checksum(id(key),view)!=get.number()) return {};
            bytes.assign(view);
        }
        // Keep a valid fallback usable even when the disk has become
        // read-only or another process temporarily owns the write lock.
        try {
            // A shared map read must not give sixteen siblings the same
            // timestamp, erasing the access order of their individual DEMs.
            Statement touch(db,"UPDATE area SET used=(SELECT max(used)+1 FROM area) WHERE dem=("
                               "SELECT dem FROM area WHERE dem=?1 OR ground=?1 OR detail=?1 "
                               "ORDER BY used DESC LIMIT 1)");
            touch.bind(1,id(key));
            touch.step();
        } catch(const Failure&) {}
        return bytes;
    }
    void write(TileKey dem,const TerrainCache::Sources& sources) {
        const auto keys=TerrainCache::keys(dem);
        std::array<Id,3> hashes;
        for(int i=0;i<3;++i) hashes[i]=checksum(id(keys[i]),*sources[i]);
        Transaction transaction(db);
        std::array<bool,3> changed{};
        // Leave a few pages for B-tree splits. Count actual occupied pages,
        // not lifetime bytes written: SQLite reuses freed overflow pages.
        Id needed=10;
        for(int i=0;i<3;++i) {
            Statement old(db,"SELECT hash,data FROM tile WHERE id=?");
            old.bind(1,id(keys[i]));
            Id previous=0;
            if(old.step()) {
                const auto bytes=old.blob(1);
                if(old.number()==hashes[i] && bytes==*sources[i]) continue;
                previous=Id(bytes.size());
            }
            changed[i]=true;
            needed+=1+std::max<Id>(0,Id(sources[i]->size())-previous)/(page-4);
        }
        if(needed>=pages) throw Failure{SQLITE_FULL};
        Statement area(db,"INSERT OR REPLACE INTO area(dem,ground,detail,used) "
                          "VALUES(?,?,?,(SELECT coalesce(max(used),0)+1 FROM area))");
        for(int i=0;i<3;++i) area.bind(i+1,id(keys[i]));
        area.step();
        while(scalar(db,"PRAGMA page_count")-scalar(db,"PRAGMA freelist_count")+needed>pages)
            evict(id(dem));
        for(int i=0;i<3;++i) if(changed[i]) {
            Statement put(db,"INSERT OR REPLACE INTO tile(id,hash,data) VALUES(?,?,?)");
            put.bind(1,id(keys[i]));
            put.bind(2,hashes[i]);
            put.bind(3,*sources[i]);
            put.step();
        }
        transaction.commit();
    }
};
} // namespace

struct TerrainCache::Worker {
    struct Job {
        TileKey key;
        Sources sources;
        std::shared_ptr<std::promise<std::string>> reply;
        std::size_t bytes=0;
    };
    std::mutex mutex;
    std::condition_variable wake;
    std::deque<Job> jobs;
    std::size_t pending=0;
    bool stopping=false;
    std::thread thread;

    Worker(fs::path root,std::uint64_t limit):thread([this,root=std::move(root),limit] {
        std::unique_ptr<Store> store;
        try {
            fs::create_directories(root);
            const auto path=root/"terrain-v1.sqlite";
            try {
                store=std::make_unique<Store>(path,limit);
            } catch(const Failure& error) {
                // Reset only a definitively corrupt, disposable cache. Never
                // remove anything for a lock, permission or out-of-space error.
                if(error.code!=SQLITE_CORRUPT && error.code!=SQLITE_NOTADB) throw;
                if(!fs::is_regular_file(fs::symlink_status(path))) throw;
                fs::remove(root/"terrain-v1.sqlite-journal");
                fs::remove(path);
                store=std::make_unique<Store>(path,limit);
            }
        } catch(...) {
            std::fprintf(stderr,"[terrain] Disk cache unavailable; using online tiles only.\n");
        }
        bool reported=false;
        for(;;) {
            Job job;
            {
                std::unique_lock lock(mutex);
                wake.wait(lock,[&]{return stopping || !jobs.empty();});
                if(jobs.empty()) return;
                job=std::move(jobs.front());
                jobs.pop_front();
                pending-=job.bytes;
            }
            std::string result;
            if(store) try {
                if(job.reply) result=store->read(job.key);
                else store->write(job.key,job.sources);
            } catch(...) {
                if(!reported) std::fprintf(stderr,"[terrain] Disk cache operation failed; continuing.\n");
                reported=true;
            }
            if(job.reply) job.reply->set_value(std::move(result));
        }
    }) {}
    ~Worker() {
        {
            std::scoped_lock lock(mutex);
            stopping=true;
        }
        wake.notify_one();
        thread.join();
    }
    bool submit(Job job) {
        {
            std::scoped_lock lock(mutex);
            if(stopping || (!job.reply && (pending+job.bytes>64*1024*1024 || jobs.size()>=64))) return false;
            jobs.push_back(std::move(job));
            pending+=jobs.back().bytes;
        }
        wake.notify_one();
        return true;
    }
};

fs::path TerrainCache::directory() {
#ifdef _WIN32
    if(const auto* local=_wgetenv(L"LOCALAPPDATA"); local && *local)
        return fs::path(local)/"CombustionEngineModel"/"Cache";
#else
    if(const auto* cache=std::getenv("XDG_CACHE_HOME"); cache && *cache)
        return fs::path(cache)/"CombustionEngineModel";
    if(const auto* home=std::getenv("HOME"); home && *home)
        return fs::path(home)/".cache"/"CombustionEngineModel";
#endif
    return {};
}

TerrainCache::TerrainCache(fs::path root,std::uint64_t limit) {
    if(!root.empty()) try { worker=std::make_unique<Worker>(std::move(root),limit); }
    catch(...) { std::fprintf(stderr,"[terrain] Could not start disk cache worker.\n"); }
}
TerrainCache::~TerrainCache()=default;

std::string TerrainCache::read(TileKey key) {
    if(!worker || !byteLimit(key)) return {};
    auto reply=std::make_shared<std::promise<std::string>>();
    auto result=reply->get_future();
    if(!worker->submit({key,{},reply})) return {};
    return result.get();
}

bool TerrainCache::enqueue(TileKey dem,const Sources& sources) {
    if(!worker || dem.zoom!=zoom || !byteLimit(dem)) return false;
    const auto area=keys(dem);
    std::size_t bytes=0;
    for(int i=0;i<3;++i) {
        if(!sources[i] || sources[i]->empty() || sources[i]->size()>byteLimit(area[i])) return false;
        bytes+=sources[i]->size();
    }
    return worker->submit({dem,sources,{},bytes});
}

void TerrainCache::publish(const std::vector<TileKey>& active,Geodetic eye,double height,terrain::Lod lod,
                           const ElevationStream& elevations,const GroundStream& maps) {
    // Preload/lead tiles and the distant dock datum are not necessarily
    // rendered at full resolution. Only consider tiles touching the fine band.
    const double radius=lod.fine_m();
    if(!worker || active.empty() || height>=radius) { submitted.clear(); return; }
    const auto centre=tileFor(eye,zoom);
    const auto uv=tileUv(centre,eye);
    const int side=tileSide(zoom);
    const double width=40075016.686*std::cos(tileCenter(centre).latitude_deg*std::numbers::pi/180.)/side;
    const auto near=[&](TileKey k) {
        const int dx=(k.x-centre.x+side+side/2)%side-side/2;
        const double x=std::max(0.,std::abs(dx+.5-uv[0])-.5)*width;
        const double y=std::max(0.,std::abs(k.y-centre.y+.5-uv[1])-.5)*width;
        return x*x+y*y+height*height<=radius*radius;
    };
    std::erase_if(submitted,[&](const auto& a) {
        return !near(a.first) || std::ranges::find(active,a.first)==active.end();
    });
    for(auto key:active) {
        if(key.zoom!=zoom || !near(key)) continue;
        const auto area=keys(key);
        const auto dem=elevations.get(key,true);
        const auto ground=maps.get(area[1],true);
        const auto detail=maps.get(area[2],true);
        if(!dem || !ground || !detail || !dem->decoded || !ground->decoded || !detail->decoded ||
           dem->decoded->key!=key || ground->decoded->key!=area[1] || detail->decoded->key!=area[2] ||
           !dem->decoded->valid() || ground->decoded->surface.size()!=MapTile::side*MapTile::side) continue;
        Sources sources{dem->online,ground->online,detail->online};
        const auto it=submitted.find(key);
        if(it!=submitted.end() && it->second==sources) continue;
        if(enqueue(key,sources)) submitted[key]=std::move(sources);
    }
}
} // namespace world
