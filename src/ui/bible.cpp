#include "ui/bible.hpp"
#include "common/game_identity.hpp"
#include "ui/place_search.hpp"
#include "ui/typeface.hpp"
#include <nlohmann/json.hpp>
#include <charconv>
#include <cstdlib>
#include <fstream>
#include <random>

namespace scripture {
namespace {
namespace fs=std::filesystem;
constexpr int margin=42,gap=32,column=(Volume::width-2*margin-gap)/2;
constexpr int firstY=68,lineHeight=38;
constexpr Color paper{249,239,213,255},ink{42,30,27,255},rubric{143,50,33,255},gilt{224,183,103,255};
constexpr size_t maxBytes=8*1024*1024;

fs::path userDirectory() {
#ifdef _WIN32
    if(const auto* local=_wgetenv(L"LOCALAPPDATA");local && *local)
        return fs::path(local)/game::title/"Bible";
#else
    if(const auto* data=std::getenv("XDG_DATA_HOME");data && *data)
        return fs::path(data)/game::title/"Bible";
    if(const auto* home=std::getenv("HOME");home && *home)
        return fs::path(home)/".local/share"/game::title/"Bible";
#endif
    return {};
}

std::string readFile(const fs::path& path) {
    std::ifstream in(path,std::ios::binary|std::ios::ate);
    if(!in || in.tellg()<=0 || in.tellg()>std::streamoff(maxBytes)) return {};
    std::string bytes(size_t(in.tellg()),'\0');
    in.seekg(0);
    if(!in.read(bytes.data(),std::streamsize(bytes.size()))) return {};
    return bytes;
}

bool replaceFile(const fs::path& path,const std::string& bytes) {
    std::error_code ec;
    fs::create_directories(path.parent_path(),ec);
    if(ec || bytes.size()>maxBytes) return false;
    auto tmp=path;
    tmp+=".tmp";
    std::ofstream out(tmp,std::ios::binary|std::ios::trunc);
    out.write(bytes.data(),std::streamsize(bytes.size()));
    out.close();
    if(out) fs::rename(tmp,path,ec);
    if(out && !ec) return true;
    fs::remove(tmp,ec);
    return false;
}

int editionIndex(std::string_view code) {
    for(int i=0;i<int(std::size(editions));++i) if(code==editions[i].code) return i;
    return -1;
}

// Case and accent insensitive for the English and Hungarian editions.
// Collapse punctuation so a phrase can cross commas and quotation marks.
std::string fold(const std::string& s) {
    std::string out;
    out.reserve(s.size());
    for(const char* p=s.c_str();*p;) {
        int n=0,c=GetCodepointNext(p,&n);
        p+=std::max(n,1);
        if(c>='A' && c<='Z') c+='a'-'A';
        if(c>=0xc0 && c<=0xde) c+=32;
        switch(c) {
        case 0xe1: c='a'; break;
        case 0xe9: c='e'; break;
        case 0xed: c='i'; break;
        case 0xf3: case 0xf6: case 0x150: case 0x151: c='o'; break;
        case 0xfa: case 0xfc: case 0x170: case 0x171: c='u'; break;
        }
        if((c>='a' && c<='z') || (c>='0' && c<='9')) out+=char(c);
        else if(!out.empty() && out.back()!=' ') out+=' ';
    }
    if(!out.empty() && out.back()==' ') out.pop_back();
    return out;
}

int positive(std::string_view field) {
    int value=0;
    const auto [end,error]=std::from_chars(field.data(),field.data()+field.size(),value);
    return error==std::errc{} && end==field.data()+field.size() && value>0 ? value : -1;
}

std::vector<unsigned char> fontFile() {
    std::ifstream file(MAP_DATA_DIR "/CrimsonText-Regular.ttf",std::ios::binary);
    return {std::istreambuf_iterator<char>(file),{}};
}

int widthOf(const workshop_ui::Typeface& face,std::string_view s) {
    return face.layout(s,[](int,int,const Image&){});
}

void fill(Print& image,int x,int y,int w,int h,Color c) {
    const int left=std::max(0,x), right=std::min(image.width,x+w);
    if(left>=right) return;
    for(int j=std::max(0,y);j<std::min(image.height,y+h);++j)
        std::fill_n(image.pixels.begin()+j*image.width+left,right-left,c);
}

void lettering(Print& image,const workshop_ui::Typeface& face,std::string_view s,
               int x,int y,Color color,bool center=false) {
    if(center) x-=widthOf(face,s)/2;
    face.layout(s,[&](int left,int top,const Image& glyph) {
        const auto* mask=static_cast<const unsigned char*>(glyph.data);
        for(int j=0;j<glyph.height;++j) for(int i=0;i<glyph.width;++i) {
            const int px=x+left+i,py=y+top+j;
            if(px<0 || px>=image.width || py<0 || py>=image.height) continue;
            const int a=mask[j*glyph.width+i];
            auto& dst=image.pixels[py*image.width+px];
            const auto mix=[&](int d,int c){return static_cast<unsigned char>((d*(255-a)+c*a+127)/255);};
            dst={mix(dst.r,color.r),mix(dst.g,color.g),mix(dst.b,color.b),255};
        }
    });
}
} // namespace

Library Library::read(const fs::path& dir) {
    Library result;
    if(dir.empty()) return result;
    auto data=nlohmann::json::parse(readFile(dir/"bookmarks.json"),nullptr,false);
    if(!data.is_object()) return result;
    if(data["edition"].is_string()) result.edition=std::max(0,editionIndex(data["edition"].get<std::string>()));
    if(data["bookmarks"].is_array()) for(const auto& row:data["bookmarks"]) {
        if(!row.is_array() || row.size()!=3 || !row[0].is_string() || !row[1].is_string() || !row[2].is_string()) continue;
        Bookmark mark{row[0],row[1],row[2]};
        if(editionIndex(mark.code)>=0 && mark.first.size()<96 && mark.last.size()<96)
            result.bookmarks.push_back(std::move(mark));
    }
    return result;
}

bool Library::write(const fs::path& dir) const {
    if(dir.empty()) return false;
    nlohmann::json rows=nlohmann::json::array();
    for(const auto& mark:bookmarks) rows.push_back({mark.code,mark.first,mark.last});
    return replaceFile(dir/"bookmarks.json",nlohmann::json{
        {"edition",editions[edition].code},{"bookmarks",std::move(rows)}}.dump(2));
}

struct Volume::Type {
    workshop_ui::Typeface body,small;
    explicit Type(const std::vector<unsigned char>& file):body(file,39,0x17f),small(file,28,0x17f){}
};

bool Volume::parse(std::string_view csv,std::stop_token stop) {
    // Scrollmapper exports one record per line, with CSV quoting only in
    // the final field. Preserve verse numbers even where an edition omits text.
    verses.clear();
    if(csv.starts_with("\xef\xbb\xbf")) csv.remove_prefix(3);
    const auto take=[](std::string_view& text,char sep) {
        const auto n=text.find(sep);
        auto part=text.substr(0,n);
        text.remove_prefix(n==text.npos ? text.size() : n+1);
        return part;
    };
    const auto line=[&] {
        auto row=take(csv,'\n');
        if(row.ends_with('\r')) row.remove_suffix(1);
        return row;
    };
    if(line()!="Book,Chapter,Verse,Text") return false;
    int records=0,books=0,ch=0,num=0;
    std::string_view book;
    verses.reserve(editions[edition].rows);
    while(!csv.empty()) {
        auto row=line();
        if(row.empty()) continue;
        if(stop.stop_requested() || ++records>editions[edition].rows || row.size()>4096) return false;
        const auto name=take(row,',');
        const int chapter=positive(take(row,','));
        const int number=positive(take(row,','));
        if(name.empty() || name.size()>48 || chapter<1 || number<1) return false;
        if(book!=name) {
            if(!books && name!="Genesis") return false;
            book=name;
            ++books;
            ch=num=0;
        }
        if(chapter!=ch) {
            if(chapter!=ch+1) return false;
            ch=chapter;
            num=0;
        }
        if(number!=++num) return false;
        if(row.empty()) continue;
        std::string text;
        if(row.starts_with('"')) {
            if(row.size()<2 || !row.ends_with('"')) return false;
            row=row.substr(1,row.size()-2);
            while(!row.empty()) {
                if(row.front()=='"') {
                    if(!row.starts_with("\"\"")) return false;
                    row.remove_prefix(1);
                }
                text+=row.front();
                row.remove_prefix(1);
            }
        } else text=row;
        if(text.empty()) continue;
        const auto label=std::to_string(chapter)+":"+std::to_string(number);
        auto normalized=fold(text);
        verses.push_back({std::string(name)+" "+label,label,std::move(text),std::move(normalized),0});
    }
    return records==editions[edition].rows && books==66 && verses.size()>30000 &&
           verses.back().reference=="Revelation of John 22:21";
}

std::unique_ptr<Volume> Volume::load(int edition,const fs::path& dir,const Fetch& fetch,std::stop_token stop) {
    auto volume=std::make_unique<Volume>();
    volume->edition=edition;
    const auto file=std::string(editions[edition].code)+".csv";
    const auto path=dir/file;
    if(dir.empty() || !volume->parse(readFile(path),stop)) {
        const auto url="https://raw.githubusercontent.com/scrollmapper/bible_databases/master/formats/csv/"+file;
        std::string bytes;
        if(stop.stop_requested() || !fetch || !fetch(url,bytes,stop) ||
           bytes.size()>maxBytes || !volume->parse(bytes,stop)) return {};
        if(!dir.empty()) replaceFile(path,bytes);
    }
    if(stop.stop_requested()) return {};
    volume->type=std::make_shared<Type>(fontFile());
    if(!widthOf(volume->type->body,"Bible")) return {};
    volume->paginate(stop);
    if(stop.stop_requested()) return {};
    return volume;
}

void Volume::paginate(std::stop_token stop) {
    // Retain byte ranges rather than bitmaps for the thousands of pages.
    // The exact same advances drive wrapping and ink placement.
    const auto& face=type->body;
    for(int i=0;i<int(verses.size());++i) {
        if(stop.stop_requested()) return;
        auto& verse=verses[i];
        verse.firstLine=int(lines.size());
        const std::string_view text=verse.text;
        int available=column-widthOf(type->small,verse.number)-9;
        size_t start=0;
        while(start<text.size()) {
            size_t end=start;
            int width=0;
            while(end<text.size()) {
                const auto next=std::min(text.find(' ',end+1),text.size());
                const int advance=widthOf(face,text.substr(end,next-end));
                if(width+advance>available) break;
                width+=advance;
                end=next;
            }
            if(end==start) {
                // Very long compounds must not cross the column rule.
                while(end<text.size()) {
                    int n=0;
                    GetCodepointNext(text.data()+end,&n);
                    const auto next=std::min(text.size(),end+std::max(1,n));
                    if(end>start && widthOf(face,text.substr(start,next-start))>available) break;
                    end=next;
                }
            }
            lines.push_back({i,int(start),int(end-start)});
            start=end;
            while(start<text.size() && text[start]==' ') ++start;
            available=column;
        }
    }
}

std::vector<int> Volume::search(const std::string& query) const {
    const auto key=fold(query);
    std::vector<int> result;
    if(key.empty()) return result;
    const bool reference=key.back()>='0' && key.back()<='9';
    for(int i=0;i<int(verses.size());++i) {
        const auto& verse=verses[i];
        if(reference) {
            if(fold(verse.reference)==key) result.push_back(i);
        } else {
            for(auto p=verse.normalized.find(key);p!=std::string::npos;p=verse.normalized.find(key,p+1)) {
                if((!p || verse.normalized[p-1]==' ') &&
                   (p+key.size()==verse.normalized.size() || verse.normalized[p+key.size()]==' ')) {
                    result.push_back(i);
                    break;
                }
            }
        }
    }
    return result;
}

Bookmark Volume::bookmark(Passage range) const {
    return {editions[edition].code,verses[range.first].reference,verses[range.last].reference};
}
std::optional<Passage> Volume::resolve(const Bookmark& mark) const {
    if(mark.code!=editions[edition].code) return {};
    const auto a=std::ranges::find(verses,mark.first,&Verse::reference);
    const auto b=std::find_if(a,verses.end(),[&](const auto& v){return v.reference==mark.last;});
    if(b==verses.end()) return {};
    return Passage{int(a-verses.begin()),int(b-verses.begin())};
}

std::optional<int> Volume::pick(int spread,float u,float v) const {
    if(u<0 || u>=1 || v<0 || v>=1) return {};
    const int x=int(u*(width*2)),y=int(v*height);
    const int start=x%width-margin;
    if(start<0 || start>2*column+gap || (start>=column && start<column+gap) ||
       y<firstY || y>=firstY+lineHeight*rows) return {};
    const int col=2*(x/width)+int(start>=column+gap);
    const int i=spread*linesPerSpread+col*rows+(y-firstY)/lineHeight;
    if(i<0 || i>=int(lines.size())) return {};
    return lines[i].verse;
}

void Volume::print(Print& atlas,int spread,int row,std::optional<Passage> selected,
                   const std::vector<Passage>& marks) const {
    atlas.width=2*width;
    atlas.height=2*height;
    atlas.pixels.resize(atlas.width*atlas.height);
    const int y0=row*height;
    fill(atlas,0,y0,atlas.width,height,paper);
    for(int page=0;page<2;++page) {
        const int x0=width*page,mid=x0+width/2;
        const int first=spread*linesPerSpread+page*2*rows;
        if(first>=int(lines.size())) continue;
        const int end=std::min(first+2*rows,int(lines.size()));
        const auto& head=verses[lines[first].verse];
        const auto& tail=verses[lines[end-1].verse];
        lettering(atlas,type->small,head.reference+"   \xe2\x80\x94   "+tail.reference,mid,y0+22,rubric,true);
        fill(atlas,x0+margin,y0+54,width-2*margin,2,gilt);
        fill(atlas,mid,y0+firstY,1,rows*lineHeight,gilt);
        fill(atlas,x0+margin,y0+height-54,width-2*margin,1,gilt);
        lettering(atlas,type->small,std::string(editions[edition].code)+"    /    "+std::to_string(spread*2+page+1),
                  mid,y0+height-46,rubric,true);
        for(int k=first;k<end;++k) {
            const auto& line=lines[k];
            const auto& verse=verses[line.verse];
            int x=x0+margin+(k-first)/rows*(column+gap);
            const int y=y0+firstY+(k-first)%rows*lineHeight;
            const bool hot=selected && selected->contains(line.verse);
            if(hot || std::ranges::any_of(marks,[&](Passage p){return p.contains(line.verse);}))
                fill(atlas,x-4,y,column+8,lineHeight,hot ? Color{255,209,111,255} : Color{241,224,155,255});
            if(k==verse.firstLine) {
                lettering(atlas,type->small,verse.number,x,y+2,rubric);
                x+=widthOf(type->small,verse.number)+9;
            }
            lettering(atlas,type->body,std::string_view(verse.text).substr(line.offset,line.count),x,y,ink);
        }
    }
}

Print Volume::cover() {
    Print art{448,576,{}};
    art.pixels.assign(art.width*art.height,Color{28,28,33,255});
    const workshop_ui::Typeface title(fontFile(),148,126);
    for(int inset:{18,25}) {
        const int thickness=inset==18 ? 3 : 1;
        for(int x:{inset,448-inset-thickness}) fill(art,x,inset,thickness,576-2*inset,gilt);
        for(int y:{inset,576-inset-thickness}) fill(art,inset,y,448-2*inset,thickness,gilt);
    }
    for(int y:{139,309}) {
        for(int x:{121,244}) fill(art,x,y,83,2,gilt);
        for(int i=-12;i<=12;++i) {
            const int r=std::max(1,(12-std::abs(i))/2);
            fill(art,224-r,y+i,2*r,1,gilt);
        }
    }
    lettering(art,title,"Bible",224,152,gilt,true);
    return art;
}

namespace {
struct Layout {
    Rectangle edition,search,find,marks,save,close,back,forward,retry,list;
    static constexpr int page=8;
    static constexpr float step=49;
    Layout(float w,float h,bool right) {
        const float x=w*.5f-526;
        edition={x,12,175,38};
        search={x+185,12,361,38};
        find={x+550,12,78,38};
        marks={x+638,12,167,38};
        save={x+815,12,182,38};
        close={x+1007,12,45,38};
        back={x,h-49,112,36};
        forward={x+940,h-49,112,36};
        retry={w*.5f-100,h*.5f+28,200,40};
        list={right ? x+1052-524 : x,59,524,step*page+52};
    }
};
int randomSpread(const Volume& volume) {
    static thread_local std::mt19937 engine(std::random_device{}());
    return std::uniform_int_distribution<int>(0,volume.spreads()-1)(engine);
}
std::string rangeLabel(const Bookmark& mark) {
    return mark.first==mark.last ? mark.first : mark.first+" - "+mark.last;
}
} // namespace

float Bible::scale(float w,float h) {
    return std::min((w-52)/(2*workshop::Book::width+.016f),(h-118)/(workshop::Book::height+.018f));
}

void Bible::open() {
    if(!initialized) {
        if(directory.empty()) directory=userDirectory();
        library=Library::read(directory);
        initialized=true;
    }
    book.raised=true;
    panel=Panel::none;
    typing=drag=false;
    selection.reset();
    anchor=top=bottom=-1;
    jump.reset();
    if(volume) book.reset(randomSpread(*volume));
    else load(library.edition);
}

void Bible::load(int edition) {
    cancel.request_stop();
    library.edition=edition;
    loading=true;
    panel=Panel::none;
    hits.clear();
    marks.clear();
    volume.reset();
    selection.reset();
    drag=typing=false;
    top=bottom=anchor=-1;
    book.reset(0);
}

void Bible::save() {
    saveError=!library.write(directory);
}

void Bible::restoreMarks() {
    marks.clear();
    for(const auto& item:library.bookmarks)
        if(auto range=volume->resolve(item)) marks.push_back(*range);
    top=bottom=-1;
}

void Bible::select(Passage range,bool go) {
    selection=range;
    top=bottom=-1;
    if(go) {
        anchor=range.first;
        book.go(volume->spreadOf(anchor));
    }
}

void Bible::advance(float seconds) {
    using namespace std::chrono_literals;
    if(!book.visible()) return;
    book.advance(seconds,!volume);
    if(!book.visible()) {
        atlas={};
        return;
    }
    if(!loading) return;
    // Never destroy a running async future on the UI thread when switching
    // editions. Cancel it, drain its result and start only the newest request.
    if(pending.valid()) {
        if(pending.wait_for(0s)!=std::future_status::ready) return;
        std::unique_ptr<Volume> result;
        try { result=pending.get(); } catch(const std::exception&) {}
        if(!cancel.stop_requested() && requested==library.edition) {
            loading=false;
            if(!result) return;
            volume=std::move(result);
            restoreMarks();
            book.reset(randomSpread(*volume));
            if(jump) {
                if(auto range=volume->resolve(*jump)) select(*range,true);
                jump.reset();
            }
            return;
        }
    }
    requested=library.edition;
    cancel=std::stop_source{};
    try {
        pending=std::async(std::launch::async,Volume::load,requested,directory,fetch,cancel.get_token());
    } catch(const std::exception&) { loading=false; }
}

const Print* Bible::updatePrint() {
    if(!volume || !book.visible()) return nullptr;
    if(book.turning()) {
        if(top==book.spread && bottom==book.next) return nullptr;
    } else if(top==book.spread || bottom==book.spread) return nullptr;
    top=book.spread;
    bottom=book.turning() ? book.next : -1;
    volume->print(atlas,top,0,selection,marks);
    if(bottom>=0) volume->print(atlas,bottom,1,selection,marks);
    return &atlas;
}

int Bible::entries() const {
    switch(panel) {
    case Panel::editions: return int(std::size(editions));
    case Panel::bookmarks: return int(library.bookmarks.size());
    case Panel::results: return int(hits.size());
    default: return 0;
    }
}

void Bible::panelAction(int row,bool erase) {
    if(row<0 || row>=entries()) return;
    if(panel==Panel::editions && (row!=library.edition || !volume)) {
        jump.reset();
        load(row);
        save();
    } else if(panel==Panel::results) {
        select({hits[row],hits[row]},true);
    } else if(panel==Panel::bookmarks) {
        const auto mark=library.bookmarks[row];
        if(erase) {
            library.bookmarks.erase(library.bookmarks.begin()+row);
            if(volume) restoreMarks();
            scroll=std::min(scroll,std::max(0,entries()-Layout::page));
            save();
            return;
        }
        if(volume && mark.code==editions[library.edition].code) {
            if(auto range=volume->resolve(mark)) select(*range,true);
        } else {
            jump=mark;
            load(editionIndex(mark.code));
            save();
        }
    }
    panel=Panel::none;
}

void Bible::find() {
    if(!volume) return;
    hits=volume->search(query);
    typing=false;
    scroll=0;
    if(hits.size()==1) {
        panel=Panel::none;
        select({hits[0],hits[0]},true);
    } else panel=Panel::results;
}

void Bible::controls(workshop_ui::Input& in,Vector2 mouse,float w,float h) {
    if(!book.raised) return;
    const auto& key=in.pressed;
    const bool click=in.clicked[MOUSE_BUTTON_LEFT];
    const Layout ui(w,h,panel==Panel::bookmarks);
    const auto at=[&](Rectangle r){return CheckCollisionPointRec(mouse,r);};
    if(key[KEY_ESCAPE] && (typing || panel!=Panel::none)) {
        typing=false;
        panel=Panel::none;
        return;
    }
    if(key[KEY_TAB] || key[KEY_ESCAPE] || (click && at(ui.close))) {
        book.raised=false;
        return;
    }
    if(!in.buttons[MOUSE_BUTTON_LEFT]) drag=false;
    if(click) {
        typing=at(ui.search);
        if(at(ui.edition) || at(ui.marks)) {
            const Panel choice=at(ui.edition) ? Panel::editions : Panel::bookmarks;
            if(choice!=panel) scroll=0;
            panel=choice==panel ? Panel::none : choice;
            return;
        }
        if(at(ui.find)) { find(); return; }
        if(at(ui.save) && selection && volume) {
            const auto mark=volume->bookmark(*selection);
            if(std::ranges::find(library.bookmarks,mark)==library.bookmarks.end())
                library.bookmarks.insert(library.bookmarks.begin(),mark);
            save();
            selection.reset();
            anchor=-1;
            restoreMarks();
            panel=Panel::bookmarks;
            scroll=0;
            return;
        }
    }
    if(panel!=Panel::none) {
        scroll=std::clamp(scroll-int(in.wheel)*3+int(key[KEY_DOWN])-int(key[KEY_UP]),
                          0,std::max(0,entries()-Layout::page));
        if(click) {
            if(!at(ui.list)) panel=Panel::none;
            else if(mouse.y>=ui.list.y+44) {
                const int i=int((mouse.y-ui.list.y-44)/Layout::step);
                if(i<Layout::page) panelAction(scroll+i,mouse.x>=ui.list.x+ui.list.width-44);
            }
        }
        return;
    }
    if(key[KEY_F] && (in.keys[KEY_LEFT_CONTROL] || in.keys[KEY_RIGHT_CONTROL])) typing=true;
    if(typing) {
        for(const int c:in.characters) if(c>=32 && query.size()<96) {
            int length=0;
            const auto* bytes=CodepointToUTF8(c,&length);
            query.append(bytes,length);
        }
        if(key[KEY_A] && (in.keys[KEY_LEFT_CONTROL] || in.keys[KEY_RIGHT_CONTROL])) query.clear();
        if((key[KEY_BACKSPACE] || in.repeated[KEY_BACKSPACE]) && !query.empty()) {
            auto pos=query.size()-1;
            while(pos && (static_cast<unsigned char>(query[pos])&192)==128) --pos;
            query.resize(pos);
        }
        if(key[KEY_ENTER] || key[KEY_KP_ENTER]) find();
        return;
    }
    if(!volume) {
        if(!loading && click && at(ui.retry)) load(library.edition);
        return;
    }
    const int direction=int(key[KEY_RIGHT] || key[KEY_PAGE_DOWN] || in.wheel<0 || (click && at(ui.forward)))-
                        int(key[KEY_LEFT] || key[KEY_PAGE_UP] || in.wheel>0 || (click && at(ui.back)));
    if(direction || key[KEY_HOME] || key[KEY_END]) {
        const int last=volume->spreads()-1;
        book.go(key[KEY_HOME] ? 0 : key[KEY_END] ? last : std::clamp(book.destination+direction,0,last));
        return;
    }
    if(book.opening()<1 || book.turning()) return;
    const float s=scale(w,h);
    const auto verse=volume->pick(book.spread,.5f+(mouse.x-w*.5f)/(2*s*book.width),
                                  .5f+(mouse.y-h*.5f)/(s*book.height));
    if(verse) {
        in.cursor=MOUSE_CURSOR_POINTING_HAND;
        if(click) {
            if(anchor<0 || !(in.keys[KEY_LEFT_SHIFT] || in.keys[KEY_RIGHT_SHIFT])) anchor=*verse;
            drag=true;
        }
        if(drag && anchor>=0) {
            const auto [a,b]=std::minmax(anchor,*verse);
            if(!selection || a!=selection->first || b!=selection->last) select({a,b},false);
        }
    } else if(click && selection) {
        selection.reset();
        top=bottom=anchor=-1;
    }
}

void Bible::draw(float w,float h,Vector2 mouse) const {
    using namespace workshop_ui;
    constexpr Color ebony{25,33,39,249},teal{48,80,81,255};
    const Layout ui(w,h,panel==Panel::bookmarks);
    const auto label=[&](Rectangle box,const std::string& value,Color color,float size=15.f) {
        text(value.c_str(),{box.x+(box.width-textWidth(value.c_str(),size))*.5f,
                            box.y+(box.height-size)*.5f},size,color);
    };
    const auto button=[&](Rectangle r,const std::string& value,bool active=false,bool enabled=true) {
        const bool hot=enabled && CheckCollisionPointRec(mouse,r);
        rounded(r,.24f,6,active || hot ? teal : ebony);
        label(r,value,!enabled ? Color{148,151,151,255} : hot || active ? gilt : paper);
    };
    button(ui.edition,std::string("EDITION: ")+editions[library.edition].code+"  v",panel==Panel::editions);
    rounded(ui.search,.22f,6,paper);
    navigation::placeText(query.empty() && !typing ? "Search words or John 3:16" : query+(typing?"|":""),
        {ui.search.x+12,ui.search.y+9,ui.search.width-24,20},ink,true);
    button(ui.find,"FIND",panel==Panel::results,bool(volume));
    button(ui.marks,"MARKS ("+std::to_string(library.bookmarks.size())+")",panel==Panel::bookmarks);
    button(ui.save,"SAVE BOOKMARK",false,selection.has_value());
    button(ui.close,"X");
    if(!volume) {
        const Rectangle notice{w*.5f-225,h*.5f+74,450,67};
        rounded(notice,.18f,6,ebony);
        label(notice,loading ? "PREPARING EDITION..." : "EDITION UNAVAILABLE",paper,18);
        if(!loading) button(ui.retry,"RETRY DOWNLOAD");
    } else {
        button(ui.back,"< PREV",false,book.destination>0);
        button(ui.forward,"NEXT >",false,book.destination+1<volume->spreads());
    }
    std::string hint="ARROWS / WHEEL  TURN     DRAG / SHIFT-CLICK  SELECT     ESC  STOW";
    if(selection && volume) hint=rangeLabel(volume->bookmark(*selection))+"    /    SAVE BOOKMARK";
    if(typing) hint="ENTER  SEARCH     CTRL+A  CLEAR     ESC  CANCEL";
    if(saveError) hint="COULD NOT SAVE BOOKMARKS TO DISK";
    const Rectangle footer{w*.5f-409,h-49,818,36};
    rounded(footer,.2f,6,ebony);
    label(footer,hint,saveError ? Color{255,142,107,255} : paper,14);

    if(panel==Panel::none) return;
    auto r=ui.list;
    const int count=entries(),shown=std::min(Layout::page,count-scroll);
    r.height=52+shown*Layout::step;
    rounded(r,.06f,6,ebony);
    std::string title=panel==Panel::editions ? "TRANSLATION" : panel==Panel::results ?
        (count ? "SEARCH RESULTS" : "NO MATCHES") : (count ? "BOOKMARKS" : "NO BOOKMARKS YET");
    if(count>Layout::page) title+="   "+std::to_string(scroll+1)+"-"+std::to_string(scroll+shown)+
                                 " / "+std::to_string(count)+"   WHEEL TO SCROLL";
    label({r.x,r.y,r.width,44},title,gilt);
    for(int i=0;i<shown;++i) {
        const int j=i+scroll;
        const Rectangle row{r.x+6,r.y+44+i*Layout::step,r.width-12,Layout::step-1};
        if(CheckCollisionPointRec(mouse,row)) rounded(row,.1f,5,teal);
        if(panel==Panel::results) {
            const auto& v=volume->verses[hits[j]];
            text(v.reference.c_str(),{row.x+10,row.y+5},14,gilt);
            navigation::placeText(v.text,{row.x+10,row.y+22,row.width-20,21},paper);
        } else if(panel==Panel::editions) {
            const auto& e=editions[j];
            navigation::placeText(std::string(e.code)+"   /   "+e.title,
                                  {row.x+10,row.y+14,row.width-20,21},j==library.edition ? gilt : paper);
        } else {
            const auto& mark=library.bookmarks[j];
            navigation::placeText(mark.code+"   /   "+rangeLabel(mark),{row.x+10,row.y+14,row.width-58,21},paper);
            label({row.x+row.width-38,row.y,38,row.height},"X",gilt);
        }
    }
}
} // namespace scripture
