#include "ui/navigation_map.hpp"
#include "ui/place_search.hpp"
#include "world/planet_world.hpp"
#include <nlohmann/json.hpp>
#include <cstdio>
#include <fstream>
#include <iterator>
#include <utility>

namespace navigation {
namespace {
using namespace world::chart;
constexpr Color land{239,235,216,255},sea{143,199,211,255},empty{205,211,201,255};
constexpr Color paper{255,249,228,255},ink{34,55,61,255},accent{255,189,99,255};

Color blend(Color a,Color b,float t) {
    return {static_cast<unsigned char>(a.r+(b.r-a.r)*t+.5f),
            static_cast<unsigned char>(a.g+(b.g-a.g)*t+.5f),
            static_cast<unsigned char>(a.b+(b.b-a.b)*t+.5f),255};
}

// Only CPU glyph bitmaps are used. No OpenGL context or device access on the worker.
class Typeface {
    std::unordered_map<int,GlyphInfo> glyphs;
    GlyphInfo* data=nullptr;
    int count=0;
public:
    Typeface(const std::vector<unsigned char>& file,int size) {
        std::vector<int> codes;
        for (int c=32;c<=0x52f;++c) codes.push_back(c);
        for (int c=0x1e00;c<=0x1eff;++c) codes.push_back(c);
        for (int c:{0x2013,0x2014,0x2018,0x2019,0x201c,0x201d}) codes.push_back(c);
        count=int(codes.size());
        if (!file.empty()) data=LoadFontData(file.data(),int(file.size()),size,codes.data(),count,FONT_DEFAULT);
        if (data) for (int i=0;i<count;++i)
            if (data[i].advanceX>0 || data[i].image.data) glyphs.emplace(codes[i],data[i]);
    }
    ~Typeface(){if (data) UnloadFontData(data,count);}
    Typeface(const Typeface&)=delete;
    Typeface& operator=(const Typeface&)=delete;
    int layout(const std::string& name,auto visit) const {
        int x=0;
        for (auto p=name.c_str();*p;) {
            int length=0;
            const int c=GetCodepointNext(p,&length);
            p+=std::max(1,length);
            auto it=glyphs.find(c);
            if (it==glyphs.end()) it=glyphs.find('?');
            if (it==glyphs.end()) continue;
            const auto& g=it->second;
            if (g.image.data) visit(x+g.offsetX,g.offsetY,g.image);
            x+=g.advanceX;
        }
        return x;
    }
};
struct Fonts {
    static std::vector<unsigned char> load(){
        std::ifstream in(MAP_DATA_DIR "/NotoSans-SemiBold.ttf",std::ios::binary);
        return {std::istreambuf_iterator<char>(in),{}};
    }
    std::vector<unsigned char> file=load();
    Typeface small{file,18},medium{file,21},large{file,26};
};
struct Box { int l,t,r,b; };
struct Label {
    const Feature* feature;
    int x,y;
    float angle;
};
// Administrative boundary tiles often carry just a level and linework.
// Natural Earth supplies missing regional label points, not substitute shapes.
struct Region {
    Point location;
    Feature label;
};
std::vector<Region> loadRegions() {
    std::ifstream input(MAP_DATA_DIR "/regions.txt");
    std::vector<Region> result;
    world::Geodetic location;
    std::string name;
    while (input>>location.latitude_deg>>location.longitude_deg && std::getline(input>>std::ws,name)) {
        if (!location.valid()) continue;
        Feature f;
        f.admin=6;
        f.minZoom=9;
        f.priority=79000;
        f.name=name;
        result.push_back({project(location),std::move(f)});
    }
    return result;
}
struct Painter {
    Sheet& sheet;
    int w,h;
    Box clip{};
    std::vector<Label> labels;
    // Labels and occupied name views borrow feature storage until the
    // lettering pass finishes, even if a download evicts a tile meanwhile.
    std::vector<Data> pinned;
    std::vector<std::vector<float>> rows;
    explicit Painter(Sheet& s):sheet(s),w(s.view.width),h(s.view.height),rows(h) {
        sheet.pixels.assign(w*h,empty);
    }
    void pixel(int x,int y,Color color,float alpha) {
        if (x<clip.l || x>=clip.r || y<clip.t || y>=clip.b) return;
        auto& p=sheet.pixels[y*w+x];
        p=blend(p,color,alpha);
    }
    void stroke(Vector2 a,Vector2 b,Color color,float width,bool dash=false) {
        const float dx=b.x-a.x,dy=b.y-a.y;
        bool steep=std::abs(dy)>std::abs(dx);
        if (steep) {std::swap(a.x,a.y);std::swap(b.x,b.y);}
        if (a.x>b.x) std::swap(a,b);
        const int start=std::max(steep?clip.t:clip.l,int(std::floor(a.x)));
        const int stop=std::min(steep?clip.b:clip.r,int(std::ceil(b.x)));
        const float slope=(b.y-a.y)/std::max(.0001f,b.x-a.x);
        const float r=.5f*width*std::sqrt(1+slope*slope)+.5f;
        for (int i=start;i<stop;++i) {
            if (dash && i%10>=6) continue;
            const float y=a.y+(i+.5f-a.x)*slope;
            for(int j=int(std::floor(y-r));j<=int(y+r);++j) {
                const float f=std::clamp(r-std::abs(j+.5f-y),0.f,1.f);
                pixel(steep?j:i,steep?i:j,color,f);
            }
        }
    }

    // Even/odd scan conversion keeps holes in islands, lakes, and courtyards.
    void area(const Feature& feature,auto transform,Color color) {
        int first=h,last=0;
        for (const auto& path:feature.paths) {
            auto a=transform(path.back());
            for (auto p:path) {
                auto b=transform(p);
                const int lo=std::max(clip.t,int(std::ceil(std::min(a.y,b.y)-.5f)));
                const int hi=std::min(clip.b,int(std::ceil(std::max(a.y,b.y)-.5f)));
                for (int y=lo;y<hi;++y)
                    rows[y].push_back(a.x+(y+.5f-a.y)*(b.x-a.x)/(b.y-a.y));
                first=std::min(first,lo); last=std::max(last,hi);
                a=b;
            }
        }
        for (int i=first;i<last;++i) {
            auto& row=rows[i];
            std::ranges::sort(row);
            for (std::size_t k=1;k<row.size();k+=2) {
                int l=std::max(clip.l,int(std::ceil(row[k-1]-.5f)));
                int r=std::min(clip.r,int(std::ceil(row[k]-.5f)));
                if (l<r) std::fill_n(sheet.pixels.begin()+i*w+l,r-l,color);
            }
            row.clear();
        }
    }

    void tile(TilePosition pos,const Tile& tile) {
        const auto scale=sheet.view.scale(), zoom=sheet.view.zoom;
        const auto edge=[](double n){return int(std::ceil(n-.5));};
        clip={std::max({0,edge(pos.left),edge((w-scale)*.5)}),std::max(0,edge(pos.top)),
              std::min({w,edge(pos.left+pos.size),edge((w+scale)*.5)}),std::min(h,edge(pos.top+pos.size))};
        if (clip.l>=clip.r || clip.t>=clip.b) return;
        for (int y=clip.t;y<clip.b;++y) std::fill_n(sheet.pixels.begin()+y*w+clip.l,clip.r-clip.l,land);
        const auto transform=[&](world::mvt::Point p) {
            return Vector2{float(pos.left+p.x*pos.size/512),float(pos.top+p.y*pos.size/512)};
        };
        for (const auto& f:tile.features) {
            if (f.ink==Ink::border && zoom<boundaryZoom(f.admin)) continue;
            if (f.ink==Ink::none && zoom<f.minZoom) continue;
            Color fill=land,line=ink;
            float width=0;
            bool dash=false;
            switch(f.ink) {
            case Ink::meadow: fill={206,223,178,255}; break;
            case Ink::forest: fill={162,199,153,255}; break;
            case Ink::park: fill={181,218,156,255}; line={84,145,98,255}; width=1.3f; break;
            case Ink::water: fill=sea; line={85,159,181,255}; width=1.15f; break;
            case Ink::building: fill={210,192,171,255}; line={182,163,148,255}; width=zoom>=15 ? 1.f:0; break;
            case Ink::river: line={85,159,181,255}; width=2; break;
            case Ink::apron: fill={191,193,194,255}; break;
            case Ink::taxiway: fill=line={165,148,94,255}; width=float(std::clamp(zoom-11.,1.,6.)); break;
            case Ink::runway: fill=line={101,111,125,255}; width=float(std::clamp(2.*(zoom-10.),2.,16.)); break;
            case Ink::railway: line={109,110,110,255}; width=1.4f; dash=true; break;
            case Ink::street: line={255,255,255,255}; width=float(std::clamp(zoom-10.,1.,7.)); break;
            case Ink::highway: line={231,168,91,255}; width=float(std::clamp(zoom-7.,1.5,9.)); break;
            case Ink::border: line={137,81,111,255}; width=f.admin<=2 ? 2.4f:1.55f; dash=f.admin>2; break;
            default: break;
            }
            if (f.type==3 && f.ink!=Ink::none && f.ink!=Ink::border) area(f,transform,fill);
            float best=-1,angle=0;
            Vector2 anchor{};
            for (const auto& path:f.paths) {
                auto a=transform(path.front());
                float x0=a.x,x1=a.x,y0=a.y,y1=a.y;
                for (std::size_t i=1;i<path.size()+(f.type==3);++i) {
                    auto b=transform(path[i%path.size()]);
                    if (width>0) stroke(a,b,line,width,dash);
                    x0=std::min(x0,b.x); x1=std::max(x1,b.x);
                    y0=std::min(y0,b.y); y1=std::max(y1,b.y);
                    if (f.type==2) {
                        float dx=b.x-a.x,dy=b.y-a.y;
                        const float length=dx*dx+dy*dy;
                        Vector2 mid{(a.x+b.x)*.5f,(a.y+b.y)*.5f};
                        if (length>best && mid.x>=clip.l && mid.x<clip.r && mid.y>=clip.t && mid.y<clip.b) {
                            best=length; anchor=mid;
                            angle=std::remainder(std::atan2(dy,dx),float(std::numbers::pi));
                        }
                    }
                    a=b;
                }
                // World tiles include extra copies of country points one
                // world east/west. Choose the visible copy, not the first.
                Vector2 center{(x0+x1)*.5f,(y0+y1)*.5f};
                if (f.type!=2 && (x1-x0)*(y1-y0)>best && center.x>=clip.l && center.x<clip.r &&
                    center.y>=clip.t && center.y<clip.b) {
                    best=(x1-x0)*(y1-y0); anchor=center;
                }
            }
            if (!f.name.empty() && f.minZoom<=zoom && best>=0)
                labels.push_back({&f,int(anchor.x),int(anchor.y),angle});
        }
    }

    void lettering(const Fonts& fonts,const std::vector<Region>& regions) {
        clip={0,0,w,h};
        // Level 6 outlines become available at native zoom 9.
        if (sheet.view.zoom>=9 && sheet.view.zoom<11) for (const auto& region:regions) {
            const auto p=sheet.view.screen(region.location);
            if (p.x>=0 && p.y>=0 && p.x<w && p.y<h)
                labels.push_back({&region.label,int(p.x),int(p.y),0});
        }
        std::stable_sort(labels.begin(),labels.end(),[](auto a,auto b){return a.feature->priority<b.feature->priority;});
        std::vector<std::pair<Box,std::string_view>> occupied;
        for (auto [f,x,y,angle]:labels) {
            const auto& font=sheet.view.zoom<3 ? fonts.small :
                f->minZoom<=6 ? fonts.large : f->minZoom<=11 ? fonts.medium : fonts.small;
            int width=font.layout(f->name,[](int,int,const Image&){});
            if (!width) continue;
            const float c=std::cos(angle),s=std::sin(angle);
            int dx=int(std::abs(c)*width*.5+std::abs(s)*10)+4;
            int dy=int(std::abs(s)*width*.5+std::abs(c)*10)+2;
            Box box{x-dx,y-dy,x+dx,y+dy};
            if (box.l<0 || box.t<0 || box.r>w || box.b>h) continue;
            if (std::ranges::any_of(occupied,[&](const auto& entry) {
                const auto& [b,text]=entry;
                const int pad=text==f->name ? 200:1;
                return b.l<box.r+pad && b.r+pad>box.l && b.t<box.b+pad && b.b+pad>box.t;
            })) continue;
            occupied.emplace_back(box,f->name);
            const Color tint=f->admin ? Color{130,65,101,255} : f->waterLabel
                 ? Color{19,92,139,255} : f->ink==Ink::park ? Color{24,96,55,255} : ink;
            // Sample back into each glyph so rotated street names don't have holes.
            for (int pass=0;pass<2;++pass) font.layout(f->name,[&](int left,int top,const Image& g) {
                const auto mask=static_cast<const unsigned char*>(g.data);
                const int l=left-width/2,t=top-(&font==&fonts.large ? 13:10);
                const int cx=x+int(c*(l+g.width*.5)-s*(t+g.height*.5));
                const int cy=y+int(s*(l+g.width*.5)+c*(t+g.height*.5));
                const int r=(g.width+g.height)/2+3;
                for(int j=cy-r;j<=cy+r;++j) for(int i=cx-r;i<=cx+r;++i) {
                    const float u=c*(i-x)+s*(j-y)-l,v=c*(j-y)-s*(i-x)-t;
                    if (u<=-1 || v<=-1 || u>=g.width || v>=g.height) continue;
                    const int a0=int(std::floor(u)),b0=int(std::floor(v));
                    const auto sample=[&](int col,int row){
                        return col<0 || row<0 || col>=g.width || row>=g.height ? 0.f:mask[row*g.width+col]/255.f;
                    };
                    const float a=std::lerp(std::lerp(sample(a0,b0),sample(a0+1,b0),u-a0),
                                            std::lerp(sample(a0,b0+1),sample(a0+1,b0+1),u-a0),v-b0);
                    if (a<=0) continue;
                    if (pass) pixel(i,j,tint,a);
                    else for(int oy=-1;oy<=1;++oy) for(int ox=-1;ox<=1;++ox)
                        pixel(i+ox,j+oy,paper,a);
                }
            });
        }
        sheet.names=int(occupied.size());
    }
};

void drawHangars(const View& view,Vector2 player,Vector2 mouse) {
    using namespace workshop_ui;
    // Keep each pin at the surveyed coordinate. Fan out only the badges
    // when several ports share a few pixels on the world chart.
    if(view.width<30 || view.height<138) return;
    struct Pin { Vector2 badge; std::string_view name; };
    std::array<Pin,world::workshopLocations.size()> pins{};
    std::size_t count=0;
    for(const auto& site:world::workshopLocations) {
        const auto p=view.screen(project(site.coordinate));
        if(p.x<0 || p.x>=view.width || p.y<48 || p.y>=view.height-54) continue;
        const Vector2 base{float(p.x),float(p.y)};
        Vector2 badge{};
        for(int i=0;i<24;++i) {
            const float dx=float((i%3+1)/2)*(i%3==1 ? -31.f : 31.f);
            const float dy=(i%6<3 ? -1.f : 1.f)*(27.f+30.f*(i/6));
            badge={std::clamp(base.x+dx,15.f,view.width-15.f),
                   std::clamp(base.y+dy,63.f,view.height-69.f)};
            if(std::hypot(player.x-badge.x,player.y-badge.y)<26) continue;
            bool available=true;
            for(std::size_t j=0;j<count;++j)
                if(std::hypot(pins[j].badge.x-badge.x,pins[j].badge.y-badge.y)<30) available=false;
            if(available) break;
        }
        pins[count++]={badge,site.name};
        line(base,badge,4,ink);
        line(base,badge,1.5f,paper);
        circle(base,4,ink);
        circle(base,2,accent);
    }
    const Pin* hover=nullptr;
    for(std::size_t i=0;i<count;++i) {
        const auto& pin=pins[i];
        const auto [x,y]=pin.badge;
        const bool hot=std::hypot(mouse.x-x,mouse.y-y)<=14;
        if(hot) hover=&pin;
        circle({x,y},14,ink);
        circle({x,y},12.5f,hot ? accent : paper);
        rectangle({x-8,y-2,16,10},ink);
        rectangle({x-6,y,12,8},{65,124,121,255});
        rectangle({x-.65f,y,1.3f,8},paper);
        triangle({x-11,y-2},{x,y-10},{x+11,y-2},{176,68,33,255});
        rectangle({x-2,y-6,4,2},paper);
    }
    if(hover) {
        const std::string name=std::string("HANGAR / ").append(hover->name);
        const float width=textWidth(name.c_str(),15)+16;
        const float x=std::clamp(hover->badge.x-width*.5f,0.f,std::max(0.f,view.width-width));
        const float y=hover->badge.y+(hover->badge.y>100 ? -46.f : 18.f);
        rectangle({x,y,width,27},ink);
        text(name.c_str(),{x+8,y+6},15,paper);
    }
}
}

#include "ui/map_weather.inl"

void placeText(const std::string& value, Rectangle area, Color color, bool alignEnd) {
    static const Typeface font(Fonts::load(),18);
    int start = int(area.x);
    if (alignEnd) start -= std::max(0,font.layout(value,[](int,int,const Image&){})-int(area.width));
    font.layout(value,[&](int left,int top,const Image& glyph) {
        const auto mask=static_cast<const unsigned char*>(glyph.data);
        const int x=start+left;
        if (x<area.x || x+glyph.width>area.x+area.width) return;
        for (int j=0;j<glyph.height;++j) {
            const auto line=mask+j*glyph.width;
            for (int i=0;i<glyph.width;) {
                if (line[i++]<96) continue;
                const int first=i-1;
                while (i<glyph.width && line[i]>=96) ++i;
                workshop_ui::rectangle({float(x+first),area.y+top+j,float(i-first),1},color);
            }
        }
    });
}

Renderer::Renderer(Fetch fetch)
    :tiles([fetch=std::move(fetch)](world::TileKey k,Data& data) {
        std::string bytes;
        if (!fetch || !fetch(k,bytes)) return false;
        data=decode(bytes);
        return bool(data);
    },48,3),worker([this] {
        for(;;) {
            try {
                run();
                return;
            } catch(const std::exception& e) {
                std::fprintf(stderr,"[chart] Unable to render map: %s\n",e.what());
                std::unique_lock lock(mutex);
                if(changed.wait_for(lock,std::chrono::seconds(2),[&]{return stop;})) return;
                dirty=true;
            }
        }
    }) {}

Renderer::~Renderer() {
    {
        std::scoped_lock lock(mutex);
        stop=true;
    }
    changed.notify_one();
    worker.join();
}

void Renderer::request(std::optional<View> view) {
    {
        std::scoped_lock lock(mutex);
        pending=view;
        dirty=true;
        ready.reset();
    }
    changed.notify_one();
}
std::unique_ptr<Sheet> Renderer::take() {
    std::scoped_lock lock(mutex);
    return std::move(ready);
}

void Renderer::run() {
    Fonts fonts;
    const auto regions=loadRegions();
    std::vector<world::TileKey> keys;
    std::vector<TilePosition> positions;
    std::size_t previous=0;
    for (;;) {
        std::unique_lock lock(mutex);
        auto wake=[&]{return stop || dirty;};
        if (previous==keys.size()) changed.wait(lock,wake);
        else changed.wait_for(lock,std::chrono::milliseconds(120),wake);
        if (stop) return;
        const auto view=pending;
        const bool redraw=std::exchange(dirty,false);
        lock.unlock();
        if (redraw) {
            keys.clear();
            positions=view ? view->tiles() : std::vector<TilePosition>{};
            for (auto p:positions)
                if (std::ranges::find(keys,p.key)==keys.end()) keys.push_back(p.key);
            tiles.retain(keys);
        }
        if (!view) { previous=0; continue; }
        tiles.request(keys);
        const auto count=tiles.size();
        if (!redraw && count==previous) continue;
        previous=count;
        auto next=std::make_unique<Sheet>();
        next->view=*view;
        next->total=int(keys.size());
        next->loaded=int(count);
        if (count) {
            Painter painter(*next);
            for(auto p:positions) if(auto tile=tiles.get(p.key)) {
                painter.pinned.push_back(std::move(*tile));
                painter.tile(p,*painter.pinned.back());
            }
            painter.lettering(fonts,regions);
        }
        lock.lock();
        if (pending && pending->zoom==view->zoom) ready=std::move(next);
    }
}

void Map::toggle(world::Geodetic position) {
    open=!open;
    dragging=false;
    following=true;
    view.center=project(position);
    displayed.reset();
    loaded=total=0;
    if (!open && renderer) {
        requested.reset();
        renderer->request(std::nullopt);
    }
}

void Map::controls(const workshop_ui::Input& input,Vector2 mouse,Vector2 delta,world::Geodetic position) {
    pointer=mouse;
    if(input.clicked[0] && weather.click(mouse,float(view.width))) {
        dragging=false;
        return;
    }
    if (input.pressed[KEY_HOME]) {
        following=true;
        view.center=project(position);
    }
    dragging=input.buttons[0] && (dragging || input.clicked[0]);
    const double speed=std::min(input.seconds,.1f)*560;
    const double dx=speed*(input.keys[KEY_LEFT]-input.keys[KEY_RIGHT]);
    const double dy=speed*(input.keys[KEY_UP]-input.keys[KEY_DOWN]);
    if (dx || dy || (dragging && !input.clicked[0] && (delta.x || delta.y))) {
        view.move(dx+(dragging?delta.x:0),dy+(dragging?delta.y:0));
        following=false;
    }
    if (input.wheel) {
        view.zoomAt(.5*input.wheel,mouse.x,mouse.y);
        following=false;
    }
    const int step=input.pressed[KEY_EQUAL]+input.pressed[KEY_KP_ADD]-input.pressed[KEY_MINUS]-input.pressed[KEY_KP_SUBTRACT];
    if (step) view.zoomAt(step,view.width*.5,view.height*.5);
}

void Map::preload(float w,float h,world::Geodetic position) {
    // Warm just the opening sheet on the existing worker. Leave the image
    // there until M is pressed; the menu needs neither a GPU upload nor a draw.
    if (!open && fetch && w>0 && h>0) requestSheet(w,h,position);
}

void Map::requestSheet(float w,float h,world::Geodetic position) {
    if (!renderer) renderer=std::make_unique<Renderer>(fetch);
    view.width=int(w); view.height=int(h);
    if (following) view.center=project(position);
    // Keep an overscan margin for immediate, sub-tile panning. A wheel gesture
    // scales the old sheet while the new vector detail is being downloaded.
    View next=view;
    next.width+=160; next.height+=160;
    const auto offset=requested ? view.screen(requested->center) : Point{};
    if (!requested || requested->zoom!=next.zoom || requested->width!=next.width ||
        requested->height!=next.height || std::abs(offset.x-w*.5)>48 || std::abs(offset.y-h*.5)>48) {
        requested=next;
        renderer->request(next);
    }
}

void Map::draw(workshop_ui::Canvas& canvas,float w,float h,world::Geodetic position,
               const std::function<void(const Sheet&)>& upload,const world::WeatherSample& live) {
    using namespace workshop_ui;
    requestSheet(w,h,position);
    const auto here=project(position);
    if (auto sheet=renderer->take()) {
        loaded=sheet->loaded;
        total=sheet->total;
        if (!sheet->pixels.empty()) {
            upload(*sheet);
            displayed=sheet->view;
        }
    }
    rectangle({0,0,w,h},empty);
    if (displayed) {
        const auto p=view.screen(displayed->center);
        const double ratio=view.scale()/displayed->scale();
        const double bw=displayed->width*ratio,bh=displayed->height*ratio;
        const double x=p.x-bw*.5,y=p.y-bh*.5;
        auto point=[&](float a,float b) {
            const auto pack=[](double t){return unsigned(std::clamp(t,0.,1.)*65535+.5);};
            unsigned u=pack((a-x)/bw),v=pack((b-y)/bh);
            canvas.vertices.push_back({{a,b,2},{uint8_t(u>>8),uint8_t(u),uint8_t(v>>8),uint8_t(v)}});
        };
        const float l=std::max(0.f,float(x)),t=std::max(0.f,float(y));
        const float r=std::min(w,float(x+bw)),b=std::min(h,float(y+bh));
        if (l<r && t<b) {point(l,t);point(r,t);point(r,b);point(l,t);point(r,b);point(l,b);}
    }
    const auto geo=world::tileCoordinate({},view.center.x,view.center.y);
    char status[180];
    std::snprintf(status,sizeof(status),"NORTH UP    /    Z %.1f    /    %.5f   %.5f    /    %s    /    %s %d OF %d",
        view.zoom,geo.latitude_deg,geo.longitude_deg,following?"FOLLOW":"PAN",
        total && loaded==total?"TILES":"LOADING",loaded,total);
    rectangle({0,0,w,48},ink);
    text("MAP",{21,12},23,accent);
    text(status,{90,16},15,paper);
    rectangle({0,h-54,w,54},ink);
    text("DRAG / ARROWS  PAN     WHEEL / +/-  ZOOM     HOME  FOLLOW     M / ESC  CLOSE",{21,h-35},15,paper);
    const double meters=40075016.69*std::cos(geo.latitude_deg*std::numbers::pi/180.)/view.scale();
    double length=std::pow(10.,std::floor(std::log10(150*meters)));
    if (5*length<=150*meters) length*=5;
    else if (2*length<=150*meters) length*=2;
    std::snprintf(status,sizeof(status),length>=1000?"%.0f KM":"%.0f M",length>=1000?length/1000:length);
    text(status,{w-176,h-43},15,paper);
    rectangle({w-176,h-19,float(length/meters),3},accent);
    const auto reading=weather.drawField(canvas,view,pointer,here,live);
    const auto player=view.screen(here);
    const Vector2 marker{float(player.x),float(player.y)};
    drawHangars(view,marker,pointer);
    if(marker.x>=0 && marker.x<w && marker.y>=48 && marker.y<h-54) {
        circle(marker,11,ink); circle(marker,9,paper); circle(marker,6,{213,73,43,255});
    }
    weather.drawPanel(w,pointer,reading);
}
} // namespace navigation
