// Included in namespace navigation alongside the map palette.
std::optional<Conditions> WeatherGrid::at(world::chart::Point p) const {
    if(samples.empty() || p.y<0 || p.y>1) return {};
    const int n=region.divisions,w=region.width();
    double x=p.x*n-region.left;
    x-=std::floor(x/n)*n;
    const double y=region.globe ?
        std::clamp(3.-std::atan(std::sinh((.5-p.y)*2*std::numbers::pi))*180./(25*std::numbers::pi),0.,6.) :
        p.y*n-region.top;
    if((w<n && x>w-1) || y<0 || y>6) return {};
    const int i=int(x),j=std::min(int(y),5);
    const auto row=[&](int k) {
        return Conditions::mix(Conditions(samples[k*w+i]),Conditions(samples[k*w+(i+1)%w]),float(x-i));
    };
    return Conditions::mix(row(j),row(j+1),float(y-j));
}

bool WeatherGrid::fresh() const {
    const double cutoff=world::weatherUnixNow()-600;
    return !samples.empty() && std::ranges::all_of(samples,[&](const auto& s){return s.observedUnixSeconds>cutoff;});
}

WeatherGrid WeatherGrid::download(Region region,const Fetch& fetch,const WeatherGrid& cached) {
    WeatherGrid result{region};
    const int n=region.divisions,w=region.width();
    result.samples.resize(w*7);
    std::vector<int> missing;
    std::ostringstream lat,lon;
    for(auto* out:{&lat,&lon}) {
        out->imbue(std::locale::classic());
        *out<<std::fixed<<std::setprecision(5);
    }
    // Reuse the overlapping rows and columns when panning. A batch
    // contains only new or expired points, never one request per point.
    const double cutoff=world::weatherUnixNow()-600;
    for(int j=0;j<7;++j) for(int i=0;i<w;++i) {
        const int x=(region.left+i)%n,y=region.top+j,k=j*w+i;
        if(cached.region.divisions==n && cached.region.globe==region.globe) {
            const int a=(x-cached.region.left+n)%n,b=y-cached.region.top;
            if(a<w && b>=0 && b<7) {
                const auto& s=cached.samples[b*w+a];
                if(s.observedUnixSeconds>cutoff) { result.samples[k]=s; continue; }
            }
        }
        auto geo=world::tileCoordinate({},double(x)/n,double(y)/n);
        if(region.globe) geo.latitude_deg=75.-25.*j;
        if(!missing.empty()) { lat<<','; lon<<','; }
        lat<<geo.latitude_deg;
        lon<<geo.longitude_deg;
        missing.push_back(k);
    }
    if(missing.empty()) return result;
    const auto url="https://api.open-meteo.com/v1/forecast?latitude="+lat.str()+"&longitude="+lon.str()+
        "&current=temperature_2m,relative_humidity_2m,surface_pressure,wind_speed_10m,wind_direction_10m,cloud_cover"
        ",precipitation&wind_speed_unit=ms";
    std::string body;
    if(!fetch || !fetch(url,body)) return {};
    auto readings=nlohmann::json::parse(body,nullptr,false);
    if(readings.is_object()) readings=nlohmann::json::array({readings});
    if(!readings.is_array() || readings.size()!=missing.size()) return {};
    for(std::size_t i=0;i<missing.size();++i) {
        auto& item=readings[i];
        if(!item.is_object() || !item["current"].is_object() || !item["current"]["cloud_cover"].is_number() ||
           !item["current"]["precipitation"].is_number()) return {};
        const auto id=item.value("location_id",i);
        if(id>=missing.size() || result.samples[missing[id]].valid) return {};
        auto reading=world::parseOpenMeteo(item.dump());
        if(!reading.valid) return {};
        result.samples[missing[id]]=reading;
    }
    return result;
}

WeatherGrid::Region CloudForecast::region(world::Geodetic eye,bool global) {
    if(global) return {9,0,0,true};
    constexpr int n=256;
    const auto p=world::chart::project(eye);
    return {n,(int(std::round(p.x*n))+n-4)%n,std::clamp(int(std::round(p.y*n))-3,0,n-6)};
}

CloudField CloudForecast::update(WeatherGrid::Region request,const WeatherGrid::Fetch& fetch,
                                 Clock::time_point now) {
    using namespace std::chrono_literals;
    if(wanted!=request) {
        wanted=request;
        settled=now+(request.globe ? 0ms : 600ms);
    }
    if(pending.valid() && pending.wait_for(0s)==std::future_status::ready) {
        WeatherGrid result;
        try { result=pending.get(); } catch(const std::exception&) {}
        if(result.samples.empty()) nextRequest=now+60s;
        else {
            previous=std::move(current);
            current=std::move(result);
            received=now;
        }
    }
    if(fetch && !pending.valid() && now>=settled && now>=nextRequest &&
       (current.region!=request || !current.fresh())) {
        nextRequest=now+30s;
        pending=std::async(std::launch::async,WeatherGrid::download,request,fetch,current);
    }
    CloudField out;
    if(current.samples.empty()) return out;
    const auto r=current.region;
    const float t=std::clamp(std::chrono::duration<float>(now-received).count()/8.f,0.f,1.f);
    out.grid={float(r.divisions),float(r.left),float(r.top),previous.samples.empty()?t:1.f};
    for(int k=0;k<int(current.samples.size());++k) {
        float c=current.samples[k].cloudCover;
        if(t<1 && !previous.samples.empty()) {
            if(r==previous.region) c=std::lerp(previous.samples[k].cloudCover,c,t);
            else if(auto old=previous.at({double(r.left+k%9)/r.divisions,double(r.top+k/9)/r.divisions}))
                c=std::lerp(old->clouds,c,t);
        }
        out.cover[k]=c;
    }
    return out;
}

void MapWeather::update(const world::chart::View& view) {
    using namespace std::chrono_literals;
    const auto now=Clock::now();
    const auto region=WeatherGrid::Region::forView(view);
    if(region!=wanted) {
        wanted=region;
        settled=now+400ms;
    }
    if(pending.valid()) {
        if(pending.wait_for(0s)!=std::future_status::ready) return;
        WeatherGrid next;
        try { next=pending.get(); } catch(const std::exception&) {}
        failed=next.samples.empty();
        if(failed) nextRequest=now+30s;
        else if(next.region==wanted) {
            previous=std::move(grid);
            grid=std::move(next);
            received=now;
        }
    }
    if(!fetch || now<settled || now<nextRequest || (grid.region==region && grid.fresh())) return;
    nextRequest=now+5s;
    pending=std::async(std::launch::async,WeatherGrid::download,region,fetch,grid);
}

namespace {
using Layer=MapWeather::Layer;
Rectangle weatherButton(float w) { return {w-166,7,146,34}; }
Rectangle weatherPanel(float w) { return {w-334,62,314,148}; }
constexpr const char* labels[]={"CLOUDS","WIND","TEMP","PRECIP"};
Rectangle layerButton(float w,int i) { return {w-324+i*74.f,72,71,31}; }

// Each ramp is shared by the map and its key.
Color weatherColor(Layer layer,float t) {
    constexpr Color ramps[][5]={
        {{5,45,145,255},{0,159,236,255},{252,254,255,255},{123,100,182,255},{26,6,56,255}},
        {{104,187,209,255},{22,174,140,255},{238,212,69,255},{238,114,42,255},{166,40,87,255}},
        {{68,48,171,255},{28,143,232,255},{66,207,161,255},{255,199,50,255},{210,43,35,255}},
        {{226,232,235,255},{29,174,229,255},{5,171,106,255},{255,186,40,255},{192,22,82,255}}
    };
    const auto& ramp=ramps[int(layer)];
    const float x=4*std::clamp(t,0.f,1.f);
    const int i=std::min(3,int(x));
    return blend(ramp[i],ramp[i+1],x-i);
}

void windArrow(Vector2 center,const Conditions& value) {
    using namespace workshop_ui;
    const float speed=std::hypot(value.east,value.north);
    if(speed<.25f) { circle(center,4,paper); circle(center,2,ink); return; }
    const float dx=value.east/speed,dy=-value.north/speed;
    const float strength=speed/(speed+10.f);
    const float half=5+23*strength,head=5+10*strength;
    auto point=[&](float x,float y) { return Vector2{center.x+x*dx-y*dy,center.y+x*dy+y*dx}; };
    for(int pass=0;pass<2;++pass) {
        const Color color=pass ? ink : paper;
        const float rim=pass ? 0.f : 1.5f;
        const float thickness=1.6f+5*strength+2*rim;
        line(point(-half-rim,0),point(half-head*.75f,0),thickness,color);
        const float wing=.58f*head+rim;
        triangle(point(half+rim,0),point(half-head-rim,wing),point(half-head-rim,-wing),color);
    }
}
}

bool MapWeather::click(Vector2 mouse,float width) {
    if(CheckCollisionPointRec(mouse,weatherButton(width))) {
        enabled=!enabled;
        return true;
    }
    if(!enabled || !CheckCollisionPointRec(mouse,weatherPanel(width))) return false;
    for(int i=0;i<int(std::size(labels));++i) if(CheckCollisionPointRec(mouse,layerButton(width,i))) layer=Layer(i);
    return true;
}

std::optional<Conditions> MapWeather::drawField(workshop_ui::Canvas& canvas,const world::chart::View& view,
        Vector2 mouse,world::chart::Point player,const world::WeatherSample& live) {
    if(!enabled) return {};
    update(view);
    const double scale=view.scale(),cx=view.width*.5,cy=view.height*.5;
    const float left=float(std::max(0.,cx-scale*.5)),right=float(view.width)-left;
    const float top=float(std::max(48.,cy-view.center.y*scale));
    const float bottom=float(std::min(view.height-54.,cy+(1.-view.center.y)*scale));
    if(left>=right || top>=bottom) return {};
    const float fade=std::min(1.f,std::chrono::duration<float>(Clock::now()-received).count()/8.f);
    const double localRadius=std::min(1./wanted.divisions,
        5000.*std::cosh((.5-player.y)*2*std::numbers::pi)/40075016.69);
    const auto sample=[&](double x,double y) -> std::optional<Conditions> {
        const world::chart::Point p{view.center.x+(x-cx)/scale,
                                    std::clamp(view.center.y+(y-cy)/scale,0.,1.)};
        auto value=grid.at(p);
        if(value && fade<1) if(auto old=previous.at(p)) value=Conditions::mix(*old,*value,fade);
        // The player sees exactly the time-interpolated reading used by
        // the 3D sky. Don't paint that single reading over distant places.
        if(live.valid) {
            const double dx=std::remainder(p.x-player.x,1.),dy=p.y-player.y;
            const float r2=float((dx*dx+dy*dy)/(localRadius*localRadius));
            if(r2<1) {
                if(!value) return Conditions(live);
                value=Conditions::mix(*value,Conditions(live),(1-r2)*(1-r2));
            }
        }
        return value;
    };

    // The existing Vulkan UI pipeline interpolates vertex tints. No map
    // texture upload or re-rasterization when the layer changes or pans.
    const int cols=int(std::ceil((right-left)/28)),rows=int(std::ceil((bottom-top)/28));
    std::vector<workshop_ui::Vertex> strip(cols+1);
    for(int j=0;j<=rows;++j) {
        const float y=std::lerp(top,bottom,float(j)/rows);
        workshop_ui::Vertex a{},d{};
        for(int i=0;i<=cols;++i) {
            const float x=std::lerp(left,right,float(i)/cols);
            Color color{};
            if(const auto v=sample(x,y)) {
                // A square-root scale keeps drizzle visible beside downpours.
                const float t=layer==Layer::precipitation ? std::sqrt(v->precipitation/16.f) :
                              layer==Layer::clouds ? v->clouds :
                              layer==Layer::temperature ? (v->temperature+20)/60 : std::hypot(v->east,v->north)/20;
                color=weatherColor(layer,t);
                color.a=191; // 75% of 255
            }
            const workshop_ui::Vertex b=strip[i],c{{x,y,0},color};
            if(i && j && (a.color.a || b.color.a || c.color.a || d.color.a))
                canvas.vertices.insert(canvas.vertices.end(),{a,b,c,a,c,d});
            strip[i]=c;
            a=b;
            d=c;
        }
    }
    if(layer==Layer::wind) {
        using namespace workshop_ui;
        for(int j=0;top+72+j*80<bottom;++j) for(int i=0;left+70+i*80<right;++i) {
            const float x=left+40+i*80,y=top+32+j*80;
            if(auto v=sample(x,y)) {
                windArrow({x,y},*v);
                if((i+j)%3==0) {
                    char speed[16];
                    std::snprintf(speed,sizeof(speed),"%.1f",std::hypot(v->east,v->north));
                    const float w=textWidth(speed,14);
                    rectangle({x-w*.5f-3,y+28,w+6,15},ink);
                    text(speed,{x-w*.5f,y+31},14,paper);
                }
            }
        }
    }
    if(mouse.x<left || mouse.x>right || mouse.y<top || mouse.y>bottom ||
       CheckCollisionPointRec(mouse,weatherPanel(float(view.width)))) return {};
    return sample(mouse.x,mouse.y);
}

void MapWeather::drawPanel(float w,Vector2 mouse,std::optional<Conditions> reading) const {
    using namespace workshop_ui;
    const auto button=[&](Rectangle r,const char* label,bool selected) {
        const bool hover=CheckCollisionPointRec(mouse,r);
        rectangle(r,selected ? accent : hover ? Color{77,108,119,255} : Color{49,74,81,255});
        if(hover || !enabled) border(r,1,paper);
        text(label,{r.x+(r.width-textWidth(label,15))*.5f,r.y+(r.height-11)*.5f},15,selected ? ink : paper);
    };
    button(weatherButton(w),enabled ? "WEATHER  ON" : "WEATHER  OFF",enabled);
    if(!enabled) return;
    const auto panel=weatherPanel(w);
    rectangle(panel,ink);
    for(int i=0;i<int(std::size(labels));++i) button(layerButton(w,i),labels[i],int(layer)==i);
    const int x=int(panel.x)+13;
    for(int i=0;i<4;++i)
        gradientH(x+i*72,115,72,10,weatherColor(layer,i*.25f),weatherColor(layer,(i+1)*.25f));
    constexpr const char* ticks[][3]={{"0%","50%","100%"},{"0 M/S","10 M/S","20+ M/S"},
                                     {"-20 C","10 C","40+ C"},{"0 MM/H","4 MM/H","16+ MM/H"}};
    for(int i=0;i<3;++i) {
        const auto label=ticks[int(layer)][i];
        text(label,{x+i*(288-textWidth(label,14))*.5f,132},14,paper);
    }
    char value[64]="MOVE CURSOR OVER MAP";
    if(reading) {
        const auto& v=*reading;
        if(layer==Layer::clouds) std::snprintf(value,sizeof(value),"CLOUD COVER   %.0f%%",v.clouds*100);
        else if(layer==Layer::precipitation) std::snprintf(value,sizeof(value),"PRECIP   %.2f MM/H",v.precipitation);
        else if(layer==Layer::temperature) std::snprintf(value,sizeof(value),"AIR TEMP   %.1f C",v.temperature);
        else if(std::hypot(v.east,v.north)<.25f) std::snprintf(value,sizeof(value),"WIND   CALM");
        else std::snprintf(value,sizeof(value),"%.1f M/S   TO %03d DEG",std::hypot(v.east,v.north),
                 (int(std::round(std::atan2(v.east,v.north)*180/std::numbers::pi))+360)%360);
    }
    text(value,{float(x),156},17,accent);
    const char* status=!fetch ? "LOCAL ONLY" : failed ? "RETRYING" :
        pending.valid() || grid.region!=wanted ? "LOADING" : "INTERPOLATED";
    text("OPEN-METEO",{float(x),185},14,paper);
    text(status,{x+288-textWidth(status,14),185},14,paper);
}
