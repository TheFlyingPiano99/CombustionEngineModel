#pragma once
#include "ui/workshop_ui.hpp"
#include "world/chart.hpp"
#include "world/weather_service.hpp"
#include <future>

namespace SimulatorSandbox {

namespace navigation {

// Keep wind in east/north components all the way through interpolation.
// Averaging compass bearings would reverse a flow straddling north.
struct Conditions {
    float clouds,temperature,east,north,precipitation;
    explicit Conditions(const world::WeatherSample& s)
        :clouds(s.cloudCover),temperature(s.temperature_C),east(s.windEast_m_s),north(s.windNorth_m_s),
         precipitation(s.precipitation_mm_h) {}
    static Conditions mix(Conditions a,Conditions b,float t) {
        a.clouds=std::lerp(a.clouds,b.clouds,t);
        a.temperature=std::lerp(a.temperature,b.temperature,t);
        a.east=std::lerp(a.east,b.east,t);
        a.north=std::lerp(a.north,b.north,t);
        a.precipitation=std::lerp(a.precipitation,b.precipitation,t);
        return a;
    }
};

struct WeatherGrid {
    // At most 9 x 7 points, snapped to a world lattice with a margin for
    // panning. At street zoom don't request sub-kilometre forecasts.
    struct Region {
        int divisions=0,left=0,top=0;
        bool globe=false; // equal latitude bands instead of the chart's Mercator spacing
        bool operator==(const Region&) const = default;
        int width() const { return std::min(divisions,9); }
        static Region forView(const world::chart::View& view) {
            const int n=std::clamp(int(view.scale()*std::min(6./view.width,4./view.height)),6,8192);
            const int x=n<=9 ? 0 : (int(std::round(view.center.x*n))+n-4)%n;
            return {n,x,std::clamp(int(std::round(view.center.y*n))-3,0,n-6)};
        }
    };
    using Fetch=world::WeatherService::Fetcher;
    Region region;
    std::vector<world::WeatherSample> samples;
    std::optional<Conditions> at(world::chart::Point p) const;
    bool fresh() const;
    static WeatherGrid download(Region region,const Fetch& fetch,const WeatherGrid& cached);
};

// Two small forecast windows for the 3D sky. Four scalar readings pack
// into each vec4 in the lighting uniform. No planet-sized cloud texture.
struct CloudField {
    Vector4 grid{}; // divisions, left, top, confidence
    std::array<float,64> cover{};
};
class CloudForecast {
    using Clock=std::chrono::steady_clock;
    WeatherGrid current,previous;
    WeatherGrid::Region wanted;
    std::future<WeatherGrid> pending;
    Clock::time_point settled{},nextRequest{},received{};
public:
    static WeatherGrid::Region region(world::Geodetic eye,bool global);
    CloudField update(WeatherGrid::Region request,const WeatherGrid::Fetch& fetch,
                      Clock::time_point now=Clock::now());
};

class MapWeather {
public:
    static Rectangle panelBounds(float w) {return {w-334,62,314,148};}
    enum class Layer { clouds,wind,temperature,precipitation };
    Layer layer=Layer::clouds;
    bool enabled=false;
    WeatherGrid::Fetch fetch;
    std::optional<Conditions> drawField(workshop_ui::Canvas& canvas,const world::chart::View& view,
              Vector2 mouse,world::chart::Point player,const world::WeatherSample& live);
    void drawPanel(float width,std::optional<Conditions> reading) const;
private:
    using Clock=std::chrono::steady_clock;
    WeatherGrid grid,previous;
    WeatherGrid::Region wanted;
    std::future<WeatherGrid> pending;
    Clock::time_point settled{},nextRequest{},received{};
    bool failed=false;
    void update(const world::chart::View& view);
};
}

} // namespace SimulatorSandbox
