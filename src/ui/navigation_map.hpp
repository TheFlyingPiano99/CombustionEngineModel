#pragma once
#include "world/chart.hpp"
#include "ui/workshop_ui.hpp"

namespace navigation {
using Fetch=world::TileStreamService::Fetcher;

struct Sheet {
    world::chart::View view;
    std::vector<Color> pixels;
    int loaded=0,total=0,names=0;
};

// One pending view, one completed image. New input supersedes queued work.
class Renderer {
public:
    explicit Renderer(Fetch fetch);
    ~Renderer();
    void request(std::optional<world::chart::View> view);
    std::unique_ptr<Sheet> take();
private:
    void run();
    world::TileStream<world::chart::Data> tiles;
    std::mutex mutex;
    std::condition_variable changed;
    std::optional<world::chart::View> pending;
    std::unique_ptr<Sheet> ready;
    bool stop=false,dirty=false;
    std::thread worker;
};

class Map {
public:
    bool open=false;
    world::chart::View view;
    bool following=true;
    void toggle(world::Geodetic position);
    void controls(const workshop_ui::Input& input,Vector2 mouse,Vector2 delta,world::Geodetic position);
    void draw(workshop_ui::Canvas& canvas,float w,float h,world::Geodetic position,
              const std::function<void(const Sheet&)>& upload);
    Fetch fetch;
private:
    std::unique_ptr<Renderer> renderer;
    std::optional<world::chart::View> requested,displayed;
    int loaded=0,total=0;
    bool dragging=false;
};
}
