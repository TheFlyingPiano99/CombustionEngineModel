#pragma once
#include <condition_variable>
#include <future>
#include <deque>
#include <array>
#include <cstdio>
#include <set>
#include "world/route_parallel.hpp"
#include <mutex>
#include <thread>

namespace SimulatorSandbox {

namespace route_inspection {
void lowerPreloadPriority();

// One independent queue and thread per placement stage. A packaged task
// transfers its result without a future destructor joining the renderer.
class PreloadWorker {
    std::mutex mutex;
    std::condition_variable_any wake;
    std::deque<std::packaged_task<void()>> queue;
    bool lowPriority;
    std::jthread thread;
    void run(std::stop_token stop) {
        if(lowPriority) lowerPreloadPriority();
        while(!stop.stop_requested()) {
            std::packaged_task<void()> next;
            {
                std::unique_lock lock(mutex);
                if(!wake.wait(lock,stop,[&]{return !queue.empty();})) break;
                next=std::move(queue.front());
                queue.pop_front();
            }
            next();
        }
    }
public:
    explicit PreloadWorker(bool background=true):lowPriority(background) {}
    // Camera work takes precedence over speculative cells.
    template<class F>
    auto submit(F work,bool urgent=false) {
        std::packaged_task<std::invoke_result_t<F>()> task(std::move(work));
        auto result=task.get_future();
        {
            std::lock_guard lock(mutex);
            if(!thread.joinable())
                thread=std::jthread([this](std::stop_token stop){run(stop);});
            if(urgent) queue.emplace_front(std::move(task));
            else queue.emplace_back(std::move(task));
        }
        wake.notify_one();
        return result;
    }
};

// Only ready inputs enter the pool. A worker finishing a tile takes the
// nearest remaining input itself, even if the scene has stopped ticking.
template<class Cell>
class ReadyGeometry {
    using Rank=std::function<std::optional<world::routes::RoutePriority>(Cell)>;
    std::mutex mutex;
    Rank rank;
    world::routes::RouteBatch batch;
    void refresh() {
        if(!batch.due()) return;
        pending.clear();
        for(const auto& [cell,job]:work) if(rank(cell)) pending.push_back(cell);
    }
    std::map<Cell,std::function<void()>> work;
    std::vector<Cell> pending;
    std::set<Cell> active;
    std::array<bool,world::routes::routeLanes()> busy{};
    std::array<PreloadWorker,world::routes::routeLanes()> lanes;
    void run(size_t lane) {
        for(;;) {
            std::unique_lock lock(mutex);
            refresh();
            auto cell=world::routes::takeNearest(pending,rank);
            if(!cell) {busy[lane]=false;return;}
            active.insert(*cell);
            auto job=std::move(work.extract(*cell).mapped());
            lock.unlock();
            try {job();}
            catch(const std::exception& e) {std::fprintf(stderr,"[geometry-cell] %s\n",e.what());}
            lock.lock();
            active.erase(*cell);
            lock.unlock();
        }
    }
public:
    // Replace unclaimed work atomically so all three lanes see the
    // complete eligibility set before the first nearest-distance claim.
    void replace(Rank next,std::map<Cell,std::function<void()>> jobs) {
        std::lock_guard lock(mutex);
        rank=std::move(next);
        work=std::move(jobs);
        pending.clear();
        for(const auto& [cell,job]:work)
            if(!active.contains(cell) && rank(cell)) pending.push_back(cell);
        for(auto cell:active) work.erase(cell);
        size_t count=pending.size();
        for(size_t i=0;i<busy.size() && count;++i) if(!busy[i]) {
            lanes[i].submit([this,i]{run(i);});
            busy[i]=true;
            --count;
        }
    }
    void update(Rank next) {
        std::lock_guard lock(mutex);
        rank=std::move(next);
        refresh();
        std::erase_if(pending,[&](Cell cell){
            if(rank(cell)) return false;
            work.erase(cell);
            return true;
        });
    }
    template<class Show> void preview(Show show) {
        std::lock_guard lock(mutex);
        for(auto cell:pending) show(cell,world::routes::TileState::waiting);
        for(auto cell:active) show(cell,world::routes::TileState::processing);
    }
    void clear() {
        std::lock_guard lock(mutex);
        pending.clear();
        work.clear();
    }
    ~ReadyGeometry() {clear();}
    void publish(Cell cell,std::function<void()> job) {
        std::lock_guard lock(mutex);
        if(!rank || !rank(cell) || active.contains(cell) || !work.try_emplace(cell,std::move(job)).second) return;
        pending.push_back(cell);
        for(size_t i=0;i<busy.size();++i) if(!busy[i]) {
            lanes[i].submit([this,i]{run(i);});
            busy[i]=true;
            break;
        }
    }
};
}

} // namespace SimulatorSandbox
