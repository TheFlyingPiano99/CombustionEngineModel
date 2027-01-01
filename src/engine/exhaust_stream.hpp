#pragma once
#include <algorithm>
#include <cmath>
#include <cstddef>
#include <limits>
#include <stdexcept>
#include <utility>
#include <vector>

namespace SimulatorSandbox {

namespace cycle {
// A native observation at a physics boundary. Positive flow leaves the
// engine. Keep the two signals on one clock through playback and overflow.
struct ExhaustPoint {
    double time_s{}, pressure_kPa{}, flow_kg_s{}, firstBank_kg_s{};
};

class ExhaustStream {
    struct Span {
        ExhaustPoint a,b;
        std::size_t first,count;
    };
public:
    struct Batch {
        double origin_s, period_s;
        std::size_t count{};
        std::vector<Span> spans;

        template<class Emit>
        void render(Emit&& emit) const {
            for (const auto& s : spans) {
                for (std::size_t k = 0; k < s.count; ++k) {
                    const double time = origin_s+(s.first+k)*period_s;
                    const double width = s.b.time_s-s.a.time_s;
                    const double f = width > 0 ? std::clamp((time-s.a.time_s)/width,0.,1.) : 1.;
                    emit(ExhaustPoint{time,
                        std::lerp(s.a.pressure_kPa,s.b.pressure_kPa,f),
                        std::lerp(s.a.flow_kg_s,s.b.flow_kg_s,f),
                        std::lerp(s.a.firstBank_kg_s,s.b.firstBank_kg_s,f)});
                }
            }
        }
    };

    ExhaustStream(double start, double period, std::size_t capacity)
        : buffer{start,period}, limit(capacity) {
        if (!capacity || !(period > 0 && std::isfinite(period) && std::isfinite(start)))
            throw std::invalid_argument("Invalid exhaust recording clock");
        buffer.spans.reserve(std::min<std::size_t>(capacity,1024));
    }

    // One bounded operation per native tick, even at very high audio rates.
    // Store interpolation endpoints. The consumer generates the samples.
    void capture(ExhaustPoint a, ExhaustPoint b) {
        const double index = (b.time_s-buffer.origin_s)/buffer.period_s;
        if (!(index >= 0 && index < double(std::numeric_limits<std::size_t>::max()-1)) ||
            b.time_s < a.time_s || a.time_s < lastTime)
            throw std::invalid_argument("Invalid exhaust observation time");
        lastTime = b.time_s;
        auto through = std::size_t(index)+1;
        // Correct a rounding ambiguity at a sample boundary using the
        // same exact timestamp expression as the playback thread.
        if (buffer.origin_s+(through-1)*buffer.period_s > b.time_s) --through;
        else if (buffer.origin_s+through*buffer.period_s <= b.time_s) ++through;
        if (through <= next) return;
        const auto count = std::min(through-next,limit-buffer.count);
        if (count) buffer.spans.push_back({a,b,next,count});
        buffer.count += count;
        lost += through-next-count;
        next = through;
    }

    std::size_t dropped() const { return lost; }
    Batch take() {
        Batch result{buffer.origin_s,buffer.period_s,buffer.count,{}};
        if (buffer.count) {
            result.spans.assign(buffer.spans.begin(),buffer.spans.end());
            buffer.spans.clear();
            buffer.count = 0;
        }
        return result;
    }
private:
    Batch buffer;
    std::size_t limit, next{}, lost{};
    double lastTime = -std::numeric_limits<double>::infinity();
};
}

} // namespace SimulatorSandbox
