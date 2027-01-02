#pragma once
#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <memory>
#include <numbers>
#include <vector>

namespace SimulatorSandbox {

namespace vehicle_audio { class Feed; }
namespace spatial {
    using Point = std::array<float, 3>;
    struct Listener {
        Point eye{0, -3, 0}, right{1, 0, 0}, forward{0, 1, 0}, up{0, 0, 1};
        Point switches{}, radio{}, quay{}, bench{}, engineer{};
        bool operator==(const Listener&) const = default;

        // A smooth outer limit for local sounds, in addition to the voice's
        // inverse-distance gain. All source and listener positions are metres.
        float proximity(Point source, float inner, float outer) const {
            const float distance=std::hypot(eye[0]-source[0],eye[1]-source[1],eye[2]-source[2]);
            const float t=std::clamp((outer-distance)/(outer-inner),0.f,1.f);
            return t*t*(3-2*t);
        }
        float radioReach() const { return proximity(radio,25,120); }

        // A remote vehicle shares the camera's terrain origin. Keep the
        // workshop emitters at their existing offsets from the listener.
        Listener inTerrainFrame(Point camera) const {
            auto local=*this;
            local.eye=camera;
            for(auto* emitter:{&local.switches,&local.radio,&local.quay,&local.bench,&local.engineer})
                for(int i=0;i<3;++i) (*emitter)[i]=camera[i]+((*emitter)[i]-eye[i]);
            return local;
        }
    };

    struct WinchSound {
        Point position{};
        unsigned breaks=0;
        bool running=false;
        float rate=0,load=0;
    };

    struct LaunchSound {
        Point position{};
        std::shared_ptr<vehicle_audio::Feed> exhaust;
        float rpm{};
        bool allowBridge=false;
        bool unattended=false;
    };

    struct RoadMotor {
        std::uint64_t id=0;
        Point position{};
        float firingHz=0,load=0,gain=0;
    };
    using TrafficSounds=std::array<RoadMotor,3>;

    enum Source { exhaustA, exhaustB, propeller, starter, blower, boost, primer, auxiliary,
                  fuel, oil, water, contact, oilSpray, coolantSpray, sourceCount };
    using Positions = std::array<Point, sourceCount>;

    struct Stereo {
        float left{}, right{};
        Stereo& operator+=(Stereo b) { left += b.left; right += b.right; return *this; }
    };

    // The compact KEMAR measurements include ear arrival times and pinna cues.
    // Interpolate in direction space only when the relative pose changes.
    class Voice {
        static constexpr int taps = 144;
        struct Filter { std::array<float, taps> left{}, right{}; };
        static Filter response(float azimuth, float elevation, unsigned rate);
        Filter filter{}, target{};
        std::array<float, 2 * taps> history{};
        std::vector<float> path;
        unsigned rate;
        int write = 0, head = 0, tail = 0, fade = 0;
        float delay = 0, nextDelay = 0, gain = 0, nextGain = 0, loss = 1, nextLoss = 1, air = 0, bass = 0;
        Point last{};
        bool placed = false;

        float read(float offset) const {
            const int whole = int(offset);
            const int i = (write - whole) & 8191;
            return std::lerp(path[i], path[(i - 1) & 8191], offset - whole);
        }

    public:
        explicit Voice(unsigned sampleRate = 48000) : path(8192), rate(sampleRate) {}

        void place(const Listener& listener, Point point) {
            for (int i = 0; i < 3; ++i) point[i] -= listener.eye[i];
            const auto dot = [&](Point v) { return point[0]*v[0] + point[1]*v[1] + point[2]*v[2]; };
            const Point local{dot(listener.right), dot(listener.forward), dot(listener.up)};
            // Finish a delay crossfade before accepting another pose. Otherwise
            // input updates faster than 100 Hz can keep restarting the old tap.
            if (placed && (last == local || (tail && fade))) return;
            last = local;
            const float distance = std::sqrt(dot(point));
            constexpr float deg = 180 / std::numbers::pi_v<float>;
            target = response(deg * std::atan2(local[0], local[1]),
                              deg * std::atan2(local[2], std::hypot(local[0], local[1])), rate);
            nextDelay = std::min(distance * rate / 343.f, 8190.f);
            // Finite source radius avoids a singularity inside a machine.
            nextGain = 2.4f / std::sqrt(1.44f + distance * distance);
            nextLoss = 1 - std::exp(-2 * std::numbers::pi_v<float> * 17500 / (rate * (1 + .085f * distance)));
            if (!placed || !tail) {
                filter = target;
                delay = nextDelay;
                gain = nextGain;
                loss = nextLoss;
                fade = 0;
            } else {
                fade = std::max(1, int(rate / 100));
            }
            placed = true;
        }

        Stereo process(float sample) {
            if (std::abs(sample) > 1e-10f) tail = 8192 + taps + int(rate / 25);
            else if (!tail) return {};
            else --tail;
            // Restore bass below the measurement speaker's low-frequency rolloff.
            bass += (sample - bass) * (700.f / rate);
            if (fade) loss += (nextLoss - loss) / fade;
            air += (sample + 1.8f * bass - air) * loss;
            path[write] = air;
            float input = read(delay) * gain;
            if (fade) {
                // Crossfade delay taps on camera cuts; do not pitch-bend a running engine.
                const float a = 1.f / fade;
                input = std::lerp(input, read(nextDelay) * nextGain, 1.f - float(fade - 1) / std::max(1u, rate / 100));
                for (int i = 0; i < taps; ++i) {
                    filter.left[i] += (target.left[i] - filter.left[i]) * a;
                    filter.right[i] += (target.right[i] - filter.right[i]) * a;
                }
                if (!--fade) { delay = nextDelay; gain = nextGain; }
            }
            write = (write + 1) & 8191;
            head = head ? head - 1 : taps - 1;
            history[head] = history[head + taps] = input;
            // Independent partial sums keep the FIR vectorizable without fast-math.
            float l[4]{}, r[4]{};
            for (int i = 0; i < taps; i += 4) {
                for (int j = 0; j < 4; ++j) {
                    l[j] += history[head + i + j] * filter.left[i + j];
                    r[j] += history[head + i + j] * filter.right[i + j];
                }
            }
            return {l[0]+l[1]+l[2]+l[3], r[0]+r[1]+r[2]+r[3]};
        }
    };

    // Sparse stereo room impulse: asymmetric early returns from the hangar
    // walls and rafters, with a damped recirculating late field.
    class Room {
        std::vector<float> history;
        int cursor = 0;
        std::array<int, 6> lag{};
        float damped = 0;
    public:
        explicit Room(unsigned rate = 48000) : history(rate / 8 + 1) {
            constexpr std::array ms{13, 19, 37, 43, 71, 89};
            for (int i = 0; i < 6; ++i) lag[i] = int(rate * ms[i] / 1000);
        }
        Stereo process(Stereo direct) {
            const auto tap = [&](int i) {
                int index = cursor - lag[i];
                return history[index < 0 ? index + int(history.size()) : index];
            };
            const float late = .28f * tap(4) - .21f * tap(5);
            const Stereo wet{.072f*tap(0) + .043f*tap(3) + .035f*tap(4),
                             .069f*tap(1) + .046f*tap(2) + .033f*tap(5)};
            damped += .36f * (.5f * (direct.left + direct.right) + late - damped);
            history[cursor] = std::abs(damped) < 1e-12f ? 0 : damped;
            if (++cursor == int(history.size())) cursor = 0;
            direct += wet;
            return direct;
        }
    };
}

} // namespace SimulatorSandbox
