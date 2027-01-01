#pragma once
#include <algorithm>
#include <array>
#include <cstdint>
#include <string>
#include <string_view>
#include <utility>

namespace SimulatorSandbox::workshop {
    // A serial rather than a queue: a slow audio device must never replay old syllables.
    struct SpeechCue {
        std::uint32_t serial{};
        char letter{};
        bool excited{};
    };

    class Dialogue {
    public:
        enum class Event { welcome, gust, gale, sustained, easing, thinAir, freezing, heat, delivery, inspection };
        // Own the words: a custom layout can be edited or replaced while a line is playing.
        struct Line { std::string first, second; };
        struct VisibleLine { std::string_view first, second; };

        void trigger(Event event, Line comment = {}) {
            static const std::array<Line, 3> gusts{{
                {"Whoa! That gust caught my notebook!", "Give me a second to grab the pages."},
                {"There goes my pencil!", "Did you see where it landed?"},
                {"I can feel that slipstream from here.", "Look at the smoke curling past me!"}
            }};
            static const std::array<Line, 2> gales{{
                {"Hey! A little less throttle, please!", "I can barely keep my footing!"},
                {"My goggles are trying to take off!", "Can you ease her back a notch?"}
            }};
            switch (event) {
            case Event::delivery:
            case Event::inspection: line = std::move(comment); break;
            case Event::thinAir: line = {"I'm getting light-headed!", "Could we bring the pressure back up?"}; break;
            case Event::freezing: line = {"My fingers are freezing!", "I can barely hold this wrench."}; break;
            case Event::heat: line = {"It's boiling in here!", "Can we cool the hangar down?"}; break;
            case Event::welcome:
                line = {"Welcome to the workshop!", "Pull up a stool. Which engine shall we try?"};
                break;
            case Event::gust: line = gusts[gustIndex++ % gusts.size()]; break;
            case Event::gale: line = gales[galeIndex++ % gales.size()]; break;
            case Event::sustained:
                line = {"Still blowing hard out here!", "I should move out of the slipstream."};
                break;
            case Event::easing:
                line = {"Whew... that's better.", "Now I can hear myself think again."};
                break;
            }
            current = event;
            visible = 0;
            age = nextLetter = nextSound = hold = 0;
            cue.letter = 0;
            cue.excited = event == Event::gust || event == Event::gale || event == Event::sustained;
        }

        // Wind events use simulation time. A short spike cannot start an episode,
        // and crossing the threshold repeatedly cannot retrigger the same line.
        void wind(float dt, float speed, bool loaded) {
            if (dt <= 0) return;
            cooldown = std::max(0.f, cooldown - dt);
            const bool exposed = loaded && speed >= (reacted ? 5.f : 8.f);
            if (!exposed) {
                strong = 0;
                if (!reacted) duration = 0;
                if ((quiet += dt) >= 1.8f) {
                    if (reacted && severe && !active() && cooldown <= 0) trigger(Event::easing);
                    reacted = severe = sustained = false;
                    duration = 0;
                }
                return;
            }
            quiet = 0;
            duration += dt;
            strong = speed >= 16.f ? strong + dt : 0;
            if (active() || cooldown > 0) return;
            if (!severe && strong >= .6f) {
                trigger(Event::gale);
                reacted = severe = true;
            } else if (!reacted && duration >= .8f) {
                trigger(Event::gust);
                reacted = true;
            } else if (reacted && !sustained && duration >= 22.f) {
                trigger(Event::sustained);
                sustained = true;
            } else return;
            cooldown = 9.f;
        }

        void atmosphere(float kPa, float celsius) {
            if (kPa > 75) thin = false;
            if (celsius > 3) cold = false;
            if (celsius < 32) hot = false;
            if (active()) return;
            if (kPa < 70 && !thin) { thin = true; trigger(Event::thinAir); }
            else if (celsius < 0 && !cold) { cold = true; trigger(Event::freezing); }
            else if (celsius > 35 && !hot) { hot = true; trigger(Event::heat); }
        }

        void endInspection() {
            if (current == Event::inspection) dismiss();
        }

        void resetWind() {
            if (current != Event::welcome && current != Event::inspection) dismiss();
            duration = quiet = strong = cooldown = 0;
            reacted = severe = sustained = false;
        }

        // Text uses the real clock, so a paused engine never strands a half-spoken line.
        void advance(float dt) {
            if (!active()) return;
            age += dt;
            if (complete()) {
                if ((hold += dt) >= 4.f) dismiss();
                return;
            }
            while (!complete() && age >= nextLetter) {
                const char c = visible < line.first.size() ? line.first[visible] : line.second[visible - line.first.size()];
                ++visible;
                if (((c >= 'A' && c <= 'Z') || (c >= 'a' && c <= 'z')) && age >= nextSound) {
                    ++cue.serial;
                    cue.letter = c;
                    nextSound = age + .067f;
                }
                nextLetter += c == ',' ? .13f : c == '.' || c == '?' || c == '!' ? .21f : .032f;
                if (visible == line.first.size()) nextLetter += .1f;
            }
        }

        void finish() {
            if (complete()) dismiss();
            else { visible = length(); cue.letter = 0; }
        }
        void dismiss() { line = {}; visible = 0; cue.letter = 0; }
        bool active() const { return !line.first.empty(); }
        bool complete() const { return visible == length(); }
        Event event() const { return current; }
        VisibleLine shown() const {
            return {std::string_view(line.first).substr(0, visible),
                    std::string_view(line.second).substr(0, visible > line.first.size() ? visible - line.first.size() : 0)};
        }
        float elapsed() const { return age; }
        SpeechCue speech() const { return cue; }

    private:
        std::size_t length() const { return line.first.size() + line.second.size(); }
        Line line{};
        bool thin = false, cold = false, hot = false;
        Event current = Event::welcome;
        SpeechCue cue;
        std::size_t visible = 0, gustIndex = 0, galeIndex = 0;
        float age = 0, nextLetter = 0, nextSound = 0, hold = 0;
        float duration = 0, quiet = 0, strong = 0, cooldown = 0;
        bool reacted = false, severe = false, sustained = false;
    };
}
