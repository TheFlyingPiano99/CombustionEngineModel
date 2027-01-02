#pragma once
#include "common/atmosphere.hpp"
#include <chrono>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <sstream>
#include <string>
#include <vector>
#include <ctime>
#include <locale>
#include <stdexcept>

namespace SimulatorSandbox::performance {
    struct Point {
        float pressure{}, throttle{}, governor{};
        int boost{}; // 0 off, 1 low, 2 high, 3 permanently geared
        float rpm{}, propRPM{}, power{}, fuel{}, thrust{}, manifold{}, pitch{}, seconds{};
        int quality{}; // 0 steady, 1 timed out, 2 stalled
    };

    struct Profile {
        std::string engine, stamp;
        float temperature{}, mixture{};
        std::vector<Point> points;
        std::filesystem::path path;
    };

    inline std::vector<Point> grid(Atmosphere air, float minimum, float maximum, bool blower, bool fixedDrive = false, bool permanentDrive = false) {
        std::vector<float> pressures{101.325f, Atmosphere::altitude(2500).pressure_kPa,
                                    Atmosphere::altitude(5000).pressure_kPa};
        if (std::ranges::none_of(pressures, [&](float p){ return std::abs(p-air.pressure_kPa) < .05f; }))
            pressures.push_back(air.pressure_kPa);
        std::ranges::sort(pressures, std::greater<>{});
        std::vector<float> governors{maximum};
        if (maximum > minimum) {
            governors.push_back((maximum + minimum) * .5f);
            governors.push_back(minimum);
        }
        std::vector<Point> result;
        for (auto pressure : pressures)
            for (int boost = fixedDrive ? 3 : permanentDrive ? 1 : 0; boost <= (fixedDrive ? 3 : blower ? 2 : 0); ++boost)
                for (auto rpm : governors)
                    for (int step = 4; step >= 0; --step)
                        result.push_back({pressure, step * .25f, rpm, boost});
        return result;
    }

    inline std::string timestamp() {
        const auto now = std::chrono::system_clock::to_time_t(std::chrono::system_clock::now());
        std::ostringstream s;
        s << std::put_time(std::localtime(&now), "%Y-%m-%d_%H-%M-%S");
        return s.str();
    }

    // Only files with our signature and a complete, bounded table are browsable/deletable.
    struct Archive {
        std::filesystem::path folder;
        std::vector<Profile> records;
        std::size_t selected = 0;
        std::string notice;
        const Profile* current() const { return records.empty() ? nullptr : &records[selected]; }

        static bool read(Profile& p) {
            std::ifstream in(p.path);
            in.imbue(std::locale::classic());
            std::string id;
            std::size_t n{};
            if (!(in >> id >> std::quoted(p.engine) >> p.stamp >> p.temperature >> p.mixture >> n)
                || id != "WORKSHOP-DYNO-1" || !n || n > 1024) return false;
            p.points.resize(n);
            for (auto& v : p.points) {
                if (!(in >> v.pressure >> v.throttle >> v.governor >> v.boost >> v.rpm >> v.propRPM
                         >> v.power >> v.fuel >> v.thrust >> v.manifold >> v.pitch >> v.seconds >> v.quality)
                    || !(v.throttle >= 0 && v.throttle <= 1 && v.pressure >= 20 && v.pressure <= 115)
                    || v.boost < 0 || v.boost > 3 || v.quality < 0 || v.quality > 2) return false;
            }
            return true;
        }

        explicit Archive(std::filesystem::path directory) : folder(std::move(directory)) {
            std::error_code error;
            if (!std::filesystem::exists(folder, error)) return;
            std::filesystem::directory_iterator it(folder, error);
            for (; !error && it != std::filesystem::directory_iterator{}; it.increment(error)) {
                if (it->path().extension() != ".dyno" || it->is_symlink(error) ||
                    !it->is_regular_file(error) || it->file_size(error) > 1024*1024) continue;
                Profile p;
                p.path = it->path();
                if (read(p)) records.push_back(std::move(p));
            }
            std::ranges::sort(records, std::greater<>{}, &Profile::stamp);
            if (error) notice = "CANNOT READ PROFILE DIRECTORY";
        }

        void save(Profile p) {
            try {
                std::filesystem::create_directories(folder);
                std::string name = p.engine.substr(0, 70);
                for (auto& c : name) if (!std::isalnum((unsigned char)c) && c != '-') c = '_';
                auto base = name + "_" + p.stamp;
                auto dest = folder / (base + ".dyno");
                for (int i = 1; std::filesystem::exists(dest); ++i)
                    dest = folder / (base + "_" + std::to_string(i) + ".dyno");
                auto temp = dest;
                temp += ".part";
                std::ofstream out;
                out.exceptions(std::ios::failbit | std::ios::badbit);
                out.open(temp, std::ios::noreplace);
                out.imbue(std::locale::classic());
                out << std::setprecision(9) << "WORKSHOP-DYNO-1 " << std::quoted(p.engine) << ' ' << p.stamp
                    << ' ' << p.temperature << ' ' << p.mixture << ' ' << p.points.size() << '\n';
                for (const auto& v : p.points)
                    out << v.pressure << ' ' << v.throttle << ' ' << v.governor << ' ' << v.boost << ' '
                        << v.rpm << ' ' << v.propRPM << ' ' << v.power << ' ' << v.fuel << ' ' << v.thrust
                        << ' ' << v.manifold << ' ' << v.pitch << ' ' << v.seconds << ' ' << v.quality << '\n';
                out.close();
                std::filesystem::rename(temp, dest);
                p.path = dest;
                notice.clear();
            } catch (const std::exception&) {
                notice = "SAVE FAILED - SESSION ONLY";
            }
            records.insert(records.begin(), std::move(p));
            selected = 0;
        }

        void cycle(int step) {
            if (!records.empty()) selected = (selected + records.size() + step) % records.size();
            notice.clear();
        }
        void eraseSelected() {
            if (!current()) return;
            std::error_code error;
            if (!current()->path.empty() && !std::filesystem::remove(current()->path, error) && error) {
                notice = "DELETE FAILED";
                return;
            }
            records.erase(records.begin() + selected);
            if (selected == records.size()) selected = 0;
            notice.clear();
        }
    };

    struct Progress {
        int done = 0, total = 0;
        Point setting;
        const char* phase = "";
        bool active() const { return total > 0; }
    };
}
