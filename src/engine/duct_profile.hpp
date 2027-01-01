#pragma once
#include <algorithm>
#include <cmath>
#include <numbers>
#include <stdexcept>
#include <vector>

namespace SimulatorSandbox {

// Piecewise linear bore diameter along a runner's normalised centreline.
// Integrate the same conical segments for the drawing and every gas cell.
struct DuctProfile {
    struct Station { double fraction, diameter_m; };
    std::vector<Station> stations;

    double diameter(double f) const {
        auto right = std::upper_bound(stations.begin(),stations.end(),f,
                                      [](double x,const Station& s){return x < s.fraction;});
        if (right == stations.begin()) return right->diameter_m;
        if (right == stations.end()) return stations.back().diameter_m;
        const auto& left = *(right-1);
        return std::lerp(left.diameter_m,right->diameter_m,(f-left.fraction)/(right->fraction-left.fraction));
    }
    double volume(double length_m,double begin = 0,double end = 1) const {
        double result = 0;
        for (std::size_t i = 1; i < stations.size(); ++i) {
            const auto& a = stations[i-1];
            const auto& b = stations[i];
            const double lo = std::max(begin,a.fraction), hi = std::min(end,b.fraction);
            if (hi <= lo) continue;
            const auto at = [&](double f) {
                return std::lerp(a.diameter_m,b.diameter_m,(f-a.fraction)/(b.fraction-a.fraction));
            };
            const double x = at(lo), y = at(hi);
            result += (hi-lo)*(x*x+x*y+y*y);
        }
        return result*length_m*std::numbers::pi/12;
    }
};

} // namespace SimulatorSandbox
