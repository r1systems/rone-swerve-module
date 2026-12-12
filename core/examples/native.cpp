#include "rone/rone.hpp"
#include <cmath>
int main() {
    std::array<rone::ModuleConfig, 1> m{};
    std::array<rone::ModuleState, 1> s{};
    std::array<rone::Target, 1> p{}, out{};
    rone::Limits l{1, 1, 1, 1, .25, .5};
    m[0].steering_min_rad = -RONE_PI;
    m[0].steering_max_rad = RONE_PI;
    int rc = rone::solve(m, s, p, 1., 0., 0., .1, l, out);
    return rc || std::abs(out[0].speed_mps - .1) > 1e-8;
}
