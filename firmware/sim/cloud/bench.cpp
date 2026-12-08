// CPU benchmark for SIM_CPU_SLOWDOWN calibration (sim/cloud/modal_regress.py): the firmware's own Trial 1 planner on
// the official layout, planned 40 times. Same source, same -O2, on the Mac and in the cloud: the time ratio scales the
// simulated STM32's speed so the firmware sees the same loop timing on both.
#include <chrono>
#include <cstdio>
#include "trial1.hpp"

int main() {
    static mission::Section1Planner P;
    mission::Section1Planner::Pt out[mission::Section1Planner::kMaxRoute];
    const auto t0 = std::chrono::steady_clock::now();
    int total = 0;
    for (int i = 0; i < 40; ++i) {
        P.reset();
        trial1::map_walls(P);
        trial1::map_cubes(P);
        total += P.plan_route(2307.0f, 126.0f, 3.14159f, trial1::kGoalX, trial1::kGoalY, out);
    }
    const double s = std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count();
    std::printf("%.4f %d\n", s, total);
    return 0;
}
