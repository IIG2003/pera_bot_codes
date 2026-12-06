// phys_check: does the MuJoCo drive train move the wheels exactly like the kinematic model, and how does
// the robot move? Both models get IDENTICAL input, made from the firmware's pin bits (STBY, IN1/IN2, TIM4
// duty) through the same decoder (phys::decode_drive) that stm32_sim uses.
//
// Run:  SIM_PHYS=1 SIM_PHYS_MODEL=sim/physics/perabots_visual_flat.xml sim/bin/phys_check
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <vector>

#include "phys.h"

namespace {
constexpr uint32_t kArr = 11999;   // TIM4 ARR in the firmware (20 kHz)

// duty -1..1 per wheel -> GPIOD ODR + CCRs exactly as the firmware's motor driver sets them
struct Pins { uint32_t odr, ccr_l, ccr_r; };
Pins pins(double dl, double dr, bool stby = true) {
    Pins p{stby ? (1U << 12) : 0U, 0, 0};
    auto side = [&](double dty, int in1, int in2, uint32_t &ccr) {
        if (dty > 0) p.odr |= 1U << in2; else if (dty < 0) p.odr |= 1U << in1;   // IN2 high = forward
        ccr = static_cast<uint32_t>(std::lround(std::fabs(dty) * (kArr + 1)));
    };
    side(dl, 8, 9, p.ccr_l);
    side(dr, 10, 11, p.ccr_r);
    return p;
}

struct Phase { const char *what; double secs, dl, dr; bool stby; };
struct Row { double t, kt[2], pt[2], ktps[2], ptps[2], kx, ky, kh, px, py, ph; };

std::vector<Row> run(const std::vector<Phase> &plan) {
    phys::reset();
    double tps[2] = {0, 0}, ticks[2] = {0, 0}, kx = 0, ky = 0, kh = 90, yaw = 0;
    const double dt = 0.001;
    double t = 0;
    std::vector<Row> out;
    for (const auto &ph : plan) {
        const Pins p = pins(ph.dl, ph.dr, ph.stby);
        const phys::DriveCmd c = phys::decode_drive(p.odr, p.ccr_l, p.ccr_r, kArr);
        for (double e = 0; e < ph.secs - 1e-9; e += dt) {
            t += dt;
            phys::kinematic_step(tps, ticks, c, dt);
            phys::kinematic_pose(kx, ky, kh, yaw, tps, dt);
            phys::step_to(t, c);
            Row r{t, {ticks[0], ticks[1]}, {}, {tps[0], tps[1]}, {}, kx, ky, kh, 0, 0, 0};
            for (int w = 0; w < 2; ++w) {
                r.pt[w] = phys::wheel_angle(w) / (2 * phys::kPi) * phys::kTicksPerRev;
                r.ptps[w] = phys::wheel_omega(w) / (2 * phys::kPi) * phys::kTicksPerRev;
            }
            phys::pose_fw(r.px, r.py, r.ph);
            out.push_back(r);
        }
    }
    return out;
}

double rise_time(const std::vector<Row> &rows, int w, bool phys_side, double target) {   // 63 % of target
    for (const auto &r : rows)
        if ((phys_side ? r.ptps[w] : r.ktps[w]) >= 0.632 * target) return r.t;
    return NAN;
}

int fails = 0;
void check(const char *what, double kin, double phy, double tol_pct, double tol_abs = 0) {
    const double diff = phy - kin, pct = kin != 0 ? 100.0 * diff / std::fabs(kin) : 0.0;
    const bool ok = std::fabs(diff) <= tol_abs || std::fabs(pct) <= tol_pct;
    if (!ok) ++fails;
    std::printf("  %-44s kinematic %10.2f   physics %10.2f   diff %+7.2f%%  %s\n", what, kin, phy, pct, ok ? "ok" : "CHECK");
}
}  // namespace

int main() {
    if (!phys::init()) { std::fprintf(stderr, "set SIM_PHYS=1 (and SIM_PHYS_MODEL=sim/physics/perabots_visual_flat.xml)\n"); return 2; }
    std::printf("Encoder sign / mapping (the same decoder as stm32_sim): forward = IN2 high, 1400 ticks per wheel turn\n");

    {   // 1. straight 60 %, 2 s, then coast 1 s
        auto rows = run({{"forward 60 %", 2.0, 0.6, 0.6, true}, {"coast", 1.0, 0, 0, true}});
        const Row &s = rows[1499], &e = rows.back();
        std::printf("\n1. Straight, 60 %% duty for 2 s, then coast 1 s\n");
        check("left wheel speed at 1.5 s (ticks/s)", s.ktps[0], s.ptps[0], 2.0);
        check("right wheel speed at 1.5 s (ticks/s)", s.ktps[1], s.ptps[1], 2.0);
        check("left wheel 63 % rise time (ms)", 1000 * rise_time(rows, 0, false, s.ktps[0]), 1000 * rise_time(rows, 0, true, s.ptps[0]), 15.0, 8.0);
        check("left wheel ticks after 3 s", e.kt[0], e.pt[0], 2.0);
        check("right wheel ticks after 3 s", e.kt[1], e.pt[1], 2.0);
        check("distance travelled (mm)", std::hypot(e.kx, e.ky), std::hypot(e.px, e.py), 3.0);
        check("heading after (deg, drifts left: right motor 4 % weak)", e.kh, e.ph, 2.0, 1.0);
    }
    {   // 2. full reverse 1 s
        auto rows = run({{"reverse 100 %", 1.0, -1.0, -1.0, true}});
        const Row &e = rows.back();
        std::printf("\n2. Reverse, 100 %% duty for 1 s\n");
        check("left wheel ticks", e.kt[0], e.pt[0], 2.0);
        check("right wheel ticks", e.kt[1], e.pt[1], 2.0);
        check("distance (mm, backwards)", e.ky, e.py, 3.0);
    }
    {   // 3. firmware 'a' arc turn at base 160: left 90/255, right 220/255
        auto rows = run({{"arc left", 2.0, 90.0 / 255, 220.0 / 255, true}});
        const Row &e = rows.back();
        std::printf("\n3. Arc turn (firmware 'a', base speed 160), 2 s\n");
        check("left wheel ticks", e.kt[0], e.pt[0], 3.0);
        check("right wheel ticks", e.kt[1], e.pt[1], 3.0);
        check("heading change (deg)", e.kh - 90, e.ph - 90, 8.0);
    }
    {   // 4. spin in place 60 %, 2 s
        auto rows = run({{"spin", 2.0, -0.6, 0.6, true}});
        const Row &e = rows.back();
        std::printf("\n4. Spin on the spot, 60 %% duty for 2 s\n");
        check("left wheel ticks", e.kt[0], e.pt[0], 3.0);
        check("right wheel ticks", e.kt[1], e.pt[1], 3.0);
        check("heading change (deg; kinematic assumes 3 % scrub)", e.kh - 90, e.ph - 90, 10.0);
        check("drift from the spot (mm)", 0.0, std::hypot(e.px, e.py), 0.0, 15.0);
    }
    {   // 5. STBY low: driver off, nothing may move
        auto rows = run({{"stby low", 1.0, 1.0, 1.0, false}});
        const Row &e = rows.back();
        std::printf("\n5. STBY low with 100 %% duty set: the driver is off\n");
        check("left wheel ticks", e.kt[0], e.pt[0], 0.0, 1.0);
        check("right wheel ticks", e.kt[1], e.pt[1], 0.0, 1.0);
    }
    {   // 6. What the firmware really commands: base speed 160 with its 2-per-ms PWM ramp. Does it tip?
        std::printf("\n6. Firmware-like driving (base 160, PWM ramp 2 / ms): forward 1.5 s, stop ('x'), reverse ('s') 1 s, stop\n");
        phys::reset();
        struct Seg { const char *what; double secs; int target; };
        const Seg segs[] = {{"forward 'w'", 1.5, 160}, {"stop 'x'", 0.8, 0}, {"reverse 's'", 1.0, -160}, {"stop 'x'", 0.8, 0}};
        int pwm = 0;
        double t = 0;
        for (const auto &sg : segs) {
            double worst = 0;
            for (double e = 0; e < sg.secs - 1e-9; e += 0.001) {
                t += 0.001;
                if (sg.target > pwm + 2) pwm += 2; else if (sg.target < pwm - 2) pwm -= 2; else pwm = sg.target;
                const Pins p = pins(pwm / 255.0, pwm / 255.0);
                phys::step_to(t, phys::decode_drive(p.odr, p.ccr_l, p.ccr_r, kArr));
                const double pr = phys::pitch_deg();
                if (std::fabs(pr) > std::fabs(worst)) worst = pr;
            }
            const bool tipped = std::fabs(worst) > 10.0;
            if (tipped) ++fails;
            std::printf("  %-14s worst pitch %+6.1f deg (+ = nose down)  %s\n", sg.what, worst,
                        tipped ? "TIPS (nose or tail hits the floor)" : "stays level");
        }
    }
    {   // 7. simrun's drive test, as the firmware runs it (base 200, PWM ramp 2 / ms, 'a' = L-70 / R+60)
        std::printf("\n7. simrun drive test replayed: w 3 s, fail-safe stop, a 1.2 s, x, w 2.1 s, x\n");
        phys::reset();
        struct Seg { const char *what; double secs; int tl, tr; };
        const Seg segs[] = {{"forward 200", 3.0, 200, 200}, {"fail-safe stop", 2.0, 0, 0}, {"turn 'a'", 1.2, 130, 255},
                            {"stop 'x'", 1.5, 0, 0}, {"forward 200", 2.1, 200, 200}, {"stop 'x'", 1.5, 0, 0}};
        int pl = 0, pr = 0;
        double t = 0;
        auto ramp = [](int cur, int tgt) { return tgt > cur + 2 ? cur + 2 : (tgt < cur - 2 ? cur - 2 : tgt); };
        for (const auto &sg : segs) {
            double worst = 0;
            for (double e = 0; e < sg.secs - 1e-9; e += 0.001) {
                t += 0.001;
                pl = ramp(pl, sg.tl); pr = ramp(pr, sg.tr);
                const Pins p = pins(pl / 255.0, pr / 255.0);
                phys::step_to(t, phys::decode_drive(p.odr, p.ccr_l, p.ccr_r, kArr));
                const double pp = phys::pitch_deg();
                if (std::fabs(pp) > std::fabs(worst)) worst = pp;
            }
            double x, y, h;
            phys::pose_fw(x, y, h);
            std::printf("  %-15s worst pitch %+6.1f deg   now at (%5.0f, %5.0f) mm heading %6.1f deg\n", sg.what, worst, x, y, h);
        }
    }
    std::printf("\n%s\n", fails ? "SOME CHECKS OUTSIDE TOLERANCE (see CHECK)" : "ALL CHECKS OK");
    return fails ? 1 : 0;
}
