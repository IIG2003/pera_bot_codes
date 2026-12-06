module;

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <deque>
#include <functional>
#include <raylib.h>
#include <string>
#include <vector>

export module perabots.motor_panel;

import perabots.ui;
import perabots.protocol;

// =============================================================================================
// Drive-train panel: PeraBots Studio port of the TB6612 / N20 motor dashboard (motor_ui.py).
// Same features: W/A/S/D/STOP drive pad + keys, hold-to-drive, speed slider + presets, distance /
// velocity / pose / heading cards, wheel geometry + encoder inversion + PWM-estimate, 2D top-down
// path map (pose, chevrons, zoom / pan / fit / center / auto-fit), velocity and distance plots.
// Odometry is the same differential-drive model (midpoint integration, EMA 0.35).
// =============================================================================================

export namespace perabots {

struct RobotParams {
    float wheel_diameter_mm = 43.0f;    // RB0003 43 x 19 mm (chassis CAD)
    float wheelbase_mm      = 139.0f;   // track from chassis/make_chassis.py (wheel centres)
    float ticks_per_rev     = 1400.0f;  // N20 7 PPR x 50:1 x4 quadrature (the ESP32 sketch counted x1 = 350)
    bool  invert_left       = false;
    bool  invert_right      = false;
    bool  estimate_from_pwm = false;
    float pwm_max_speed_cm_s = 28.0f;
};

class Odometry {
public:
    RobotParams p;
    static constexpr size_t kHist = 600;      // 30 s at 20 Hz
    bool have_prev = false;
    uint32_t t0 = 0, prev_t = 0;
    int32_t prev_l = 0, prev_r = 0;
    double x = 0, y = 0, th = M_PI / 2;       // Start at origin facing +Y ('w' drives up)
    double dist_l = 0, dist_r = 0, total = 0;
    double vel_l = 0, vel_r = 0, vel_lin = 0;
    int32_t last_l = 0, last_r = 0;
    int last_lp = 0, last_rp = 0, last_base = 0;
    std::deque<float> t_h, vl_h, vr_h, vlin_h, dl_h, dr_h;
    std::vector<Vector2> path{{0, 0}};
    std::vector<Vector3> arrows;              // x, y, angle
    double since_arrow = 0;

    void reset() { *this = Odometry{p}; }
    explicit Odometry(RobotParams rp = {}) : p(rp) {}

    double cm_per_tick() const { return M_PI * (p.wheel_diameter_mm / 10.0) / std::max(1.0f, p.ticks_per_rev); }
    double wheelbase_cm() const { return std::max(1.0, p.wheelbase_mm / 10.0); }

    void push(float t) {
        auto add = [](std::deque<float> &d, float v) { d.push_back(v); if (d.size() > kHist) d.pop_front(); };
        add(t_h, t); add(vl_h, static_cast<float>(vel_l)); add(vr_h, static_cast<float>(vel_r));
        add(vlin_h, static_cast<float>(vel_lin)); add(dl_h, static_cast<float>(dist_l)); add(dr_h, static_cast<float>(dist_r));
    }

    void update(const MotorSample &s) {
        const int32_t l = p.invert_left ? -s.left : s.left;
        const int32_t r = p.invert_right ? -s.right : s.right;
        last_l = l; last_r = r; last_lp = s.left_pwm; last_rp = s.right_pwm; last_base = s.base;
        if (!have_prev) { have_prev = true; t0 = prev_t = s.t_ms; prev_l = l; prev_r = r; push(0); return; }
        const double dt = (static_cast<int32_t>(s.t_ms - prev_t)) / 1000.0;
        if (dt <= 0.0 || dt > 2.0) { prev_t = s.t_ms; prev_l = l; prev_r = r; return; } // Reboot / gap
        double dl, dr, ivl, ivr;
        if (p.estimate_from_pwm) {
            const double k = p.pwm_max_speed_cm_s / 255.0;
            ivl = s.left_pwm * k; ivr = s.right_pwm * k; dl = ivl * dt; dr = ivr * dt;
        } else {
            dl = (l - prev_l) * cm_per_tick(); dr = (r - prev_r) * cm_per_tick();
            ivl = dl / dt; ivr = dr / dt;
        }
        prev_t = s.t_ms; prev_l = l; prev_r = r;
        constexpr double a = 0.35;
        vel_l = a * ivl + (1 - a) * vel_l;
        vel_r = a * ivr + (1 - a) * vel_r;
        vel_lin = 0.5 * (vel_l + vel_r);
        dist_l += dl; dist_r += dr;
        const double dc = 0.5 * (dl + dr), dth = (dr - dl) / wheelbase_cm();
        const double mid = th + 0.5 * dth;
        x += dc * std::cos(mid); y += dc * std::sin(mid); th += dth;
        total += std::fabs(dc);
        push(static_cast<float>((s.t_ms - t0) / 1000.0));
        if (std::fabs(dc) > 0.02 || std::fabs(dth) > 0.005) {
            path.push_back({static_cast<float>(x), static_cast<float>(y)});
            if (path.size() > 6000) path.erase(path.begin(), path.begin() + 1000);
            since_arrow += std::fabs(dc);
            if (since_arrow >= 4.0) {
                arrows.push_back({static_cast<float>(x), static_cast<float>(y), static_cast<float>(dc >= 0 ? th : th + M_PI)});
                if (arrows.size() > 300) arrows.erase(arrows.begin());
                since_arrow = 0;
            }
        }
    }
};

class MotorPanel {
public:
    // Wiring (set by main): send a drive command char / base speed to the STM32
    std::function<void(char)> send_cmd;
    std::function<void(int)>  send_speed;

    void add_sample(const MotorSample &s) {
        odo_.update(s);
        last_sample_time_ = GetTime();
        if (s.has_pose) {
            robot_ = s;
            have_robot_ = true;
            const Vector2 p{s.x_mm / 10.0f, s.y_mm / 10.0f};
            if (robot_path_.empty() || std::hypot(p.x - robot_path_.back().x, p.y - robot_path_.back().y) > 0.2f) {
                robot_path_.push_back(p);
                if (robot_path_.size() > 6000) robot_path_.erase(robot_path_.begin(), robot_path_.begin() + 1000);
            }
        }
    }
    double sample_age() const { return last_sample_time_ < 0 ? 1e9 : GetTime() - last_sample_time_; }

    // Keyboard + keepalive; call every frame while the panel is open
    void handle_input() {
        const struct { int key; char c; } map[] = {
            {KEY_W, 'w'}, {KEY_UP, 'w'}, {KEY_S, 's'}, {KEY_DOWN, 's'},
            {KEY_A, 'a'}, {KEY_LEFT, 'a'}, {KEY_D, 'd'}, {KEY_RIGHT, 'd'}};
        for (const auto &m : map) {
            if (IsKeyPressed(m.key)) drive(m.c);
            if (hold_ && IsKeyReleased(m.key) && mode_ == m.c) drive('x');
        }
        if (IsKeyPressed(KEY_X) || IsKeyPressed(KEY_SPACE)) drive('x');
        if (IsKeyPressed(KEY_EQUAL) || IsKeyPressed(KEY_KP_ADD)) set_speed(speed_ + 15);
        if (IsKeyPressed(KEY_MINUS) || IsKeyPressed(KEY_KP_SUBTRACT)) set_speed(speed_ - 15);
        // STM32 stops after 1 s without commands (fail-safe): refresh while moving
        if (mode_ != 'x' && GetTime() - last_send_ >= 0.3) { send('k'); }
        // Slider changes are rate-limited to 20 Hz like the original
        if (pending_speed_ >= 0 && GetTime() - last_speed_send_ >= 0.05) {
            if (send_speed) send_speed(pending_speed_);
            pending_speed_ = -1;
            last_speed_send_ = GetTime();
        }
    }

    void stop_if_moving() { if (mode_ != 'x') drive('x'); }

    void draw(const ui::Theme &th, Rectangle r, const char *link_text, bool link_ok) {
        DrawRectangleRounded(r, 0.02f, 8, ColorAlpha(ui::kBg, 0.98f));
        DrawRectangleRoundedLinesEx(r, 0.02f, 8, 1.4f, {250, 204, 21, 200});
        ui::draw_text(th.sans, "Drive Train  -  TB6612FNG + 2x N20", r.x + 18, r.y + 12, 19, ui::kText);
        char sub[160];
        std::snprintf(sub, sizeof(sub), "[M] close  |  W/A/S/D or arrows drive, X/Space stop, +/- speed  |  %s", link_text);
        ui::draw_text(th.mono, sub, r.x + 360, r.y + 16, 11.5f, link_ok ? Color{74, 222, 128, 255} : ui::kMuted);

        const float top = r.y + 44, lx = r.x + 18, lw = 330;
        draw_drive_pad(th, {lx, top, lw, 150});
        draw_speed(th, {lx, top + 160, lw, 74});
        draw_metrics(th, {lx, top + 244, lw, 150});
        draw_geometry(th, {lx, top + 404, lw, r.y + r.height - (top + 404) - 10});

        const float px = lx + lw + 14, pw = 430;
        draw_path(th, {px, top, pw, r.height - 54});

        const float gx = px + pw + 14, gw = r.x + r.width - 18 - gx, gh = (r.height - 54 - 10) / 2;
        draw_series(th, {gx, top, gw, gh}, "Velocity (cm/s) vs time", odo_.vl_h, odo_.vr_h, &odo_.vlin_h);
        draw_series(th, {gx, top + gh + 10, gw, gh}, "Distance (cm) vs time", odo_.dl_h, odo_.dr_h, nullptr);
    }

private:
    Odometry odo_{};
    MotorSample robot_{};          // Latest on-robot pose (STM32: encoders + gyro)
    bool have_robot_ = false;
    std::vector<Vector2> robot_path_{{0, 0}};
    char mode_ = 'x';
    int speed_ = 160, pending_speed_ = -1;
    bool hold_ = false;
    double last_send_ = 0, last_speed_send_ = 0, last_sample_time_ = -1;
    // Path view (cm): center + half-span
    float view_cx_ = 0, view_cy_ = 0, view_half_ = 60;
    bool auto_fit_ = true, dragging_ = false;
    Vector2 drag_last_{};

    static constexpr Color kL{9, 105, 218, 255}, kR{225, 111, 36, 255}, kG{26, 127, 55, 255};

    void send(char c) { if (send_cmd) send_cmd(c); last_send_ = GetTime(); }
    void drive(char c) { mode_ = c; send(c); }
    void set_speed(int v) { speed_ = std::clamp(v, 0, 255); pending_speed_ = speed_; }

    static bool button(const ui::Theme &th, Rectangle b, const char *txt, bool active, Color accent = {56, 189, 248, 255}) {
        const bool hov = CheckCollisionPointRec(GetMousePosition(), b);
        DrawRectangleRounded(b, 0.25f, 6, active ? ColorAlpha(accent, 0.85f) : (hov ? ui::kSlateH : ui::kSlate));
        DrawRectangleRoundedLinesEx(b, 0.25f, 6, 1.0f, ColorAlpha(WHITE, hov ? 0.3f : 0.12f));
        const Vector2 ts = MeasureTextEx(th.sans, txt, 14, 0.3f);
        ui::draw_text(th.sans, txt, b.x + (b.width - ts.x) / 2, b.y + (b.height - ts.y) / 2, 14, WHITE);
        return hov && IsMouseButtonPressed(MOUSE_BUTTON_LEFT);
    }
    static bool pressed_in(Rectangle b) { return CheckCollisionPointRec(GetMousePosition(), b) && IsMouseButtonPressed(MOUSE_BUTTON_LEFT); }
    static bool released_after_hold(Rectangle b) { return CheckCollisionPointRec(GetMousePosition(), b) && IsMouseButtonReleased(MOUSE_BUTTON_LEFT); }

    void group(const ui::Theme &th, Rectangle g, const char *title) {
        DrawRectangleRounded(g, 0.05f, 6, ui::kCard);
        DrawRectangleRoundedLinesEx(g, 0.05f, 6, 1.0f, ui::kBorder);
        ui::draw_text(th.sans, title, g.x + 10, g.y + 6, 13.5f, {56, 189, 248, 255});
    }

    void draw_drive_pad(const ui::Theme &th, Rectangle g) {
        group(th, g, "Drive Control (W / A / S / D)");
        const float bw = 88, bh = 34, cx = g.x + g.width / 2 - bw / 2, y0 = g.y + 26;
        const Rectangle bW{cx, y0, bw, bh}, bA{cx - bw - 8, y0 + bh + 6, bw, bh}, bX{cx, y0 + bh + 6, bw, bh},
                        bD{cx + bw + 8, y0 + bh + 6, bw, bh}, bS{cx, y0 + 2 * (bh + 6), bw, bh};
        if (button(th, bW, "W  Forward", mode_ == 'w')) drive('w');
        if (button(th, bA, "A  Left", mode_ == 'a')) drive('a');
        if (button(th, bX, "STOP", mode_ == 'x', {190, 24, 48, 255})) drive('x');
        if (button(th, bD, "D  Right", mode_ == 'd')) drive('d');
        if (button(th, bS, "S  Reverse", mode_ == 's')) drive('s');
        if (hold_ && mode_ != 'x' && IsMouseButtonReleased(MOUSE_BUTTON_LEFT)) {
            for (const Rectangle &b : {bW, bA, bD, bS}) if (released_after_hold(b)) drive('x');
        }
        const Rectangle chk{g.x + 10, g.y + g.height - 20, 14, 14};
        DrawRectangleRec(chk, hold_ ? Color{56, 189, 248, 255} : ui::kWell);
        DrawRectangleLinesEx(chk, 1, ui::kBorder);
        ui::draw_text(th.sans, "Hold-to-drive (release key/button to stop)", chk.x + 20, chk.y - 1, 12.5f, ui::kMuted);
        if (pressed_in({chk.x, chk.y, 260, 16})) hold_ = !hold_;
    }

    void draw_speed(const ui::Theme &th, Rectangle g) {
        group(th, g, "Motor Speed (PWM 0 - 255)");
        const Rectangle tr{g.x + 12, g.y + 32, g.width - 80, 8};
        DrawRectangleRounded(tr, 1, 6, ui::kWell);
        DrawRectangleRounded({tr.x, tr.y, tr.width * speed_ / 255.0f, tr.height}, 1, 6, {56, 189, 248, 255});
        const float kx = tr.x + tr.width * speed_ / 255.0f;
        DrawCircle(static_cast<int>(kx), static_cast<int>(tr.y + 4), 8, WHITE);
        const Rectangle hit{tr.x - 6, tr.y - 10, tr.width + 12, 28};
        if (CheckCollisionPointRec(GetMousePosition(), hit) && IsMouseButtonDown(MOUSE_BUTTON_LEFT)) {
            const int v = static_cast<int>(std::lround((GetMousePosition().x - tr.x) / tr.width * 255.0f));
            if (v != speed_) set_speed(v);
        }
        char b[16];
        std::snprintf(b, sizeof(b), "%3d", speed_);
        ui::draw_text(th.mono, b, g.x + g.width - 56, g.y + 24, 18, ui::kText);
        const int presets[] = {80, 120, 160, 200, 255};
        float x = g.x + 12;
        for (int pv : presets) {
            std::snprintf(b, sizeof(b), "%d", pv);
            if (button(th, {x, g.y + 48, 54, 20}, b, speed_ == pv)) set_speed(pv);
            x += 60;
        }
    }

    void card(const ui::Theme &th, float x, float y, float w, const char *title, const char *val, Color c) {
        DrawRectangleRounded({x, y, w, 36}, 0.2f, 6, ui::kWell);
        DrawRectangleRec({x, y + 4, 3, 28}, c);
        ui::draw_text(th.sans, title, x + 10, y + 3, 11.5f, ui::kMuted);
        ui::draw_text(th.mono, val, x + 10, y + 17, 14, c);
    }

    void draw_metrics(const ui::Theme &th, Rectangle g) {
        group(th, g, "Live Distance & Velocity");
        const float w = (g.width - 30) / 2, x1 = g.x + 10, x2 = x1 + w + 10;
        char a[48], b[48];
        std::snprintf(a, sizeof(a), "%+.1f cm", odo_.dist_l); std::snprintf(b, sizeof(b), "%+.1f cm", odo_.dist_r);
        card(th, x1, g.y + 24, w, "Left Motor Distance", a, kL); card(th, x2, g.y + 24, w, "Right Motor Distance", b, kR);
        std::snprintf(a, sizeof(a), "%+.1f cm/s", odo_.vel_l); std::snprintf(b, sizeof(b), "%+.1f cm/s", odo_.vel_r);
        card(th, x1, g.y + 64, w, "Left Velocity", a, kL); card(th, x2, g.y + 64, w, "Right Velocity", b, kR);
        double hd = std::fmod(odo_.th * 180.0 / M_PI, 360.0);
        if (hd < 0) hd += 360;
        std::snprintf(a, sizeof(a), "%+.1f, %+.1f cm", odo_.x, odo_.y); std::snprintf(b, sizeof(b), "%.0f deg | %.1f cm", hd, odo_.total);
        card(th, x1, g.y + 104, w, "Position (X, Y)", a, kG); card(th, x2, g.y + 104, w, "Heading / Path", b, kG);
        std::snprintf(a, sizeof(a), "Ticks L=%ld R=%ld | PWM L=%d R=%d", static_cast<long>(odo_.last_l),
                      static_cast<long>(odo_.last_r), odo_.last_lp, odo_.last_rp);
        ui::draw_text(th.mono, a, g.x + 10, g.y + g.height + 2, 11, ui::kMuted);
    }

    bool stepper(const ui::Theme &th, float x, float y, const char *label, float &v, float step, float lo, float hi, const char *fmt) {
        ui::draw_text(th.sans, label, x, y + 3, 12.5f, ui::kText);
        char b[24];
        std::snprintf(b, sizeof(b), fmt, static_cast<double>(v));
        bool ch = false;
        if (button(th, {x + 128, y, 24, 20}, "-", false)) { v = std::max(lo, v - step); ch = true; }
        ui::draw_text(th.mono, b, x + 160, y + 3, 13, ui::kText);
        if (button(th, {x + 236, y, 24, 20}, "+", false)) { v = std::min(hi, v + step); ch = true; }
        return ch;
    }
    void check(const ui::Theme &th, float x, float y, const char *label, bool &v) {
        const Rectangle c{x, y + 2, 14, 14};
        DrawRectangleRec(c, v ? Color{56, 189, 248, 255} : ui::kWell);
        DrawRectangleLinesEx(c, 1, ui::kBorder);
        ui::draw_text(th.sans, label, x + 20, y + 1, 12.5f, ui::kText);
        if (pressed_in({x, y, 150, 18})) v = !v;
    }

    void draw_geometry(const ui::Theme &th, Rectangle g) {
        group(th, g, "Robot Geometry & Encoder Options");
        float y = g.y + 26;
        stepper(th, g.x + 12, y, "Wheel dia (mm):", odo_.p.wheel_diameter_mm, 0.5f, 10, 200, "%.1f"); y += 24;
        stepper(th, g.x + 12, y, "Wheelbase (mm):", odo_.p.wheelbase_mm, 1.0f, 20, 400, "%.0f"); y += 24;
        stepper(th, g.x + 12, y, "Ticks / rev:", odo_.p.ticks_per_rev, 10.0f, 10, 20000, "%.0f"); y += 26;
        check(th, g.x + 12, y, "Invert Left Enc", odo_.p.invert_left);
        check(th, g.x + 170, y, "Invert Right Enc", odo_.p.invert_right); y += 22;
        check(th, g.x + 12, y, "Estimate from PWM (no encoders)", odo_.p.estimate_from_pwm); y += 24;
        if (button(th, {g.x + 12, y, 150, 22}, "Reset Odometry", false)) { odo_.reset(); robot_path_.assign(1, {0, 0}); }
        if (button(th, {g.x + 172, y, 146, 22}, "Zero Encoders", false)) { send('r'); odo_.reset(); robot_path_.assign(1, {0, 0}); }
    }

    // ---- 2D path map
    void fit() {
        float mnx = 0, mxx = 0, mny = 0, mxy = 0;
        for (auto &p : odo_.path) { mnx = std::min(mnx, p.x); mxx = std::max(mxx, p.x); mny = std::min(mny, p.y); mxy = std::max(mxy, p.y); }
        view_cx_ = (mnx + mxx) / 2; view_cy_ = (mny + mxy) / 2;
        view_half_ = std::max(30.0f, 0.6f * std::max(mxx - mnx, mxy - mny));
    }

    void draw_path(const ui::Theme &th, Rectangle g) {
        group(th, g, "2D Robot Path & Direction (Top-Down Map)");
        float bx = g.x + 10;
        auto tb = [&](const char *t, float w) { const bool c = button(th, {bx, g.y + 26, w, 22}, t, false); bx += w + 6; return c; };
        if (tb("Zoom +", 64)) { view_half_ *= 0.8f; auto_fit_ = false; }
        if (tb("Zoom -", 64)) { view_half_ *= 1.25f; auto_fit_ = false; }
        if (tb("Fit Path", 72)) { fit(); }
        if (tb("Center", 64)) { view_cx_ = static_cast<float>(odo_.x); view_cy_ = static_cast<float>(odo_.y); auto_fit_ = false; }
        check(th, bx + 4, g.y + 27, "Auto-Fit", auto_fit_);

        const Rectangle pl{g.x + 10, g.y + 56, g.width - 20, g.height - 66};
        DrawRectangleRec(pl, {250, 250, 250, 255});
        const float scale = std::min(pl.width, pl.height) / (2 * view_half_);
        const Vector2 c{pl.x + pl.width / 2, pl.y + pl.height / 2};
        auto P = [&](float x, float y) { return Vector2{c.x + (x - view_cx_) * scale, c.y - (y - view_cy_) * scale}; };

        // Mouse: wheel zoom about cursor, drag pan
        const Vector2 m = GetMousePosition();
        if (CheckCollisionPointRec(m, pl)) {
            const float wh = GetMouseWheelMove();
            if (wh != 0) {
                const float wx = view_cx_ + (m.x - c.x) / scale, wy = view_cy_ - (m.y - c.y) / scale;
                const float f = wh > 0 ? 0.85f : 1.18f;
                view_half_ = std::clamp(view_half_ * f, 5.0f, 5000.0f);
                view_cx_ = wx - (wx - view_cx_) * f; view_cy_ = wy - (wy - view_cy_) * f;
                auto_fit_ = false;
            }
            if (IsMouseButtonPressed(MOUSE_BUTTON_LEFT)) { dragging_ = true; drag_last_ = m; }
        }
        if (dragging_) {
            if (IsMouseButtonDown(MOUSE_BUTTON_LEFT)) {
                view_cx_ -= (m.x - drag_last_.x) / scale; view_cy_ += (m.y - drag_last_.y) / scale;
                drag_last_ = m; auto_fit_ = false;
            } else dragging_ = false;
        }
        if (auto_fit_) {
            const float mx = 0.12f * 2 * view_half_;
            if (std::fabs(odo_.x - view_cx_) > view_half_ - mx || std::fabs(odo_.y - view_cy_) > view_half_ - mx) fit();
        }

        BeginScissorMode(static_cast<int>(pl.x), static_cast<int>(pl.y), static_cast<int>(pl.width), static_cast<int>(pl.height));
        // Grid (10 cm, bold every 50 cm)
        const float step = view_half_ > 300 ? 100.0f : (view_half_ > 80 ? 50.0f : 10.0f);
        const float x0 = std::floor((view_cx_ - view_half_ * 2) / step) * step, y0 = std::floor((view_cy_ - view_half_ * 2) / step) * step;
        for (float x = x0; x < view_cx_ + view_half_ * 2; x += step) DrawLineV(P(x, view_cy_ - 4 * view_half_), P(x, view_cy_ + 4 * view_half_), {226, 230, 235, 255});
        for (float y = y0; y < view_cy_ + view_half_ * 2; y += step) DrawLineV(P(view_cx_ - 4 * view_half_, y), P(view_cx_ + 4 * view_half_, y), {226, 230, 235, 255});
        DrawLineV(P(0, view_cy_ - 4 * view_half_), P(0, view_cy_ + 4 * view_half_), {200, 205, 212, 255});
        DrawLineV(P(view_cx_ - 4 * view_half_, 0), P(view_cx_ + 4 * view_half_, 0), {200, 205, 212, 255});
        // Path + chevrons + start
        for (size_t i = 1; i < odo_.path.size(); ++i)
            DrawLineEx(P(odo_.path[i - 1].x, odo_.path[i - 1].y), P(odo_.path[i].x, odo_.path[i].y), 2.4f, {130, 80, 223, 255});
        for (auto &a : odo_.arrows) {
            const Vector2 q = P(a.x, a.y);
            const float s = 6;
            const Vector2 tip{q.x + s * std::cos(a.z), q.y - s * std::sin(a.z)};
            const Vector2 l{q.x + s * std::cos(a.z + 2.5f), q.y - s * std::sin(a.z + 2.5f)};
            const Vector2 rr{q.x + s * std::cos(a.z - 2.5f), q.y - s * std::sin(a.z - 2.5f)};
            DrawLineEx(l, tip, 1.6f, {130, 80, 223, 200}); DrawLineEx(rr, tip, 1.6f, {130, 80, 223, 200});
        }
        DrawCircleV(P(0, 0), 5, kG);
        // The robot's OWN odometry (STM32 encoders + MPU-6050 heading): green trail + outline
        if (have_robot_) {
            for (size_t i = 1; i < robot_path_.size(); ++i)
                DrawLineEx(P(robot_path_[i - 1].x, robot_path_[i - 1].y), P(robot_path_[i].x, robot_path_[i].y), 2.0f, {26, 160, 70, 220});
            const Vector2 q = P(robot_.x_mm / 10.0f, robot_.y_mm / 10.0f);
            const float a = robot_.heading_cdeg / 100.0f * static_cast<float>(M_PI) / 180.0f;
            DrawLineEx(q, {q.x + 26 * std::cos(a), q.y - 26 * std::sin(a)}, 2.5f, {26, 160, 70, 255});
            DrawCircleLinesV(q, 9, {26, 160, 70, 255});
        }
        // Robot: triangle pointing along heading + heading line
        const Vector2 rp = P(static_cast<float>(odo_.x), static_cast<float>(odo_.y));
        const float t = static_cast<float>(odo_.th), s = 14;
        const Vector2 tip{rp.x + s * std::cos(t), rp.y - s * std::sin(t)};
        const Vector2 bl{rp.x + 0.7f * s * std::cos(t + 2.5f), rp.y - 0.7f * s * std::sin(t + 2.5f)};
        const Vector2 br{rp.x + 0.7f * s * std::cos(t - 2.5f), rp.y - 0.7f * s * std::sin(t - 2.5f)};
        DrawTriangle(tip, bl, br, {225, 111, 36, 230});
        DrawTriangle(tip, br, bl, {225, 111, 36, 230});
        DrawLineEx(rp, {rp.x + 2.2f * s * std::cos(t), rp.y - 2.2f * s * std::sin(t)}, 2, {31, 35, 40, 255});
        EndScissorMode();
        char b[64];
        std::snprintf(b, sizeof(b), "grid %.0f cm  |  scroll = zoom, drag = pan", static_cast<double>(step));
        ui::draw_text(th.mono, b, pl.x + 6, pl.y + pl.height - 16, 11, {90, 96, 105, 255});
        // Legend + robot pose readout
        ui::draw_text(th.mono, "purple: Studio (encoders only)", pl.x + 6, pl.y + 4, 11, {130, 80, 223, 255});
        char rb[160];
        if (have_robot_) {
            std::snprintf(rb, sizeof(rb), "green: robot %s  x %+.1f  y %+.1f cm  hdg %.1f deg  (enc-only %.1f)  gyro %+.1f deg/s",
                          robot_.gyro_ok ? "[gyro OK]" : "[gyro OFF -> enc heading]", robot_.x_mm / 10.0, robot_.y_mm / 10.0,
                          robot_.heading_cdeg / 100.0, robot_.heading_enc_cdeg / 100.0, robot_.gyro_cdps / 100.0);
        } else {
            std::snprintf(rb, sizeof(rb), "green: robot's own pose - needs the new STM32 firmware (MPU-6050)");
        }
        ui::draw_text(th.mono, rb, pl.x + 6, pl.y + 18, 11, robot_.gyro_ok ? Color{26, 127, 55, 255} : Color{160, 90, 20, 255});
    }

    // ---- time-series plot (left / right [+ linear])
    void draw_series(const ui::Theme &th, Rectangle g, const char *title, const std::deque<float> &a,
                     const std::deque<float> &b, const std::deque<float> *c) {
        group(th, g, title);
        const Rectangle pl{g.x + 44, g.y + 26, g.width - 54, g.height - 44};
        DrawRectangleRec(pl, {250, 250, 250, 255});
        const auto &t = odo_.t_h;
        if (t.size() < 2) { ui::draw_text(th.sans, "waiting for encoder telemetry...", pl.x + 10, pl.y + 10, 12.5f, ui::kMuted); return; }
        float lo = 0, hi = 1;
        auto span = [&](const std::deque<float> &d) { for (float v : d) { lo = std::min(lo, v); hi = std::max(hi, v); } };
        span(a); span(b); if (c) span(*c);
        const float pad = 0.08f * (hi - lo);
        lo -= pad; hi += pad;
        const float t0 = t.front(), t1 = std::max(t.back(), t0 + 1.0f);
        auto P = [&](float tt, float v) { return Vector2{pl.x + (tt - t0) / (t1 - t0) * pl.width, pl.y + pl.height - (v - lo) / (hi - lo) * pl.height}; };
        if (lo < 0 && hi > 0) DrawLineV(P(t0, 0), P(t1, 0), {200, 205, 212, 255});
        auto line = [&](const std::deque<float> &d, Color col, float w) {
            const size_t n = std::min(d.size(), t.size());
            for (size_t i = 1; i < n; ++i) DrawLineEx(P(t[t.size() - n + i - 1], d[d.size() - n + i - 1]), P(t[t.size() - n + i], d[d.size() - n + i]), w, col);
        };
        line(a, kL, 2); line(b, kR, 2); if (c) line(*c, {31, 35, 40, 255}, 1.5f);
        char s[32];
        std::snprintf(s, sizeof(s), "%.0f", static_cast<double>(hi)); ui::draw_text(th.mono, s, g.x + 6, pl.y, 11, ui::kMuted);
        std::snprintf(s, sizeof(s), "%.0f", static_cast<double>(lo)); ui::draw_text(th.mono, s, g.x + 6, pl.y + pl.height - 12, 11, ui::kMuted);
        std::snprintf(s, sizeof(s), "%.0f s", static_cast<double>(t1 - t0));
        ui::draw_text(th.mono, s, pl.x + pl.width - 34, g.y + g.height - 16, 11, ui::kMuted);
        ui::draw_text(th.sans, "Left", g.x + g.width - 140, g.y + 6, 12, kL);
        ui::draw_text(th.sans, "Right", g.x + g.width - 100, g.y + 6, 12, kR);
        if (c) ui::draw_text(th.sans, "Linear", g.x + g.width - 56, g.y + 6, 12, ui::kText);
    }
};

} // namespace perabots
