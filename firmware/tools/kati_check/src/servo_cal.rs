//! "Servos" tab: bench calibration of the four servos - arm Lift PB4 + Grip PB5 and the top camera CamTilt PB3 + CamPan PA15 -
//! like a servo tester. Each starts with the calibration already in the firmware (kDefaultCal).
//!
//! The tool holds a servo at a raw pulse width (firmware `g_servo_us_req`, kept alive by `g_servo_cal_beat`), ramps it
//! at a limited speed (no current spikes), shows the live position on a gauge, can oscillate it, locks it to the
//! 0-180 degree range, and turns the two end positions you find by eye into the `Cal` line for
//! stm32h7/app/drivers/servo.cppm.

use crate::{project_root, Cmd, Snap};
use eframe::egui::{self, Color32, Pos2, RichText, Shape, Stroke, Vec2};
use std::sync::mpsc::Sender;
use std::time::{Duration, Instant};

/// 1500 us = 90 deg (centre), 550..2450 us = 0..180 deg: the MG90S / SG90 slope the firmware uses (10.56 us per degree).
const US_PER_DEG: f32 = 1900.0 / 180.0;
const HARD_LO: f32 = 500.0;
const HARD_HI: f32 = 2500.0;

fn us_to_deg(us: f32) -> f32 {
    90.0 + (us - 1500.0) / US_PER_DEG
}
fn deg_to_us(d: f32) -> f32 {
    1500.0 + (d - 90.0) * US_PER_DEG
}

struct Chan {
    key: &'static str,
    name: &'static str,
    pin: &'static str,
    idx: u8,
    lo_name: &'static str, // what the servo does at the low end of the joint range
    hi_name: &'static str,
    deg_lo: f32, // joint angle (firmware Cal) at us_lo
    deg_hi: f32,
    slew_dps: f32,
    us_lo: f32, // measured: pulse at joint angle deg_lo
    us_hi: f32,
    enabled: bool,
    target: f32,
    sent: f32,
    last_val: u16,
    last_tx: Instant,
    speed_dps: f32,
    lock: bool,
    lock_lo: f32,
    lock_hi: f32,
    osc: bool,
    osc_swing: f32,
    osc_center: f32,
    osc_up: bool,
}

impl Chan {
    fn new(key: &'static str, name: &'static str, pin: &'static str, idx: u8, lo_name: &'static str, hi_name: &'static str,
           deg_lo: f32, deg_hi: f32, slew_dps: f32, us_lo: f32, us_hi: f32) -> Chan {
        Chan { key, name, pin, idx, lo_name, hi_name, deg_lo, deg_hi, slew_dps, us_lo, us_hi, enabled: false, target: 1500.0,
               sent: 1500.0, last_val: 0, last_tx: Instant::now(), speed_dps: 60.0, lock: true, lock_lo: 550.0,
               lock_hi: 2450.0, osc: false, osc_swing: 20.0, osc_center: 90.0, osc_up: true }
    }
    fn limits(&self) -> (f32, f32) {
        if self.lock { (self.lock_lo.max(HARD_LO), self.lock_hi.min(HARD_HI)) } else { (HARD_LO, HARD_HI) }
    }
    fn snippet(&self) -> String {
        let (a, b) = (self.us_lo.round() as i32, self.us_hi.round() as i32);
        let (umin, umax, inv) = if a <= b { (a, b, false) } else { (b, a, true) };
        format!("// {} ({}): {} {:.0} deg = {} us, {} {:.0} deg = {} us\n{{{:6.1}f, {:6.1}f, {:4}U, {:4}U, {:.1}f, {}}},",
                self.name, self.pin, self.lo_name, self.deg_lo, a, self.hi_name, self.deg_hi, b,
                self.deg_lo, self.deg_hi, umin, umax, self.slew_dps, inv)
    }
}

pub struct ServoCal {
    chans: [Chan; 4],
    last_step: Instant,
    last_beat: Instant,
    status: String,
}

fn cal_path() -> std::path::PathBuf {
    project_root().join("tools/kati_check/servo_cal.txt")
}

impl ServoCal {
    pub fn new() -> ServoCal {
        let mut s = ServoCal {
            // the values below are the calibration already in stm32h7/app/drivers/servo.cppm (kDefaultCal)
            chans: [
                // Lift: -48 deg floor grab .. +62 deg stow (919..2081 us), slew 180 deg/s
                Chan::new("lift", "Arm Lift", "PB4", 0, "floor grab", "stow", -48.0, 62.0, 180.0, 919.0, 2081.0),
                // Grip: 10 deg closed .. 60 deg open (1060..1940 us), slew 240 deg/s
                Chan::new("grip", "Arm Grip", "PB5", 1, "closed", "open", 10.0, 60.0, 240.0, 1060.0, 1940.0),
                // CamTilt: 0 deg ahead .. 75 deg floor (1104..1896 us)
                Chan::new("tilt", "CamTilt", "PB3", 2, "ahead", "floor", 0.0, 75.0, 260.0, 1104.0, 1896.0),
                // CamPan: -90 deg right .. +90 deg left (550..2450 us)
                Chan::new("pan", "CamPan", "PA15", 3, "right", "left", -90.0, 90.0, 360.0, 550.0, 2450.0),
            ],
            last_step: Instant::now(),
            last_beat: Instant::now(),
            status: String::new(),
        };
        s.load();
        s
    }

    fn load(&mut self) {
        if let Ok(t) = std::fs::read_to_string(cal_path()) {
            for l in t.lines() {
                let Some((k, v)) = l.split_once('=') else { continue };
                let Ok(v) = v.trim().parse::<f32>() else { continue };
                let k = k.trim();
                for c in self.chans.iter_mut() {
                    if k == format!("{}_lo", c.key) { c.us_lo = v; }
                    if k == format!("{}_hi", c.key) { c.us_hi = v; }
                }
            }
            self.status = format!("loaded {}", cal_path().display());
        }
    }

    fn save(&mut self) {
        let t: String = self.chans.iter()
            .map(|c| format!("{}_lo={}\n{}_hi={}\n", c.key, c.us_lo.round(), c.key, c.us_hi.round())).collect();
        self.status = match std::fs::write(cal_path(), t) {
            Ok(_) => format!("saved {}", cal_path().display()),
            Err(e) => format!("save failed: {e}"),
        };
    }

    /// Give every servo back to the normal controller.
    pub fn release_all(&mut self, tx: &Sender<Cmd>) {
        for c in self.chans.iter_mut() {
            if c.enabled {
                let _ = tx.send(Cmd::ServoUs(c.idx, 0));
            }
            c.enabled = false;
            c.osc = false;
        }
    }

    /// Ramp each held servo toward its target and keep the firmware's watchdog fed. Called every frame.
    pub fn step(&mut self, snap: &Snap, tx: &Sender<Cmd>) {
        let now = Instant::now();
        let dt = now.duration_since(self.last_step).as_secs_f32().min(0.2);
        self.last_step = now;
        let mut any = false;
        for c in self.chans.iter_mut() {
            if !c.enabled || !snap.ok {
                continue;
            }
            any = true;
            let (lo, hi) = c.limits();
            if c.osc {
                let half = c.osc_swing * US_PER_DEG;
                let cen = deg_to_us(c.osc_center);
                let (a, b) = ((cen - half).clamp(lo, hi), (cen + half).clamp(lo, hi));
                c.target = if c.osc_up { b } else { a };
                if (c.sent - c.target).abs() < 0.5 {
                    c.osc_up = !c.osc_up;
                }
            } else {
                c.target = c.target.clamp(lo, hi);
            }
            let max_step = c.speed_dps.max(1.0) * US_PER_DEG * dt;
            let d = c.target - c.sent;
            c.sent = if d.abs() <= max_step { c.target } else { c.sent + max_step * d.signum() };
            let v = c.sent.round() as u16;
            if v != c.last_val || c.last_tx.elapsed() > Duration::from_millis(200) {
                let _ = tx.send(Cmd::ServoUs(c.idx, v));
                c.last_val = v;
                c.last_tx = now;
            }
        }
        if any && self.last_beat.elapsed() > Duration::from_millis(300) {
            let _ = tx.send(Cmd::ServoBeat);
            self.last_beat = now;
        }
    }

    pub fn ui(&mut self, ui: &mut egui::Ui, snap: &Snap, tx: &Sender<Cmd>) {
        ui.horizontal(|ui| {
            ui.heading("Servo calibration - arm and camera");
            if ui.button("Release all").clicked() {
                self.release_all(tx);
            }
        });
        ui.label(RichText::new(
            "Horns OFF the servos until the centre is set. Servo red wires go to the XL4015 5 V (not the DevEBox 5V pin), \
             grounds joined. Tick 'Take control' to hold a servo at a pulse; it starts from where it is and ramps at the \
             move speed.").small());
        if !snap.ok {
            ui.label(RichText::new("Not connected to the robot (ST-Link + battery).").color(Color32::from_rgb(235, 80, 70)));
        }
        ui.add_space(4.0);

        let live = snap.servo_us;
        let mut saved = false;
        let mut released: Vec<u8> = Vec::new();
        for row in self.chans.chunks_mut(2) {
            ui.columns(2, |cols| {
                for (ui, c) in cols.iter_mut().zip(row.iter_mut()) {
                    if let Some(i) = chan_ui(ui, c, live[c.idx as usize], snap.ok, snap.servo_on & (1 << c.idx) != 0) {
                        released.push(i);
                    }
                }
            });
        }
        for i in released {
            let _ = tx.send(Cmd::ServoUs(i, 0)); // handed back to the normal controller
        }
        // (chan_ui only edits state; the held pulses are sent by step())
        ui.separator();
        ui.horizontal(|ui| {
            if ui.button("Save calibration").clicked() {
                self.save();
                saved = true;
            }
            if ui.button("Copy all Cal lines").clicked() {
                let t = self.chans.iter().map(|c| c.snippet()).collect::<Vec<_>>().join("\n");
                ui.ctx().copy_text(t);
                self.status = "copied".into();
            }
            ui.label(RichText::new(&self.status).small());
        });
        let _ = saved;
        ui.label(RichText::new("Paste into kDefaultCal[0..3] (Lift, Grip, CamTilt, CamPan) in stm32h7/app/drivers/servo.cppm, \
                                then rebuild and flash. Or tell Claude the two numbers per servo.").small());
    }
}

fn gauge(ui: &mut egui::Ui, c: &Chan, live_us: u16) {
    let (resp, p) = ui.allocate_painter(Vec2::new(ui.available_width().min(380.0), 190.0), egui::Sense::hover());
    let r = resp.rect;
    let (cx, cy) = (r.center().x, r.bottom() - 26.0);
    let rad = (r.width() / 2.0 - 24.0).min(150.0);
    let pt = |deg: f32, rr: f32| -> Pos2 {
        let t = deg.clamp(-20.0, 200.0).to_radians();
        Pos2::new(cx - rr * t.cos(), cy - rr * t.sin())
    };
    let arc = |a: f32, b: f32, rr: f32| -> Vec<Pos2> {
        let n = 40;
        (0..=n).map(|i| pt(a + (b - a) * i as f32 / n as f32, rr)).collect()
    };
    p.rect_filled(r, 6.0, Color32::from_gray(25));
    // locked range (the 180 deg lock) and the calibrated joint range
    let (lo, hi) = c.limits();
    let lock_poly: Vec<Pos2> = std::iter::once(Pos2::new(cx, cy)).chain(arc(us_to_deg(lo), us_to_deg(hi), rad)).collect();
    p.add(Shape::convex_polygon(lock_poly, Color32::from_rgb(40, 52, 70), Stroke::NONE));
    let (cl, ch) = (us_to_deg(c.us_lo.min(c.us_hi)), us_to_deg(c.us_lo.max(c.us_hi)));
    let cal_poly: Vec<Pos2> = std::iter::once(Pos2::new(cx, cy)).chain(arc(cl, ch, rad - 6.0)).collect();
    p.add(Shape::convex_polygon(cal_poly, Color32::from_rgb(40, 90, 140), Stroke::NONE));
    p.add(Shape::line(arc(0.0, 180.0, rad), Stroke::new(2.0, Color32::from_gray(130))));
    for d in (0..=180).step_by(15) {
        let major = d % 45 == 0;
        p.line_segment([pt(d as f32, rad), pt(d as f32, rad - if major { 14.0 } else { 7.0 })], Stroke::new(1.0, Color32::from_gray(150)));
        if major {
            p.text(pt(d as f32, rad + 13.0), egui::Align2::CENTER_CENTER, format!("{d}"),
                   egui::FontId::proportional(11.0), Color32::from_gray(170));
        }
    }
    // target marker (orange) and live arm (red)
    if c.enabled {
        p.circle_filled(pt(us_to_deg(c.target), rad - 3.0), 5.0, Color32::from_rgb(243, 156, 18));
    }
    let live_txt = if live_us >= 400 {
        p.line_segment([Pos2::new(cx, cy), pt(us_to_deg(live_us as f32), rad - 20.0)], Stroke::new(5.0, Color32::from_rgb(231, 76, 60)));
        format!("{:.0} deg", us_to_deg(live_us as f32))
    } else {
        "-- deg".to_string()
    };
    p.circle_filled(Pos2::new(cx, cy), 8.0, Color32::from_gray(60));
    p.text(Pos2::new(cx, cy - 50.0), egui::Align2::CENTER_CENTER, live_txt, egui::FontId::proportional(28.0), Color32::from_gray(235));
    p.text(Pos2::new(cx, cy + 14.0), egui::Align2::CENTER_CENTER,
           format!("live {} us   (grey = lock, blue = calibrated range)", live_us),
           egui::FontId::proportional(11.0), Color32::from_gray(160));
}

fn chan_ui(ui: &mut egui::Ui, c: &mut Chan, live_us: u16, ok: bool, powered: bool) -> Option<u8> {
    let mut released = None;
    egui::Frame::group(ui.style()).show(ui, |ui| {
        ui.horizontal(|ui| {
            ui.label(RichText::new(format!("{}  ({})", c.name, c.pin)).strong().size(16.0));
            if ok {
                let (t, col) = if powered { ("powered", Color32::from_rgb(90, 200, 120)) } else { ("off (idle - no pulse)", Color32::from_gray(150)) };
                ui.label(RichText::new(t).small().color(col));
            }
        });
        gauge(ui, c, live_us);

        let mut take = c.enabled;
        if ui.add_enabled(ok, egui::Checkbox::new(&mut take, "Take control")).changed() {
            c.enabled = take;
            if take {
                c.sent = if live_us >= 500 { live_us as f32 } else { 1500.0 };
                c.target = c.sent;
                c.last_val = 0;
            } else {
                c.osc = false;
                c.last_val = 0;
                released = Some(c.idx);
            }
        }
        ui.add_enabled_ui(c.enabled, |ui| {
            let (lo, hi) = c.limits();
            ui.add(egui::Slider::new(&mut c.target, lo..=hi).text("pulse us").integer());
            ui.horizontal(|ui| {
                for (t, dv) in [("-50", -50.0), ("-10", -10.0), ("-1", -1.0), ("+1", 1.0), ("+10", 10.0), ("+50", 50.0)] {
                    if ui.button(t).clicked() {
                        c.osc = false;
                        c.target = (c.target + dv).clamp(lo, hi);
                    }
                }
            });
            ui.horizontal(|ui| {
                if ui.button("Centre 1500").clicked() { c.osc = false; c.target = 1500.0f32.clamp(lo, hi); }
                if ui.button(format!("Go {}", c.lo_name)).clicked() { c.osc = false; c.target = c.us_lo.clamp(lo, hi); }
                if ui.button(format!("Go {}", c.hi_name)).clicked() { c.osc = false; c.target = c.us_hi.clamp(lo, hi); }
            });
            ui.add(egui::Slider::new(&mut c.speed_dps, 5.0..=300.0).text("move speed deg/s"));
            ui.separator();
            ui.label(RichText::new("Find the two ends by eye, then capture:").small());
            ui.horizontal(|ui| {
                if ui.button(format!("Set {} {:.0} deg here", c.lo_name, c.deg_lo)).clicked() { c.us_lo = c.sent.round(); }
                if ui.button(format!("Set {} {:.0} deg here", c.hi_name, c.deg_hi)).clicked() { c.us_hi = c.sent.round(); }
            });
        });
        ui.separator();
        ui.horizontal(|ui| {
            ui.checkbox(&mut c.lock, "LOCK to 0-180 deg");
            ui.add_enabled_ui(c.lock, |ui| {
                ui.add(egui::DragValue::new(&mut c.lock_lo).range(HARD_LO..=1500.0).suffix(" us"));
                ui.label("to");
                ui.add(egui::DragValue::new(&mut c.lock_hi).range(1500.0..=HARD_HI).suffix(" us"));
            });
        });
        ui.add_enabled_ui(c.enabled, |ui| {
            ui.horizontal(|ui| {
                ui.add(egui::DragValue::new(&mut c.osc_swing).range(1.0..=90.0).prefix("swing +/-").suffix(" deg"));
                ui.add(egui::DragValue::new(&mut c.osc_center).range(0.0..=180.0).prefix("centre ").suffix(" deg"));
            });
            let (lo, hi) = c.limits();
            let (a, b) = ((deg_to_us(c.osc_center) - c.osc_swing * US_PER_DEG).clamp(lo, hi),
                          (deg_to_us(c.osc_center) + c.osc_swing * US_PER_DEG).clamp(lo, hi));
            let secs = (b - a) / US_PER_DEG / c.speed_dps.max(1.0);
            ui.label(RichText::new(format!("{:.0}-{:.0} deg, about {:.2} s per move{}", us_to_deg(a), us_to_deg(b), secs,
                                           if c.lock && (deg_to_us(c.osc_center) - c.osc_swing * US_PER_DEG < lo
                                               || deg_to_us(c.osc_center) + c.osc_swing * US_PER_DEG > hi) { "   (clipped by the lock)" } else { "" })).small());
            ui.horizontal(|ui| {
                if ui.button(if c.osc { "Stop oscillating" } else { "Start oscillating" }).clicked() {
                    c.osc = !c.osc;
                    c.osc_up = c.sent < c.target || c.sent < deg_to_us(c.osc_center);
                }
            });
        });
        ui.separator();
        let sp = c.snippet();
        ui.monospace(&sp);
        let span = (c.us_hi - c.us_lo).abs() / (c.deg_hi - c.deg_lo).abs().max(0.1);
        ui.label(RichText::new(format!("{:.2} us per degree (an SG90 / MG90S is about 10.6){}", span,
                                       if c.us_hi < c.us_lo { "   - inverted" } else { "" })).small());
    });
    released
}

