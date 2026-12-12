//! KATI Check - live hardware check over the ST-Link (no ESP32-CAM needed).
//!
//!   cargo run --release            (from tools/kati_check; robot powered, ST-Link plugged in, its 3.3V wire OFF)
//!
//! Spawns openocd (TCL port 6666), finds the firmware variables in stm32h7/build/perabots_stm32h7.elf with
//! arm-none-eabi-nm, and reads them ~20x a second while the robot runs (no halt). Arrow keys drive the motors
//! (hold to drive, release = stop), Space = stop. The firmware stops the motors by itself 1 s after the last command.

mod servo_cal;

use eframe::egui::{self, Color32, Key, Pos2, Rect, RichText, Stroke, Vec2};
use std::collections::HashMap;
use std::io::{Read, Write};
use std::net::TcpStream;
use std::path::PathBuf;
use std::process::{Child, Command, Stdio};
use std::sync::mpsc::{channel, Receiver, Sender};
use std::sync::{Arc, Mutex};
use std::time::{Duration, Instant};

const TOF_NAMES: [&str; 8] = ["F", "FL45", "FR45", "FL70", "FR70", "L", "R", "B"];
const TOF_DEG: [f32; 8] = [0.0, 45.0, -45.0, 70.0, -70.0, 90.0, -90.0, 180.0]; // + = left
const RESET: [&str; 6] = ["power-on", "reset pin", "software", "watchdog", "brownout", "other"];

#[derive(Clone, Default)]
struct Snap {
    ok: bool,
    status: String,
    tof_online: u8,
    tof_present: u8,
    tof_mm: [u16; 8],
    tof_status: [u8; 8],
    tof_fails: [u8; 8],
    ir_raw: [u16; 8],
    ir_norm: [u16; 8],
    ir_pos: i16,
    ir_on: bool,
    pwm_l: i16,
    pwm_r: i16,
    enc_l: i32,
    enc_r: i32,
    reset: u8,
    rate_hz: f32,
    servo_us: [u16; 4],
    servo_on: u8,
    flash_msg: String,
}

enum Cmd {
    Motor(u8),
    Speed(i16),
    ServoUs(u8, u16), // calibration: hold servo channel at a raw pulse (us), 0 = release
    ServoBeat,        // calibration watchdog feed
    IrCmd(u8),        // line-bar IR: 0 off, 1 auto, 2 always on
    Flash(bool),      // rebuild + flash the STM32 over the ST-Link: true = competition build (auto-start), false = bench build
}

pub(crate) fn project_root() -> PathBuf {
    if let Ok(p) = std::env::var("PERABOTS") {
        return PathBuf::from(p);
    }
    // tools/kati_check -> project root
    let here = PathBuf::from(env!("CARGO_MANIFEST_DIR"));
    here.parent().and_then(|p| p.parent()).map(|p| p.to_path_buf()).unwrap_or(here)
}

fn symbols(root: &PathBuf) -> Result<HashMap<String, u32>, String> {
    let elf = root.join("stm32h7/build/perabots_stm32h7.elf");
    let out = Command::new("arm-none-eabi-nm").arg("-C").arg(&elf).output()
        .map_err(|e| format!("arm-none-eabi-nm: {e}"))?;
    let mut m = HashMap::new();
    for l in String::from_utf8_lossy(&out.stdout).lines() {
        let f: Vec<&str> = l.split_whitespace().collect();
        if f.len() == 3 {
            if let Ok(a) = u32::from_str_radix(f[0], 16) {
                m.insert(f[2].to_string(), a);
            }
        }
    }
    for need in ["g_tof", "g_ir", "g_pwm_right", "g_mot_cmd", "g_mot_speed_req", "g_reset_cause", "g_servo_us_req", "g_servo_cal_beat", "g_servo_us", "g_servo_on", "g_qtr_ir_cmd"] {
        if !m.contains_key(need) {
            return Err(format!("{need} not in {}", elf.display()));
        }
    }
    Ok(m)
}

struct Ocd {
    child: Child,
    sock: TcpStream,
}

impl Ocd {
    fn start(root: &PathBuf) -> Result<Ocd, String> {
        let _ = Command::new("pkill").args(["-x", "openocd"]).status(); // one ST-Link user at a time
        std::thread::sleep(Duration::from_millis(300));
        let child = Command::new("openocd")
            .current_dir(root)
            .args(["-f", "interface/stlink.cfg", "-f", "target/stm32h7x.cfg",
                   "-c", "tcl_port 6666", "-c", "telnet_port disabled", "-c", "gdb_port disabled", "-c", "init"])
            .stdout(Stdio::null()).stderr(Stdio::null())
            .spawn().map_err(|e| format!("openocd: {e}"))?;
        let t0 = Instant::now();
        loop {
            if let Ok(s) = TcpStream::connect("127.0.0.1:6666") {
                s.set_read_timeout(Some(Duration::from_secs(2))).ok();
                s.set_nodelay(true).ok();
                return Ok(Ocd { child, sock: s });
            }
            if t0.elapsed() > Duration::from_secs(8) {
                let mut c = child;
                let _ = c.kill();
                return Err("openocd did not start: ST-Link plugged in? robot powered?".into());
            }
            std::thread::sleep(Duration::from_millis(150));
        }
    }

    fn cmd(&mut self, c: &str) -> Result<String, String> {
        self.sock.write_all(c.as_bytes()).map_err(|e| e.to_string())?;
        self.sock.write_all(&[0x1a]).map_err(|e| e.to_string())?;
        let mut out = Vec::new();
        let mut buf = [0u8; 4096];
        loop {
            let n = self.sock.read(&mut buf).map_err(|e| e.to_string())?;
            if n == 0 {
                return Err("openocd closed".into());
            }
            out.extend_from_slice(&buf[..n]);
            if out.last() == Some(&0x1a) {
                out.pop();
                return Ok(String::from_utf8_lossy(&out).into_owned());
            }
        }
    }

    fn read_bytes(&mut self, addr: u32, n: usize) -> Result<Vec<u8>, String> {
        let r = self.cmd(&format!("read_memory 0x{addr:08x} 8 {n}"))?;
        let v: Vec<u8> = r.split_whitespace()
            .filter_map(|t| u8::from_str_radix(t.trim_start_matches("0x"), 16).ok()).collect();
        if v.len() != n {
            return Err(format!("read failed: {}", r.trim()));
        }
        Ok(v)
    }
}

impl Drop for Ocd {
    fn drop(&mut self) {
        let _ = self.child.kill();
        let _ = self.child.wait();
    }
}

fn u16le(b: &[u8], o: usize) -> u16 { u16::from_le_bytes([b[o], b[o + 1]]) }
fn i16le(b: &[u8], o: usize) -> i16 { i16::from_le_bytes([b[o], b[o + 1]]) }
fn i32le(b: &[u8], o: usize) -> i32 { i32::from_le_bytes([b[o], b[o + 1], b[o + 2], b[o + 3]]) }

fn worker(root: PathBuf, shared: Arc<Mutex<Snap>>, rx: Receiver<Cmd>, ctx: egui::Context) {
    let set_status = |s: String| {
        let mut g = shared.lock().unwrap();
        g.ok = false;
        g.status = s;
        ctx.request_repaint();
    };
    let mut flash_msg = String::new();
    let mut pending_flash: Option<bool> = None;
    loop {
        if let Some(comp) = pending_flash.take() {
            // the ST-Link is free now (openocd closed): rebuild in the chosen mode and flash with the Makefile
            let target = if comp { "flash-auto" } else { "flash" };
            set_status(format!("building + flashing ({target}) ..."));
            let out = Command::new("make").arg("-C").arg(root.join("stm32h7")).arg(target).output();
            flash_msg = match out {
                Ok(o) => {
                    let all = format!("{}{}", String::from_utf8_lossy(&o.stdout), String::from_utf8_lossy(&o.stderr));
                    if o.status.success() && all.contains("Verified OK") {
                        format!("FLASHED {} build: Verified OK", if comp { "COMPETITION (auto-start 2 s after power-on)" } else { "BENCH (no auto-start)" })
                    } else {
                        let tail: Vec<&str> = all.lines().rev().filter(|l| !l.trim().is_empty()).take(4).collect();
                        format!("FLASH FAILED: {}", tail.into_iter().rev().collect::<Vec<_>>().join(" | "))
                    }
                }
                Err(e) => format!("FLASH FAILED: make: {e}"),
            };
            {
                let mut g = shared.lock().unwrap();
                g.flash_msg = flash_msg.clone();
                g.status = flash_msg.clone();
                ctx.request_repaint();
            }
        }
        let sym = match symbols(&root) {   // read again after every flash: the variables may have moved
            Ok(s) => s,
            Err(e) => { set_status(e); std::thread::sleep(Duration::from_secs(2)); continue; }
        };
        set_status("starting openocd ...".into());
        let mut ocd = match Ocd::start(&root) {
            Ok(o) => o,
            Err(e) => { set_status(e); std::thread::sleep(Duration::from_secs(2)); continue; }
        };
        let mut last = Instant::now();
        let mut rate = 0.0f32;
        let mut beat: u8 = 0;
        loop {
            // commands first: lowest latency for the keys
            let mut err = None;
            while let Ok(c) = rx.try_recv() {
                let r = match c {
                    Cmd::Motor(m) => ocd.cmd(&format!("mwb 0x{:08x} {}", sym["g_mot_cmd"], m)),
                    Cmd::Speed(s) => ocd.cmd(&format!("mwh 0x{:08x} {}", sym["g_mot_speed_req"], s as u16)),
                    Cmd::ServoUs(ch, us) => ocd.cmd(&format!("mwh 0x{:08x} {}", sym["g_servo_us_req"] + 2 * ch as u32, us)),
                    Cmd::ServoBeat => { beat = beat.wrapping_add(1); ocd.cmd(&format!("mwb 0x{:08x} {}", sym["g_servo_cal_beat"], beat)) }
                    Cmd::IrCmd(v) => ocd.cmd(&format!("mwb 0x{:08x} {}", sym["g_qtr_ir_cmd"], v)),
                    Cmd::Flash(comp) => { pending_flash = Some(comp); Ok(String::new()) }
                };
                if let Err(e) = r { err = Some(e); }
            }
            if pending_flash.is_some() {
                break; // close openocd so make can use the ST-Link
            }
            let rd = (|| -> Result<Snap, String> {
                let tof = ocd.read_bytes(sym["g_tof"], 36)?;
                let ir = ocd.read_bytes(sym["g_ir"], 36)?;
                let mot = ocd.read_bytes(sym["g_pwm_right"], 12)?;
                let rst = ocd.read_bytes(sym["g_reset_cause"], 1)?;
                let sv = ocd.read_bytes(sym["g_servo_us"], 8)?;
                let son = ocd.read_bytes(sym["g_servo_on"], 1)?;
                let mut s = Snap { ok: true, status: "live".into(), ..Default::default() };
                s.tof_online = tof[0];
                s.tof_present = tof[1];
                for i in 0..8 {
                    s.tof_mm[i] = u16le(&tof, 2 + 2 * i);
                    s.tof_status[i] = tof[18 + i];
                    s.tof_fails[i] = tof[26 + i];
                    s.ir_raw[i] = u16le(&ir, 2 * i);
                    s.ir_norm[i] = u16le(&ir, 16 + 2 * i);
                }
                s.ir_pos = i16le(&ir, 32);
                s.ir_on = ir[34] != 0;
                s.pwm_r = i16le(&mot, 0);
                s.pwm_l = i16le(&mot, 2);
                s.enc_r = i32le(&mot, 4);
                s.enc_l = i32le(&mot, 8);
                s.reset = rst[0];
                for i in 0..4 { s.servo_us[i] = u16le(&sv, 2 * i); }
                s.servo_on = son[0];
                s.flash_msg = flash_msg.clone();
                Ok(s)
            })();
            if pending_flash.is_some() { break; }
            match (rd, err) {
                (Ok(mut s), None) => {
                    let dt = last.elapsed().as_secs_f32();
                    last = Instant::now();
                    rate = if rate == 0.0 { 1.0 / dt } else { 0.8 * rate + 0.2 / dt };
                    s.rate_hz = rate;
                    *shared.lock().unwrap() = s;
                    ctx.request_repaint();
                }
                (Err(e), _) | (_, Some(e)) => {
                    set_status(format!("lost the robot ({e}); reconnecting ..."));
                    break;
                }
            }
            std::thread::sleep(Duration::from_millis(40));
        }
        drop(ocd);
        std::thread::sleep(Duration::from_secs(1));
    }
}

struct App {
    snap: Arc<Mutex<Snap>>,
    tx: Sender<Cmd>,
    speed: i32,
    sent_speed: i32,
    driving: u8,
    last_send: Instant,
    tab: u8, // 0 = live check + motors, 1 = servo calibration
    ir_force: bool,
    comp_ok: bool,
    servo: servo_cal::ServoCal,
}

impl App {
    fn send_motor(&mut self, m: u8) {
        let _ = self.tx.send(Cmd::Motor(m));
        self.last_send = Instant::now();
    }
}

fn tof_color(mm: u16, on: bool) -> Color32 {
    if !on { return Color32::from_gray(90); }
    match mm {
        0..=80 => Color32::from_rgb(235, 80, 70),
        81..=200 => Color32::from_rgb(240, 180, 60),
        _ => Color32::from_rgb(90, 200, 120),
    }
}

impl eframe::App for App {
    fn update(&mut self, ctx: &egui::Context, _frame: &mut eframe::Frame) {
        let s = self.snap.lock().unwrap().clone();

        // ---- keys: hold an arrow to drive, release = stop
        let want = if self.tab != 0 { 0 } else { ctx.input(|i| {
            if i.key_down(Key::Space) { b'x' }
            else if i.key_down(Key::ArrowUp) { b'w' }
            else if i.key_down(Key::ArrowDown) { b's' }
            else if i.key_down(Key::ArrowLeft) { b'a' }
            else if i.key_down(Key::ArrowRight) { b'd' }
            else { 0 }
        }) };
        let want = if want == b'x' { 0 } else { want };
        if want != self.driving {
            self.send_motor(if want == 0 { b'x' } else { want });
            self.driving = want;
        } else if want != 0 && self.last_send.elapsed() > Duration::from_millis(200) {
            self.send_motor(want); // repeat while held (the firmware stops 1 s after the last command)
        }
        if self.speed != self.sent_speed {
            let _ = self.tx.send(Cmd::Speed(self.speed as i16));
            self.sent_speed = self.speed;
        }

        egui::TopBottomPanel::top("top").show(ctx, |ui| {
            ui.horizontal(|ui| {
                ui.heading("KATI Check");
                ui.selectable_value(&mut self.tab, 0, "Live check + motors");
                if ui.selectable_value(&mut self.tab, 1, "Servos (calibration)").clicked() && self.driving != 0 {
                    self.send_motor(b'x');
                    self.driving = 0;
                }
                let (c, t) = if s.ok { (Color32::from_rgb(90, 200, 120), format!("* live  {:.0} Hz", s.rate_hz)) }
                             else { (Color32::from_rgb(235, 80, 70), format!("* {}", s.status)) };
                ui.label(RichText::new(t).color(c));
                if s.ok {
                    ui.separator();
                    ui.label(format!("last reset: {}", RESET.get(s.reset as usize).copied().unwrap_or("?")));
                }
            });
        });

        if self.tab == 1 {
            self.servo.step(&s, &self.tx);
            egui::CentralPanel::default().show(ctx, |ui| {
                egui::ScrollArea::vertical().show(ui, |ui| self.servo.ui(ui, &s, &self.tx));
            });
            ctx.request_repaint_after(Duration::from_millis(33));
            return;
        }
        // leaving a calibration tab: any held servo goes back to the normal controller
        self.servo.release_all(&self.tx);

        egui::SidePanel::right("motors").min_width(300.0).show(ctx, |ui| {
            ui.heading("Motors");
            ui.label("Hold the arrow keys (up/down/left/right) to drive, release or Space = stop.");
            ui.label(RichText::new("Wheels off the table first!").color(Color32::from_rgb(240, 180, 60)));
            ui.add_space(6.0);
            ui.add(egui::Slider::new(&mut self.speed, 0..=255).text("speed (PWM)"));
            ui.add_space(8.0);
            let key = |ui: &mut egui::Ui, label: &str, on: bool| {
                let b = egui::Button::new(RichText::new(label).size(16.0))
                    .min_size(Vec2::new(64.0, 44.0))
                    .fill(if on { Color32::from_rgb(60, 130, 220) } else { Color32::from_gray(45) });
                ui.add(b)
            };
            // on-screen keys also work with the mouse (press and hold)
            let mut click = 0u8;
            ui.horizontal(|ui| {
                ui.add_space(72.0);
                if key(ui, "FWD", self.driving == b'w').is_pointer_button_down_on() { click = b'w'; }
            });
            ui.horizontal(|ui| {
                if key(ui, "LEFT", self.driving == b'a').is_pointer_button_down_on() { click = b'a'; }
                if key(ui, "BACK", self.driving == b's').is_pointer_button_down_on() { click = b's'; }
                if key(ui, "RIGHT", self.driving == b'd').is_pointer_button_down_on() { click = b'd'; }
            });
            if want == 0 && click != self.driving {
                self.send_motor(if click == 0 { b'x' } else { click });
                self.driving = click;
            }
            ui.add_space(6.0);
            if ui.add(egui::Button::new(RichText::new("STOP").size(18.0).color(Color32::WHITE))
                .fill(Color32::from_rgb(180, 50, 45)).min_size(Vec2::new(180.0, 36.0))).clicked() {
                self.send_motor(b'x');
                self.driving = 0;
            }
            ui.add_space(10.0);
            ui.strong("Autonomous runs");
            ui.label(RichText::new("Starts at once from where the robot stands (no camera or colour needed). STOP ends it.").small());
            ui.horizontal_wrapped(|ui| {
                for (lbl, c) in [("T test move", b'T'), ("O Trial 1", b'O'), ("M maze", b'M'), ("P Trial 3", b'P'), ("A full run", b'A')] {
                    if ui.button(lbl).clicked() {
                        self.send_motor(c);
                        self.driving = 0;
                    }
                }
            });
            ui.add_space(10.0);
            ui.strong("Flash firmware (ST-Link)");
            ui.label(RichText::new("Rebuilds stm32h7 and flashes it; the app reconnects after.").small());
            if ui.button("Flash BENCH build (no auto-start)").clicked() {
                let _ = self.tx.send(Cmd::Flash(false));
            }
            ui.checkbox(&mut self.comp_ok, "I know the competition build drives off 2 s after every battery power-on");
            if ui.add_enabled(self.comp_ok, egui::Button::new("Flash COMPETITION build (auto-start)")).clicked() {
                let _ = self.tx.send(Cmd::Flash(true));
                self.comp_ok = false;
            }
            if !s.flash_msg.is_empty() {
                let col = if s.flash_msg.starts_with("FLASHED") { Color32::from_rgb(90, 200, 120) } else { Color32::from_rgb(235, 80, 70) };
                ui.label(RichText::new(&s.flash_msg).small().color(col));
            }
            ui.add_space(12.0);
            egui::Grid::new("mot").num_columns(3).spacing([18.0, 6.0]).show(ui, |ui| {
                ui.label(""); ui.strong("left (A)"); ui.strong("right (B)"); ui.end_row();
                ui.label("encoder"); ui.monospace(format!("{:>8}", s.enc_l)); ui.monospace(format!("{:>8}", s.enc_r)); ui.end_row();
                ui.label("PWM"); ui.monospace(format!("{:>8}", s.pwm_l)); ui.monospace(format!("{:>8}", s.pwm_r)); ui.end_row();
            });
            if ui.button("reset encoders").clicked() {
                self.send_motor(b'r');
            }
            ui.add_space(6.0);
            ui.label(RichText::new("Turn a wheel by hand: its encoder count should change. \
                Forward (up arrow / FWD) should make both PWMs positive and both counts go up.").small());
        });

        egui::CentralPanel::default().show(ctx, |ui| {
            // ---------------- ToF
            ui.heading(format!("ToF  {}/8 online", s.tof_online.count_ones()));
            ui.horizontal(|ui| {
                let size = Vec2::new(300.0, 300.0);
                let (resp, p) = ui.allocate_painter(size, egui::Sense::hover());
                let r = resp.rect;
                let c = r.center();
                p.rect_filled(r, 6.0, Color32::from_gray(25));
                let scale = 130.0 / 600.0; // 600 mm = edge
                for ring in [100.0, 300.0, 600.0] {
                    p.circle_stroke(c, ring * scale, Stroke::new(1.0, Color32::from_gray(50)));
                }
                p.rect_filled(Rect::from_center_size(c, Vec2::new(26.0, 34.0)), 4.0, Color32::from_gray(150));
                p.text(c + Vec2::new(0.0, -26.0), egui::Align2::CENTER_BOTTOM, "front", egui::FontId::proportional(11.0), Color32::from_gray(160));
                for i in 0..8 {
                    let on = (s.tof_online >> i) & 1 == 1;
                    let a = TOF_DEG[i].to_radians();
                    let dir = Vec2::new(-a.sin(), -a.cos()); // up = front, + angle = left
                    let mm = if on && s.tof_mm[i] < 8000 { s.tof_mm[i].min(600) as f32 } else { 600.0 };
                    let start = c + dir * 18.0;
                    let end = c + dir * (18.0 + mm * scale);
                    let col = tof_color(s.tof_mm[i], on);
                    p.line_segment([start, end], Stroke::new(if on { 3.0 } else { 1.0 }, col));
                    let txt = if !on { format!("{} off", TOF_NAMES[i]) }
                              else if s.tof_mm[i] >= 8000 { format!("{} --", TOF_NAMES[i]) }
                              else { format!("{} {}", TOF_NAMES[i], s.tof_mm[i]) };
                    let lp: Pos2 = c + dir * 140.0;
                    p.text(lp, egui::Align2::CENTER_CENTER, txt, egui::FontId::monospace(11.0), col);
                }
                ui.vertical(|ui| {
                    egui::Grid::new("tof").striped(true).num_columns(5).spacing([14.0, 3.0]).show(ui, |ui| {
                        ui.strong("#"); ui.strong("name"); ui.strong("mm"); ui.strong("status"); ui.strong("fails"); ui.end_row();
                        for i in 0..8 {
                            let on = (s.tof_online >> i) & 1 == 1;
                            ui.label(format!("{}", i + 1));
                            ui.label(TOF_NAMES[i]);
                            let mm = if !on { "off".to_string() } else if s.tof_mm[i] >= 8000 { "--".into() } else { s.tof_mm[i].to_string() };
                            ui.label(RichText::new(mm).monospace().color(tof_color(s.tof_mm[i], on)));
                            ui.label(format!("{}{}", s.tof_status[i], if s.tof_status[i] == 11 { " ok" } else { "" }));
                            ui.label(format!("{}", s.tof_fails[i]));
                            ui.end_row();
                        }
                    });
                    ui.label(RichText::new(format!("found at boot 0x{:02X} - online 0x{:02X}", s.tof_present, s.tof_online)).small());
                    ui.label(RichText::new("Wave a hand in front of each sensor: its ray should shorten.").small());
                });
            });

            ui.separator();
            // ---------------- line sensor
            ui.horizontal(|ui| {
                ui.heading("Line sensor");
                if ui.checkbox(&mut self.ir_force, "IR LEDs on (bench view)").changed() {
                    let _ = self.tx.send(Cmd::IrCmd(if self.ir_force { 2 } else { 1 }));
                }
                ui.label(RichText::new("off = firmware auto: IR only during line following / calibration").small());
            });
            ui.label(RichText::new(format!(
                "IR {} - position {} - raw 0..2500 = 0..3.3 V at the pin (higher = darker); 2500 everywhere = nothing under it or VCC too high",
                if s.ir_on { "on" } else { "off" }, s.ir_pos)).small());
            let (resp, p) = ui.allocate_painter(Vec2::new(ui.available_width().min(640.0), 190.0), egui::Sense::hover());
            let r = resp.rect;
            p.rect_filled(r, 6.0, Color32::from_gray(25));
            let w = r.width() / 8.0;
            let h = r.height() - 44.0;
            for i in 0..8 {
                let x0 = r.left() + w * i as f32 + 10.0;
                let raw = s.ir_raw[i].min(2500) as f32;
                let frac = raw / 2500.0;
                let top = r.top() + 18.0 + h * (1.0 - frac);
                let shade = (255.0 * (1.0 - frac)) as u8;
                let bar = Rect::from_min_max(Pos2::new(x0, top), Pos2::new(x0 + w - 20.0, r.top() + 18.0 + h));
                p.rect_filled(bar, 3.0, Color32::from_rgb(shade.max(40), shade.max(40), shade.max(40)));
                p.rect_stroke(Rect::from_min_max(Pos2::new(x0, r.top() + 18.0), Pos2::new(x0 + w - 20.0, r.top() + 18.0 + h)),
                    3.0, Stroke::new(1.0, Color32::from_gray(70)));
                p.text(Pos2::new(x0 + (w - 20.0) / 2.0, r.top() + 4.0), egui::Align2::CENTER_TOP,
                    format!("{}", s.ir_raw[i]), egui::FontId::monospace(11.0), Color32::from_gray(200));
                p.text(Pos2::new(x0 + (w - 20.0) / 2.0, r.bottom() - 22.0), egui::Align2::CENTER_TOP,
                    format!("D{} {:.2}V", i + 1, raw / 2500.0 * 3.3), egui::FontId::monospace(11.0), Color32::from_gray(200));
                p.text(Pos2::new(x0 + (w - 20.0) / 2.0, r.bottom() - 10.0), egui::Align2::CENTER_TOP,
                    format!("n {}", s.ir_norm[i]), egui::FontId::monospace(10.0), Color32::from_gray(140));
            }
            ui.label(RichText::new("White paper 3-5 mm under the bar should drop the bars (lighter); black tape should raise one or two.").small());
        });

        ctx.request_repaint_after(Duration::from_millis(50));
    }

    fn on_exit(&mut self, _gl: Option<&eframe::glow::Context>) {
        let _ = self.tx.send(Cmd::Motor(b'x'));
        let _ = self.tx.send(Cmd::IrCmd(1)); // back to auto: IR only while something reads the line
        self.servo.release_all(&self.tx);
        std::thread::sleep(Duration::from_millis(150));
    }
}

fn main() -> eframe::Result<()> {
    let root = project_root();
    let opts = eframe::NativeOptions {
        viewport: egui::ViewportBuilder::default().with_inner_size([1100.0, 760.0]).with_title("KATI Check"),
        ..Default::default()
    };
    eframe::run_native("KATI Check", opts, Box::new(move |cc| {
        let snap = Arc::new(Mutex::new(Snap { status: "starting ...".into(), ..Default::default() }));
        let (tx, rx) = channel();
        let ctx = cc.egui_ctx.clone();
        let sh = snap.clone();
        std::thread::spawn(move || worker(root, sh, rx, ctx));
        let _ = tx.send(Cmd::Speed(120));
        let _ = tx.send(Cmd::IrCmd(2)); // bench view: line-bar IR on while the app is open (firmware default is auto)
        Ok(Box::new(App { snap, tx, speed: 120, sent_speed: 120, driving: 0, last_send: Instant::now(), tab: 0, servo: servo_cal::ServoCal::new(), ir_force: true, comp_ok: false }))
    }))
}
