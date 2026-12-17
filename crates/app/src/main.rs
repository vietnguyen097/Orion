#![cfg_attr(not(debug_assertions), windows_subsystem = "windows")]
//! Orion (M1): DE2 ảo tối thiểu + lint/sim ex01/ex02 + dạng sóng. Backend: Verilator trong WSL.
use eframe::egui::{self, Align2, Color32, FontId, Pos2, RichText, Sense, Stroke, Vec2};
use std::collections::HashMap;
use std::path::PathBuf;
use std::sync::mpsc::{channel, Receiver, Sender};
use orion_core::de2::{self, Board, BoardKind};
use orion_core::hdl::{self, Diag, LiveSession};
use orion_core::vcd::{Val, Vcd};
use orion_core::quartus;
use orion_core::wsl;

mod bb;
mod bb_guide;
mod de2_view;
mod mod_view;
mod uno_view;
mod ui_kit;
mod verilog_ref;
mod layout_audit;
mod logic_diagram;

/// Bảng dạng sóng đã lấy mẫu: cols[cột][tín hiệu].
#[derive(Default, Clone)]
struct Wave {
    names: Vec<String>,
    widths: Vec<u32>,
    cols: Vec<Vec<Option<u64>>>, // None = x/z
}

enum Msg {
    Lint(Result<hdl::LintResult, String>),
    Sim(Result<hdl::SimResult, String>),
    Live(Result<LiveSession, String>),
}

struct App {
    projects: Vec<PathBuf>,
    sel: usize,
    use_fixed: bool,
    log: String,
    diags: Vec<Diag>,
    tx: Sender<Msg>,
    rx: Receiver<Msg>,
    busy: Option<String>,
    live: Option<LiveSession>,
    live_exercise: Option<(usize, usize)>,
    loading_exercise: Option<(usize, usize)>,
    board: Board,
    board_kind: BoardKind,
    board_save_error: Option<String>,
    keys_down: u32,
    outs: HashMap<String, u64>,
    live_wave: Wave,
    sim_wave: Option<Wave>,
    show_sim_wave: bool,
    tick_n: String,
    pin_warn: Vec<String>,
    tab: usize,
    last_tab: usize,
    frames: u32,
    ui_fx: bool,
    ui_fx_error: Option<String>,
    bb: bb::Bb,
    /// dự án Quartus thật của người dùng: đường dẫn thư mục, có theo dõi không, dấu thời gian lần nạp gần nhất
    q_path: String,
    q_watch: bool,
    q_stamp: Option<std::time::SystemTime>,
    q_poll: std::time::Instant,
    keep_board: bool,
    run_clock: bool,
    /// luyện thao tác như bo thật: bật nguồn kit, cắm USB-Blaster, nạp bằng Programmer ảo
    practice: bool,
    /// 0 = bài mẫu, 1 = dự án Quartus
    src_mode: usize,
    vref: verilog_ref::VerilogRef,
    kit_power: bool,
    kit_cable: bool,
    programmed: bool,
    programming: bool,
    clock_nanos: u128,
    prog_open: bool,
    prog_check: bool,
    last_run: std::time::Instant,
}

fn mask(w: u32) -> u64 {
    if w >= 64 { u64::MAX } else { (1u64 << w) - 1 }
}

fn load_fonts(ctx: &egui::Context) {
    // Chỉ nạp đúng 4 font cần dùng (bỏ các font mặc định không dùng của egui như Ubuntu/Hack/NotoEmoji và segoeui trùng lặp)
    // để giảm mạnh RAM và dung lượng atlas GPU mà vẫn hiển thị đủ tiếng Việt + ký hiệu toán/logic (⊕, Σ, Ω).
    use std::sync::Arc;
    let mut f = egui::FontDefinitions::empty();
    f.font_data.insert("bvp".into(), Arc::new(egui::FontData::from_static(include_bytes!("../../../assets/fonts/BeVietnamPro-Regular.ttf"))));
    f.font_data.insert("bvp_semi".into(), Arc::new(egui::FontData::from_static(include_bytes!("../../../assets/fonts/BeVietnamPro-SemiBold.ttf"))));
    let mut prop = vec!["bvp".to_string()];
    let mut mono = Vec::new();
    // chữ đơn cách có đủ dấu tiếng Việt: Consolas, rồi Cascadia Mono
    for path in [r"C:\Windows\Fonts\consola.ttf", r"C:\Windows\Fonts\CascadiaMono.ttf"] {
        if let Ok(bytes) = std::fs::read(path) {
            f.font_data.insert("mono_vn".into(), Arc::new(egui::FontData::from_owned(bytes)));
            mono.push("mono_vn".into());
            break;
        }
    }
    mono.push("bvp".into());
    // Segoe UI Symbol: ký hiệu toán/logic như ⊕ (XOR) mà Be Vietnam Pro thiếu
    if let Ok(bytes) = std::fs::read(r"C:\Windows\Fonts\seguisym.ttf") {
        f.font_data.insert("sym".into(), Arc::new(egui::FontData::from_owned(bytes)));
        prop.push("sym".into());
        mono.push("sym".into());
    }
    let mut semibold = Vec::with_capacity(prop.len() + 1);
    semibold.push("bvp_semi".into());
    semibold.extend(prop.iter().cloned());
    f.families.insert(egui::FontFamily::Proportional, prop);
    f.families.insert(egui::FontFamily::Monospace, mono);
    f.families.insert(egui::FontFamily::Name("semibold".into()), semibold);
    ctx.set_fonts(f);
}

impl App {
    fn new(cc: &eframe::CreationContext<'_>) -> Self {
        load_fonts(&cc.egui_ctx);
        apply_theme(&cc.egui_ctx);
        layout_audit::install(&cc.egui_ctx);
        let board_kind = match std::fs::read_to_string(wsl::repo_root().join("saves/fpga_board.txt")).as_deref().map(str::trim) {
            Ok("de2") => BoardKind::De2,
            _ => BoardKind::De10,
        };
        let board_kind = if std::env::var_os("ORION_SHOT").is_some() {
            match std::env::var("ORION_SHOT_BOARD").as_deref() {
                Ok("de2") => BoardKind::De2,
                Ok("de10") => BoardKind::De10,
                _ => board_kind,
            }
        } else {
            board_kind
        };
        let projects = Vec::new();
        let (tx, rx) = channel();
        App {
            projects,
            sel: 0,
            use_fixed: false,
            log: String::new(),
            diags: vec![],
            tx,
            rx,
            busy: None,
            live: None,
            live_exercise: None,
            loading_exercise: None,
            board: Board::default(),
            board_kind,
            board_save_error: None,
            keys_down: 0,
            outs: HashMap::new(),
            live_wave: Wave::default(),
            sim_wave: None,
            show_sim_wave: false,
            tick_n: "10".into(),
            pin_warn: vec![],
            tab: std::env::var("ORION_TAB").ok().and_then(|v| v.parse().ok()).unwrap_or(0),
            last_tab: usize::MAX,
            frames: 0,
            ui_fx: ui_kit::load_fx(),
            ui_fx_error: None,
            bb: {
                let mut b = bb::Bb::new();
                b.set_sandbox();
                b
            },
            q_path: std::fs::read_to_string(wsl::repo_root().join("saves/quartus_path.txt")).unwrap_or_default().trim().to_string(),
            q_watch: false,
            q_stamp: None,
            q_poll: std::time::Instant::now(),
            keep_board: false,
            run_clock: false,
            practice: std::env::var("ORION_PRACTICE").is_ok(),
            src_mode: if std::env::var("ORION_QPATH").is_ok() { 1 } else { 0 },
            vref: verilog_ref::VerilogRef { open: std::env::var("ORION_PRACTICE").map(|v| v == "2").unwrap_or(false), ..Default::default() },
            kit_power: false,
            kit_cable: false,
            programmed: false,
            programming: false,
            clock_nanos: 0,
            prog_open: std::env::var("ORION_PRACTICE").map(|v| v == "3").unwrap_or(false),
            prog_check: true,
            last_run: std::time::Instant::now(),
        }
    }

    /// Đọc dự án Quartus, chuẩn bị rồi nạp lên DE2 ảo. `reload` = nạp lại sau khi người dùng lưu (giữ trạng thái SW/KEY).
    fn load_quartus(&mut self, ctx: &egui::Context, reload: bool) {
        if self.busy.is_some() { return; }
        let dir = PathBuf::from(self.q_path.trim());
        let r = quartus::read_project(&dir).and_then(|p| {
            let board = p.board(self.board_kind)?;
            let stamp = quartus::stamp(&p);
            let name = dir.file_name().map(|n| n.to_string_lossy().into_owned()).unwrap_or_else(|| "proj".into());
            quartus::stage(&p, &name).map(|(d, top)| (d, top, stamp, board))
        });
        match r {
            Ok((stage, top, stamp, board)) => {
                self.set_board(board);
                self.q_stamp = stamp;
                let _ = std::fs::create_dir_all(wsl::repo_root().join("saves"));
                let _ = std::fs::write(wsl::repo_root().join("saves/quartus_path.txt"), &self.q_path);
                self.keep_board = reload;
                if !reload {
                    self.live = None;
                }
                self.log = format!("Dự án Quartus: top-level = {top}. Đang biên dịch (Verilator)…
");
                self.spawn("live", ctx, move |tx| {
                    let _ = tx.send(Msg::Live(LiveSession::start(&stage)));
                });
            }
            Err(e) => self.log = format!("LỖI dự án Quartus: {e}
"),
        }
    }

    /// Theo dõi dự án: khi mã nguồn hoặc .sof đổi (lưu / Compile trong Quartus) thì nạp lại.
    fn watch_quartus(&mut self, ctx: &egui::Context) {
        if !self.q_watch {
            return;
        }
        ctx.request_repaint_after(std::time::Duration::from_millis(700));
        if self.q_poll.elapsed().as_millis() < 700 { return; }
        self.q_poll = std::time::Instant::now();
        if self.busy.is_some() || (self.practice && !self.programmed) {
            return;
        }
        let Ok(p) = quartus::read_project(&PathBuf::from(self.q_path.trim())) else { return };
        let now = quartus::stamp(&p);
        if now.is_some() && now != self.q_stamp {
            self.load_quartus(ctx, true);
        }
    }

    fn live_busy_free(&self) -> bool {
        self.busy.is_none()
    }

    fn project(&self) -> Option<PathBuf> {
        let p = self.projects.get(self.sel)?.clone();
        if self.use_fixed {
            match hdl::stage_fixed(&p) {
                Ok(d) => Some(d),
                Err(e) => {
                    eprintln!("{e}");
                    None
                }
            }
        } else {
            Some(p)
        }
    }

    fn spawn<F: FnOnce(Sender<Msg>) + Send + 'static>(&mut self, what: &str, ctx: &egui::Context, f: F) {
        if self.busy.is_some() {
            return;
        }
        self.busy = Some(what.to_string());
        let (tx, ctx) = (self.tx.clone(), ctx.clone());
        std::thread::spawn(move || {
            f(tx);
            ctx.request_repaint();
        });
    }

    fn poll(&mut self) {
        while let Ok(m) = self.rx.try_recv() {
            self.busy = None;
            match m {
                Msg::Lint(Ok(r)) => {
                    self.log = format!("{}{}", r.output, if r.ok { "LINT: không lỗi\n" } else { "" });
                    self.diags = r.diags;
                }
                Msg::Sim(Ok(r)) => {
                    self.log = r.output.clone();
                    if let Some((f, l, c)) = &r.assertion {
                        self.log.push_str(&format!("\nSIM: assertion fail ở {f}:{l}, chu kỳ {c}\n"));
                    } else if r.ok {
                        self.log.push_str("\nSIM: đạt (không assertion nào fail)\n");
                    }
                    self.diags.clear();
                    self.sim_wave = r.vcd.as_ref().and_then(|p| std::fs::read_to_string(p).ok()).and_then(|t| Vcd::parse(&t).ok()).map(|v| vcd_to_wave(&v));
                    self.show_sim_wave = self.sim_wave.is_some();
                }
                Msg::Live(Ok(s)) => {
                    self.live_exercise = self.loading_exercise.take();
                    let programmed = std::mem::take(&mut self.programming) && self.kit_power && self.kit_cable;
                    self.programmed |= programmed;
                    let pins = self.board_kind.load_pins().unwrap_or_default();
                    self.pin_warn = de2::check_wrapper_ports(&s.ports, &pins);
                    self.log = format!("Bo ảo đang chạy mạch '{}'.\n", s.top);
                    if programmed { self.log.push_str("Programmer: nạp thành công (100%).\n"); }
                    self.live = Some(s);
                    self.clock_nanos = 0;
                    self.last_run = std::time::Instant::now();
                    if !std::mem::take(&mut self.keep_board) {
                        self.board = Board::default();
                    }
                    self.live_wave = Wave::default();
                    self.show_sim_wave = false;
                    self.apply();
                }
                Msg::Live(Err(e)) => {
                    self.loading_exercise = None;
                    self.keep_board = false;
                    self.programming = false;
                    self.log = format!("LỖI: {e}\n");
                }
                Msg::Lint(Err(e)) | Msg::Sim(Err(e)) => self.log = format!("LỖI: {e}\n"),
            }
        }
    }

    /// Đẩy SW/KEY xuống mạch, tính lại, đọc ngõ ra, ghi một mẫu dạng sóng.
    fn apply(&mut self) {
        let Some(s) = self.live.as_mut() else { return };
        let mut err = None;
        let inputs: Vec<_> = s.ports.iter().filter(|p| p.is_input).cloned().collect();
        for p in &inputs {
            let v = match p.name.as_str() {
                "SW" => Some(self.board.sw as u64),
                "KEY" => Some(self.board.key as u64),
                _ => None,
            };
            if let Some(v) = v {
                if let Err(e) = s.set(&p.name, v & mask(p.width)) {
                    err = Some(e);
                }
            }
        }
        if err.is_none() {
            err = s.eval().err();
        }
        if err.is_none() {
            match s.get() {
                Ok(m) => self.outs = m,
                Err(e) => err = Some(e),
            }
        }
        if let Some(e) = err {
            self.log = format!("LỖI mạch: {e}\n");
            return;
        }
        self.record();
    }

    fn tick(&mut self, n: u64) {
        if n == 0 { return; }
        let Some(s) = self.live.as_ref() else { return };
        let Some(clk) = s.ports.iter().find(|p| p.is_input && p.width == 1 && p.name.to_uppercase().contains("CLOCK")).map(|p| p.name.clone()) else {
            self.log = "Mạch này không có ngõ vào CLOCK_x.\n".into();
            return;
        };
        // ghi mẫu sau mỗi chu kỳ (tối đa 200 mẫu) để dạng sóng thấy được từng xung
        let mut err = None;
        let steps = n.min(200);
        for i in 0..steps {
            let batch = clock_batch(n, steps, i);
            let Some(s) = self.live.as_mut() else { return };
            if let Err(e) = s.tick(&clk, batch, batch) {
                err = Some(e);
                break;
            }
            match s.get() {
                Ok(m) => self.outs = m,
                Err(e) => {
                    err = Some(e);
                    break;
                }
            }
            self.record();
        }
        if let Some(e) = err {
            self.log = format!("LỖI mạch: {e}\n");
        }
    }

    fn record(&mut self) {
        let Some(s) = self.live.as_ref() else { return };
        self.live_wave.record(&s.ports, &self.board, &self.outs);
    }
}

impl Wave {
    fn record(&mut self, ports: &[hdl::Port], board: &Board, outs: &HashMap<String, u64>) {
        let w = self;
        if w.names.is_empty() {
            for p in ports {
                if p.name.to_uppercase().contains("CLOCK") {
                    continue;
                }
                w.names.push(p.name.clone());
                w.widths.push(p.width);
            }
        }
        let col: Vec<Option<u64>> = w
            .names
            .iter()
            .map(|n| match n.as_str() {
                "SW" => Some(board.sw as u64),
                "KEY" => Some(board.key as u64),
                _ => outs.get(n).copied(),
            })
            .zip(w.widths.iter())
            .map(|(v, wd)| v.map(|v| v & mask(*wd)))
            .collect();
        w.cols.push(col);
        if w.cols.len() > 400 {
            w.cols.remove(0);
        }
    }
}

fn wave_card(ui: &mut egui::Ui, wave: &Wave) {
    ui.add_space(6.0);
    ui_kit::card(ui, Some("Dạng sóng"), |ui| {
        egui::ScrollArea::vertical().id_salt("kit_wave").max_height(130.0).show(ui, |ui| draw_wave(ui, wave));
    });
}

fn clock_batch(n: u64, steps: u64, i: u64) -> u64 {
    n / steps + u64::from(i < n % steps)
}

fn clock_elapsed(dt: std::time::Duration, remainder: &mut u128) -> u64 {
    // Một chu kỳ ở 50 MHz dài đúng 20 ns.
    let total = dt.as_nanos() + *remainder;
    *remainder = total % 20;
    (total / 20).min(2_000_000) as u64
}

#[cfg(test)]
mod clock_tests {
    use super::*;

    #[test]
    fn preserves_all_requested_cycles() {
        for n in [0, 1, 199, 200, 201, 50_000_003, u64::MAX] {
            let steps = n.min(200);
            assert_eq!((0..steps).map(|i| clock_batch(n, steps, i)).sum::<u64>(), n);
        }
    }

    #[test]
    fn carries_fraction_without_inventing_cycles() {
        use std::time::Duration;
        let mut remainder = 0;
        assert_eq!(clock_elapsed(Duration::ZERO, &mut remainder), 0);
        assert_eq!(clock_elapsed(Duration::from_nanos(5), &mut remainder), 0);
        assert_eq!(clock_elapsed(Duration::from_nanos(15), &mut remainder), 1);
        assert_eq!(remainder, 0);
    }
}

fn vcd_to_wave(v: &Vcd) -> Wave {
    // chỉ lấy tín hiệu mức TOP.top.* và TOP.top.dut.* cho gọn
    let sigs: Vec<_> = v.signals.iter().filter(|s| s.name.starts_with("TOP.top.") && s.name.matches('.').count() <= 3 || s.name.starts_with("TOP.top.dut.") && s.name.matches('.').count() == 3).collect();
    let mut times: Vec<u64> = sigs.iter().flat_map(|s| s.changes.iter().map(|c| c.0)).collect();
    times.sort_unstable();
    times.dedup();
    let mut seen = std::collections::HashSet::new();
    let sigs: Vec<_> = sigs.into_iter().filter(|s| seen.insert(s.name.clone())).collect();
    Wave {
        names: sigs.iter().map(|s| s.name.trim_start_matches("TOP.top.").to_string()).collect(),
        widths: sigs.iter().map(|s| s.width).collect(),
        cols: times.iter().map(|t| sigs.iter().map(|s| match s.at(*t) { Some(Val::Known(x)) => Some(x), _ => None }).collect()).collect(),
    }
}

fn draw_wave(ui: &mut egui::Ui, w: &Wave) {
    let (cw, rh, label_w) = (10.0, 26.0, 110.0);
    egui::ScrollArea::both().auto_shrink([false, false]).show(ui, |ui| {
        let size = Vec2::new(label_w + cw * w.cols.len() as f32 + 20.0, rh * w.names.len() as f32 + 8.0);
        let (resp, p) = ui.allocate_painter(size, Sense::hover());
        let o = resp.rect.min;
        let fg = ui.visuals().text_color();
        for (i, name) in w.names.iter().enumerate() {
            let y0 = o.y + 4.0 + rh * i as f32;
            p.text(Pos2::new(o.x + 4.0, y0 + rh / 2.0), Align2::LEFT_CENTER, format!("{name} [{}]", w.widths[i]), FontId::proportional(12.0), fg);
            let (hi, lo) = (y0 + 4.0, y0 + rh - 5.0);
            for (c, col) in w.cols.iter().enumerate() {
                let x0 = o.x + label_w + cw * c as f32;
                let x1 = x0 + cw;
                let prev = if c > 0 { w.cols[c - 1][i] } else { col[i] };
                if w.widths[i] == 1 {
                    let y = |v: Option<u64>| if v == Some(1) { hi } else { lo };
                    let col_c = if col[i].is_none() { Color32::RED } else { Color32::from_rgb(80, 200, 120) };
                    if prev != col[i] {
                        p.line_segment([Pos2::new(x0, y(prev)), Pos2::new(x0, y(col[i]))], Stroke::new(1.5_f32, col_c));
                    }
                    p.line_segment([Pos2::new(x0, y(col[i])), Pos2::new(x1, y(col[i]))], Stroke::new(1.5_f32, col_c));
                } else {
                    let changed = prev != col[i] || c == 0;
                    let col_c = if col[i].is_none() { Color32::RED } else { Color32::from_rgb(90, 160, 255) };
                    p.line_segment([Pos2::new(x0, hi), Pos2::new(x1, hi)], Stroke::new(1.0_f32, col_c));
                    p.line_segment([Pos2::new(x0, lo), Pos2::new(x1, lo)], Stroke::new(1.0_f32, col_c));
                    if changed {
                        p.line_segment([Pos2::new(x0, hi), Pos2::new(x0, lo)], Stroke::new(1.0_f32, col_c));
                        let txt = col[i].map(|v| format!("{v:X}")).unwrap_or_else(|| "x".into());
                        p.text(Pos2::new(x0 + 3.0, (hi + lo) / 2.0), Align2::LEFT_CENTER, txt, FontId::monospace(11.0), fg);
                    }
                }
            }
        }
    });
}

impl eframe::App for App {
    fn update(&mut self, ctx: &egui::Context, _f: &mut eframe::Frame) {
        self.poll();
        // Windows: with_maximized lúc tạo cửa sổ đôi khi chỉ đặt cờ mà không phóng thật
        // → gửi lệnh phóng to lại ở vài khung hình đầu (trừ khi đang chụp ảnh với ORION_SIZE).
        if std::env::var_os("ORION_SIZE").is_none() {
            static N: std::sync::atomic::AtomicU32 = std::sync::atomic::AtomicU32::new(0);
            let n = N.fetch_add(1, std::sync::atomic::Ordering::Relaxed);
            if n == 1 || n == 5 {
                ctx.send_viewport_cmd(egui::ViewportCommand::Maximized(false));
                ctx.send_viewport_cmd(egui::ViewportCommand::Maximized(true));
            }
        }
        // chụp màn hình để kiểm tra giao diện: ORION_SHOT=đường_dẫn.png (tự thoát sau khi lưu)
        if let Ok(path) = std::env::var("ORION_SHOT") {
            self.frames += 1;
            if self.frames == 3 {
                if let Ok(q) = std::env::var("ORION_QPATH") {
                    self.q_path = q;
                    self.load_quartus(ctx, false);
                }
            }
            if self.frames == 4 && self.live.is_none() && std::env::var("ORION_QPATH").is_ok() {
                self.frames = 3;
            }
            if self.live.is_some() && self.frames == 20 {
                if let Ok(n) = std::env::var("ORION_DEMO_TICK") {
                    self.board.sw = 0b1010_0101;
                    self.apply();
                    self.tick(n.parse().unwrap_or(1000));
                }
            }
            if self.frames == 40 {
                if std::env::var_os("ORION_SHOT_LAYOUT").is_some() {
                    layout_audit::mark_frame(ctx);
                }
                ctx.send_viewport_cmd(egui::ViewportCommand::Screenshot(egui::UserData::default()));
            }
            let shots: Vec<std::sync::Arc<egui::ColorImage>> = ctx.input(|i| i.events.iter().filter_map(|e| if let egui::Event::Screenshot { image, .. } = e { Some(image.clone()) } else { None }).collect());
            if let Some(img) = shots.first() {
                if let Some(mut pm) = resvg::tiny_skia::Pixmap::new(img.width() as u32, img.height() as u32) {
                    for (dst, c) in pm.data_mut().chunks_exact_mut(4).zip(img.pixels.iter()) {
                        dst.copy_from_slice(&[c.r(), c.g(), c.b(), c.a()]);
                    }
                    let _ = pm.save_png(&path);
                }
                ctx.send_viewport_cmd(egui::ViewportCommand::Close);
            }
            ctx.request_repaint();
        }
        ui_kit::background(ctx, self.ui_fx, ctx.input(|input| input.time));
        // Thanh tiêu đề ứng dụng Kỹ thuật số (gọn kiểu sandbox)
        egui::TopBottomPanel::top("rooms").frame(ui_kit::bar_frame()).show(ctx, |ui| {
            ui.horizontal_wrapped(|ui| {
                ui_kit::logo(ui);
                ui.label(RichText::new("Orion").size(19.0).strong());
                ui.add_space(12.0);
                self.tab = 0;
            });
        });
        if self.tab != self.last_tab {
            self.run_clock = false;
            self.last_tab = self.tab;
        }
        self.vref.show(ctx);
        if self.tab == 0 {
            self.bb.embedded = true;
            let _ = self.bb.show_with_exam(ctx, None);
            return;
        }
        self.watch_quartus(ctx);
        if self.practice && self.prog_open {
            let sof = std::fs::read_dir(PathBuf::from(self.q_path.trim()).join("output_files"))
                .ok()
                .and_then(|rd| rd.flatten().map(|e| e.path()).filter(|f| f.extension().and_then(|x| x.to_str()) == Some("sof")).max_by_key(|f| f.metadata().and_then(|m| m.modified()).ok()));
            let mut open = true;
            egui::Window::new("Programmer (ảo)").open(&mut open).collapsible(false).default_width(420.0).show(ctx, |ui| {
                let hw = if self.kit_cable { self.board_kind.hardware() } else { "No Hardware" };
                ui.horizontal(|ui| {
                    ui.label("Hardware Setup:");
                    ui.colored_label(if self.kit_cable { Color32::LIGHT_GREEN } else { Color32::LIGHT_RED }, hw);
                });
                ui.label("Mode: JTAG");
                if self.kit_cable && self.board_kind == BoardKind::De10 {
                    for (index, (name, id)) in de2::DE10_JTAG.into_iter().enumerate() {
                        ui.monospace(format!("{}   {name:<10} {id}", index + 1));
                    }
                }
                ui.horizontal(|ui| {
                    ui.checkbox(&mut self.prog_check, "Program/Configure");
                    match &sof {
                        Some(f) => ui.label(f.file_name().map(|n| n.to_string_lossy().into_owned()).unwrap_or_default()),
                        None => ui.colored_label(Color32::LIGHT_RED, "Chưa có file .sof — Compile trong Quartus trước"),
                    };
                });
                ui.small("(Ảo: app đọc mã nguồn của project để mô phỏng, không đọc nội dung file .sof.)");
                let ready = self.busy.is_none();
                if ui_kit::action_button(ui, ui_kit::ActionRole::Primary, "Nạp mạch", ready).clicked() {
                    if !self.kit_power {
                        self.log = "Programmer: kit chưa bật nguồn.".into();
                    } else if !self.kit_cable {
                        self.log = "Programmer: chưa cắm cáp USB-Blaster.".into();
                    } else if sof.is_none() {
                        self.log = "Programmer: chưa có file .sof.".into();
                    } else if !self.prog_check {
                        self.log = "Programmer: chưa tích Program/Configure.".into();
                    } else {
                        self.programmed = false;
                        self.load_quartus(ctx, false);
                        self.programming = self.busy.is_some();
                    }
                }
                if self.programming {
                    ui.spinner();
                    ui.label("Đang chờ Verilator READY…");
                } else if !self.programmed {
                    ui.label(&self.log);
                }
                if self.programmed {
                    ui.colored_label(Color32::LIGHT_GREEN, "Successful — kit đã được lập trình.");
                }
            });
            self.prog_open = open;
        }
        egui::TopBottomPanel::bottom("wave")
            .resizable(true)
            .min_height(120.0)
            .default_height(210.0)
            .frame(egui::Frame::new().fill(ui_kit::SURFACE).inner_margin(egui::Margin::symmetric(14, 10)).stroke(egui::Stroke::new(1.0_f32, ui_kit::rgb(0x222d3c))))
            .show(ctx, |ui| {
                ui.horizontal(|ui| {
                    ui.label(egui::RichText::new("DẠNG SÓNG").size(11.5).color(ui_kit::MUTED).strong());
                    let mut k = self.show_sim_wave as usize;
                    if self.sim_wave.is_some() {
                        ui_kit::segmented(ui, &mut k, &["Bo ảo (tương tác)", "Từ make sim (VCD)"]);
                    } else {
                        ui_kit::chip(ui, "Bo ảo (tương tác)", ui_kit::Kind::Info);
                    }
                    self.show_sim_wave = k == 1 && self.sim_wave.is_some();
                });
                let w = if self.show_sim_wave { self.sim_wave.clone().unwrap_or_default() } else { self.live_wave.clone() };
                draw_wave(ui, &w);
            });

        // Cột phải DE2 tự do: gom Nguồn mạch, Luyện thao tác, Tra cứu và Kết quả (trái là danh sách bài, giữa là bo FPGA)
        let vw = ctx.screen_rect().width();
        egui::SidePanel::right("de2_free_right")
            .resizable(true)
            .default_width((vw * 0.28).clamp(240.0, 348.0))
            .min_width(220.0)
            .max_width((vw * 0.42).max(260.0))
            .frame(egui::Frame::new().fill(ui_kit::BG).inner_margin(egui::Margin::same(12)))
            .show(ctx, |ui| {
                egui::ScrollArea::vertical().show(ui, |ui| {
                    ui_kit::card(ui, Some("Nguồn mạch"), |ui| {
                        ui_kit::segmented(ui, &mut self.src_mode, &["Bài mẫu", "Dự án Quartus"]);
                        ui.add_space(4.0);
                        let idle = self.busy.is_none();
                        if self.src_mode == 0 {
                            let names: Vec<String> = self.projects.iter().map(|p| p.file_name().and_then(|n| n.to_str()).unwrap_or("?").to_owned()).collect();
                            egui::ComboBox::from_id_salt("bai").width(ui.available_width()).selected_text(names.get(self.sel).cloned().unwrap_or_default()).show_ui(ui, |ui| {
                                for (i, n) in names.iter().enumerate() {
                                    ui.selectable_value(&mut self.sel, i, n);
                                }
                            });
                            ui.checkbox(&mut self.use_fixed, "Dùng bản đã sửa bug (fixed/)");
                            ui.horizontal_wrapped(|ui| {
                                if ui_kit::action_button(ui, ui_kit::ActionRole::Primary, "Mở bo ảo", idle).clicked() {
                                    if let Some(p) = self.project() {
                                        self.live = None;
                                        self.spawn("live", ctx, move |tx| {
                                            let _ = tx.send(Msg::Live(LiveSession::start(&p)));
                                        });
                                    }
                                }
                                if ui_kit::action_button(ui, ui_kit::ActionRole::Info, "Lint", idle).clicked() {
                                    if let Some(p) = self.project() {
                                        self.spawn("lint", ctx, move |tx| {
                                            let _ = tx.send(Msg::Lint(hdl::lint(&p)));
                                        });
                                    }
                                }
                                if ui_kit::action_button(ui, ui_kit::ActionRole::Info, "Mô phỏng", idle).on_hover_text("make sim: mô phỏng ngẫu nhiên bằng Verilator").clicked() {
                                    if let Some(p) = self.project() {
                                        self.spawn("sim", ctx, move |tx| {
                                            let _ = tx.send(Msg::Sim(hdl::sim(&p)));
                                        });
                                    }
                                }
                            });
                        } else {
                            ui.add(egui::TextEdit::singleline(&mut self.q_path).hint_text(r"Thư mục project Quartus, ví dụ D:\Quartus\lab4").desired_width(f32::INFINITY));
                            if ui_kit::action_button(ui, ui_kit::ActionRole::Ghost, "Chọn thư mục…", true).clicked() {
                                let out = std::process::Command::new("powershell")
                                    .args(["-NoProfile", "-Command", "Add-Type -AssemblyName System.Windows.Forms; $d = New-Object System.Windows.Forms.FolderBrowserDialog; if ($d.ShowDialog() -eq 'OK') { $d.SelectedPath }"])
                                    .output();
                                if let Ok(o) = out {
                                    let t = String::from_utf8_lossy(&o.stdout).trim().to_string();
                                    if !t.is_empty() {
                                        self.q_path = t;
                                    }
                                }
                            }
                            let ready = self.busy.is_none() && !self.q_path.trim().is_empty();
                            if !self.practice {
                                if ui_kit::action_button(ui, ui_kit::ActionRole::Primary, "Mở bo ảo", ready).clicked() {
                                    self.load_quartus(ctx, false);
                                }
                                ui.checkbox(&mut self.q_watch, "Tự nạp lại khi lưu / Compile")
                                    .on_hover_text("Mỗi lần bạn lưu file .v/.sv hoặc Compile xong (.sof mới) trong Quartus, bo ảo tự nạp lại mạch, giữ nguyên trạng thái công tắc.");
                            } else {
                                ui_kit::muted(ui, "Đang ở chế độ luyện thao tác: nạp bằng Programmer ảo bên dưới.");
                            }
                        }
                        if let Some(b) = &self.busy {
                            ui.horizontal(|ui| {
                                ui.spinner();
                                ui_kit::muted(ui, &format!("đang chạy {b}…"));
                            });
                        }
                    });
                    ui.add_space(10.0);
                    ui_kit::card(ui, Some("Luyện thao tác như bo thật"), |ui| {
                        ui.checkbox(&mut self.practice, "Bật chế độ luyện thao tác")
                            .on_hover_text("Bo tối đen tới khi bạn bật nguồn kit, cắm USB-Blaster, rồi nạp bằng Programmer ảo (giống Quartus → Tools → Programmer).");
                        if self.practice {
                            if ui.checkbox(&mut self.kit_power, "1. Bật nguồn kit").changed() && !self.kit_power {
                                self.programmed = false;
                            }
                            ui.checkbox(&mut self.kit_cable, "2. Cắm cáp USB-Blaster");
                            if ui_kit::action_button(ui, ui_kit::ActionRole::Info, "3. Mở Programmer", true).clicked() {
                                if self.busy.is_none() && self.src_mode == 1 && !self.q_path.trim().is_empty() {
                                    match quartus::read_project(&PathBuf::from(self.q_path.trim()))
                                        .and_then(|project| project.board(self.board_kind))
                                    {
                                        Ok(kind) => self.set_board(kind),
                                        Err(error) => self.log = format!("Dự án Quartus: {error}"),
                                    }
                                }
                                self.prog_open = true;
                            }
                            ui.horizontal(|ui| {
                                ui_kit::chip(ui, if self.kit_power { "Nguồn bật" } else { "Nguồn tắt" }, if self.kit_power { ui_kit::Kind::Ok } else { ui_kit::Kind::Neutral });
                                ui_kit::chip(ui, if self.kit_cable { "Cáp đã cắm" } else { "Chưa cắm cáp" }, if self.kit_cable { ui_kit::Kind::Ok } else { ui_kit::Kind::Neutral });
                                ui_kit::chip(ui, if self.programmed { "Đã lập trình" } else { "Chưa lập trình" }, if self.programmed { ui_kit::Kind::Ok } else { ui_kit::Kind::Warn });
                            });
                        } else {
                            ui_kit::muted(ui, "Tắt: bo chạy ngay khi nạp mạch.");
                        }
                    });
                    ui.add_space(10.0);
                    ui_kit::card(ui, Some("Tra cứu"), |ui| {
                        if ui_kit::action_button(ui, ui_kit::ActionRole::Ghost, "Cẩm nang Verilog", true).clicked() {
                            self.vref.open = !self.vref.open;
                        }
                    });
                    ui.add_space(10.0);
                    ui_kit::card(ui, Some("Kết quả"), |ui| {
                        if !self.diags.is_empty() {
                            for d in &self.diags {
                                let col = if d.severity == "Error" { ui_kit::BAD } else { ui_kit::WARN };
                                ui.colored_label(col, format!("{}:{}  {} {}", d.file, d.line, d.severity, d.msg));
                            }
                            ui.separator();
                        }
                        egui::ScrollArea::vertical().id_salt("de2_log_scroll").max_height(220.0).show(ui, |ui| {
                            ui_kit::code_box(ui, |ui| ui.add(egui::TextEdit::multiline(&mut self.log.as_str()).font(egui::TextStyle::Monospace).desired_width(f32::INFINITY).min_size(egui::vec2(0.0, 120.0)).frame(false)));
                        });
                    });
                });
            });

        egui::CentralPanel::default().frame(egui::Frame::new().fill(ui_kit::background_fill(ctx)).inner_margin(egui::Margin::same(14))).show(ctx, |ui| {
            egui::ScrollArea::vertical().show(ui, |ui| {
                self.board_picker(ui);
                self.de2_body(ui, false);
            });
        });
    }
}

impl App {
    /// Khởi động phiên DE2 ảo cho dự án hiện tại, giữ trạng thái công tắc.
    fn open_live(&mut self, ctx: &egui::Context, p: PathBuf, _factor: u64) {
        if self.busy.is_some() { return; }
        self.keep_board = true;
        self.log = "Đang nạp bo ảo…".into();
        let proj = p;
        self.spawn("live", ctx, move |tx| {
            let _ = tx.send(Msg::Live(LiveSession::start(&proj)));
        });
    }

    fn set_board(&mut self, kind: BoardKind) {
        if self.board_kind == kind { return; }
        self.board_kind = kind;
        self.live = None;
        self.live_exercise = None;
        self.outs.clear();
        self.pin_warn.clear();
        self.board = Board::default();
        self.keys_down = 0;
        self.live_wave = Wave::default();
        self.programmed = false;
        self.run_clock = false;
        self.log.clear();
        let saves = wsl::repo_root().join("saves");
        let value = if kind == BoardKind::De10 { "de10" } else { "de2" };
        self.board_save_error = std::fs::create_dir_all(&saves)
            .and_then(|()| std::fs::write(saves.join("fpga_board.txt"), value))
            .err().map(|e| format!("Lưu lựa chọn bo thất bại: {e}"));
    }

    fn board_picker(&mut self, ui: &mut egui::Ui) {
        let mut selected = self.board_kind;
        ui.add_enabled_ui(self.live_busy_free(), |ui| {
            ui.horizontal(|ui| {
                ui.label(RichText::new("Bo FPGA:").size(12.5).color(ui_kit::MUTED).strong());
                for (kind, label, is_main) in [
                    (BoardKind::De10, "DE10-Standard (HCMUT)", true),
                    (BoardKind::De2, "Altera DE2", false),
                ] {
                    let on = selected == kind;
                    let text = if is_main && on {
                        format!("● {label}")
                    } else {
                        label.to_string()
                    };
                    let btn = egui::Button::new(RichText::new(text).size(12.5).color(if on { ui_kit::ACCENT } else { ui_kit::TEXT }))
                        .fill(if on { ui_kit::ACCENT_SOFT } else { ui_kit::SURFACE2 })
                        .stroke(if on { Stroke::new(1.0_f32, ui_kit::ACCENT) } else { Stroke::new(1.0_f32, ui_kit::BORDER) })
                        .corner_radius(6);
                    if ui.add(btn)
                        .on_hover_text(format!("{} · {}\n{}", kind.family(), kind.device(), kind.hardware()))
                        .clicked()
                    {
                        selected = kind;
                    }
                }
            });
        });
        self.set_board(selected);
        if let Some(error) = &self.board_save_error {
            ui.colored_label(Color32::LIGHT_RED, error);
        }
        ui.add_space(6.0);
    }

    /// Thân khung DE2 ảo (bo, xung clock); dùng ở tab DE2 tự do.
    fn de2_body(&mut self, ui: &mut egui::Ui, embedded: bool) {
        let active = self.live.is_some() && !embedded;
        let ports = self.live.as_ref().filter(|_| active).map(|s| s.ports.clone()).unwrap_or_default();
        for w in self.pin_warn.iter().filter(|_| active) {
            ui.colored_label(Color32::YELLOW, w);
        }
        let mut changed = false;
        let powered = embedded || !self.practice || (self.kit_power && self.programmed);
        let kit_power = (!embedded && self.practice).then_some(self.kit_power);
        let empty = HashMap::new();
        let outs = if active { &self.outs } else { &empty };
        let (inp, power_clicked) =
            de2_view::show_with_power(ui, self.board_kind, &self.board, &ports, outs, None, kit_power, powered);
        if self.board_kind == BoardKind::De10 {
            ui.small("Gạt SW để đổi mức. Giữ KEY để đọc 0, nhả để đọc 1.");
        }
        if power_clicked {
            self.kit_power = !self.kit_power;
            if !self.kit_power {
                self.programmed = false;
            }
        }
        if !powered {
            ui.colored_label(Color32::LIGHT_YELLOW, "Bo chưa hoạt động: bật nguồn kit, cắm USB-Blaster rồi nạp bằng Programmer.");
        }
        for i in inp.toggled {
            self.board.toggle_sw(i);
            changed = true;
        }
        if inp.keys != self.keys_down {
            for i in 0..de2::N_KEY {
                self.board.set_key_pressed(i, inp.keys >> i & 1 == 1);
            }
            self.keys_down = inp.keys;
            changed = true;
        }
        if changed && active { self.apply(); }
        ui.add_space(6.0);
        if !active {
            ui.small("Chọn dự án Quartus ở cột phải để nạp mạch.");
            return;
        }
        // --- xung clock
        if ports.iter().any(|p| p.name.to_uppercase().contains("CLOCK")) {
            ui.add_space(8.0);
            ui_kit::card(ui, Some("Xung CLOCK · 50 MHz"), |ui| {
                ui.horizontal_wrapped(|ui| {
                    let mut n = None;
                    for (t, v) in [("+1 xung", 1u64), ("+10 xung", 10), ("+1 triệu", 1_000_000), ("+50 triệu (1 s)", 50_000_000)] {
                        if ui_kit::table_button(ui, ui_kit::ActionRole::Ghost, t, true).clicked() {
                            n = Some(v);
                        }
                    }
                    ui.add(egui::TextEdit::singleline(&mut self.tick_n).desired_width(90.0));
                    if ui_kit::table_button(ui, ui_kit::ActionRole::Info, "+N xung", true).clicked() {
                        n = self.tick_n.trim().replace('_', "").parse::<u64>().ok();
                    }
                    if let Some(n) = n {
                        self.tick(n);
                    }
                });
                if ui.checkbox(&mut self.run_clock, "Chạy liên tục (50 MHz)").changed() {
                    self.last_run = std::time::Instant::now();
                    self.clock_nanos = 0;
                }
                if self.run_clock {
                    let dt = self.last_run.elapsed();
                    let n = clock_elapsed(dt, &mut self.clock_nanos);
                    self.tick(n);
                    ui.ctx().request_repaint();
                }
            });
        }
        self.last_run = std::time::Instant::now();

    }
}

fn main() -> eframe::Result<()> {
    // icon cửa sổ: assets/orion_icon_64.rgba
    let icon = egui::IconData { rgba: include_bytes!("../../../assets/orion_icon_64.rgba").to_vec(), width: 64, height: 64 };
    // Kích thước vùng nội dung theo điểm egui, dùng khi chụp ảnh kiểm thử.
    let size = std::env::var("ORION_SIZE").ok().and_then(|value| {
        let (w, h) = value.split_once('x')?;
        let (w, h) = (w.parse::<f32>().ok()?, h.parse::<f32>().ok()?);
        (w.is_finite() && h.is_finite() && w > 0.0 && h > 0.0).then_some([w, h])
    });
    let viewport = egui::ViewportBuilder::default()
        .with_inner_size(size.unwrap_or([1250.0, 800.0]))
        .with_maximized(size.is_none())
        .with_icon(icon);
    // egui tự khử răng cưa bằng feathering 2D nên không cần MSAA/depth/stencil buffer (tiết kiệm đáng kể RAM/VRAM driver GPU).
    let opts = eframe::NativeOptions {
        viewport,
        multisampling: 0,
        depth_buffer: 0,
        stencil_buffer: 0,
        ..Default::default()
    };
    eframe::run_native("Orion — Phòng thí nghiệm Kỹ thuật số", opts, Box::new(|cc| Ok(Box::new(App::new(cc)))))
}


/// Giao diện tối gọn: bo góc, màu nhấn xanh ngọc, khoảng cách thoáng. Chỉ chỉnh style (không ảnh hưởng tốc độ).
/// Hệ thiết kế chung của hai phòng thí nghiệm: nền xám than ba lớp, đồng thau cho thứ bấm được,
/// màu tín hiệu cố định (CH1 vàng, CH2 lam, GND xanh lá). Không đổ bóng, ranh giới bằng viền và độ sáng.
pub fn apply_theme(ctx: &egui::Context) {
    ui_kit::theme(ctx);
}
