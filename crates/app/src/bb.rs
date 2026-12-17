//! Tab Breadboard + Sandbox: cắm mạch, đi dây, cấp nguồn, đọc LED, dao động ký, tích hợp kit DE2/DE10.
use eframe::egui::{self, Align2, Color32, FontId, Pos2, Rect, Sense, Stroke, StrokeKind, Vec2};
use serde::{Deserialize, Serialize};
use std::collections::HashMap;
use std::path::{Path, PathBuf};
use orion_core::breadboard::*;
use orion_core::circuit::{LcdColor, LcdSize, LedColor, Part, Solution, WarnKind};
use orion_core::cosim::CoSim;
use orion_core::de2::BoardKind;
use orion_core::hdl_lab;
use orion_core::ic::IcLib;
use orion_core::lab::{self, Exhaustive, LabDef, StepResult};
use orion_core::logic::Logic;
use orion_core::sim::Sim;
use orion_core::wsl;

#[path = "bb_geo.rs"]
mod bb_geo;

/// Khoảng cách từ điểm tới đường gấp khúc.
fn dist_to_polyline(pts: &[Pos2], p: Pos2) -> f32 {
    pts.windows(2)
        .map(|w| {
            let (a, b) = (w[0], w[1]);
            let ab = b - a;
            let len2 = ab.length_sq();
            let t = if len2 > 0.0 {
                ((p - a).dot(ab) / len2).clamp(0.0, 1.0)
            } else {
                0.0
            };
            (a + ab * t).distance(p)
        })
        .fold(f32::MAX, f32::min)
}

#[derive(Clone, Copy, PartialEq, Eq, Debug)]
enum Tool {
    Select,
    Wire,
    Resistor,
    CapNonPol,
    CapPol,
    Led,
    Diode,
    Zener,
    Ic,
    Dip,
    Supply,
    Generator,
    Probe,
    Button,
    Pot,
    SevenSeg,
    Lcd,
    LcdI2c,
    Lcd2004,
    Lcd2004I2c,
    BjtNpn,
    BjtPnp,
    Delete,
}

/// Phép biến đổi lỗ breadboard chuẩn -> vị trí màn hình của linh kiện đặt tự do (có xoay).
/// Nhờ đó linh kiện ngoài mạch được vẽ bằng đúng mã vẽ của linh kiện trên breadboard.
struct FreeXf<'a> {
    geo: &'a bb_geo::Geo,
    center: Pos2,
    rot: u8,
    cx: f32,
    cy: f32,
    sx: f32,
    sy: f32,
}

impl<'a> FreeXf<'a> {
    fn new(geo: &'a bb_geo::Geo, center: Pos2, rot: u8, pins: &[Hole], sx: f32, sy: f32) -> Self {
        let n = pins.len().max(1) as f32;
        let (mut cx, mut cy) = (0.0, 0.0);
        for h in pins {
            let (x, y) = geo.pos(*h);
            cx += x;
            cy += y;
        }
        FreeXf { geo, center, rot, cx: cx / n, cy: cy / n, sx, sy }
    }

    fn map(&self, h: Hole) -> Pos2 {
        let (x, y) = self.geo.pos(h);
        let d = Vec2::new((x - self.cx) * self.sx, (y - self.cy) * self.sy);
        self.center + Bb::rot_vec(d, self.rot)
    }
}

struct ExtraFpga {
    kind: BoardKind,
    offset: Vec2,
    code: String,
    qsf: String,
    inputs: orion_core::de2::Board,
    outs: HashMap<String, u64>,
    sv_sim: Option<orion_core::sv_sim::SvSim>,
    err: String,
}

struct ExtraUno {
    kind: crate::uno_view::ArduinoKind,
    offset: Vec2,
    code: String,
    sim: Option<orion_core::uno_sim::UnoSim>,
    err: String,
}

#[derive(Clone, Copy)]
struct DragPart {
    idx: usize,
    press_pos: Pos2,
    anchor: Hole,
}

#[derive(Clone)]
struct ScopeBench {
    offset: Vec2,
    sec_per_div: f32,
    v_div_1: f32,
    v_div_2: f32,
    pos_1: f32,
    pos_2: f32,
    pos_x: f32,
    trig_level: f32,
    trig_src: u8,
    trig_rising: bool,
    ch1_on: bool,
    ch2_on: bool,
    run_stop: bool,
}

impl ScopeBench {
    fn new(offset: Vec2) -> Self {
        Self {
            offset,
            sec_per_div: 0.001,
            v_div_1: 2.0,
            v_div_2: 2.0,
            pos_1: 0.0,
            pos_2: -1.5,
            pos_x: 0.0,
            trig_level: 2.5,
            trig_src: 0,
            trig_rising: true,
            ch1_on: true,
            ch2_on: true,
            run_stop: true,
        }
    }
}

#[derive(Clone)]
struct SupplyBench {
    offset: Vec2,
    volts: f64,
    on: bool,
}

impl SupplyBench {
    fn new(offset: Vec2) -> Self {
        Self { offset, volts: 5.0, on: true }
    }
}

#[derive(Clone)]
struct GenBench {
    offset: Vec2,
    freq: f64,
    vpp: f64,
    offset_v: f64,
    on: bool,
    wave: u8,
}

impl GenBench {
    fn new(offset: Vec2) -> Self {
        Self { offset, freq: 1000.0, vpp: 5.0, offset_v: 2.5, on: true, wave: 0 }
    }
}

const SUPPLY_BENCH_SIZE: Vec2 = Vec2::new(260.0, 195.0);
const GEN_BENCH_SIZE: Vec2 = Vec2::new(340.0, 210.0);
const VOM_SHUNT_OHMS: f64 = 0.01;
const VOM_INPUT_OHMS: f64 = 10_000_000.0;

fn supply_pin_pos(pin: u8) -> Option<Pos2> {
    match pin {
        0 => Some(Pos2::new(95.0, 174.0)),
        1 => Some(Pos2::new(165.0, 174.0)),
        _ => None,
    }
}

fn gen_pin_pos(pin: u8) -> Option<Pos2> {
    match pin {
        0 => Some(Pos2::new(135.0, 189.0)),
        1 => Some(Pos2::new(205.0, 189.0)),
        _ => None,
    }
}

const SCOPE_SIZE: Vec2 = Vec2::new(475.0, 250.0);
const SCOPE_V_DIVS: [f32; 7] = [0.1, 0.2, 0.5, 1.0, 2.0, 5.0, 10.0];
const SCOPE_SEC_DIVS: [f32; 13] = [0.0001, 0.0002, 0.0005, 0.001, 0.002, 0.005, 0.01, 0.02, 0.05, 0.1, 0.2, 0.5, 1.0];

fn scope_pin_pos(pin: u8) -> Option<Pos2> {
    match pin {
        0 => Some(Pos2::new(152.0, 228.0)), // CH1
        1 => Some(Pos2::new(202.0, 228.0)), // CH2
        2 => Some(Pos2::new(252.0, 228.0)), // TRIG
        3 => Some(Pos2::new(302.0, 228.0)), // GND
        _ => None,
    }
}

#[derive(Clone)]
struct CircuitClipboard {
    boards: Vec<(u8, Vec2)>,
    fpgas: Vec<(usize, BoardKind, Vec2, String, String)>,
    unos: Vec<(usize, crate::uno_view::ArduinoKind, Vec2, String)>,
    l298ns: Vec<(usize, Vec2)>,
    motors: Vec<(usize, Vec2, f32)>,
    servos: Vec<(usize, Vec2, f32)>,
    hcsr04s: Vec<(usize, Vec2, f32)>,
    scopes: Vec<(usize, ScopeBench)>,
    supplies: Vec<(usize, SupplyBench)>,
    gens: Vec<(usize, GenBench)>,
    parts: Vec<Placed>,
    free_parts: Vec<orion_core::breadboard::FreePart>,
    board_size: Vec2,
    kit_size: Vec2,
    paste_count: usize,
}

#[derive(Serialize, Deserialize)]
#[serde(default)]
struct SavedFpga {
    kind: String,
    offset: [f32; 2],
    code: String,
    qsf: String,
}

impl Default for SavedFpga {
    fn default() -> Self {
        Self {
            kind: "De10".into(),
            offset: [0.0, 0.0],
            code: String::new(),
            qsf: String::new(),
        }
    }
}

#[derive(Serialize, Deserialize)]
#[serde(default)]
struct SavedUno {
    kind: String,
    offset: [f32; 2],
    code: String,
}

impl Default for SavedUno {
    fn default() -> Self {
        Self {
            kind: "Uno".into(),
            offset: [0.0, 0.0],
            code: String::new(),
        }
    }
}

#[derive(Serialize, Deserialize)]
#[serde(default)]
struct SavedScope {
    offset: [f32; 2],
    sec_per_div: f32,
    v_div_1: f32,
    v_div_2: f32,
    pos_1: f32,
    pos_2: f32,
    pos_x: f32,
    trig_level: f32,
    trig_src: u8,
    trig_rising: bool,
    ch1_on: bool,
    ch2_on: bool,
    run_stop: bool,
}

impl Default for SavedScope {
    fn default() -> Self {
        let s = ScopeBench::new(Vec2::ZERO);
        Self {
            offset: [0.0, 0.0],
            sec_per_div: s.sec_per_div,
            v_div_1: s.v_div_1,
            v_div_2: s.v_div_2,
            pos_1: s.pos_1,
            pos_2: s.pos_2,
            pos_x: s.pos_x,
            trig_level: s.trig_level,
            trig_src: s.trig_src,
            trig_rising: s.trig_rising,
            ch1_on: s.ch1_on,
            ch2_on: s.ch2_on,
            run_stop: s.run_stop,
        }
    }
}

#[derive(Serialize, Deserialize)]
#[serde(default)]
struct SavedSupply {
    offset: [f32; 2],
    volts: f64,
    on: bool,
}

impl Default for SavedSupply {
    fn default() -> Self {
        Self { offset: [0.0, 0.0], volts: 5.0, on: true }
    }
}

#[derive(Serialize, Deserialize)]
#[serde(default)]
struct SavedGen {
    offset: [f32; 2],
    freq: f64,
    vpp: f64,
    offset_v: f64,
    on: bool,
    wave: u8,
}

impl Default for SavedGen {
    fn default() -> Self {
        Self { offset: [0.0, 0.0], freq: 1000.0, vpp: 5.0, offset_v: 2.5, on: true, wave: 0 }
    }
}

#[derive(Serialize, Deserialize)]
#[serde(default)]
struct SavedProject {
    version: u32,
    board: Board,
    main_board_offset: [f32; 2],
    extra_boards: Vec<[f32; 2]>,
    hidden_boards: Vec<bool>,
    fpga_board: String,
    de2_offset: [f32; 2],
    fpga_code: String,
    fpga_qsf: String,
    extra_fpga: Vec<SavedFpga>,
    active_fpga: usize,
    uno_kind: String,
    uno_offset: [f32; 2],
    uno_code: String,
    uno_baud: u32,
    extra_unos: Vec<SavedUno>,
    active_uno: usize,
    l298n_boards: Vec<[f32; 2]>,
    motors: Vec<([f32; 2], f32)>,
    #[serde(default)]
    servos: Vec<([f32; 2], f32)>,
    #[serde(default)]
    hcsr04s: Vec<([f32; 2], f32)>,
    #[serde(default)]
    voms: Vec<([f32; 2], bool, u8)>,
    scopes: Vec<SavedScope>,
    supplies_bench: Vec<SavedSupply>,
    gens_bench: Vec<SavedGen>,
    supply_offs: HashMap<usize, [f32; 2]>,
    gen_offs: HashMap<usize, [f32; 2]>,
    gen_freq: f64,
    gen_vpp: f64,
    gen_off: f64,
    gen_wave: u8,
    scope_ms: f64,
    probe_ch: u8,
    zoom: f32,
    board_offset: [f32; 2],
}

impl Default for SavedProject {
    fn default() -> Self {
        Self {
            version: 1,
            board: Board::default(),
            main_board_offset: [0.0, 0.0],
            extra_boards: vec![],
            hidden_boards: vec![true],
            fpga_board: "De10".into(),
            de2_offset: [18.0, 210.0],
            fpga_code: String::new(),
            fpga_qsf: String::new(),
            extra_fpga: vec![],
            active_fpga: 0,
            uno_kind: "Uno".into(),
            uno_offset: [-18.0, 260.0],
            uno_code: String::new(),
            uno_baud: 9600,
            extra_unos: vec![],
            active_uno: 0,
            l298n_boards: vec![],
            motors: vec![],
            servos: vec![],
            hcsr04s: vec![],
            voms: vec![],
            scopes: vec![],
            supplies_bench: vec![],
            gens_bench: vec![],
            supply_offs: HashMap::new(),
            gen_offs: HashMap::new(),
            gen_freq: 1000.0,
            gen_vpp: 5.0,
            gen_off: 2.5,
            gen_wave: 0,
            scope_ms: 10.0,
            probe_ch: 1,
            zoom: 1.0,
            board_offset: [0.0, 0.0],
        }
    }
}

fn fpga_kind_to_str(k: BoardKind) -> &'static str {
    match k {
        BoardKind::De2 => "De2",
        BoardKind::De10 => "De10",
    }
}

fn str_to_fpga_kind(s: &str) -> BoardKind {
    match s {
        "De2" => BoardKind::De2,
        _ => BoardKind::De10,
    }
}

fn uno_kind_to_str(k: crate::uno_view::ArduinoKind) -> &'static str {
    match k {
        crate::uno_view::ArduinoKind::Uno => "Uno",
        crate::uno_view::ArduinoKind::Nano => "Nano",
        crate::uno_view::ArduinoKind::Mega => "Mega",
    }
}

fn str_to_uno_kind(s: &str) -> crate::uno_view::ArduinoKind {
    match s {
        "Nano" => crate::uno_view::ArduinoKind::Nano,
        "Mega" => crate::uno_view::ArduinoKind::Mega,
        _ => crate::uno_view::ArduinoKind::Uno,
    }
}

fn ps_quote(s: &str) -> String {
    format!("'{}'", s.replace('\'', "''"))
}

fn run_ps_dialog(script: &str) -> Option<PathBuf> {
    let mut cmd = std::process::Command::new("powershell");
    cmd.args(["-NoProfile", "-Sta", "-Command", script]);
    #[cfg(windows)]
    {
        use std::os::windows::process::CommandExt;
        cmd.creation_flags(0x0800_0000);
    }
    let out = cmd.output().ok()?;
    let path_str = String::from_utf8_lossy(&out.stdout).trim().to_string();
    if path_str.is_empty() { None } else { Some(PathBuf::from(path_str)) }
}

fn pick_save_project_path(current: Option<&Path>) -> Option<PathBuf> {
    let mut script = String::from(
        "[Console]::OutputEncoding = [System.Text.Encoding]::UTF8; \
         Add-Type -AssemblyName System.Windows.Forms; \
         $d = New-Object System.Windows.Forms.SaveFileDialog; \
         $d.Filter = 'Orion Project (*.orion)|*.orion|JSON (*.json)|*.json'; \
         $d.DefaultExt = 'orion'; \
         $d.AddExtension = $true; \
         $d.OverwritePrompt = $true; \
         $d.Title = 'Lưu dự án Orion'; "
    );
    if let Some(p) = current {
        if let Some(dir) = p.parent().filter(|d| d.exists()) {
            script.push_str(&format!("$d.InitialDirectory = {}; ", ps_quote(&dir.to_string_lossy())));
        }
        if let Some(name) = p.file_name() {
            script.push_str(&format!("$d.FileName = {}; ", ps_quote(&name.to_string_lossy())));
        }
    } else {
        script.push_str("$d.FileName = 'du_an_moi.orion'; ");
    }
    script.push_str(
        "$f = New-Object System.Windows.Forms.Form -Property @{ TopMost = $true }; \
         if ($d.ShowDialog($f) -eq [System.Windows.Forms.DialogResult]::OK) { [Console]::Out.Write($d.FileName) }; \
         $f.Dispose()"
    );
    run_ps_dialog(&script)
}

fn pick_open_project_path(current: Option<&Path>) -> Option<PathBuf> {
    let mut script = String::from(
        "[Console]::OutputEncoding = [System.Text.Encoding]::UTF8; \
         Add-Type -AssemblyName System.Windows.Forms; \
         $d = New-Object System.Windows.Forms.OpenFileDialog; \
         $d.Filter = 'Orion Project (*.orion;*.json)|*.orion;*.json|Tất cả file (*.*)|*.*'; \
         $d.Title = 'Mở dự án Orion'; "
    );
    if let Some(p) = current {
        if let Some(dir) = p.parent().filter(|d| d.exists()) {
            script.push_str(&format!("$d.InitialDirectory = {}; ", ps_quote(&dir.to_string_lossy())));
        }
    }
    script.push_str(
        "$f = New-Object System.Windows.Forms.Form -Property @{ TopMost = $true }; \
         if ($d.ShowDialog($f) -eq [System.Windows.Forms.DialogResult]::OK) { [Console]::Out.Write($d.FileName) }; \
         $f.Dispose()"
    );
    run_ps_dialog(&script)
}

pub struct Bb {
    geo: Option<bb_geo::Geo>,
    zoom: f32,
    hide_side: bool,
    sandbox: bool,
    drawer_open: bool,
    drawer_search: String,
    drawer_cat: usize,
    board_offset: Vec2,
    main_board_offset: Vec2,
    extra_boards: Vec<Vec2>,
    drag_bb: Option<usize>,
    drag_part: Option<DragPart>,
    hidden_boards: Vec<bool>,
    supply_offs: HashMap<usize, Vec2>,
    gen_offs: HashMap<usize, Vec2>,
    gen_wave: u8,
    sel_board: Option<usize>,
    sel_kit: Option<usize>,
    l298n_boards: Vec<Vec2>,
    motors: Vec<(Vec2, f32)>,
    servos: Vec<(Vec2, f32)>,
    hcsr04s: Vec<(Vec2, f32)>,
    voms: Vec<(Vec2, bool, u8)>,
    drag_l298n: Option<usize>,
    drag_motor: Option<usize>,
    drag_servo: Option<usize>,
    drag_hcsr04: Option<usize>,
    drag_vom: Option<usize>,
    sel_l298n: Option<usize>,
    sel_motor: Option<usize>,
    sel_servo: Option<usize>,
    sel_hcsr04: Option<usize>,
    sel_vom: Option<usize>,
    palette_drag_l298n: bool,
    palette_drag_motor: bool,
    palette_drag_servo: bool,
    palette_drag_hcsr04: bool,
    palette_drag_vom: bool,
    scopes: Vec<ScopeBench>,
    drag_scope: Option<usize>,
    sel_scope: Option<usize>,
    palette_drag_scope: bool,
    supplies_bench: Vec<SupplyBench>,
    drag_supply_bench: Option<usize>,
    sel_supply_bench: Option<usize>,
    palette_drag_supply: bool,
    supply_part_map: HashMap<u8, usize>,
    vom_input_parts: Vec<usize>,
    gens_bench: Vec<GenBench>,
    drag_gen_bench: Option<usize>,
    sel_gen_bench: Option<usize>,
    palette_drag_gen: bool,
    uno_kind: crate::uno_view::ArduinoKind,
    uno_offset: Vec2,
    uno_drag: Option<usize>,
    sel_uno: Option<usize>,
    palette_drag_uno: Option<crate::uno_view::ArduinoKind>,
    uno_code_open: bool,
    uno_serial_open: bool,
    uno_baud: u32,
    uno_code: String,
    uno_sim: Option<orion_core::uno_sim::UnoSim>,
    uno_err: String,
    arduino_libs: Vec<orion_core::uno_sim::ArduinoLib>,
    last_tick_uno: f64,
    extra_unos: Vec<ExtraUno>,
    active_uno: usize,
    de2_offset: Vec2,
    de2_drag: Option<usize>,
    code_open: bool,
    code_tab: usize,
    last_tick_fpga: f64,
    sv_sim: Option<orion_core::sv_sim::SvSim>,
    fpga_code: String,
    fpga_qsf: String,
    pin_sig_input: String,
    pin_loc_input: String,
    extra_fpga: Vec<ExtraFpga>,
    active_fpga: usize,
    exam_hdl: Option<hdl_lab::HdlEx>,
    exam_on: bool,
    drag: Option<Hole>,
    palette_drag: Option<Tool>,
    palette_drag_fpga: Option<BoardKind>,
    palette_drag_bb: bool,
    undo: Vec<Board>,
    selected: Option<usize>,
    sel_free: Option<u16>,
    multi_selected: Vec<usize>,
    multi_selected_free: Vec<u16>,
    multi_selected_boards: Vec<usize>,
    multi_selected_fpgas: Vec<usize>,
    multi_selected_unos: Vec<usize>,
    multi_selected_l298n: Vec<usize>,
    multi_selected_motors: Vec<usize>,
    multi_selected_servos: Vec<usize>,
    multi_selected_hcsr04s: Vec<usize>,
    multi_selected_voms: Vec<usize>,
    multi_selected_scopes: Vec<usize>,
    multi_selected_supplies: Vec<usize>,
    multi_selected_gens: Vec<usize>,
    box_select: Option<(Pos2, Pos2)>,
    clipboard: Option<CircuitClipboard>,
    paste_preview: bool,
    drag_free: Option<(u16, Vec2)>,
    place_rot: u8,
    res_edit_idx: Option<usize>,
    res_edit_val: String,
    res_edit_unit: usize,
    cosim: Option<CoSim>,
    lab5_outs: HashMap<String, u64>,
    fpga_board: BoardKind,
    lab5_inputs: orion_core::de2::Board,
    co_rx: Option<std::sync::mpsc::Receiver<Result<CoSim, String>>>,
    co_run: bool,
    co_accel: u64,
    co_err: String,
    last_frame: f64,
    tex: Option<egui::TextureHandle>,
    holes: Vec<Hole>,
    sim: Option<Sim>,
    lab_sel: usize,
    /// nhúng trong tab Lab n của app: ẩn ô chọn Lab nội bộ
    pub embedded: bool,
    sim_running: bool,
    sim_started_at: Option<std::time::Instant>,
    sim_elapsed: f64,
    last_sim_elapsed: f64,
    run: bool,
    last_tick: f64,
    scope_ms: f64,
    gen_freq: f64,
    gen_vpp: f64,
    gen_off: f64,
    probe_ch: u8,
    lib: IcLib,
    lab: Option<LabDef>,
    err: String,
    ex: usize,
    var: usize,
    board: Board,
    tool: Tool,
    pending: Option<Hole>,
    pending_bends: Vec<[f32; 2]>,
    ic_kind: String,
    flip: bool,
    ohms: f64,
    cap_nonpol_f: f64,
    cap_pol_f: f64,
    led_color: LedColor,
    lcd_color: LcdColor,
    diode_vf: f64,
    zener_vz: f64,
    wire_color: WireColor,
    dip_pos: u8,
    status: String,
    built: Option<Built>,
    sol: Solution,
    checks: Vec<StepResult>,
    exh: Option<Result<Exhaustive, String>>,
    dirty_sol: bool,
    dirty_checks: bool,
    guide_next: Option<Placed>,
    warn_expanded: bool,
    current_project_path: Option<PathBuf>,
}

impl Bb {
    pub fn new() -> Bb {
        let (lib, mut err) = match IcLib::load_default() {
            Ok(l) => (l, String::new()),
            Err(e) => (IcLib::default(), e),
        };
        let lab = None;
        let geo = bb_geo::Geo::load();
        if let Err(e) = &geo {
            err = e.clone();
        }
        let geo = geo.ok();
        let holes = geo.as_ref().map(|g| g.all_holes()).unwrap_or_default();
        let de2_y = geo.as_ref().map(|g| g.height + 24.0).unwrap_or(210.0);
        let mut b = Bb {
            warn_expanded: false,
            geo,
            zoom: 1.0,
            hide_side: false,
            sandbox: false,
            drawer_open: true,
            drawer_search: String::new(),
            drawer_cat: 0,
            board_offset: Vec2::ZERO,
            main_board_offset: Vec2::ZERO,
            extra_boards: vec![],
            drag_bb: None,
            drag_part: None,
            hidden_boards: vec![false],
            supply_offs: HashMap::new(),
            gen_offs: HashMap::new(),
            gen_wave: 0,
            sel_board: None,
            sel_kit: None,
            l298n_boards: vec![],
            motors: vec![],
            servos: vec![],
            hcsr04s: vec![],
            voms: vec![],
            drag_l298n: None,
            drag_motor: None,
            drag_servo: None,
            drag_hcsr04: None,
            drag_vom: None,
            sel_l298n: None,
            sel_motor: None,
            sel_servo: None,
            sel_hcsr04: None,
            sel_vom: None,
            palette_drag_l298n: false,
            palette_drag_motor: false,
            palette_drag_servo: false,
            palette_drag_hcsr04: false,
            palette_drag_vom: false,
            scopes: vec![],
            drag_scope: None,
            sel_scope: None,
            palette_drag_scope: false,
            supplies_bench: vec![],
            drag_supply_bench: None,
            sel_supply_bench: None,
            palette_drag_supply: false,
            supply_part_map: HashMap::new(),
            vom_input_parts: vec![],
            gens_bench: vec![],
            drag_gen_bench: None,
            sel_gen_bench: None,
            palette_drag_gen: false,
            uno_kind: crate::uno_view::ArduinoKind::Uno,
            uno_offset: Vec2::new(-18.0, 260.0),
            uno_drag: None,
            sel_uno: None,
            palette_drag_uno: None,
            uno_code_open: false,
            uno_serial_open: false,
            uno_baud: 9600,
            uno_code: "void setup() {\n  pinMode(13, OUTPUT);\n  Serial.begin(9600);\n}\n\nvoid loop() {\n  digitalWrite(13, HIGH);\n  Serial.println(\"LED ON\");\n  delay(500);\n  digitalWrite(13, LOW);\n  Serial.println(\"LED OFF\");\n  delay(500);\n}\n".into(),
            uno_sim: None,
            uno_err: String::new(),
            arduino_libs: vec![],
            last_tick_uno: 0.0,
            extra_unos: vec![],
            active_uno: 0,
            de2_offset: Vec2::new(18.0, de2_y),
            de2_drag: None,
            code_open: false,
            code_tab: 0,
            last_tick_fpga: 0.0,
            sv_sim: None,
            fpga_code: "module top(\n    input  logic [17:0] SW,\n    input  logic [3:0]  KEY,\n    output logic [17:0] LEDR,\n    output logic [8:0]  LEDG,\n    inout  logic [35:0] GPIO_0,\n    inout  logic [35:0] GPIO_1\n);\n    assign LEDR = SW;\n    assign LEDG = {5'b0, ~KEY};\n    assign GPIO_0[0] = SW[0];\nendmodule\n".into(),
            fpga_qsf: BoardKind::De10.pin_qsf(),
            pin_sig_input: String::new(),
            pin_loc_input: String::new(),
            extra_fpga: vec![],
            active_fpga: 0,
            exam_hdl: None,
            exam_on: false,
            drag: None,
            palette_drag: None,
            palette_drag_fpga: None,
            palette_drag_bb: false,
            undo: vec![],
            selected: None,
            sel_free: None,
            multi_selected: vec![],
            multi_selected_free: vec![],
            multi_selected_boards: vec![],
            multi_selected_fpgas: vec![],
            multi_selected_unos: vec![],
            multi_selected_l298n: vec![],
            multi_selected_motors: vec![],
            multi_selected_servos: vec![],
            multi_selected_hcsr04s: vec![],
            multi_selected_voms: vec![],
            multi_selected_scopes: vec![],
            multi_selected_supplies: vec![],
            multi_selected_gens: vec![],
            box_select: None,
            clipboard: None,
            paste_preview: false,
            drag_free: None,
            place_rot: 0,
            res_edit_idx: None,
            res_edit_val: String::new(),
            res_edit_unit: 0,
            cosim: None,
            lab5_outs: HashMap::new(),
            fpga_board: BoardKind::De2,
            lab5_inputs: orion_core::de2::Board::default(),
            co_rx: None,
            co_run: false,
            co_accel: 10,
            co_err: String::new(),
            last_frame: 0.0,
            tex: None,
            holes,
            sim: None,
            lab_sel: 0,
            embedded: false,
            sim_running: true,
            sim_started_at: Some(std::time::Instant::now()),
            sim_elapsed: 0.0,
            last_sim_elapsed: 0.0,
            run: false,
            last_tick: 0.0,
            scope_ms: 2.0,
            gen_freq: 1000.0,
            gen_vpp: 5.0,
            gen_off: 2.5,
            probe_ch: 1,
            ic_kind: "74LS00".into(),
            lib,
            lab,
            err,
            ex: 0,
            var: 0,
            board: Board::default(),
            tool: Tool::Select,
            pending: None,
            pending_bends: Vec::new(),
            flip: false,
            ohms: 1000.0,
            cap_nonpol_f: 100e-9,
            cap_pol_f: 100e-6,
            led_color: LedColor::Red,
            lcd_color: LcdColor::Green,
            diode_vf: 0.7,
            zener_vz: 5.1,
            wire_color: WireColor::Blue,
            dip_pos: 4,
            status: "Bấm vào lỗ trên breadboard để nối dây, hoặc kéo linh kiện từ ngăn bên phải.".into(),
            built: None,
            sol: Solution::default(),
            checks: vec![],
            exh: None,
            dirty_sol: true,
            dirty_checks: true,
            guide_next: None,
            current_project_path: None,
        };
        b.load_default_supply();
        b.refresh();
        b
    }

    pub fn new_lab5(kind: BoardKind) -> Self {
        let mut bb = Self::new();
        bb.lab_sel = 2;
        bb.fpga_board = kind;
        bb.board.de2 = true;
        bb
    }

    pub fn set_sandbox(&mut self) {
        self.sandbox = true;
        self.sim_running = false;
        self.sim_started_at = None;
        self.sim_elapsed = 0.0;
        self.last_sim_elapsed = 0.0;
        self.board = Board::default();
        self.hidden_boards = vec![true];
        self.main_board_offset = Vec2::ZERO;
        self.extra_boards.clear();
        self.extra_fpga.clear();
        self.extra_unos.clear();
        self.supply_offs.clear();
        self.gen_offs.clear();
        self.l298n_boards.clear();
        self.motors.clear();
        self.servos.clear();
        self.hcsr04s.clear();
        self.voms.clear();
        self.vom_input_parts.clear();
        self.scopes.clear();
        self.supplies_bench.clear();
        self.gens_bench.clear();
        self.supply_part_map.clear();
        self.sol = Solution::default();
        self.current_project_path = None;
        self.status = "Bàn làm việc trống — kéo linh kiện từ ngăn bên phải để bắt đầu.".into();
        self.touch();
    }

    pub fn set_fpga_board(&mut self, kind: BoardKind) {
        self.fpga_board = kind;
        self.dirty_sol = true;
    }

    pub fn select_lab5_exercise(&mut self, id: &str) {
        if let Ok(lab) = LabDef::load_default("lab5") {
            if let Some(i) = lab.exercises.iter().position(|e| e.id == id) {
                self.ex = i;
            }
            self.lab = Some(lab);
        }
        self.lab_sel = 2;
        self.board.de2 = true;
        self.dirty_sol = true;
        self.dirty_checks = true;
    }

    pub fn open_lab5(&mut self, ctx: &egui::Context, project: PathBuf, accel: u64) {
        self.co_accel = accel.max(1);
        self.co_err.clear();
        let board = self.board.clone();
        let lib = self.lib.clone();
        let (tx, rx) = std::sync::mpsc::channel();
        self.co_rx = Some(rx);
        let c2 = ctx.clone();
        std::thread::spawn(move || {
            let _ = tx.send(CoSim::new(&project, &board, &lib));
            c2.request_repaint();
        });
    }

    pub fn cosim_loading(&self) -> bool {
        self.co_rx.is_some()
    }

    fn default_code_for(kind: BoardKind) -> String {
        match kind {
            BoardKind::De2 => "module top(\n    input  logic        CLOCK_50,\n    input  logic [17:0] SW,\n    input  logic [3:0]  KEY,\n    output logic [17:0] LEDR,\n    output logic [8:0]  LEDG,\n    inout  logic [35:0] GPIO_0,\n    inout  logic [35:0] GPIO_1\n);\n    assign LEDR = SW;\n    assign LEDG = {5'b0, ~KEY};\n    assign GPIO_0[0] = SW[0];\nendmodule\n".into(),
            BoardKind::De10 => "module top(\n    input  logic        CLOCK_50,\n    input  logic [9:0]  SW,\n    input  logic [3:0]  KEY,\n    output logic [9:0]  LEDR,\n    inout  logic [35:0] GPIO\n);\n    assign LEDR = SW;\n    assign GPIO[0] = SW[0];\nendmodule\n".into(),
        }
    }

    fn reset_default_code(&mut self) {
        if self.fpga_code.trim().is_empty()
            || self.fpga_code == Self::default_code_for(BoardKind::De2)
            || self.fpga_code == Self::default_code_for(BoardKind::De10)
            || self.fpga_code.contains("assign LEDG = {5'b0, ~KEY};")
        {
            self.fpga_code = Self::default_code_for(self.fpga_board);
        }
        if self.fpga_qsf.trim().is_empty()
            || self.fpga_qsf == BoardKind::De2.pin_qsf()
            || self.fpga_qsf == BoardKind::De10.pin_qsf()
        {
            self.fpga_qsf = self.fpga_board.pin_qsf();
        }
    }

    fn add_fpga(&mut self, kind: BoardKind, offset: Option<Vec2>) {
        if !self.board.de2 {
            self.board.de2 = true;
            self.fpga_board = kind;
            self.reset_default_code();
            if let Some(off) = offset { self.de2_offset = off; }
            self.active_fpga = 0;
        } else if self.extra_fpga.len() < 7 {
            let idx = self.extra_fpga.len() + 1;
            let off = offset.unwrap_or_else(|| self.de2_offset + Vec2::new(18.0 * idx as f32, 220.0 * idx as f32));
            self.extra_fpga.push(ExtraFpga {
                kind,
                offset: off,
                code: Self::default_code_for(kind),
                qsf: kind.pin_qsf(),
                inputs: orion_core::de2::Board::default(),
                outs: HashMap::new(),
                sv_sim: None,
                err: String::new(),
            });
            self.active_fpga = idx;
        } else {
            self.status = "Tối đa 8 kit FPGA trên bàn.".into();
            return;
        }
        self.code_open = true;
        self.uno_code_open = false;
        self.dirty_sol = true;
        self.status = format!("Đã thêm Kit {} (#{}).", kind.device(), self.active_fpga + 1);
    }

    fn parse_sig_spec(spec: &str) -> (&str, Option<u32>) {
        let s = spec.trim();
        if let Some(lb) = s.find('[') {
            if let Some(rb) = s[lb + 1..].find(']') {
                if let Ok(bit) = s[lb + 1..lb + 1 + rb].trim().parse::<u32>() {
                    return (&s[..lb], Some(bit));
                }
            }
        }
        (s, None)
    }

    fn qsf_pin_to_board(kind: BoardKind) -> HashMap<String, (String, Option<u32>)> {
        let mut map = HashMap::new();
        for line in kind.pin_qsf().lines() {
            if let Some(rest) = line.trim().strip_prefix("set_location_assignment ") {
                if let Some((pin, sig)) = rest.split_once(" -to ") {
                    let (bus, bit) = Self::parse_sig_spec(sig);
                    map.insert(pin.trim().to_ascii_uppercase(), (bus.to_string(), bit));
                }
            }
        }
        map
    }

    fn apply_qsf_inputs(
        sv: &mut orion_core::sv_sim::SvSim,
        kind: BoardKind,
        qsf: &str,
        inputs: &orion_core::de2::Board,
    ) -> Vec<String> {
        let mut clocks = Vec::new();
        if sv.ports.iter().any(|p| p.name == "CLOCK_50" && p.is_input) {
            clocks.push("CLOCK_50".to_string());
        }
        let mut port_vals: HashMap<String, u64> = HashMap::new();
        port_vals.insert("SW".to_string(), inputs.sw.into());
        port_vals.insert("KEY".to_string(), inputs.key.into());

        let pin_map = Self::qsf_pin_to_board(kind);
        for line in qsf.lines() {
            let Some(rest) = line.trim().strip_prefix("set_location_assignment ") else { continue };
            let Some((pin_raw, sig_raw)) = rest.split_once(" -to ") else { continue };
            let pin = pin_raw.trim().to_ascii_uppercase();
            let Some((board_bus, board_bit)) = pin_map.get(&pin) else { continue };
            let (sig_name, sig_bit) = Self::parse_sig_spec(sig_raw);
            if sig_name.is_empty() { continue; }
            if board_bus == "CLOCK_50" {
                if sv.ports.iter().any(|p| p.name == sig_name && p.is_input) && !clocks.iter().any(|c| c == sig_name) {
                    clocks.push(sig_name.to_string());
                }
                continue;
            }
            let val_bit = match (board_bus.as_str(), board_bit) {
                ("SW", Some(idx)) if *idx < 32 => ((inputs.sw >> *idx) & 1) as u64,
                ("KEY", Some(idx)) if *idx < 32 => ((inputs.key >> *idx) & 1) as u64,
                _ => continue,
            };
            if !sv.ports.iter().any(|p| p.name == sig_name && p.is_input) {
                continue;
            }
            if sig_name == "SW" || sig_name == "KEY" {
                continue;
            }
            let bit = sig_bit.unwrap_or(0);
            if bit < 64 {
                let entry = port_vals.entry(sig_name.to_string()).or_insert(0);
                if val_bit != 0 {
                    *entry |= 1u64 << bit;
                } else {
                    *entry &= !(1u64 << bit);
                }
            }
        }
        for (name, val) in port_vals {
            sv.set(&name, val);
        }
        clocks
    }

    fn apply_qsf_outputs(outs: &mut HashMap<String, u64>, kind: BoardKind, qsf: &str) {
        let pin_map = Self::qsf_pin_to_board(kind);
        for line in qsf.lines() {
            let Some(rest) = line.trim().strip_prefix("set_location_assignment ") else { continue };
            let Some((pin_raw, sig_raw)) = rest.split_once(" -to ") else { continue };
            let pin = pin_raw.trim().to_ascii_uppercase();
            let Some((board_bus, Some(board_bit))) = pin_map.get(&pin) else { continue };
            if !matches!(board_bus.as_str(), "LEDR" | "LEDG" | "GPIO" | "GPIO_0" | "GPIO_1") || *board_bit >= 64 {
                continue;
            }
            let (sig_name, sig_bit) = Self::parse_sig_spec(sig_raw);
            if sig_name.is_empty() || sig_name == board_bus {
                continue;
            }
            let Some(&raw_val) = outs.get(sig_name) else { continue };
            let bit = (raw_val >> sig_bit.unwrap_or(0)) & 1;
            let entry = outs.entry(board_bus.clone()).or_insert(0);
            if bit != 0 {
                *entry |= 1u64 << *board_bit;
            } else {
                *entry &= !(1u64 << *board_bit);
            }
        }
    }

    fn apply_sv_gpio(&mut self) {
        if let Some(sv) = &self.sv_sim {
            let mut outs = sv.outputs();
            Self::apply_qsf_outputs(&mut outs, self.fpga_board, &self.fpga_qsf);
            self.lab5_outs = outs;
        }
        for ex in &mut self.extra_fpga {
            if let Some(sv) = &ex.sv_sim {
                let mut outs = sv.outputs();
                Self::apply_qsf_outputs(&mut outs, ex.kind, &ex.qsf);
                ex.outs = outs;
            }
        }
        let Some(sim) = &mut self.sim else { return };
        if let Some(built) = &self.built {
            for &(bank, k, pi) in &built.gpio {
                let ki = (bank / 2) as usize;
                let lb = bank % 2;
                let outs = if ki == 0 {
                    Some(&self.lab5_outs)
                } else {
                    self.extra_fpga.get(ki - 1).map(|e| &e.outs)
                };
                if let Some(outs) = outs {
                    let v = if lb == 0 {
                        outs.get("GPIO").or_else(|| outs.get("GPIO_0")).copied().unwrap_or(0)
                    } else {
                        outs.get("GPIO_1").copied().unwrap_or(0)
                    };
                    if let Some(orion_core::circuit::Part::Gpio { level, .. }) = sim.circuit.parts.get_mut(pi) {
                        *level = orion_core::logic::Logic::from_bool((v >> k) & 1 == 1);
                    }
                }
            }
        }
        sim.resolve();
        self.sol = sim.sol.clone();
        self.apply_l298n();
        self.apply_hcsr04();
    }

    fn apply_hcsr04(&mut self) {
        let Some(built) = self.built.as_ref() else { return };
        let Some(sim) = self.sim.as_ref() else { return };
        let mut ard_nets: std::collections::HashMap<(u8, u8), usize> = std::collections::HashMap::new();
        for &(ui, pin, pi) in &built.arduino {
            if let Some(orion_core::circuit::Part::Driver { net, .. } | orion_core::circuit::Part::Gpio { net, .. }) = sim.circuit.parts.get(pi) {
                ard_nets.insert((ui, pin), *net);
            }
        }
        for &(hb, nv, nt, ne, ng, _echo_pi) in &built.hcsr04 {
            let gnd_ok = !self.sol.floating.get(ng).copied().unwrap_or(true);
            let vcc_ok = !self.sol.floating.get(nv).copied().unwrap_or(true);
            let dv = self.sol.v.get(nv).copied().unwrap_or(0.0) - self.sol.v.get(ng).copied().unwrap_or(0.0);
            let powered = gnd_ok && vcc_ok && dv >= 3.3;
            let dist_cm = self.hcsr04s.get(hb as usize).map(|(_, d)| *d as f64).unwrap_or(25.0);
            let echo_us = (dist_cm * 58.8235).clamp(100.0, 25_000.0);
            let mut trig_active = self.sol.level.get(nt).copied().unwrap_or(orion_core::logic::Logic::Z) == orion_core::logic::Logic::L1;
            if !trig_active {
                for &(ui, pin, _pi) in &built.arduino {
                    if ard_nets.get(&(ui, pin)) == Some(&nt) {
                        let (kind, uno_ref) = if ui == 0 {
                            (self.uno_kind, self.uno_sim.as_ref())
                        } else {
                            match self.extra_unos.get(ui as usize - 1) {
                                Some(ex) => (ex.kind, ex.sim.as_ref()),
                                None => continue,
                            }
                        };
                        let lp = if kind != crate::uno_view::ArduinoKind::Mega && (54..=61).contains(&pin) {
                            (pin - 40) as usize
                        } else {
                            pin as usize
                        };
                        if lp < 70 && uno_ref.is_some_and(|u| u.pin_trig_seen[lp]) {
                            trig_active = true;
                            break;
                        }
                    }
                }
            }
            for &(ui, pin, _pi) in &built.arduino {
                if ard_nets.get(&(ui, pin)) == Some(&ne) {
                    let (kind, uno_mut) = if ui == 0 {
                        (self.uno_kind, self.uno_sim.as_mut())
                    } else {
                        match self.extra_unos.get_mut(ui as usize - 1) {
                            Some(ex) => (ex.kind, ex.sim.as_mut()),
                            None => continue,
                        }
                    };
                    let lp = if kind != crate::uno_view::ArduinoKind::Mega && (54..=61).contains(&pin) {
                        (pin - 40) as usize
                    } else {
                        pin as usize
                    };
                    if lp < 70 {
                        if let Some(u) = uno_mut {
                            u.pin_pulse_in_us[lp] = if powered && trig_active { Some(echo_us) } else if !powered { None } else { u.pin_pulse_in_us[lp] };
                        }
                    }
                }
            }
        }
        if let Some(u) = &mut self.uno_sim {
            u.pin_trig_seen.fill(false);
        }
        for ex in &mut self.extra_unos {
            if let Some(u) = &mut ex.sim {
                u.pin_trig_seen.fill(false);
            }
        }
    }

    fn apply_l298n(&mut self) {
        let (Some(sim), Some(built)) = (&mut self.sim, &self.built) else { return };
        if built.l298n.is_empty() { return; }
        let mut changed = false;
        for (_, nets, outs) in &built.l298n {
            let v12 = self.sol.v.get(nets[4]).copied().unwrap_or(0.0);
            let vg = self.sol.v.get(nets[5]).copied().unwrap_or(0.0);
            let v5 = self.sol.v.get(nets[6]).copied().unwrap_or(0.0);
            let gnd_ok = !self.sol.floating.get(nets[5]).copied().unwrap_or(true);
            let v12_ok = !self.sol.floating.get(nets[4]).copied().unwrap_or(true) && (v12 - vg >= 3.0);
            let v5_ok = !self.sol.floating.get(nets[6]).copied().unwrap_or(true) && (v5 - vg >= 3.0);
            let powered = gnd_ok && (v12_ok || v5_ok);
            let v_pos = if v12_ok { v12 } else if v5_ok { v5 } else { vg };
            let lv = |pin: usize| -> bool {
                let n = nets[pin];
                if self.sol.floating.get(n).copied().unwrap_or(true) {
                    false
                } else {
                    self.sol.level.get(n).copied().unwrap_or(orion_core::logic::Logic::Z) == orion_core::logic::Logic::L1
                }
            };
            let en_duty = |pin: usize| -> f64 {
                if !powered {
                    return 0.0;
                }
                let n = nets[pin];
                if self.sol.floating.get(n).copied().unwrap_or(true) {
                    1.0
                } else {
                    let v = sim.net_avg_v(n) - vg;
                    if v <= orion_core::circuit::VIL_MAX {
                        0.0
                    } else if v >= 4.5 {
                        1.0
                    } else {
                        (v / 5.0).clamp(0.0, 1.0)
                    }
                }
            };
            // ENA / ENB thả nổi (chưa nối) mặc định được kéo lên 5V qua jumper để chạy max tốc độ
            let ena = en_duty(7);
            let in1 = lv(8);
            let in2 = lv(9);
            let in3 = lv(10);
            let in4 = lv(11);
            let enb = en_duty(12);
            let ch = |en: f64, a: bool, b: bool| -> [Option<f64>; 2] {
                if en <= 0.0 {
                    [None, None]
                } else if a == b {
                    [Some(vg), Some(vg)]
                } else {
                    let v_out = vg + (v_pos - vg) * en;
                    if a {
                        [Some(v_out), Some(vg)]
                    } else {
                        [Some(vg), Some(v_out)]
                    }
                }
            };
            let [o1, o2] = ch(ena, in1, in2);
            let [o3, o4] = ch(enb, in3, in4);
            let reg_5v = if gnd_ok && !self.sol.floating.get(nets[4]).copied().unwrap_or(true) && (v12 - vg >= 6.5) {
                Some(vg + 5.0)
            } else {
                None
            };
            let desired = [o1, o2, o3, o4, reg_5v];
            for o in 0..5 {
                if let Some(orion_core::circuit::Part::Driver { volts, .. }) = sim.circuit.parts.get_mut(outs[o]) {
                    if *volts != desired[o] {
                        *volts = desired[o];
                        changed = true;
                    }
                }
            }
        }
        if changed {
            sim.resolve();
            self.sol = sim.sol.clone();
        }
    }

    fn delete_l298n(&mut self, li: usize) {
        if li >= self.l298n_boards.len() { return; }
        let snap = self.board.clone();
        let shift = |h: &mut Hole| -> bool {
            if let Hole::L298n { board, .. } = h {
                let k = *board as usize;
                if k == li { return true; }
                if k > li { *board -= 1; }
            }
            false
        };
        let mut removed_any = false;
        self.board.parts.retain_mut(|p| {
            let kill = match p {
                Placed::Wire { a, b, .. } | Placed::Resistor { a, b, .. } | Placed::Capacitor { a, b, .. } => shift(a) | shift(b),
                Placed::Led { anode: a, cathode: b, .. }
                | Placed::Diode { anode: a, cathode: b, .. }
                | Placed::Supply { plus: a, minus: b, .. }
                | Placed::Generator { out: a, gnd: b, .. } => shift(a) | shift(b),
                Placed::Probe { hole: a, .. } => shift(a),
                _ => false,
            };
            if kill { removed_any = true; }
            !kill
        });
        if removed_any { self.remember(snap); }
        self.l298n_boards.remove(li);
        self.sel_l298n = None;
        self.selected = None;
        self.pending = None;
        self.pending_bends.clear();
        self.touch();
        self.status = format!("Đã xoá Module L298N #{} khỏi bàn.", li + 1);
    }

    fn delete_motor(&mut self, mi: usize) {
        if mi >= self.motors.len() { return; }
        let snap = self.board.clone();
        let shift = |h: &mut Hole| -> bool {
            if let Hole::Motor { board, .. } = h {
                let k = *board as usize;
                if k == mi { return true; }
                if k > mi { *board -= 1; }
            }
            false
        };
        let mut removed_any = false;
        self.board.parts.retain_mut(|p| {
            let kill = match p {
                Placed::Wire { a, b, .. } | Placed::Resistor { a, b, .. } | Placed::Capacitor { a, b, .. } => shift(a) | shift(b),
                Placed::Led { anode: a, cathode: b, .. }
                | Placed::Diode { anode: a, cathode: b, .. }
                | Placed::Supply { plus: a, minus: b, .. }
                | Placed::Generator { out: a, gnd: b, .. } => shift(a) | shift(b),
                Placed::Probe { hole: a, .. } => shift(a),
                _ => false,
            };
            if kill { removed_any = true; }
            !kill
        });
        if removed_any { self.remember(snap); }
        self.motors.remove(mi);
        self.sel_motor = None;
        self.selected = None;
        self.pending = None;
        self.pending_bends.clear();
        self.touch();
        self.status = format!("Đã xoá Động cơ DC #{} khỏi bàn.", mi + 1);
    }

    fn delete_servo(&mut self, si: usize) {
        if si >= self.servos.len() { return; }
        let snap = self.board.clone();
        let shift = |h: &mut Hole| -> bool {
            if let Hole::Servo { board, .. } = h {
                let k = *board as usize;
                if k == si { return true; }
                if k > si { *board -= 1; }
            }
            false
        };
        let mut removed_any = false;
        self.board.parts.retain_mut(|p| {
            let kill = match p {
                Placed::Wire { a, b, .. } | Placed::Resistor { a, b, .. } | Placed::Capacitor { a, b, .. } => shift(a) | shift(b),
                Placed::Led { anode: a, cathode: b, .. }
                | Placed::Diode { anode: a, cathode: b, .. }
                | Placed::Supply { plus: a, minus: b, .. }
                | Placed::Generator { out: a, gnd: b, .. } => shift(a) | shift(b),
                Placed::Probe { hole: a, .. } => shift(a),
                _ => false,
            };
            if kill { removed_any = true; }
            !kill
        });
        if removed_any { self.remember(snap); }
        self.servos.remove(si);
        self.sel_servo = None;
        self.selected = None;
        self.pending = None;
        self.pending_bends.clear();
        self.touch();
        self.status = format!("Đã xoá Servo #{} khỏi bàn.", si + 1);
    }

    fn delete_vom(&mut self, vi: usize) {
        if vi >= self.voms.len() { return; }
        let snap = self.board.clone();
        let shift = |h: &mut Hole| -> bool {
            if let Hole::Vom { board, .. } = h {
                let k = *board as usize;
                if k == vi { return true; }
                if k > vi { *board -= 1; }
            }
            false
        };
        let mut removed_any = false;
        self.board.parts.retain_mut(|p| {
            let kill = match p {
                Placed::Wire { a, b, .. } | Placed::Resistor { a, b, .. } | Placed::Capacitor { a, b, .. } => shift(a) | shift(b),
                Placed::Led { anode: a, cathode: b, .. }
                | Placed::Diode { anode: a, cathode: b, .. }
                | Placed::Supply { plus: a, minus: b, .. }
                | Placed::Generator { out: a, gnd: b, .. } => shift(a) | shift(b),
                Placed::Probe { hole: a, .. } => shift(a),
                _ => false,
            };
            if kill { removed_any = true; }
            !kill
        });
        if removed_any { self.remember(snap); }
        self.voms.remove(vi);
        self.sel_vom = None;
        self.selected = None;
        self.pending = None;
        self.pending_bends.clear();
        self.touch();
    }

    fn delete_hcsr04(&mut self, hi: usize) {
        if hi >= self.hcsr04s.len() { return; }
        let snap = self.board.clone();
        let shift = |h: &mut Hole| -> bool {
            if let Hole::Hcsr04 { board, .. } = h {
                let k = *board as usize;
                if k == hi { return true; }
                if k > hi { *board -= 1; }
            }
            false
        };
        let mut removed_any = false;
        self.board.parts.retain_mut(|p| {
            let kill = match p {
                Placed::Wire { a, b, .. } | Placed::Resistor { a, b, .. } | Placed::Capacitor { a, b, .. } => shift(a) | shift(b),
                Placed::Led { anode: a, cathode: b, .. }
                | Placed::Diode { anode: a, cathode: b, .. }
                | Placed::Supply { plus: a, minus: b, .. }
                | Placed::Generator { out: a, gnd: b, .. } => shift(a) | shift(b),
                Placed::Probe { hole: a, .. } => shift(a),
                _ => false,
            };
            if kill { removed_any = true; }
            !kill
        });
        if removed_any { self.remember(snap); }
        self.hcsr04s.remove(hi);
        self.sel_hcsr04 = None;
        self.sel_vom = None;
        self.selected = None;
        self.pending = None;
        self.pending_bends.clear();
        self.touch();
        self.status = format!("Đã xoá HC-SR04 #{} khỏi bàn.", hi + 1);
    }

    fn delete_scope(&mut self, si: usize) {
        if si >= self.scopes.len() { return; }
        let snap = self.board.clone();
        let shift = |h: &mut Hole| -> bool {
            if let Hole::Scope { board, .. } = h {
                let k = *board as usize;
                if k == si { return true; }
                if k > si { *board -= 1; }
            }
            false
        };
        let mut removed_any = false;
        self.board.parts.retain_mut(|p| {
            let kill = match p {
                Placed::Wire { a, b, .. } | Placed::Resistor { a, b, .. } | Placed::Capacitor { a, b, .. } => shift(a) | shift(b),
                Placed::Led { anode: a, cathode: b, .. }
                | Placed::Diode { anode: a, cathode: b, .. }
                | Placed::Supply { plus: a, minus: b, .. }
                | Placed::Generator { out: a, gnd: b, .. } => shift(a) | shift(b),
                Placed::Probe { hole: a, .. } => shift(a),
                _ => false,
            };
            if kill { removed_any = true; }
            !kill
        });
        if removed_any { self.remember(snap); }
        self.scopes.remove(si);
        self.sel_scope = None;
        self.selected = None;
        self.pending = None;
        self.pending_bends.clear();
        self.touch();
        self.status = format!("Đã xoá Máy hiện sóng #{} khỏi bàn.", si + 1);
    }

    fn delete_supply_bench(&mut self, si: usize) {
        if si >= self.supplies_bench.len() { return; }
        let snap = self.board.clone();
        let shift = |h: &mut Hole| -> bool {
            if let Hole::Supply { board, .. } = h {
                let k = *board as usize;
                if k == si { return true; }
                if k > si { *board -= 1; }
            }
            false
        };
        let mut removed_any = false;
        self.board.parts.retain_mut(|p| {
            let kill = match p {
                Placed::Wire { a, b, .. } | Placed::Resistor { a, b, .. } | Placed::Capacitor { a, b, .. } => shift(a) | shift(b),
                Placed::Led { anode: a, cathode: b, .. }
                | Placed::Diode { anode: a, cathode: b, .. }
                | Placed::Supply { plus: a, minus: b, .. }
                | Placed::Generator { out: a, gnd: b, .. } => shift(a) | shift(b),
                Placed::Probe { hole: a, .. } => shift(a),
                _ => false,
            };
            if kill { removed_any = true; }
            !kill
        });
        if removed_any { self.remember(snap); }
        self.supplies_bench.remove(si);
        self.sel_supply_bench = None;
        self.selected = None;
        self.pending = None;
        self.pending_bends.clear();
        self.touch();
        self.status = format!("Đã xoá Nguồn DC #{} khỏi bàn.", si + 1);
    }

    fn delete_gen_bench(&mut self, gi: usize) {
        if gi >= self.gens_bench.len() { return; }
        let snap = self.board.clone();
        let shift = |h: &mut Hole| -> bool {
            if let Hole::Gen { board, .. } = h {
                let k = *board as usize;
                if k == gi { return true; }
                if k > gi { *board -= 1; }
            }
            false
        };
        let mut removed_any = false;
        self.board.parts.retain_mut(|p| {
            let kill = match p {
                Placed::Wire { a, b, .. } | Placed::Resistor { a, b, .. } | Placed::Capacitor { a, b, .. } => shift(a) | shift(b),
                Placed::Led { anode: a, cathode: b, .. }
                | Placed::Diode { anode: a, cathode: b, .. }
                | Placed::Supply { plus: a, minus: b, .. }
                | Placed::Generator { out: a, gnd: b, .. } => shift(a) | shift(b),
                Placed::Probe { hole: a, .. } => shift(a),
                _ => false,
            };
            if kill { removed_any = true; }
            !kill
        });
        if removed_any { self.remember(snap); }
        self.gens_bench.remove(gi);
        self.sel_gen_bench = None;
        self.selected = None;
        self.pending = None;
        self.pending_bends.clear();
        self.touch();
        self.status = format!("Đã xoá Máy phát xung #{} khỏi bàn.", gi + 1);
    }

    fn load_sandbox_fpga_idx(&mut self, ctx: &egui::Context, ki: usize) {
        if ki == 0 {
            self.load_sandbox_fpga(ctx);
            return;
        }
        let Some(ex) = self.extra_fpga.get_mut(ki - 1) else { return };
        ex.err.clear();
        ex.sv_sim = None;
        ex.outs.clear();
        match orion_core::sv_sim::SvSim::new(&ex.code) {
            Ok(mut sv) => {
                Self::apply_qsf_inputs(&mut sv, ex.kind, &ex.qsf, &ex.inputs);
                sv.eval_comb();
                let dev = ex.kind.device();
                ex.sv_sim = Some(sv);
                self.apply_sv_gpio();
                self.status = format!("Kit #{}: {} đang chạy.", ki + 1, dev);
            }
            Err(e) => ex.err = format!("Lỗi cú pháp SystemVerilog: {e}"),
        }
    }

    fn load_sandbox_fpga(&mut self, ctx: &egui::Context) {
        self.co_err.clear();
        self.cosim = None;
        self.sv_sim = None;
        self.lab5_outs.clear();
        let use_internal_sv = if !wsl::available() {
            true
        } else {
            orion_core::sv_sim::SvSim::new(&self.fpga_code).is_ok_and(|sv| {
                sv.ports.iter().any(|p| !matches!(p.name.as_str(), "CLOCK_50" | "SW" | "KEY" | "LEDR" | "LEDG" | "GPIO" | "GPIO_0" | "GPIO_1" | "HEX0" | "HEX1" | "HEX2" | "HEX3" | "HEX4" | "HEX5" | "HEX6" | "HEX7"))
            })
        };
        if use_internal_sv {
            match orion_core::sv_sim::SvSim::new(&self.fpga_code) {
                Ok(mut sv) => {
                    Self::apply_qsf_inputs(&mut sv, self.fpga_board, &self.fpga_qsf, &self.lab5_inputs);
                    sv.eval_comb();
                    self.sv_sim = Some(sv);
                    self.apply_sv_gpio();
                    self.status = format!("Kit {} đang chạy (mô phỏng nội bộ).", self.fpga_board.device());
                }
                Err(e) => {
                    self.co_err = format!("Lỗi cú pháp SystemVerilog: {e}");
                }
            }
            return;
        }
        let dir = wsl::repo_root().join("target/tmp/sandbox_fpga");
        if let Err(e) = (|| -> Result<(), String> {
            std::fs::create_dir_all(dir.join("quartus")).map_err(|e| e.to_string())?;
            std::fs::write(dir.join("quartus/wrapper.sv"), &self.fpga_code).map_err(|e| e.to_string())?;
            if !self.fpga_qsf.trim().is_empty() {
                std::fs::write(dir.join("quartus/pins.qsf"), &self.fpga_qsf).map_err(|e| e.to_string())?;
            }
            std::fs::write(dir.join("filelist"), "").map_err(|e| e.to_string())?;
            Ok(())
        })() {
            self.co_err = format!("Lỗi chuẩn bị mã nguồn FPGA: {e}");
            return;
        }
        self.open_lab5(ctx, dir, 10);
        self.status = format!("Đang biên dịch SystemVerilog cho Kit {}…", self.fpga_board.device());
    }

    pub fn start_exam(&mut self, ex: lab::Exercise, hdl: Option<hdl_lab::HdlEx>) {
        self.exam_on = true;
        self.exam_hdl = hdl;
        self.lab = Some(LabDef {
            id: "exam".into(),
            title: "Thi thử".into(),
            exercises: vec![ex],
        });
        self.ex = 0;
        self.var = 0;
        self.board = Board::default();
        self.load_default_supply();
        self.touch();
    }

    pub fn exam_state(&mut self) -> Option<(lab::Variant, Vec<StepResult>)> {
        self.refresh();
        let var = self
            .lab
            .as_ref()?
            .exercises
            .get(self.ex)?
            .variants
            .get(self.var)?
            .clone();
        Some((var, self.checks.clone()))
    }

    fn load_default_supply(&mut self) {
        let _ = self.board.add(
            Placed::Supply {
                plus: Hole::Rail { rail: 0, idx: 49 },
                minus: Hole::Rail { rail: 1, idx: 49 },
                volts: 5.0,
                on: true,
            },
            &self.lib,
        );
    }

    fn remember(&mut self, snap: Board) {
        self.undo.push(snap);
        if self.undo.len() > 64 {
            self.undo.remove(0);
        }
    }

    fn undo_last(&mut self) {
        if let Some(prev) = self.undo.pop() {
            self.board = prev;
            self.selected = None;
            self.sel_free = None;
            self.pending = None;
        self.pending_bends.clear();
            self.res_edit_idx = None;
            self.clear_all_drags();
            self.touch();
            self.status = "Đã hoàn tác.".into();
        }
    }

    fn touch(&mut self) {
        self.dirty_sol = true;
        self.dirty_checks = true;
        self.exh = None;
    }

    fn refresh(&mut self) {
        if let Some(rx) = &self.co_rx {
            if let Ok(res) = rx.try_recv() {
                self.co_rx = None;
                match res {
                    Ok(mut c) => {
                        if let Ok(outs) = c.live.get() {
                            self.lab5_outs = outs;
                        }
                        if self.sandbox {
                            self.sol = c.sim.sol.clone();
                        }
                        self.cosim = Some(c);
                        self.co_err.clear();
                        self.status = format!("Kit {} đã sẵn sàng.", self.fpga_board.device());
                    }
                    Err(e) => {
                        self.co_err = e;
                    }
                }
            }
        }
        if self.dirty_sol {
            self.dirty_sol = false;
            match self.board.build_for(&self.lib, self.fpga_board) {
                Ok(mut b) => {
                    let mut sup_map = HashMap::new();
                    for &(sb, np, nm) in &b.supply_bench {
                        if let Some(sup) = self.supplies_bench.get(sb as usize) {
                            let pidx = b.circuit.parts.len();
                            b.circuit.parts.push(orion_core::circuit::Part::Supply {
                                plus: np,
                                minus: nm,
                                volts: sup.volts,
                                on: sup.on,
                            });
                            sup_map.insert(sb, pidx);
                        }
                    }
                    for &(gb, nout, ngnd) in &b.gen_bench {
                        if let Some(gen) = self.gens_bench.get(gb as usize) {
                            b.circuit.parts.push(orion_core::circuit::Part::Generator {
                                out: nout,
                                gnd: ngnd,
                                freq: gen.freq,
                                v_high: gen.offset_v + gen.vpp * 0.5,
                                v_low: gen.offset_v - gen.vpp * 0.5,
                                high: false,
                                on: gen.on,
                                wave: gen.wave,
                            });
                        }
                    }
                    self.supply_part_map = sup_map;
                    let mut vom_input_parts = Vec::new();
                    let mut meter_channels = Vec::new();
                    for vi in 0..self.voms.len() {
                        let na = b.net_at(Hole::Vom { board: vi as u8, pin: 0 });
                        let nc = b.net_at(Hole::Vom { board: vi as u8, pin: 1 });
                        let nv = b.net_at(Hole::Vom { board: vi as u8, pin: 2 });
                        if let (Some(a_net), Some(c_net)) = (na, nc) {
                            if a_net != c_net {
                                b.circuit.parts.push(orion_core::circuit::Part::Resistor {
                                    a: a_net,
                                    b: c_net,
                                    ohms: VOM_SHUNT_OHMS,
                                });
                            }
                            meter_channels.push(orion_core::sim::MeterChannel {
                                id: (vi as u16) * 2 + 1,
                                pos: a_net,
                                neg: c_net,
                                scale: 1.0 / VOM_SHUNT_OHMS,
                                is_current: true,
                            });
                        }
                        if let (Some(v_net), Some(c_net)) = (nv, nc) {
                            if v_net != c_net {
                                let pidx = b.circuit.parts.len();
                                b.circuit.parts.push(orion_core::circuit::Part::Resistor {
                                    a: v_net,
                                    b: c_net,
                                    ohms: VOM_INPUT_OHMS,
                                });
                                vom_input_parts.push(pidx);
                            }
                            meter_channels.push(orion_core::sim::MeterChannel {
                                id: (vi as u16) * 2,
                                pos: v_net,
                                neg: c_net,
                                scale: 1.0,
                                is_current: false,
                            });
                        }
                    }
                    self.vom_input_parts = vom_input_parts;
                    let mut probes = b.probes.clone();
                    for (sb, nets) in &b.scope {
                        for pin in 0..4usize {
                            probes.push((100 + sb * 4 + pin as u8, nets[pin]));
                        }
                    }
                    let mut sim = Sim::new(b.circuit.clone(), probes);
                    sim.set_meter_channels(meter_channels);
                    let run_now = !self.sandbox || self.sim_running;
                    if run_now {
                        sim.resolve();
                        if !sim.probes.is_empty() || sim.has_meter_channels() {
                            let scope_win = if sim.probes.is_empty() { 0.0 } else { self.scope_ms / 1000.0 * 10.0 };
                            let meter_win = sim.min_active_freq().map(|f| (2.5 / f.max(1e-3)).clamp(0.01, 0.25)).unwrap_or(0.0);
                            let win = scope_win.max(meter_win);
                            if win > 0.0 {
                                sim.warm_up(win, 800.0);
                            }
                        }
                        if self.sandbox {
                            self.run = self.board.parts.iter().any(|p| matches!(p, Placed::Generator { on: true, .. }));
                        }
                        self.sol = sim.sol.clone();
                    } else {
                        self.sol = Solution::default();
                    }
                    self.sim = Some(sim);
                    self.built = Some(b);
                    if run_now {
                        self.apply_l298n();
                        self.apply_hcsr04();
                        self.apply_uno_pins();
                    }
                    self.err.clear();
                }
                Err(e) => {
                    self.err = e;
                    self.built = None;
                    self.sim = None;
                    self.sol = Solution::default();
                }
            }
        }
        if self.dirty_checks {
            self.dirty_checks = false;
            if let Some(lab) = &self.lab {
                if let Some(ex) = lab.exercises.get(self.ex) {
                    if let Some(var) = ex.variants.get(self.var) {
                        self.checks = lab::run_checks(&self.board, &self.lib, ex, var);
                    }
                }
            }
        }
    }

    fn advance(&mut self, half_periods: u64, dt_sec: f64) {
        if let Some(sim) = &mut self.sim {
            let t_end = if dt_sec > 0.0 {
                sim.t + dt_sec
            } else {
                let f = self
                    .board
                    .parts
                    .iter()
                    .find_map(|p| match p {
                        Placed::Generator { freq, on: true, .. } => Some(*freq),
                        _ => None,
                    })
                    .unwrap_or(1000.0)
                    .max(1e-9);
                sim.t + (half_periods.max(1) as f64) * (0.5 / f)
            };
            sim.step_to(t_end);
            self.sol = sim.sol.clone();
        }
    }

    fn export_project(&self) -> SavedProject {
        SavedProject {
            version: 1,
            board: self.board.clone(),
            main_board_offset: [self.main_board_offset.x, self.main_board_offset.y],
            extra_boards: self.extra_boards.iter().map(|v| [v.x, v.y]).collect(),
            hidden_boards: self.hidden_boards.clone(),
            fpga_board: fpga_kind_to_str(self.fpga_board).into(),
            de2_offset: [self.de2_offset.x, self.de2_offset.y],
            fpga_code: self.fpga_code.clone(),
            fpga_qsf: self.fpga_qsf.clone(),
            extra_fpga: self
                .extra_fpga
                .iter()
                .map(|ex| SavedFpga {
                    kind: fpga_kind_to_str(ex.kind).into(),
                    offset: [ex.offset.x, ex.offset.y],
                    code: ex.code.clone(),
                    qsf: ex.qsf.clone(),
                })
                .collect(),
            active_fpga: self.active_fpga,
            uno_kind: uno_kind_to_str(self.uno_kind).into(),
            uno_offset: [self.uno_offset.x, self.uno_offset.y],
            uno_code: self.uno_code.clone(),
            uno_baud: self.uno_baud,
            extra_unos: self
                .extra_unos
                .iter()
                .map(|ex| SavedUno {
                    kind: uno_kind_to_str(ex.kind).into(),
                    offset: [ex.offset.x, ex.offset.y],
                    code: ex.code.clone(),
                })
                .collect(),
            active_uno: self.active_uno,
            l298n_boards: self.l298n_boards.iter().map(|v| [v.x, v.y]).collect(),
            motors: self.motors.iter().map(|(v, r)| ([v.x, v.y], *r)).collect(),
            servos: self.servos.iter().map(|(v, r)| ([v.x, v.y], *r)).collect(),
            hcsr04s: self.hcsr04s.iter().map(|(v, d)| ([v.x, v.y], *d)).collect(),
            voms: self.voms.iter().map(|(v, p, m)| ([v.x, v.y], *p, *m)).collect(),
            scopes: self
                .scopes
                .iter()
                .map(|s| SavedScope {
                    offset: [s.offset.x, s.offset.y],
                    sec_per_div: s.sec_per_div,
                    v_div_1: s.v_div_1,
                    v_div_2: s.v_div_2,
                    pos_1: s.pos_1,
                    pos_2: s.pos_2,
                    pos_x: s.pos_x,
                    trig_level: s.trig_level,
                    trig_src: s.trig_src,
                    trig_rising: s.trig_rising,
                    ch1_on: s.ch1_on,
                    ch2_on: s.ch2_on,
                    run_stop: s.run_stop,
                })
                .collect(),
            supplies_bench: self
                .supplies_bench
                .iter()
                .map(|s| SavedSupply {
                    offset: [s.offset.x, s.offset.y],
                    volts: s.volts,
                    on: s.on,
                })
                .collect(),
            gens_bench: self
                .gens_bench
                .iter()
                .map(|g| SavedGen {
                    offset: [g.offset.x, g.offset.y],
                    freq: g.freq,
                    vpp: g.vpp,
                    offset_v: g.offset_v,
                    on: g.on,
                    wave: g.wave,
                })
                .collect(),
            supply_offs: self.supply_offs.iter().map(|(&k, v)| (k, [v.x, v.y])).collect(),
            gen_offs: self.gen_offs.iter().map(|(&k, v)| (k, [v.x, v.y])).collect(),
            gen_freq: self.gen_freq,
            gen_vpp: self.gen_vpp,
            gen_off: self.gen_off,
            gen_wave: self.gen_wave,
            scope_ms: self.scope_ms,
            probe_ch: self.probe_ch,
            zoom: self.zoom,
            board_offset: [self.board_offset.x, self.board_offset.y],
        }
    }

    fn reset_runtime_after_load(&mut self) {
        self.clear_all_drags();
        self.clear_all_selections();
        self.pending = None;
        self.pending_bends.clear();
        self.sim = None;
        self.cosim = None;
        self.co_rx = None;
        self.sv_sim = None;
        self.uno_sim = None;
        self.uno_err.clear();
        self.co_err.clear();
        self.sol = Solution::default();
        self.supply_part_map.clear();
        self.vom_input_parts.clear();
        self.run = false;
        self.sim_running = false;
        self.sim_started_at = None;
        self.sim_elapsed = 0.0;
        self.last_sim_elapsed = 0.0;
        self.code_open = false;
        self.uno_code_open = false;
        self.touch();
    }

    fn apply_project(&mut self, proj: SavedProject) {
        let snap = self.board.clone();
        self.remember(snap);
        self.board = proj.board;
        self.main_board_offset = Vec2::new(proj.main_board_offset[0], proj.main_board_offset[1]);
        self.extra_boards = proj.extra_boards.into_iter().map(|v| Vec2::new(v[0], v[1])).collect();
        self.hidden_boards = proj.hidden_boards;
        let needed_boards = 1 + self.extra_boards.len();
        if self.hidden_boards.len() < needed_boards {
            self.hidden_boards.resize(needed_boards, false);
        }
        self.fpga_board = str_to_fpga_kind(&proj.fpga_board);
        self.de2_offset = Vec2::new(proj.de2_offset[0], proj.de2_offset[1]);
        self.fpga_code = proj.fpga_code;
        self.fpga_qsf = proj.fpga_qsf;
        self.extra_fpga = proj
            .extra_fpga
            .into_iter()
            .map(|ex| {
                let kind = str_to_fpga_kind(&ex.kind);
                ExtraFpga {
                    kind,
                    offset: Vec2::new(ex.offset[0], ex.offset[1]),
                    code: ex.code,
                    qsf: ex.qsf,
                    inputs: orion_core::de2::Board::default(),
                    outs: HashMap::new(),
                    sv_sim: None,
                    err: String::new(),
                }
            })
            .collect();
        self.active_fpga = proj.active_fpga.min(self.extra_fpga.len());
        self.uno_kind = str_to_uno_kind(&proj.uno_kind);
        self.uno_offset = Vec2::new(proj.uno_offset[0], proj.uno_offset[1]);
        self.uno_code = proj.uno_code;
        self.uno_baud = proj.uno_baud.max(300);
        self.extra_unos = proj
            .extra_unos
            .into_iter()
            .map(|ex| ExtraUno {
                kind: str_to_uno_kind(&ex.kind),
                offset: Vec2::new(ex.offset[0], ex.offset[1]),
                code: ex.code,
                sim: None,
                err: String::new(),
            })
            .collect();
        self.active_uno = proj.active_uno.min(self.extra_unos.len());
        self.l298n_boards = proj.l298n_boards.into_iter().map(|v| Vec2::new(v[0], v[1])).collect();
        self.motors = proj.motors.into_iter().map(|(v, r)| (Vec2::new(v[0], v[1]), r)).collect();
        self.servos = proj.servos.into_iter().map(|(v, r)| (Vec2::new(v[0], v[1]), r)).collect();
        self.hcsr04s = proj.hcsr04s.into_iter().map(|(v, d)| (Vec2::new(v[0], v[1]), d)).collect();
        self.voms = proj.voms.into_iter().map(|(v, p, m)| (Vec2::new(v[0], v[1]), p, m)).collect();
        self.scopes = proj
            .scopes
            .into_iter()
            .map(|s| ScopeBench {
                offset: Vec2::new(s.offset[0], s.offset[1]),
                sec_per_div: s.sec_per_div,
                v_div_1: s.v_div_1,
                v_div_2: s.v_div_2,
                pos_1: s.pos_1,
                pos_2: s.pos_2,
                pos_x: s.pos_x,
                trig_level: s.trig_level,
                trig_src: s.trig_src,
                trig_rising: s.trig_rising,
                ch1_on: s.ch1_on,
                ch2_on: s.ch2_on,
                run_stop: s.run_stop,
            })
            .collect();
        self.supplies_bench = proj
            .supplies_bench
            .into_iter()
            .map(|s| SupplyBench {
                offset: Vec2::new(s.offset[0], s.offset[1]),
                volts: s.volts,
                on: s.on,
            })
            .collect();
        self.gens_bench = proj
            .gens_bench
            .into_iter()
            .map(|g| GenBench {
                offset: Vec2::new(g.offset[0], g.offset[1]),
                freq: g.freq,
                vpp: g.vpp,
                offset_v: g.offset_v,
                on: g.on,
                wave: g.wave,
            })
            .collect();
        self.supply_offs = proj.supply_offs.into_iter().map(|(k, v)| (k, Vec2::new(v[0], v[1]))).collect();
        self.gen_offs = proj.gen_offs.into_iter().map(|(k, v)| (k, Vec2::new(v[0], v[1]))).collect();
        self.gen_freq = proj.gen_freq;
        self.gen_vpp = proj.gen_vpp;
        self.gen_off = proj.gen_off;
        self.gen_wave = proj.gen_wave;
        self.scope_ms = proj.scope_ms;
        self.probe_ch = proj.probe_ch;
        self.zoom = proj.zoom.clamp(0.05, 4.0);
        self.board_offset = Vec2::new(proj.board_offset[0], proj.board_offset[1]);
        self.reset_runtime_after_load();
    }

    fn save_to_path(&mut self, p: &Path) -> String {
        if let Some(parent) = p.parent() {
            let _ = std::fs::create_dir_all(parent);
        }
        let proj = self.export_project();
        match serde_json::to_string_pretty(&proj) {
            Ok(s) => match std::fs::write(p, s) {
                Ok(()) => {
                    self.current_project_path = Some(p.to_path_buf());
                    format!("Đã lưu dự án vào {}", p.display())
                }
                Err(e) => format!("Lỗi lưu dự án: {e}"),
            },
            Err(e) => format!("Lỗi tuần tự hoá: {e}"),
        }
    }

    fn save(&mut self) -> String {
        if let Some(p) = self.current_project_path.clone() {
            self.save_to_path(&p)
        } else {
            self.save_as()
        }
    }

    fn save_as(&mut self) -> String {
        let Some(p) = pick_save_project_path(self.current_project_path.as_deref()) else {
            return "Đã huỷ lưu dự án.".into();
        };
        self.save_to_path(&p)
    }

    fn load_from_path(&mut self, p: &Path) -> String {
        let s = match std::fs::read_to_string(p) {
            Ok(s) => s,
            Err(e) => return format!("Không đọc được file ({}): {e}", p.display()),
        };
        let is_project = serde_json::from_str::<serde_json::Value>(&s)
            .ok()
            .is_some_and(|v| v.get("board").is_some());
        if is_project {
            match serde_json::from_str::<SavedProject>(&s) {
                Ok(proj) => {
                    self.apply_project(proj);
                    self.current_project_path = Some(p.to_path_buf());
                    return format!("Đã mở dự án từ {}", p.display());
                }
                Err(e) => return format!("File dự án không hợp lệ: {e}"),
            }
        }
        // Tương thích ngược với file Board cũ (chỉ lưu parts/free_parts/de2/uno).
        match serde_json::from_str::<Board>(&s) {
            Ok(b) => {
                let snap = self.board.clone();
                self.remember(snap);
                self.main_board_offset = Vec2::ZERO;
                self.extra_boards.clear();
                self.hidden_boards = vec![false];
                self.extra_fpga.clear();
                self.extra_unos.clear();
                self.l298n_boards.clear();
                self.motors.clear();
                self.servos.clear();
                self.hcsr04s.clear();
        self.voms.clear();
        self.vom_input_parts.clear();
                self.scopes.clear();
                self.supplies_bench.clear();
                self.gens_bench.clear();
                self.supply_offs.clear();
                self.gen_offs.clear();
                self.board = b;
                self.reset_runtime_after_load();
                self.current_project_path = Some(p.to_path_buf());
                format!("Đã mở mạch từ {}", p.display())
            }
            Err(e) => format!("File dự án không hợp lệ: {e}"),
        }
    }

    fn load(&mut self) -> String {
        let Some(p) = pick_open_project_path(self.current_project_path.as_deref()) else {
            return "Đã huỷ mở dự án.".into();
        };
        self.load_from_path(&p)
    }

    fn step_fpga_idx(&mut self, ki: usize, cycles: u64) {
        if ki == 0 {
            self.lab5_step(cycles);
            return;
        }
        if let Some(ex) = self.extra_fpga.get_mut(ki - 1) {
            if let Some(sv) = &mut ex.sv_sim {
                let clocks = Self::apply_qsf_inputs(sv, ex.kind, &ex.qsf, &ex.inputs);
                if cycles > 0 && !clocks.is_empty() {
                    for clk in clocks {
                        sv.tick(&clk, cycles.min(200));
                    }
                } else {
                    sv.eval_comb();
                }
            }
            self.apply_sv_gpio();
        }
    }

    fn lab5_step(&mut self, cycles: u64) {
        if let Some(sv) = &mut self.sv_sim {
            let clocks = Self::apply_qsf_inputs(sv, self.fpga_board, &self.fpga_qsf, &self.lab5_inputs);
            if cycles > 0 && !clocks.is_empty() {
                for clk in clocks {
                    sv.tick(&clk, cycles.min(200));
                }
            } else {
                sv.eval_comb();
            }
            self.apply_sv_gpio();
            return;
        }
        if let Some(c) = &mut self.cosim {
            let _ = c.set_sw(self.lab5_inputs.sw.into());
            let _ = c.set_key(self.lab5_inputs.key.into());
            let has_clk = c.live.ports.iter().any(|p| p.name == "CLOCK_50" && p.is_input);
            if cycles > 0 && has_clk {
                if let Err(e) = c.run(cycles) {
                    self.co_err = e;
                }
            }
            if let Ok(outs) = c.live.get() {
                self.lab5_outs = outs;
            }
            self.sol = c.sim.sol.clone();
        }
    }

    fn pin_label_at(&self, h: Hole, de10: bool) -> Option<String> {
        if matches!(h, Hole::Arduino { .. } | Hole::L298n { .. } | Hole::Motor { .. } | Hole::Scope { .. } | Hole::Supply { .. } | Hole::Gen { .. }) {
            return Some(h.name());
        }
        if let Hole::Free { id, pin } = h {
            return self.free_part_pin_label(id, pin);
        }
        if let Hole::De2 { bank, pin } = h {
            return Some(if de10 {
                gpio_index(pin).map_or_else(|| de2_pin_label(0, pin), |bit| format!("GPIO[{bit}]"))
            } else {
                de2_pin_label(bank, pin)
            });
        }
        let i = self.board.part_at(h, &self.lib)?;
        match &self.board.parts[i] {
            Placed::Led { anode, cathode, .. } | Placed::Diode { anode, cathode, .. } => {
                if *anode == h {
                    Some("Anode (+)".into())
                } else if *cathode == h {
                    Some("Cathode (−)".into())
                } else {
                    None
                }
            }
            Placed::Ic { kind, col, flip } => {
                let ic = self.lib.get(kind)?;
                let n = ic.n_pins();
                let pn = (1..=n).find(|&q| dip_pin_hole(n, *col, *flip, q) == h)?;
                let pd = ic.pin_by_n(pn)?;
                Some(format!("{kind} · Pin {pn}: {}", pd.name))
            }
            Placed::Dip { positions, col, flip, .. } => {
                let n = (*positions as usize) * 2;
                let p = (1..=n).find(|&q| dip_pin_hole(n, *col, *flip, q) == h)?;
                let sw = if p <= *positions as usize { p } else { n + 1 - p };
                Some(format!("DIP SW {sw}"))
            }
            Placed::SevenSeg { col, common_anode, .. } => {
                let com = if *common_anode { "COM (+)" } else { "COM (−)" };
                let names = ["g", "f", com, "a", "b", "e", "d", com, "c", "DP"];
                let ps = seven_seg_pins(*col);
                ps.iter().position(|&x| x == h).map(|idx| format!("7-Seg: {}", names[idx]))
            }
            Placed::Pot { col, row, .. } => {
                let ps = pot_pins(*col, *row);
                if ps[0] == h {
                    Some("Terminal 1".into())
                } else if ps[1] == h {
                    Some("Wiper".into())
                } else {
                    Some("Terminal 2".into())
                }
            }
            Placed::Lcd { col, row, size, .. } => {
                let names = [
                    "1: VSS (GND)", "2: VDD (5V)", "3: V0", "4: RS", "5: RW", "6: E",
                    "7: D0", "8: D1", "9: D2", "10: D3", "11: D4", "12: D5", "13: D6", "14: D7",
                    "15: A (LED+)", "16: K (LED-)",
                ];
                let ps = lcd_pins(*col, *row);
                ps.iter().position(|&x| x == h).map(|idx| format!("{} {}", size.label(), names[idx]))
            }
            Placed::LcdI2c { col, row, size, .. } => {
                let names = ["1: GND", "2: VCC (5V)", "3: SDA", "4: SCL"];
                let ps = lcd_i2c_pins(*col, *row);
                ps.iter().position(|&x| x == h).map(|idx| format!("{} I2C {}", size.label(), names[idx]))
            }
            Placed::Bjt { col, row, pnp } => {
                let tag = if *pnp { "BD140 (PNP)" } else { "BD139 (NPN)" };
                let names = ["1: E (Emitter)", "2: C (Collector)", "3: B (Base)"];
                let ps = bjt_pins(*col, *row);
                ps.iter().position(|&x| x == h).map(|idx| format!("{tag} {}", names[idx]))
            }
            Placed::Button { col, .. } => {
                let names = ["Terminal 1A", "Terminal 1B", "Terminal 2A", "Terminal 2B"];
                let ps = button_pins(*col);
                ps.iter().position(|&x| x == h).map(|idx| names[idx].into())
            }
            Placed::Resistor { a, b, .. } => {
                if *a == h {
                    Some("Terminal 1".into())
                } else if *b == h {
                    Some("Terminal 2".into())
                } else {
                    None
                }
            }
            Placed::Capacitor { a, b, polarized, .. } => {
                if *a == h {
                    Some(if *polarized { "Cực dương (+)" } else { "Chân 1" }.into())
                } else if *b == h {
                    Some(if *polarized { "Cực âm (−)" } else { "Chân 2" }.into())
                } else {
                    None
                }
            }
            Placed::Supply { plus, minus, .. } => {
                if *plus == h {
                    Some("Supply +5V".into())
                } else if *minus == h {
                    Some("Supply GND".into())
                } else {
                    None
                }
            }
            Placed::Generator { out, gnd, .. } => {
                if *out == h {
                    Some("Signal OUT".into())
                } else if *gnd == h {
                    Some("Signal GND".into())
                } else {
                    None
                }
            }
            Placed::Probe { ch, .. } => Some(format!("Scope CH{ch}")),
            Placed::Wire { .. } => None,
        }
    }

    fn delete_part(&mut self, idx: Option<usize>) {
        if let Some(i) = idx {
            if i < self.board.parts.len() {
                let snap = self.board.clone();
                self.remember(snap);
                self.board.parts.remove(i);
                let shift_map = |m: &mut HashMap<usize, Vec2>| {
                    let old = std::mem::take(m);
                    for (k, v) in old {
                        if k < i { m.insert(k, v); }
                        else if k > i { m.insert(k - 1, v); }
                    }
                };
                shift_map(&mut self.supply_offs);
                shift_map(&mut self.gen_offs);
                if self.selected == Some(i) {
                    self.selected = None;
                } else if let Some(s) = self.selected {
                    if s > i {
                        self.selected = Some(s - 1);
                    }
                }
                if self.res_edit_idx == Some(i) {
                    self.res_edit_idx = None;
                }
                self.clear_all_drags();
                self.touch();
                self.status = "Đã xoá linh kiện.".into();
            }
        }
    }

    fn add_uno(&mut self, kind: crate::uno_view::ArduinoKind, offset: Option<Vec2>) {
        if !self.board.uno {
            self.board.uno = true;
            self.uno_kind = kind;
            if let Some(off) = offset { self.uno_offset = off; }
            self.active_uno = 0;
        } else if self.extra_unos.len() < 7 {
            let idx = self.extra_unos.len() + 1;
            let off = offset.unwrap_or_else(|| self.uno_offset + Vec2::new(24.0 * idx as f32, 220.0 * idx as f32));
            self.extra_unos.push(ExtraUno {
                kind,
                offset: off,
                code: self.uno_code.clone(),
                sim: None,
                err: String::new(),
            });
            self.active_uno = idx;
        } else {
            self.status = "Tối đa 8 bo Arduino trên bàn.".into();
            return;
        }
        self.code_open = true;
        self.uno_code_open = true;
        self.dirty_sol = true;
        self.status = format!("Đã thêm {} #{}.", kind.name(), self.active_uno + 1);
    }

    fn apply_uno_pins(&mut self) {
        let (Some(sim), Some(built)) = (&mut self.sim, &self.built) else { return };
        let mut any_changed = false;
        for &(ui, pin, pi) in &built.arduino {
            let (kind, uno) = if ui == 0 {
                (self.uno_kind, self.uno_sim.as_mut())
            } else {
                match self.extra_unos.get_mut(ui as usize - 1) {
                    Some(ex) => (ex.kind, ex.sim.as_mut()),
                    None => continue,
                }
            };
            let lp = if kind != crate::uno_view::ArduinoKind::Mega && (54..=61).contains(&pin) {
                (pin - 40) as usize
            } else {
                pin as usize
            };
            if let Some(uno) = uno {
                if lp < 70 {
                    let net_opt = sim.circuit.parts.get(pi).and_then(|p| match p {
                        orion_core::circuit::Part::Driver { net, .. } => Some(*net),
                        _ => None,
                    });
                    if uno.modes[lp] == 1 {
                        if let Some(servo_us) = uno.pin_servo_us[lp] {
                            any_changed |= sim.set_pwm(pi, Some((50.0, (servo_us / 20_000.0).clamp(0.01, 0.2), 5.0, 0.0)));
                        } else if let Some(duty) = uno.pin_pwm[lp] {
                            let freq = orion_core::uno_sim::UnoSim::pwm_freq(kind == crate::uno_view::ArduinoKind::Mega, lp);
                            any_changed |= sim.set_pwm(pi, Some((freq, (duty as f64) / 255.0, 5.0, 0.0)));
                        } else {
                            any_changed |= sim.set_pwm(pi, None);
                            let desired = match uno.pin_levels[lp] {
                                orion_core::logic::Logic::L1 => Some(5.0),
                                orion_core::logic::Logic::L0 => Some(0.0),
                                _ => None,
                            };
                            if let Some(orion_core::circuit::Part::Driver { volts, .. }) = sim.circuit.parts.get_mut(pi) {
                                if *volts != desired {
                                    *volts = desired;
                                    any_changed = true;
                                }
                            }
                        }
                    } else {
                        any_changed |= sim.set_pwm(pi, None);
                        if let Some(orion_core::circuit::Part::Driver { volts, .. }) = sim.circuit.parts.get_mut(pi) {
                            if volts.is_some() {
                                *volts = None;
                                any_changed = true;
                            }
                        }
                        if let Some(net) = net_opt {
                            let lv = self.sol.level.get(net).copied().unwrap_or(orion_core::logic::Logic::Z);
                            uno.pin_inputs[lp] = lv == orion_core::logic::Logic::L1;
                            if (54..=69).contains(&pin) {
                                let v = if self.sol.floating.get(net).copied().unwrap_or(true) {
                                    0.0
                                } else {
                                    self.sol.v.get(net).copied().unwrap_or(0.0)
                                };
                                uno.analog_in[(pin - 54) as usize] = ((v / 5.0) * 1023.0).clamp(0.0, 1023.0).round();
                            }
                        }
                    }
                }
            }
        }
        // Phát các xung song song (LiquidCrystal 4-bit / shiftOut) nếu có
        let mut pin_batches: Vec<Vec<(usize, orion_core::logic::Logic)>> = Vec::new();
        for ui in 0..8u8 {
            let (kind, uno) = if ui == 0 {
                (self.uno_kind, self.uno_sim.as_mut())
            } else {
                match self.extra_unos.get_mut(ui as usize - 1) {
                    Some(ex) => (ex.kind, ex.sim.as_mut()),
                    None => continue,
                }
            };
            let Some(uno) = uno else { continue };
            if uno.pin_tx_queue.is_empty() {
                continue;
            }
            let mut pin_to_part: std::collections::HashMap<usize, usize> = std::collections::HashMap::new();
            for &(aui, pin, pi) in &built.arduino {
                if aui != ui { continue; }
                let lp = if kind != crate::uno_view::ArduinoKind::Mega && (54..=61).contains(&pin) {
                    (pin - 40) as usize
                } else {
                    pin as usize
                };
                pin_to_part.insert(lp, pi);
            }
            for step in std::mem::take(&mut uno.pin_tx_queue) {
                let mut mapped = Vec::with_capacity(step.len());
                for (lp, lv) in step {
                    if let Some(&pi) = pin_to_part.get(&lp) {
                        mapped.push((pi, lv));
                    }
                }
                if !mapped.is_empty() {
                    pin_batches.push(mapped);
                }
            }
        }
        if !pin_batches.is_empty() {
            for step in pin_batches {
                for (pi, lv) in step {
                    let v = match lv {
                        orion_core::logic::Logic::L1 => Some(5.0),
                        orion_core::logic::Logic::L0 => Some(0.0),
                        _ => None,
                    };
                    if let Some(orion_core::circuit::Part::Driver { volts, .. }) = sim.circuit.parts.get_mut(pi) {
                        *volts = v;
                    }
                }
                sim.resolve();
            }
            any_changed = true;
        }
        // Phát các xung I2C đã xếp hàng từ Wire / LiquidCrystal_I2C lên cặp chân SDA/SCL thật
        let mut i2c_batches: Vec<(usize, usize, Vec<(bool, bool)>)> = Vec::new();
        for ui in 0..8u8 {
            let (kind, uno) = if ui == 0 {
                (self.uno_kind, self.uno_sim.as_mut())
            } else {
                match self.extra_unos.get_mut(ui as usize - 1) {
                    Some(ex) => (ex.kind, ex.sim.as_mut()),
                    None => continue,
                }
            };
            let Some(uno) = uno else { continue };
            if uno.i2c_tx_queue.is_empty() {
                continue;
            }
            let (sda_lp, scl_lp) = orion_core::uno_sim::UnoSim::i2c_pins(kind == crate::uno_view::ArduinoKind::Mega);
            let mut sda_pi = None;
            let mut scl_pi = None;
            for &(aui, pin, pi) in &built.arduino {
                if aui != ui { continue; }
                let lp = if kind != crate::uno_view::ArduinoKind::Mega && (54..=61).contains(&pin) {
                    (pin - 40) as usize
                } else {
                    pin as usize
                };
                if lp == sda_lp { sda_pi = Some(pi); }
                if lp == scl_lp { scl_pi = Some(pi); }
            }
            let q = std::mem::take(&mut uno.i2c_tx_queue);
            if let (Some(sp), Some(cp)) = (sda_pi, scl_pi) {
                i2c_batches.push((sp, cp, q));
            }
        }
        if !i2c_batches.is_empty() {
            for (sda_pi, scl_pi, q) in i2c_batches {
                for (sda_hi, scl_hi) in q {
                    if let Some(orion_core::circuit::Part::Driver { volts, .. }) = sim.circuit.parts.get_mut(sda_pi) {
                        *volts = if sda_hi { None } else { Some(0.0) };
                    }
                    if let Some(orion_core::circuit::Part::Driver { volts, .. }) = sim.circuit.parts.get_mut(scl_pi) {
                        *volts = if scl_hi { None } else { Some(0.0) };
                    }
                    sim.resolve();
                }
            }
            self.sol = sim.sol.clone();
        } else if any_changed {
            sim.resolve();
            if sim.has_pwm() && !sim.probes.is_empty() && sim.trace.len() <= 4 {
                sim.warm_up(self.scope_ms / 1000.0 * 10.0, 800.0);
            }
            self.sol = sim.sol.clone();
            sim.apply_avg_to_sol(&mut self.sol);
        } else if !sim.has_pwm() {
            sim.resolve();
            self.sol = sim.sol.clone();
        }

        // Cập nhật ngay đầu vào số/tương tự sau khi resolve để hai Arduino giao tiếp không bị trễ 1 khung hình
        for &(ui, pin, pi) in &built.arduino {
            let (kind, uno) = if ui == 0 {
                (self.uno_kind, self.uno_sim.as_mut())
            } else {
                match self.extra_unos.get_mut(ui as usize - 1) {
                    Some(ex) => (ex.kind, ex.sim.as_mut()),
                    None => continue,
                }
            };
            let lp = if kind != crate::uno_view::ArduinoKind::Mega && (54..=61).contains(&pin) {
                (pin - 40) as usize
            } else {
                pin as usize
            };
            if let Some(uno) = uno {
                if lp < 70 && uno.modes[lp] != 1 {
                    if let Some(orion_core::circuit::Part::Driver { net, .. }) = sim.circuit.parts.get(pi) {
                        let lv = self.sol.level.get(*net).copied().unwrap_or(orion_core::logic::Logic::Z);
                        uno.pin_inputs[lp] = lv == orion_core::logic::Logic::L1;
                        if (54..=69).contains(&pin) {
                            let v = if self.sol.floating.get(*net).copied().unwrap_or(true) {
                                0.0
                            } else {
                                self.sol.v.get(*net).copied().unwrap_or(0.0)
                            };
                            uno.analog_in[(pin - 54) as usize] = ((v / 5.0) * 1023.0).clamp(0.0, 1023.0).round();
                        }
                    }
                }
            }
        }

        // Định tuyến UART phần cứng và SoftwareSerial giữa các bo Arduino (nối dây TX -> RX)
        let mut ard_nets: std::collections::HashMap<(u8, u8), usize> = std::collections::HashMap::new();
        for &(ui, pin, pi) in &built.arduino {
            if let Some(orion_core::circuit::Part::Driver { net, .. } | orion_core::circuit::Part::Gpio { net, .. }) = sim.circuit.parts.get(pi) {
                ard_nets.insert((ui, pin), *net);
            }
        }
        let _ = &built.arduino_gnd;
        self.apply_l298n();
        self.apply_hcsr04();
        let to_board_pin = |kind: crate::uno_view::ArduinoKind, lp: usize| -> u8 {
            if kind != crate::uno_view::ArduinoKind::Mega && (14..=21).contains(&lp) {
                (lp + 40) as u8
            } else {
                lp as u8
            }
        };
        let n_unos = 1 + self.extra_unos.len();
        let mut pending: Vec<(usize, u8, u32)> = Vec::new();
        for src_ui in 0..n_unos {
            let (kind, src_uno) = if src_ui == 0 {
                (self.uno_kind, self.uno_sim.as_mut())
            } else {
                match self.extra_unos.get_mut(src_ui - 1) {
                    Some(e) => (e.kind, e.sim.as_mut()),
                    None => continue,
                }
            };
            let Some(src) = src_uno else { continue };
            for port in 0..4 {
                if port > 0 && !src.is_mega {
                    continue;
                }
                let (tx_pin, _) = orion_core::uno_sim::UnoSim::uart_pins(port);
                let Some(&tx_net) = ard_nets.get(&(src_ui as u8, to_board_pin(kind, tx_pin))) else {
                    src.uart[port].tx_queue.clear();
                    continue;
                };
                while let Some((b, baud)) = src.uart[port].tx_queue.pop_front() {
                    pending.push((tx_net, b, baud));
                }
            }
            for su in &mut src.soft_uarts {
                let Some(&tx_net) = ard_nets.get(&(src_ui as u8, to_board_pin(kind, su.tx_pin))) else {
                    su.port.tx_queue.clear();
                    continue;
                };
                while let Some((b, baud)) = su.port.tx_queue.pop_front() {
                    pending.push((tx_net, b, baud));
                }
            }
        }
        for (tx_net, b, tx_baud) in pending {
            for dst_ui in 0..n_unos {
                let (kind, dst_uno) = if dst_ui == 0 {
                    (self.uno_kind, self.uno_sim.as_mut())
                } else {
                    match self.extra_unos.get_mut(dst_ui - 1) {
                        Some(e) => (e.kind, e.sim.as_mut()),
                        None => continue,
                    }
                };
                let Some(dst) = dst_uno else { continue };
                for port in 0..4 {
                    if port > 0 && !dst.is_mega {
                        continue;
                    }
                    let (_, rx_pin) = orion_core::uno_sim::UnoSim::uart_pins(port);
                    if ard_nets.get(&(dst_ui as u8, to_board_pin(kind, rx_pin))) == Some(&tx_net) {
                        dst.uart_receive_byte(port, b, tx_baud);
                    }
                }
                for si in 0..dst.soft_uarts.len() {
                    let rx_pin = dst.soft_uarts[si].rx_pin;
                    if ard_nets.get(&(dst_ui as u8, to_board_pin(kind, rx_pin))) == Some(&tx_net) {
                        dst.soft_uart_receive_byte(si, b, tx_baud);
                    }
                }
            }
        }
    }


    pub fn import_arduino_lib_zip(&mut self, zip_path: &std::path::Path) -> Result<String, String> {
        if !zip_path.is_file() {
            return Err("Không tìm thấy file .zip đã chọn.".into());
        }
        let stamp = std::time::SystemTime::now()
            .duration_since(std::time::UNIX_EPOCH)
            .map(|d| d.as_nanos())
            .unwrap_or(0);
        let tmp_dir = std::env::temp_dir().join(format!("orion_ard_lib_{}_{}", std::process::id(), stamp));
        std::fs::create_dir_all(&tmp_dir).map_err(|e| format!("Không tạo được thư mục tạm: {e}"))?;

        let src_esc = zip_path.to_string_lossy().replace('\'', "''");
        let dst_esc = tmp_dir.to_string_lossy().replace('\'', "''");
        let ps_cmd = format!(
            "Expand-Archive -LiteralPath '{src_esc}' -DestinationPath '{dst_esc}' -Force"
        );
        let out = std::process::Command::new("powershell")
            .args(["-NoProfile", "-Command", &ps_cmd])
            .output();
        let res = match out {
            Ok(o) if o.status.success() => {
                let fallback = zip_path
                    .file_stem()
                    .and_then(|s| s.to_str())
                    .unwrap_or("ArduinoLib");
                orion_core::uno_sim::ArduinoLib::from_dir(fallback, &tmp_dir)
            }
            Ok(o) => {
                let err = String::from_utf8_lossy(&o.stderr).trim().to_string();
                Err(if err.is_empty() {
                    "Giải nén file .zip thất bại.".into()
                } else {
                    format!("Giải nén file .zip thất bại: {err}")
                })
            }
            Err(e) => Err(format!("Không chạy được PowerShell để giải nén .zip: {e}")),
        };
        let _ = std::fs::remove_dir_all(&tmp_dir);
        let lib = res?;
        let name = lib.name.clone();
        if let Some(slot) = self
            .arduino_libs
            .iter_mut()
            .find(|l| l.name.eq_ignore_ascii_case(&name))
        {
            *slot = lib;
        } else {
            self.arduino_libs.push(lib);
        }
        Ok(name)
    }

    fn load_sandbox_uno_idx_inner(&mut self, ui: usize, apply: bool) {
        if ui == 0 {
            self.uno_err.clear();
            let is_mega = self.uno_kind == crate::uno_view::ArduinoKind::Mega;
            match orion_core::uno_sim::UnoSim::new_with_libs(&self.uno_code, is_mega, &self.arduino_libs) {
                Ok(u) => {
                    self.uno_sim = Some(u);
                    if apply { self.apply_uno_pins(); }
                    self.status = format!("{} #1 đang chạy.", self.uno_kind.name());
                }
                Err(e) => {
                    self.uno_sim = None;
                    self.uno_err = format!("Lỗi code Arduino: {e}");
                }
            }
        } else if let Some(ex) = self.extra_unos.get_mut(ui - 1) {
            ex.err.clear();
            let is_mega = ex.kind == crate::uno_view::ArduinoKind::Mega;
            let name = ex.kind.name();
            match orion_core::uno_sim::UnoSim::new_with_libs(&ex.code, is_mega, &self.arduino_libs) {
                Ok(u) => {
                    ex.sim = Some(u);
                    if apply { self.apply_uno_pins(); }
                    self.status = format!("{name} #{} đang chạy.", ui + 1);
                }
                Err(e) => {
                    ex.sim = None;
                    ex.err = format!("Lỗi code Arduino: {e}");
                }
            }
        }
    }

    fn load_sandbox_uno_idx(&mut self, ui: usize) {
        self.load_sandbox_uno_idx_inner(ui, true);
    }

    fn load_sandbox_uno(&mut self) {
        self.load_sandbox_uno_idx_inner(0, false);
        for ui in 1..=self.extra_unos.len() {
            self.load_sandbox_uno_idx_inner(ui, false);
        }
        self.apply_uno_pins();
    }

    fn delete_uno(&mut self, ui: usize) {
        let total = (self.board.uno as usize) + self.extra_unos.len();
        if ui >= total { return; }
        let snap = self.board.clone();
        let shift = |h: &mut Hole| -> bool {
            if let Hole::Arduino { board, .. } = h {
                let k = *board as usize;
                if k == ui { return true; }
                if k > ui { *board -= 1; }
            }
            false
        };
        let mut removed_any = false;
        self.board.parts.retain_mut(|p| {
            let kill = match p {
                Placed::Wire { a, b, .. } | Placed::Resistor { a, b, .. } | Placed::Capacitor { a, b, .. } => shift(a) | shift(b),
                Placed::Led { anode: a, cathode: b, .. }
                | Placed::Diode { anode: a, cathode: b, .. }
                | Placed::Supply { plus: a, minus: b, .. }
                | Placed::Generator { out: a, gnd: b, .. } => shift(a) | shift(b),
                Placed::Probe { hole: a, .. } => shift(a),
                _ => false,
            };
            if kill { removed_any = true; }
            !kill
        });
        if removed_any { self.remember(snap); }
        if ui == 0 {
            if self.extra_unos.is_empty() {
                self.board.uno = false;
                self.uno_sim = None;
                self.uno_code_open = false;
                if !self.board.de2 {
                    self.code_open = false;
                }
            } else {
                let n = self.extra_unos.remove(0);
                self.uno_kind = n.kind;
                self.uno_offset = n.offset;
                self.uno_code = n.code;
                self.uno_sim = n.sim;
                self.uno_err = n.err;
            }
        } else {
            self.extra_unos.remove(ui - 1);
        }
        self.active_uno = self.active_uno.min((self.board.uno as usize + self.extra_unos.len()).saturating_sub(1));
        self.sel_uno = None;
        self.selected = None;
        self.pending = None;
        self.pending_bends.clear();
        self.touch();
        self.status = format!("Đã xoá Arduino Uno #{} khỏi bàn.", ui + 1);
    }

    fn delete_kit(&mut self, ki: usize) {
        let total = (self.board.de2 as usize) + self.extra_fpga.len();
        if ki >= total { return; }
        let snap = self.board.clone();
        let shift = |h: &mut Hole| -> bool {
            if let Hole::De2 { bank, .. } = h {
                let k = (*bank / 2) as usize;
                if k == ki { return true; }
                if k > ki { *bank -= 2; }
            }
            false
        };
        let mut removed_any = false;
        self.board.parts.retain_mut(|p| {
            let kill = match p {
                Placed::Wire { a, b, .. } | Placed::Resistor { a, b, .. } | Placed::Capacitor { a, b, .. } => shift(a) | shift(b),
                Placed::Led { anode: a, cathode: b, .. }
                | Placed::Diode { anode: a, cathode: b, .. }
                | Placed::Supply { plus: a, minus: b, .. }
                | Placed::Generator { out: a, gnd: b, .. } => shift(a) | shift(b),
                Placed::Probe { hole: a, .. } => shift(a),
                _ => false,
            };
            if kill { removed_any = true; }
            !kill
        });
        if removed_any { self.remember(snap); }
        if ki == 0 {
            self.cosim = None;
            self.co_rx = None;
            if self.extra_fpga.is_empty() {
                self.board.de2 = false;
                self.sv_sim = None;
                if self.board.uno {
                    self.uno_code_open = true;
                } else {
                    self.code_open = false;
                }
            } else {
                let n = self.extra_fpga.remove(0);
                self.fpga_board = n.kind;
                self.de2_offset = n.offset;
                self.fpga_code = n.code;
                self.lab5_inputs = n.inputs;
                self.lab5_outs = n.outs;
                self.sv_sim = n.sv_sim;
                self.co_err = n.err;
            }
        } else {
            self.extra_fpga.remove(ki - 1);
        }
        self.active_fpga = self.active_fpga.min((self.board.de2 as usize + self.extra_fpga.len()).saturating_sub(1));
        self.sel_kit = None;
        self.selected = None;
        self.pending = None;
        self.pending_bends.clear();
        self.touch();
        self.status = format!("Đã xoá Kit FPGA #{} khỏi bàn.", ki + 1);
    }

    fn is_board_hidden(&self, bi: usize) -> bool {
        self.hidden_boards.get(bi).copied().unwrap_or(false)
    }

    fn set_board_hidden(&mut self, bi: usize, hidden: bool) {
        if bi >= self.hidden_boards.len() {
            self.hidden_boards.resize(bi + 1, false);
        }
        self.hidden_boards[bi] = hidden;
    }

    fn delete_board(&mut self, bi: usize) {
        if bi > self.extra_boards.len() || self.is_board_hidden(bi) {
            return;
        }
        let snap = self.board.clone();
        let doomed: Vec<usize> = (0..self.board.parts.len())
            .filter(|&i| {
                self.board
                    .holes_of(&self.board.parts[i], &self.lib)
                    .is_ok_and(|hs| hs.iter().any(|h| h.board_idx().is_some_and(|b| b as usize == bi)))
            })
            .collect();
        if !doomed.is_empty() {
            self.remember(snap);
        }
        for i in doomed.into_iter().rev() {
            self.board.parts.remove(i);
        }
        self.set_board_hidden(bi, true);
        self.sel_board = None;
        self.selected = None;
        self.pending = None;
        self.pending_bends.clear();
        self.clear_all_drags();
        self.touch();
        self.status = format!("Đã xoá Breadboard #{} cùng linh kiện trên nó.", bi + 1);
    }

    fn clear_all_drags(&mut self) {
        self.drag = None;
        self.drag_part = None;
        self.drag_free = None;
        self.drag_bb = None;
        self.box_select = None;
        self.paste_preview = false;
        self.de2_drag = None;
        self.uno_drag = None;
        self.drag_l298n = None;
        self.drag_motor = None;
        self.drag_servo = None;
        self.drag_hcsr04 = None;
        self.drag_scope = None;
        self.drag_supply_bench = None;
        self.drag_gen_bench = None;
        self.palette_drag = None;
        self.palette_drag_fpga = None;
        self.palette_drag_bb = false;
        self.palette_drag_uno = None;
        self.palette_drag_l298n = false;
        self.palette_drag_motor = false;
        self.palette_drag_servo = false;
        self.palette_drag_hcsr04 = false;
        self.palette_drag_scope = false;
        self.palette_drag_supply = false;
        self.palette_drag_gen = false;
    }

    fn clear_all_selections(&mut self) {
        self.selected = None;
        self.sel_free = None;
        self.multi_selected.clear();
        self.multi_selected_free.clear();
        self.multi_selected_boards.clear();
        self.multi_selected_fpgas.clear();
        self.multi_selected_unos.clear();
        self.multi_selected_l298n.clear();
        self.multi_selected_motors.clear();
        self.multi_selected_servos.clear();
        self.multi_selected_hcsr04s.clear();
        self.multi_selected_voms.clear();
        self.multi_selected_scopes.clear();
        self.multi_selected_supplies.clear();
        self.multi_selected_gens.clear();
        self.sel_board = None;
        self.sel_kit = None;
        self.sel_uno = None;
        self.sel_l298n = None;
        self.sel_motor = None;
        self.sel_servo = None;
        self.sel_hcsr04 = None;
        self.sel_vom = None;
        self.sel_scope = None;
        self.sel_supply_bench = None;
        self.sel_gen_bench = None;
    }

    fn rot_vec(v: Vec2, rot: u8) -> Vec2 {
        match rot & 3 {
            1 => Vec2::new(-v.y, v.x),
            2 => Vec2::new(-v.x, -v.y),
            3 => Vec2::new(v.y, -v.x),
            _ => v,
        }
    }

    fn free_part_pin_offsets(kind: &orion_core::breadboard::FreePartKind, lib: &IcLib) -> Vec<Vec2> {
        match kind {
            orion_core::breadboard::FreePartKind::Resistor { .. }
            | orion_core::breadboard::FreePartKind::Diode { .. } => {
                vec![Vec2::new(0.0, -2.0), Vec2::new(0.0, 2.0)]
            }
            orion_core::breadboard::FreePartKind::Led { .. }
            | orion_core::breadboard::FreePartKind::Capacitor { .. } => {
                vec![Vec2::new(-0.5, 0.0), Vec2::new(0.5, 0.0)]
            }
            orion_core::breadboard::FreePartKind::Pot { .. } => {
                vec![Vec2::new(-1.0, 0.0), Vec2::new(0.0, 0.0), Vec2::new(1.0, 0.0)]
            }
            orion_core::breadboard::FreePartKind::Button { .. } => {
                vec![
                    Vec2::new(-1.0, -1.0),
                    Vec2::new(1.0, -1.0),
                    Vec2::new(-1.0, 1.0),
                    Vec2::new(1.0, 1.0),
                ]
            }
            orion_core::breadboard::FreePartKind::Dip { positions, .. } => {
                let n = (*positions as usize) * 2;
                let half = *positions as usize;
                let cx = (half.saturating_sub(1)) as f32 * 0.5;
                (0..n)
                    .map(|i| {
                        if i < half {
                            Vec2::new(i as f32 - cx, 1.5)
                        } else {
                            Vec2::new((n - 1 - i) as f32 - cx, -1.5)
                        }
                    })
                    .collect()
            }
            orion_core::breadboard::FreePartKind::Ic { kind } => {
                let n = lib.get(kind).map(|ic| ic.n_pins()).unwrap_or(14);
                if n == 3 {
                    return (0..3).map(|i| Vec2::new(i as f32 - 1.0, 0.0)).collect();
                }
                let half = n / 2;
                let cx = (half.saturating_sub(1)) as f32 * 0.5;
                (0..n)
                    .map(|i| {
                        if i < half {
                            Vec2::new(i as f32 - cx, 1.5)
                        } else {
                            Vec2::new((n - 1 - i) as f32 - cx, -1.5)
                        }
                    })
                    .collect()
            }
            orion_core::breadboard::FreePartKind::SevenSeg { .. } => {
                let mut v = Vec::with_capacity(10);
                for i in 0..5 {
                    v.push(Vec2::new(i as f32 - 2.0, 2.5));
                }
                for i in 0..5 {
                    v.push(Vec2::new(i as f32 - 2.0, -2.5));
                }
                v
            }
            orion_core::breadboard::FreePartKind::Lcd { size, .. } => {
                let y = if *size == LcdSize::C20x4 { -4.2 } else { -2.0 };
                (0..16).map(|i| Vec2::new(i as f32 - 7.5, y)).collect()
            }
            orion_core::breadboard::FreePartKind::LcdI2c { size, .. } => {
                // 4 chân male thò ra bên trái xếp dọc: GND, VCC, SDA, SCL
                let x = if *size == LcdSize::C20x4 { -11.5 } else { -9.4 };
                (0..4).map(|i| Vec2::new(x, i as f32 - 1.5)).collect()
            }
            orion_core::breadboard::FreePartKind::Bjt { .. } => {
                vec![Vec2::new(-1.0, 1.0), Vec2::new(0.0, 1.0), Vec2::new(1.0, 1.0)]
            }
        }
    }

    fn free_part_pin_world(
        fp: &orion_core::breadboard::FreePart,
        pin: u8,
        pitch: f32,
        lib: &IcLib,
    ) -> Option<Vec2> {
        let offs = Self::free_part_pin_offsets(&fp.kind, lib);
        offs.get(pin as usize)
            .map(|&o| Vec2::new(fp.x, fp.y) + Self::rot_vec(o, fp.rot) * pitch)
    }

    fn free_part_pin_label(&self, id: u16, pin: u8) -> Option<String> {
        let fp = self.board.free_parts.iter().find(|f| f.id == id)?;
        match &fp.kind {
            orion_core::breadboard::FreePartKind::Resistor { .. } => {
                Some(if pin == 0 { "Terminal 1".into() } else { "Terminal 2".into() })
            }
            orion_core::breadboard::FreePartKind::Capacitor { polarized, .. } => {
                if *polarized {
                    Some(if pin == 0 { "Cực dương (+)".into() } else { "Cực âm (−)".into() })
                } else {
                    Some(if pin == 0 { "Chân 1".into() } else { "Chân 2".into() })
                }
            }
            orion_core::breadboard::FreePartKind::Led { .. }
            | orion_core::breadboard::FreePartKind::Diode { .. } => {
                Some(if pin == 0 { "Anode (+)".into() } else { "Cathode (−)".into() })
            }
            orion_core::breadboard::FreePartKind::Pot { .. } => Some(match pin {
                0 => "Terminal 1".into(),
                1 => "Wiper".into(),
                _ => "Terminal 2".into(),
            }),
            orion_core::breadboard::FreePartKind::Button { .. } => {
                let names = ["Terminal 1A", "Terminal 1B", "Terminal 2A", "Terminal 2B"];
                names.get(pin as usize).map(|s| (*s).into())
            }
            orion_core::breadboard::FreePartKind::Dip { positions, .. } => {
                let n = (*positions as usize) * 2;
                let p = pin as usize + 1;
                let sw = if p <= *positions as usize { p } else { n + 1 - p };
                Some(format!("DIP SW {sw}"))
            }
            orion_core::breadboard::FreePartKind::Ic { kind } => {
                let ic = self.lib.get(kind)?;
                let pn = pin as usize + 1;
                let pd = ic.pin_by_n(pn)?;
                Some(format!("{kind} · Pin {pn}: {}", pd.name))
            }
            orion_core::breadboard::FreePartKind::SevenSeg { common_anode, .. } => {
                let com = if *common_anode { "COM (+)" } else { "COM (−)" };
                let names = ["g", "f", com, "a", "b", "e", "d", com, "c", "DP"];
                names.get(pin as usize).map(|s| format!("7-Seg: {s}"))
            }
            orion_core::breadboard::FreePartKind::Lcd { size, .. } => {
                let names = [
                    "1: VSS (GND)", "2: VDD (5V)", "3: V0", "4: RS", "5: RW", "6: E",
                    "7: D0", "8: D1", "9: D2", "10: D3", "11: D4", "12: D5", "13: D6", "14: D7",
                    "15: A (LED+)", "16: K (LED-)",
                ];
                names.get(pin as usize).map(|s| format!("{} {s}", size.label()))
            }
            orion_core::breadboard::FreePartKind::LcdI2c { size, .. } => {
                let names = ["1: GND", "2: VCC (5V)", "3: SDA", "4: SCL"];
                names.get(pin as usize).map(|s| format!("{} I2C {s}", size.label()))
            }
            orion_core::breadboard::FreePartKind::Bjt { pnp } => {
                let tag = if *pnp { "BD140 (PNP)" } else { "BD139 (NPN)" };
                let names = ["1: E (Emitter)", "2: C (Collector)", "3: B (Base)"];
                names.get(pin as usize).map(|s| format!("{tag} {s}"))
            }
        }
    }

    fn tool_to_free_kind(&self, t: Tool) -> Option<orion_core::breadboard::FreePartKind> {
        use orion_core::breadboard::FreePartKind;
        match t {
            Tool::Resistor => Some(FreePartKind::Resistor { ohms: self.ohms }),
            Tool::CapNonPol => Some(FreePartKind::Capacitor { farads: self.cap_nonpol_f, polarized: false }),
            Tool::CapPol => Some(FreePartKind::Capacitor { farads: self.cap_pol_f, polarized: true }),
            Tool::Led => Some(FreePartKind::Led { color: self.led_color }),
            Tool::Diode => Some(FreePartKind::Diode { vf: self.diode_vf, vz: None }),
            Tool::Zener => Some(FreePartKind::Diode { vf: self.diode_vf, vz: Some(self.zener_vz) }),
            Tool::Button => Some(FreePartKind::Button { pressed: false }),
            Tool::Pot => Some(FreePartKind::Pot { ohms: 10_000.0, pos: 0.5 }),
            Tool::Dip => Some(FreePartKind::Dip { positions: self.dip_pos, on: vec![false; self.dip_pos as usize] }),
            Tool::Ic => Some(FreePartKind::Ic { kind: self.ic_kind.clone() }),
            Tool::SevenSeg => Some(FreePartKind::SevenSeg { color: self.led_color, common_anode: true }),
            Tool::Lcd => Some(FreePartKind::Lcd { size: LcdSize::C16x2, color: self.lcd_color }),
            Tool::LcdI2c => Some(FreePartKind::LcdI2c {
                addr: 0x27,
                size: LcdSize::C16x2,
                color: self.lcd_color,
                contrast: default_lcd_i2c_contrast(),
            }),
            Tool::Lcd2004 => Some(FreePartKind::Lcd { size: LcdSize::C20x4, color: self.lcd_color }),
            Tool::Lcd2004I2c => Some(FreePartKind::LcdI2c {
                addr: 0x27,
                size: LcdSize::C20x4,
                color: self.lcd_color,
                contrast: default_lcd_i2c_contrast(),
            }),
            Tool::BjtNpn => Some(FreePartKind::Bjt { pnp: false }),
            Tool::BjtPnp => Some(FreePartKind::Bjt { pnp: true }),
            _ => None,
        }
    }

    fn drop_free_part(&mut self, t: Tool, world_pos: Vec2) -> bool {
        let Some(kind) = self.tool_to_free_kind(t) else {
            return false;
        };
        let snap = self.board.clone();
        let next_id = self.board.free_parts.iter().map(|f| f.id + 1).max().unwrap_or(0);
        self.board.free_parts.push(orion_core::breadboard::FreePart {
            id: next_id,
            kind,
            x: world_pos.x,
            y: world_pos.y,
            rot: self.place_rot & 3,
        });
        self.remember(snap);
        self.clear_all_selections();
        self.tool = Tool::Select;
        self.pending = None;
        self.pending_bends.clear();
        self.touch();
        self.status = format!("Đã đặt {} ngoài breadboard (có thể nối dây thẳng vào chân hoặc bấm R để xoay).", Self::tool_short_name(t));
        true
    }

    fn free_snap_placed(&self, fid: u16, h: Hole) -> Option<Placed> {
        use orion_core::breadboard::FreePartKind as K;
        let fp = self.board.free_parts.iter().find(|f| f.id == fid)?;
        match &fp.kind {
            K::Resistor { ohms } => {
                let b = Self::default_second_hole(Tool::Resistor, h, fp.rot)?;
                Some(Placed::Resistor { a: h, b, ohms: *ohms })
            }
            K::Capacitor { farads, polarized } => {
                let t = if *polarized { Tool::CapPol } else { Tool::CapNonPol };
                let b = Self::default_second_hole(t, h, fp.rot)?;
                Some(Placed::Capacitor { a: h, b, farads: *farads, polarized: *polarized })
            }
            K::Led { color } => {
                let b = Self::default_second_hole(Tool::Led, h, fp.rot)?;
                Some(Placed::Led { anode: h, cathode: b, color: *color })
            }
            K::Diode { vf, vz } => {
                let t = if vz.is_some() { Tool::Zener } else { Tool::Diode };
                let b = Self::default_second_hole(t, h, fp.rot)?;
                Some(Placed::Diode { anode: h, cathode: b, vf: *vf, vz: *vz })
            }
            _ => {
                let (mut pl, _) = fp.template(&self.lib)?;
                let flip = fp.rot >= 2;
                if let Placed::Ic { flip: f, .. } | Placed::Dip { flip: f, .. } = &mut pl {
                    *f = flip;
                }
                let pins = orion_core::breadboard::ordered_pins(&pl, &self.lib)?;
                let tmp = Board { parts: vec![pl], ..Default::default() };
                tmp.preview_translate_part(0, *pins.first()?, h).ok()
            }
        }
    }

    fn snap_free_to_board(&mut self, fid: u16, placed: Placed) -> Result<(), String> {
        let new_pins = orion_core::breadboard::ordered_pins(&placed, &self.lib)
            .ok_or_else(|| "Không xác định được chân linh kiện.".to_string())?;
        let snap = self.board.clone();
        let mut next = self.board.clone();
        next.free_parts.retain(|f| f.id != fid);
        let idx = next.add(placed, &self.lib)?;
        for part in next.parts.iter_mut() {
            if let Placed::Wire { a, b, .. } = part {
                for h in [a, b] {
                    if let Hole::Free { id, pin } = *h {
                        if id == fid {
                            if let Some(nh) = new_pins.get(pin as usize) {
                                *h = *nh;
                            }
                        }
                    }
                }
            }
        }
        let mut keep_idx = idx;
        let mut i = 0usize;
        next.parts.retain(|p| {
            let drop = matches!(p, Placed::Wire { a, b, .. } if a == b);
            if drop && i < idx {
                keep_idx -= 1;
            }
            i += 1;
            !drop
        });
        self.board = next;
        self.remember(snap);
        self.sel_free = None;
        self.selected = Some(keep_idx);
        self.touch();
        Ok(())
    }

    fn placed_to_free(
        part: &Placed,
        geo: &bb_geo::Geo,
    ) -> Option<(orion_core::breadboard::FreePartKind, u8)> {
        use orion_core::breadboard::FreePartKind as K;
        let rot_from_vertical = |h0: Hole, h1: Hole| -> u8 {
            let (x0, y0) = geo.pos(h0);
            let (x1, y1) = geo.pos(h1);
            let dx = x1 - x0;
            let dy = y1 - y0;
            if dx.abs() > dy.abs() {
                if dx < 0.0 { 1 } else { 3 }
            } else if dy >= 0.0 {
                0
            } else {
                2
            }
        };
        let rot_from_horizontal = |h0: Hole, h1: Hole| -> u8 {
            let (x0, y0) = geo.pos(h0);
            let (x1, y1) = geo.pos(h1);
            let dx = x1 - x0;
            let dy = y1 - y0;
            if dx.abs() >= dy.abs() {
                if dx >= 0.0 { 0 } else { 2 }
            } else if dy >= 0.0 {
                1
            } else {
                3
            }
        };
        match part {
            Placed::Resistor { a, b, ohms } => Some((K::Resistor { ohms: *ohms }, rot_from_vertical(*a, *b))),
            Placed::Capacitor { a, b, farads, polarized } => Some((K::Capacitor { farads: *farads, polarized: *polarized }, rot_from_horizontal(*a, *b))),
            Placed::Led { anode, cathode, color } => Some((K::Led { color: *color }, rot_from_horizontal(*anode, *cathode))),
            Placed::Diode { anode, cathode, vf, vz } => Some((K::Diode { vf: *vf, vz: *vz }, rot_from_vertical(*anode, *cathode))),
            Placed::Button { pressed, .. } => Some((K::Button { pressed: *pressed }, 0)),
            Placed::Pot { ohms, pos, .. } => Some((K::Pot { ohms: *ohms, pos: *pos }, 0)),
            Placed::Dip { positions, flip, on, .. } => Some((K::Dip { positions: *positions, on: on.clone() }, if *flip { 2 } else { 0 })),
            Placed::Ic { kind, flip, .. } => Some((K::Ic { kind: kind.clone() }, if *flip { 2 } else { 0 })),
            Placed::SevenSeg { color, common_anode, .. } => Some((K::SevenSeg { color: *color, common_anode: *common_anode }, 0)),
            Placed::Lcd { size, color, .. } => Some((K::Lcd { size: *size, color: *color }, 0)),
            Placed::LcdI2c { addr, size, color, contrast, .. } => Some((
                K::LcdI2c {
                    addr: *addr,
                    size: *size,
                    color: *color,
                    contrast: *contrast,
                },
                0,
            )),
            Placed::Bjt { pnp, .. } => Some((K::Bjt { pnp: *pnp }, 0)),
            Placed::Wire { .. } | Placed::Supply { .. } | Placed::Generator { .. } | Placed::Probe { .. } => None,
        }
    }

    fn detach_part_to_free(&mut self, idx: usize, world_pos: Vec2, geo: &bb_geo::Geo) -> Option<u16> {
        let part = self.board.parts.get(idx)?;
        let (kind, rot) = Self::placed_to_free(part, geo)?;
        let snap = self.board.clone();
        self.board.parts.remove(idx);
        let shift_map = |m: &mut HashMap<usize, Vec2>| {
            let old = std::mem::take(m);
            for (k, v) in old {
                if k < idx {
                    m.insert(k, v);
                } else if k > idx {
                    m.insert(k - 1, v);
                }
            }
        };
        shift_map(&mut self.supply_offs);
        shift_map(&mut self.gen_offs);
        if self.res_edit_idx == Some(idx) {
            self.res_edit_idx = None;
        } else if let Some(ri) = self.res_edit_idx {
            if ri > idx {
                self.res_edit_idx = Some(ri - 1);
            }
        }
        let next_id = self.board.free_parts.iter().map(|f| f.id + 1).max().unwrap_or(0);
        self.board.free_parts.push(orion_core::breadboard::FreePart {
            id: next_id,
            kind,
            x: world_pos.x,
            y: world_pos.y,
            rot,
        });
        self.remember(snap);
        self.clear_all_selections();
        self.sel_free = Some(next_id);
        self.pending = None;
        self.pending_bends.clear();
        self.touch();
        self.status = "Đã nhấc linh kiện ra ngoài breadboard.".into();
        Some(next_id)
    }

    fn delete_free_part(&mut self, id: u16) {
        let snap = self.board.clone();
        let before = self.board.free_parts.len();
        self.board.free_parts.retain(|f| f.id != id);
        if self.board.free_parts.len() == before {
            return;
        }
        self.board.parts.retain(|p| {
            !matches!(p, Placed::Wire { a, b, .. } if matches!(a, Hole::Free { id: fid, .. } if *fid == id) || matches!(b, Hole::Free { id: fid, .. } if *fid == id))
        });
        self.remember(snap);
        if self.sel_free == Some(id) {
            self.sel_free = None;
        }
        self.pending = None;
        self.pending_bends.clear();
        self.clear_all_drags();
        self.touch();
        self.status = "Đã xoá linh kiện và các dây nối liên quan.".into();
    }

    fn rotate_selected_part(&mut self) {
        if let Some(fid) = self.sel_free {
            let snap = self.board.clone();
            let new_rot = if let Some(fp) = self.board.free_parts.iter_mut().find(|f| f.id == fid) {
                fp.rot = (fp.rot + 1) & 3;
                Some(fp.rot)
            } else {
                None
            };
            if let Some(rot) = new_rot {
                self.remember(snap);
                self.touch();
                self.status = format!("Đã xoay linh kiện {}°.", rot as u16 * 90);
            }
            return;
        }
        if let Some(idx) = self.selected {
            let Some(old) = self.board.parts.get(idx).cloned() else {
                return;
            };
            let updated = match old.clone() {
                Placed::Ic { kind, col, flip } => Some(Placed::Ic { kind, col, flip: !flip }),
                Placed::Dip { positions, col, flip, on } => Some(Placed::Dip { positions, col, flip: !flip, on }),
                Placed::Resistor { a, b, ohms } => {
                    Self::rotate_two_pin(a, b).map(|nb| Placed::Resistor { a, b: nb, ohms })
                        .or(Some(Placed::Resistor { a: b, b: a, ohms }))
                }
                Placed::Capacitor { a, b, farads, polarized } => {
                    Self::rotate_two_pin(a, b).map(|nb| Placed::Capacitor { a, b: nb, farads, polarized })
                        .or(Some(Placed::Capacitor { a: b, b: a, farads, polarized }))
                }
                Placed::Led { anode, cathode, color } => {
                    Self::rotate_two_pin(anode, cathode).map(|nk| Placed::Led { anode, cathode: nk, color })
                        .or(Some(Placed::Led { anode: cathode, cathode: anode, color }))
                }
                Placed::Diode { anode, cathode, vf, vz } => {
                    Self::rotate_two_pin(anode, cathode).map(|nk| Placed::Diode { anode, cathode: nk, vf, vz })
                        .or(Some(Placed::Diode { anode: cathode, cathode: anode, vf, vz }))
                }
                _ => None,
            };
            if let Some(upd) = updated {
                if self.board.can_place_moved(idx, &upd, &self.lib) {
                    let snap = self.board.clone();
                    self.board.parts[idx] = upd;
                    self.remember(snap);
                    self.touch();
                    self.status = "Đã xoay linh kiện trên breadboard.".into();
                } else {
                    self.status = "Không đủ chỗ để xoay linh kiện tại vị trí này.".into();
                }
            }
            return;
        }
        self.place_rot = (self.place_rot + 1) & 3;
        self.flip = (self.place_rot & 2) != 0;
        self.status = format!("Góc xoay đặt linh kiện: {}°.", self.place_rot as u16 * 90);
    }

    fn rotate_two_pin(a: Hole, b: Hole) -> Option<Hole> {
        let ba = a.board_idx()?;
        if b.board_idx() != Some(ba) {
            return None;
        }
        match (a.as_local(), b.as_local()) {
            (Hole::Main { col: ca, row: ra }, Hole::Main { col: cb, row: rb }) => {
                let dc = cb as i16 - ca as i16;
                let dr = rb as i16 - ra as i16;
                // Xoay 90° theo chiều kim đồng hồ: (dc, dr) -> (-dr, dc)
                let ndc = if dr == 0 { 0 } else { -dr.signum() * dr.abs().min(2) };
                let ndr = if dc == 0 { 0 } else { dc.signum() * dc.abs().min(2) };
                let nc = ca as i16 + ndc;
                let nr = ra as i16 + ndr;
                if nc >= 0 && nc < COLS as i16 && nr >= 0 && nr < ROWS as i16 {
                    let nh = Hole::main_at(ba, nc as u8, nr as u8);
                    if nh != a {
                        return Some(nh);
                    }
                }
                None
            }
            _ => None,
        }
    }

    fn polyline_intersects_rect(path: &[Pos2], r: Rect) -> bool {
        if path.iter().any(|pt| r.contains(*pt)) {
            return true;
        }
        path.windows(2).any(|w| {
            let (a, b) = (w[0], w[1]);
            let seg_rect = Rect::from_two_pos(a, b);
            if !seg_rect.intersects(r) {
                return false;
            }
            let d = b - a;
            let mut t0 = 0.0_f32;
            let mut t1 = 1.0_f32;
            let clip = |p: f32, q: f32, t0: &mut f32, t1: &mut f32| -> bool {
                if p.abs() < 1e-6 {
                    return q >= 0.0;
                }
                let t = q / p;
                if p < 0.0 {
                    if t > *t1 { return false; }
                    if t > *t0 { *t0 = t; }
                } else {
                    if t < *t0 { return false; }
                    if t < *t1 { *t1 = t; }
                }
                true
            };
            clip(-d.x, a.x - r.min.x, &mut t0, &mut t1)
                && clip(d.x, r.max.x - a.x, &mut t0, &mut t1)
                && clip(-d.y, a.y - r.min.y, &mut t0, &mut t1)
                && clip(d.y, r.max.y - a.y, &mut t0, &mut t1)
        })
    }

    fn delete_multi_selected(&mut self) {
        if self.multi_selected.is_empty()
            && self.multi_selected_free.is_empty()
            && self.multi_selected_boards.is_empty()
            && self.multi_selected_fpgas.is_empty()
            && self.multi_selected_unos.is_empty()
            && self.multi_selected_l298n.is_empty()
            && self.multi_selected_motors.is_empty()
            && self.multi_selected_servos.is_empty()
            && self.multi_selected_hcsr04s.is_empty()
            && self.multi_selected_scopes.is_empty()
            && self.multi_selected_supplies.is_empty()
            && self.multi_selected_gens.is_empty()
        {
            return;
        }
        let snap = self.board.clone();
        self.remember(snap);
        let free_ids: std::collections::HashSet<u16> = self.multi_selected_free.iter().copied().collect();
        let board_ids: std::collections::HashSet<u8> = self
            .multi_selected_boards
            .iter()
            .filter(|&&b| b <= self.extra_boards.len() && !self.is_board_hidden(b))
            .map(|&b| b as u8)
            .collect();
        let mut part_indices: Vec<usize> = self
            .multi_selected
            .iter()
            .copied()
            .filter(|&i| i < self.board.parts.len())
            .collect();
        part_indices.sort_unstable();
        part_indices.dedup();
        if !free_ids.is_empty() {
            self.board.free_parts.retain(|f| !free_ids.contains(&f.id));
        }
        for (i, p) in self.board.parts.iter().enumerate() {
            let hit_free = matches!(p, Placed::Wire { a, b, .. } if
                matches!(a, Hole::Free { id, .. } if free_ids.contains(id))
                || matches!(b, Hole::Free { id, .. } if free_ids.contains(id)));
            let hit_board = !board_ids.is_empty()
                && self.board.holes_of(p, &self.lib).is_ok_and(|hs| {
                    hs.iter().any(|h| h.board_idx().is_some_and(|b| board_ids.contains(&b)))
                });
            if (hit_free || hit_board) && part_indices.binary_search(&i).is_err() {
                part_indices.push(i);
                part_indices.sort_unstable();
            }
        }
        for &b in &board_ids {
            self.set_board_hidden(b as usize, true);
        }
        let mut count = part_indices.len() + free_ids.len() + board_ids.len();
        for i in part_indices.into_iter().rev() {
            self.board.parts.remove(i);
            let shift_map = |m: &mut HashMap<usize, Vec2>| {
                let old = std::mem::take(m);
                for (k, v) in old {
                    if k < i { m.insert(k, v); }
                    else if k > i { m.insert(k - 1, v); }
                }
            };
            shift_map(&mut self.supply_offs);
            shift_map(&mut self.gen_offs);
        }
        let del_desc = |this: &mut Self, mut s: Vec<usize>, f: fn(&mut Self, usize), count: &mut usize| {
            s.sort_unstable();
            s.dedup();
            *count += s.len();
            for idx in s.into_iter().rev() {
                f(this, idx);
            }
        };
        let fpgas = std::mem::take(&mut self.multi_selected_fpgas);
        let unos = std::mem::take(&mut self.multi_selected_unos);
        let l298ns = std::mem::take(&mut self.multi_selected_l298n);
        let motors = std::mem::take(&mut self.multi_selected_motors);
        let servos = std::mem::take(&mut self.multi_selected_servos);
        let hcsr04s = std::mem::take(&mut self.multi_selected_hcsr04s);
        let voms = std::mem::take(&mut self.multi_selected_voms);
        let scopes = std::mem::take(&mut self.multi_selected_scopes);
        let supplies = std::mem::take(&mut self.multi_selected_supplies);
        let gens = std::mem::take(&mut self.multi_selected_gens);
        del_desc(self, fpgas, Self::delete_kit, &mut count);
        del_desc(self, unos, Self::delete_uno, &mut count);
        del_desc(self, l298ns, Self::delete_l298n, &mut count);
        del_desc(self, motors, Self::delete_motor, &mut count);
        del_desc(self, servos, Self::delete_servo, &mut count);
        del_desc(self, hcsr04s, Self::delete_hcsr04, &mut count);
        del_desc(self, voms, Self::delete_vom, &mut count);
        del_desc(self, scopes, Self::delete_scope, &mut count);
        del_desc(self, supplies, Self::delete_supply_bench, &mut count);
        del_desc(self, gens, Self::delete_gen_bench, &mut count);

        self.clear_all_selections();
        self.pending = None;
        self.pending_bends.clear();
        self.clear_all_drags();
        self.touch();
        self.status = format!("Đã xoá {count} mục đã chọn.");
    }

    fn board_world_offset(&self, bi: usize) -> Vec2 {
        if bi == 0 {
            if self.sandbox { self.main_board_offset } else { Vec2::ZERO }
        } else {
            self.extra_boards.get(bi - 1).copied().unwrap_or(Vec2::ZERO)
        }
    }

    fn copy_selection(&mut self) {
        let mut board_indices: Vec<usize> = if !self.multi_selected_boards.is_empty() {
            self.multi_selected_boards.clone()
        } else if let Some(bi) = self.sel_board {
            vec![bi]
        } else {
            vec![]
        };
        board_indices.sort_unstable();
        board_indices.dedup();
        let boards: Vec<(u8, Vec2)> = board_indices
            .into_iter()
            .filter(|&bi| bi <= self.extra_boards.len() && !self.is_board_hidden(bi))
            .map(|bi| (bi as u8, self.board_world_offset(bi)))
            .collect();

        let mut fpga_indices = if !self.multi_selected_fpgas.is_empty() {
            self.multi_selected_fpgas.clone()
        } else if let Some(ki) = self.sel_kit {
            vec![ki]
        } else {
            vec![]
        };
        fpga_indices.sort_unstable();
        fpga_indices.dedup();
        let fpgas: Vec<(usize, BoardKind, Vec2, String, String)> = fpga_indices
            .into_iter()
            .filter_map(|ki| {
                if ki == 0 && self.board.de2 {
                    Some((0, self.fpga_board, self.de2_offset, self.fpga_code.clone(), self.fpga_qsf.clone()))
                } else if ki > 0 {
                    self.extra_fpga
                        .get(ki - 1)
                        .map(|ex| (ki, ex.kind, ex.offset, ex.code.clone(), ex.qsf.clone()))
                } else {
                    None
                }
            })
            .collect();

        let mut uno_indices = if !self.multi_selected_unos.is_empty() {
            self.multi_selected_unos.clone()
        } else if let Some(ui) = self.sel_uno {
            vec![ui]
        } else {
            vec![]
        };
        uno_indices.sort_unstable();
        uno_indices.dedup();
        let unos: Vec<(usize, crate::uno_view::ArduinoKind, Vec2, String)> = uno_indices
            .into_iter()
            .filter_map(|ui| {
                if ui == 0 && self.board.uno {
                    Some((0, self.uno_kind, self.uno_offset, self.uno_code.clone()))
                } else if ui > 0 {
                    self.extra_unos
                        .get(ui - 1)
                        .map(|ex| (ui, ex.kind, ex.offset, ex.code.clone()))
                } else {
                    None
                }
            })
            .collect();

        let mut l298n_indices = if !self.multi_selected_l298n.is_empty() {
            self.multi_selected_l298n.clone()
        } else if let Some(li) = self.sel_l298n {
            vec![li]
        } else {
            vec![]
        };
        l298n_indices.sort_unstable();
        l298n_indices.dedup();
        let l298ns: Vec<(usize, Vec2)> = l298n_indices
            .into_iter()
            .filter_map(|li| self.l298n_boards.get(li).copied().map(|off| (li, off)))
            .collect();

        let mut motor_indices = if !self.multi_selected_motors.is_empty() {
            self.multi_selected_motors.clone()
        } else if let Some(mi) = self.sel_motor {
            vec![mi]
        } else {
            vec![]
        };
        motor_indices.sort_unstable();
        motor_indices.dedup();
        let motors: Vec<(usize, Vec2, f32)> = motor_indices
            .into_iter()
            .filter_map(|mi| self.motors.get(mi).copied().map(|(off, ang)| (mi, off, ang)))
            .collect();

        let mut servo_indices = if !self.multi_selected_servos.is_empty() {
            self.multi_selected_servos.clone()
        } else if let Some(si) = self.sel_servo {
            vec![si]
        } else {
            vec![]
        };
        servo_indices.sort_unstable();
        servo_indices.dedup();
        let servos: Vec<(usize, Vec2, f32)> = servo_indices
            .into_iter()
            .filter_map(|si| self.servos.get(si).copied().map(|(off, ang)| (si, off, ang)))
            .collect();

        let mut hcsr04_indices = if !self.multi_selected_hcsr04s.is_empty() {
            self.multi_selected_hcsr04s.clone()
        } else if let Some(hi) = self.sel_hcsr04 {
            vec![hi]
        } else {
            vec![]
        };
        hcsr04_indices.sort_unstable();
        hcsr04_indices.dedup();
        let hcsr04s: Vec<(usize, Vec2, f32)> = hcsr04_indices
            .into_iter()
            .filter_map(|hi| self.hcsr04s.get(hi).copied().map(|(off, dist)| (hi, off, dist)))
            .collect();

        let mut scope_indices = if !self.multi_selected_scopes.is_empty() {
            self.multi_selected_scopes.clone()
        } else if let Some(si) = self.sel_scope {
            vec![si]
        } else {
            vec![]
        };
        scope_indices.sort_unstable();
        scope_indices.dedup();
        let scopes: Vec<(usize, ScopeBench)> = scope_indices
            .into_iter()
            .filter_map(|si| self.scopes.get(si).cloned().map(|sc| (si, sc)))
            .collect();

        let mut supply_indices = if !self.multi_selected_supplies.is_empty() {
            self.multi_selected_supplies.clone()
        } else if let Some(si) = self.sel_supply_bench {
            vec![si]
        } else {
            vec![]
        };
        supply_indices.sort_unstable();
        supply_indices.dedup();
        let supplies: Vec<(usize, SupplyBench)> = supply_indices
            .into_iter()
            .filter_map(|si| self.supplies_bench.get(si).cloned().map(|sb| (si, sb)))
            .collect();

        let mut gen_indices = if !self.multi_selected_gens.is_empty() {
            self.multi_selected_gens.clone()
        } else if let Some(gi) = self.sel_gen_bench {
            vec![gi]
        } else {
            vec![]
        };
        gen_indices.sort_unstable();
        gen_indices.dedup();
        let gens: Vec<(usize, GenBench)> = gen_indices
            .into_iter()
            .filter_map(|gi| self.gens_bench.get(gi).cloned().map(|gb| (gi, gb)))
            .collect();

        let mut indices: Vec<usize> = if !self.multi_selected.is_empty() {
            self.multi_selected.clone()
        } else if let Some(i) = self.selected {
            vec![i]
        } else {
            vec![]
        };
        if !boards.is_empty() && indices.is_empty() {
            let bset: std::collections::HashSet<u8> = boards.iter().map(|(b, _)| *b).collect();
            for (i, p) in self.board.parts.iter().enumerate() {
                if self.board.holes_of(p, &self.lib).is_ok_and(|hs| {
                    hs.iter().any(|h| h.board_idx().is_some_and(|b| bset.contains(&b)))
                }) {
                    indices.push(i);
                }
            }
        }
        indices.sort_unstable();
        indices.dedup();
        let mut parts: Vec<Placed> = indices
            .into_iter()
            .filter_map(|i| self.board.parts.get(i).cloned())
            .collect();

        let mut free_ids: Vec<u16> = if !self.multi_selected_free.is_empty() {
            self.multi_selected_free.clone()
        } else if let Some(fid) = self.sel_free {
            vec![fid]
        } else {
            vec![]
        };
        free_ids.sort_unstable();
        free_ids.dedup();
        let free_parts: Vec<orion_core::breadboard::FreePart> = self
            .board
            .free_parts
            .iter()
            .filter(|f| free_ids.contains(&f.id))
            .cloned()
            .collect();

        let has_world_items = !boards.is_empty()
            || !fpgas.is_empty()
            || !unos.is_empty()
            || !l298ns.is_empty()
            || !motors.is_empty()
            || !servos.is_empty()
            || !hcsr04s.is_empty()
            || !scopes.is_empty()
            || !supplies.is_empty()
            || !gens.is_empty();
        let bset: std::collections::HashSet<u8> = boards.iter().map(|(b, _)| *b).collect();
        let fpga_set: std::collections::HashSet<usize> = fpgas.iter().map(|(k, ..)| *k).collect();
        let uno_set: std::collections::HashSet<usize> = unos.iter().map(|(u, ..)| *u).collect();
        let l298n_set: std::collections::HashSet<usize> = l298ns.iter().map(|(l, _)| *l).collect();
        let motor_set: std::collections::HashSet<usize> = motors.iter().map(|(m, ..)| *m).collect();
        let servo_set: std::collections::HashSet<usize> = servos.iter().map(|(s, ..)| *s).collect();
        let hcsr04_set: std::collections::HashSet<usize> = hcsr04s.iter().map(|(h, ..)| *h).collect();
        let scope_set: std::collections::HashSet<usize> = scopes.iter().map(|(s, _)| *s).collect();
        let supply_set: std::collections::HashSet<usize> = supplies.iter().map(|(s, _)| *s).collect();
        let gen_set: std::collections::HashSet<usize> = gens.iter().map(|(g, _)| *g).collect();
        let free_set: std::collections::HashSet<u16> = free_parts.iter().map(|f| f.id).collect();
        let hole_covered = |h: &Hole| -> bool {
            match h {
                Hole::Main { .. } | Hole::Rail { .. } | Hole::ExtMain { .. } | Hole::ExtRail { .. } => {
                    if has_world_items {
                        h.board_idx().is_some_and(|b| bset.contains(&b))
                    } else {
                        true
                    }
                }
                Hole::Free { id, .. } => free_set.contains(id),
                Hole::De2 { bank, .. } => fpga_set.contains(&((*bank / 2) as usize)),
                Hole::Arduino { board, .. } => uno_set.contains(&(*board as usize)),
                Hole::L298n { board, .. } => l298n_set.contains(&(*board as usize)),
                Hole::Motor { board, .. } => motor_set.contains(&(*board as usize)),
                Hole::Servo { board, .. } => servo_set.contains(&(*board as usize)),
                Hole::Hcsr04 { board, .. } => hcsr04_set.contains(&(*board as usize)),
                Hole::Scope { board, .. } => scope_set.contains(&(*board as usize)),
                Hole::Supply { board, .. } => supply_set.contains(&(*board as usize)),
                Hole::Gen { board, .. } => gen_set.contains(&(*board as usize)),
                Hole::Vom { .. } => false,
            }
        };
        parts.retain(|p| match p {
            Placed::Wire { a, b, .. } => hole_covered(a) && hole_covered(b),
            _ => true,
        });

        let dev_count = boards.len()
            + fpgas.len()
            + unos.len()
            + l298ns.len()
            + motors.len()
            + servos.len()
            + hcsr04s.len()
            + scopes.len()
            + supplies.len()
            + gens.len();
        let total = dev_count + parts.len() + free_parts.len();
        if total == 0 {
            self.status = "Chưa chọn mạch hoặc thiết bị để sao chép.".into();
            return;
        }
        let (board_size, kit_size) = self
            .geo
            .as_ref()
            .map(|g| {
                let ks = g.pitch / 13.0;
                (Vec2::new(g.width, g.height), crate::de2_view::BOARD_SIZE * ks)
            })
            .unwrap_or((Vec2::new(820.0, 260.0), crate::de2_view::BOARD_SIZE));
        self.paste_preview = false;
        self.clipboard = Some(CircuitClipboard {
            boards,
            fpgas,
            unos,
            l298ns,
            motors,
            servos,
            hcsr04s,
            scopes,
            supplies,
            gens,
            parts,
            free_parts,
            board_size,
            kit_size,
            paste_count: 0,
        });
        self.status = format!("Đã sao chép {total} mục (Ctrl+V tại vị trí chuột để dán).");
    }

    fn shift_hole_copy(
        h: Hole,
        tb: u8,
        dc: i16,
        dr: i16,
        id_map: &HashMap<u16, u16>,
        fpga_map: &HashMap<usize, usize>,
        uno_map: &HashMap<usize, usize>,
        l298n_map: &HashMap<usize, usize>,
        motor_map: &HashMap<usize, usize>,
        servo_map: &HashMap<usize, usize>,
        hcsr04_map: &HashMap<usize, usize>,
        scope_map: &HashMap<usize, usize>,
        supply_map: &HashMap<usize, usize>,
        gen_map: &HashMap<usize, usize>,
    ) -> Option<Hole> {
        match h {
            Hole::Main { col, row } | Hole::ExtMain { col, row, .. } => {
                let nc = col as i16 + dc;
                let nr = row as i16 + dr;
                if nc >= 0 && nc < COLS as i16 && nr >= 0 && nr < ROWS as i16 {
                    Some(Hole::main_at(tb, nc as u8, nr as u8))
                } else {
                    None
                }
            }
            Hole::Rail { rail, idx } | Hole::ExtRail { rail, idx, .. } => {
                let nidx = idx as i16 + dc;
                if nidx >= 0 && nidx < RAIL_LEN as i16 {
                    Some(Hole::rail_at(tb, rail, nidx as u8))
                } else {
                    None
                }
            }
            Hole::Free { id, pin } => id_map.get(&id).map(|&nid| Hole::Free { id: nid, pin }),
            Hole::De2 { bank, pin } => {
                let ki = (bank / 2) as usize;
                let nki = fpga_map.get(&ki).copied().unwrap_or(ki);
                Some(Hole::De2 { bank: (nki as u8) * 2 + (bank % 2), pin })
            }
            Hole::Arduino { board, pin } => {
                let nb = uno_map.get(&(board as usize)).copied().unwrap_or(board as usize) as u8;
                Some(Hole::Arduino { board: nb, pin })
            }
            Hole::L298n { board, pin } => {
                let nb = l298n_map.get(&(board as usize)).copied().unwrap_or(board as usize) as u8;
                Some(Hole::L298n { board: nb, pin })
            }
            Hole::Motor { board, pin } => {
                let nb = motor_map.get(&(board as usize)).copied().unwrap_or(board as usize) as u8;
                Some(Hole::Motor { board: nb, pin })
            }
            Hole::Servo { board, pin } => {
                let nb = servo_map.get(&(board as usize)).copied().unwrap_or(board as usize) as u8;
                Some(Hole::Servo { board: nb, pin })
            }
            Hole::Hcsr04 { board, pin } => {
                let nb = hcsr04_map.get(&(board as usize)).copied().unwrap_or(board as usize) as u8;
                Some(Hole::Hcsr04 { board: nb, pin })
            }
            Hole::Scope { board, pin } => {
                let nb = scope_map.get(&(board as usize)).copied().unwrap_or(board as usize) as u8;
                Some(Hole::Scope { board: nb, pin })
            }
            Hole::Supply { board, pin } => {
                let nb = supply_map.get(&(board as usize)).copied().unwrap_or(board as usize) as u8;
                Some(Hole::Supply { board: nb, pin })
            }
            Hole::Gen { board, pin } => {
                let nb = gen_map.get(&(board as usize)).copied().unwrap_or(board as usize) as u8;
                Some(Hole::Gen { board: nb, pin })
            }
            Hole::Vom { .. } => None,
        }
    }

    #[allow(clippy::too_many_arguments)]
    fn shift_placed_copy(
        &self,
        p: &Placed,
        tb: u8,
        dc: i16,
        dr: i16,
        id_map: &HashMap<u16, u16>,
        fpga_map: &HashMap<usize, usize>,
        uno_map: &HashMap<usize, usize>,
        l298n_map: &HashMap<usize, usize>,
        motor_map: &HashMap<usize, usize>,
        servo_map: &HashMap<usize, usize>,
        hcsr04_map: &HashMap<usize, usize>,
        scope_map: &HashMap<usize, usize>,
        supply_map: &HashMap<usize, usize>,
        gen_map: &HashMap<usize, usize>,
    ) -> Option<Placed> {
        let sh = |h: Hole| {
            Self::shift_hole_copy(
                h, tb, dc, dr, id_map, fpga_map, uno_map, l298n_map, motor_map, servo_map, hcsr04_map, scope_map,
                supply_map, gen_map,
            )
        };
        let shift_col_span = |col: u16, span: u8| -> Option<u16> {
            let nc = (col % 64) as i16 + dc;
            if nc >= 0 && nc + span as i16 <= COLS as i16 {
                Some(tb as u16 * 64 + nc as u16)
            } else {
                None
            }
        };
        match p.clone() {
            Placed::Wire { a, b, color, bends } => Some(Placed::Wire {
                a: sh(a)?,
                b: sh(b)?,
                color,
                bends: bends
                    .into_iter()
                    .map(|[bx, by]| [bx + dc as f32 * 13.0, by + dr as f32 * 13.0])
                    .collect(),
            }),
            Placed::Resistor { a, b, ohms } => Some(Placed::Resistor { a: sh(a)?, b: sh(b)?, ohms }),
            Placed::Capacitor { a, b, farads, polarized } => Some(Placed::Capacitor { a: sh(a)?, b: sh(b)?, farads, polarized }),
            Placed::Led { anode, cathode, color } => Some(Placed::Led { anode: sh(anode)?, cathode: sh(cathode)?, color }),
            Placed::Diode { anode, cathode, vf, vz } => Some(Placed::Diode { anode: sh(anode)?, cathode: sh(cathode)?, vf, vz }),
            Placed::Ic { kind, col, flip } => Some(Placed::Ic { kind, col: shift_col_span(col, 1)?, flip }),
            Placed::Dip { positions, col, flip, on } => Some(Placed::Dip { positions, col: shift_col_span(col, positions)?, flip, on }),
            Placed::Button { col, pressed } => Some(Placed::Button { col: shift_col_span(col, 3)?, pressed }),
            Placed::SevenSeg { col, color, common_anode } => Some(Placed::SevenSeg { col: shift_col_span(col, 5)?, color, common_anode }),
            Placed::Pot { col, row, ohms, pos } => {
                let nr = row as i16 + dr;
                if nr >= 0 && nr < ROWS as i16 {
                    Some(Placed::Pot { col: shift_col_span(col, 3)?, row: nr as u8, ohms, pos })
                } else {
                    None
                }
            }
            Placed::Lcd { col, row, size, color } => {
                let nr = row as i16 + dr;
                if nr >= 0 && nr < ROWS as i16 {
                    Some(Placed::Lcd { col: shift_col_span(col, 16)?, row: nr as u8, size, color })
                } else {
                    None
                }
            }
            Placed::LcdI2c { col, row, addr, size, color, contrast } => {
                let nr = row as i16 + dr;
                if nr >= 0 && nr < ROWS as i16 {
                    Some(Placed::LcdI2c { col: shift_col_span(col, 4)?, row: nr as u8, addr, size, color, contrast })
                } else {
                    None
                }
            }
            Placed::Bjt { col, row, pnp } => {
                let nr = row as i16 + dr;
                if nr >= 0 && nr < ROWS as i16 {
                    Some(Placed::Bjt { col: shift_col_span(col, 3)?, row: nr as u8, pnp })
                } else {
                    None
                }
            }
            Placed::Supply { plus, minus, volts, on } => Some(Placed::Supply { plus: sh(plus)?, minus: sh(minus)?, volts, on }),
            Placed::Generator { out, gnd, freq, vpp, offset, on, wave } => Some(Placed::Generator {
                out: sh(out)?,
                gnd: sh(gnd)?,
                freq,
                vpp,
                offset,
                on,
                wave,
            }),
            Placed::Probe { hole, ch } => Some(Placed::Probe { hole: sh(hole)?, ch }),
        }
    }

    fn paste_clipboard(&mut self, hover_hole: Option<Hole>, hover_world: Option<Vec2>) {
        let Some(mut clip) = self.clipboard.clone() else {
            return;
        };
        clip.paste_count += 1;
        let paste_count = clip.paste_count;

        let snap = self.board.clone();
        let mut next_id = self.board.free_parts.iter().map(|f| f.id).max().unwrap_or(0).saturating_add(1);
        let mut id_map = HashMap::new();
        let mut new_free = Vec::with_capacity(clip.free_parts.len());

        let has_world_items = !clip.boards.is_empty()
            || !clip.fpgas.is_empty()
            || !clip.unos.is_empty()
            || !clip.l298ns.is_empty()
            || !clip.motors.is_empty()
            || !clip.servos.is_empty()
            || !clip.hcsr04s.is_empty()
            || !clip.scopes.is_empty()
            || !clip.supplies.is_empty()
            || !clip.gens.is_empty();

        // Case 1: World-positioned items (breadboards, DE2/DE10, Arduino, L298N, Motor, Scope, Supply, Gen)
        if has_world_items && self.sandbox {
            let mut min_x = f32::MAX;
            let mut max_x = f32::MIN;
            let mut min_y = f32::MAX;
            let mut max_y = f32::MIN;
            let mut expand = |off: Vec2, sz: Vec2| {
                min_x = min_x.min(off.x);
                max_x = max_x.max(off.x + sz.x);
                min_y = min_y.min(off.y);
                max_y = max_y.max(off.y + sz.y);
            };
            for &(_, off) in &clip.boards {
                expand(off, clip.board_size);
            }
            for &(_, _, off, _, _) in &clip.fpgas {
                expand(off, clip.kit_size);
            }
            let ks = self.geo.as_ref().map(|g| g.pitch / 13.0).unwrap_or(1.0);
            for &(_, ukind, off, _) in &clip.unos {
                expand(off, crate::uno_view::board_size(ukind) * ks);
            }
            for &(_, off) in &clip.l298ns {
                expand(off, crate::mod_view::L298N_SIZE * ks);
            }
            for &(_, off, _) in &clip.motors {
                expand(off, crate::mod_view::MOTOR_SIZE * ks);
            }
            for &(_, off, _) in &clip.servos {
                expand(off, crate::mod_view::SERVO_SIZE * ks);
            }
            for &(_, off, _) in &clip.hcsr04s {
                expand(off, crate::mod_view::HCSR04_SIZE * ks);
            }
            for (_, sc) in &clip.scopes {
                expand(sc.offset, SCOPE_SIZE * ks);
            }
            for (_, sb) in &clip.supplies {
                expand(sb.offset, SUPPLY_BENCH_SIZE * ks);
            }
            for (_, gb) in &clip.gens {
                expand(gb.offset, GEN_BENCH_SIZE * ks);
            }
            for fp in &clip.free_parts {
                expand(Vec2::new(fp.x - 20.0, fp.y - 20.0), Vec2::new(40.0, 40.0));
            }
            let group_center = Vec2::new((min_x + max_x) * 0.5, (min_y + max_y) * 0.5);
            let delta_world = if let Some(hw) = hover_world {
                hw - group_center
            } else {
                Vec2::new(40.0, 40.0) * paste_count as f32
            };

            let mut board_map: HashMap<u8, u8> = HashMap::new();
            let mut new_hidden = self.hidden_boards.clone();
            let mut new_main_off = self.main_board_offset;
            let mut new_extra = self.extra_boards.clone();
            let mut pasted_boards = Vec::new();
            for &(orig_bi, orig_off) in &clip.boards {
                let target_off = orig_off + delta_world;
                if new_hidden.first().copied().unwrap_or(false) {
                    if new_hidden.is_empty() {
                        new_hidden.push(false);
                    } else {
                        new_hidden[0] = false;
                    }
                    new_main_off = target_off;
                    board_map.insert(orig_bi, 0);
                    pasted_boards.push(0);
                } else if let Some(bi) = (1..=new_extra.len()).find(|&b| new_hidden.get(b).copied().unwrap_or(false)) {
                    new_hidden[bi] = false;
                    new_extra[bi - 1] = target_off;
                    board_map.insert(orig_bi, bi as u8);
                    pasted_boards.push(bi);
                } else if new_extra.len() < 254 {
                    new_extra.push(target_off);
                    let bi = new_extra.len();
                    if bi >= new_hidden.len() {
                        new_hidden.resize(bi + 1, false);
                    }
                    new_hidden[bi] = false;
                    board_map.insert(orig_bi, bi as u8);
                    pasted_boards.push(bi);
                } else {
                    self.status = "Đã đạt giới hạn số lượng breadboard trên bàn.".into();
                    return;
                }
            }

            let mut fpga_map = HashMap::new();
            let mut pasted_fpgas = Vec::new();
            for (orig_ki, kind, orig_off, code, qsf) in &clip.fpgas {
                let off = *orig_off + delta_world;
                if !self.board.de2 {
                    self.board.de2 = true;
                    self.fpga_board = *kind;
                    self.de2_offset = off;
                    self.fpga_code = code.clone();
                    self.fpga_qsf = qsf.clone();
                    fpga_map.insert(*orig_ki, 0);
                    pasted_fpgas.push(0);
                } else if self.extra_fpga.len() < 7 {
                    let nki = self.extra_fpga.len() + 1;
                    self.extra_fpga.push(ExtraFpga {
                        kind: *kind,
                        offset: off,
                        code: code.clone(),
                        qsf: qsf.clone(),
                        inputs: orion_core::de2::Board::default(),
                        outs: HashMap::new(),
                        sv_sim: None,
                        err: String::new(),
                    });
                    fpga_map.insert(*orig_ki, nki);
                    pasted_fpgas.push(nki);
                }
            }

            let mut uno_map = HashMap::new();
            let mut pasted_unos = Vec::new();
            for (orig_ui, ukind, orig_off, code) in &clip.unos {
                let off = *orig_off + delta_world;
                if !self.board.uno {
                    self.board.uno = true;
                    self.uno_kind = *ukind;
                    self.uno_offset = off;
                    self.uno_code = code.clone();
                    uno_map.insert(*orig_ui, 0);
                    pasted_unos.push(0);
                } else if self.extra_unos.len() < 7 {
                    let nui = self.extra_unos.len() + 1;
                    self.extra_unos.push(ExtraUno {
                        kind: *ukind,
                        offset: off,
                        code: code.clone(),
                        sim: None,
                        err: String::new(),
                    });
                    uno_map.insert(*orig_ui, nui);
                    pasted_unos.push(nui);
                }
            }

            let mut l298n_map = HashMap::new();
            let mut pasted_l298n = Vec::new();
            for &(orig_li, orig_off) in &clip.l298ns {
                if self.l298n_boards.len() < 8 {
                    let nli = self.l298n_boards.len();
                    self.l298n_boards.push(orig_off + delta_world);
                    l298n_map.insert(orig_li, nli);
                    pasted_l298n.push(nli);
                }
            }

            let mut motor_map = HashMap::new();
            let mut pasted_motors = Vec::new();
            for &(orig_mi, orig_off, ang) in &clip.motors {
                if self.motors.len() < 8 {
                    let nmi = self.motors.len();
                    self.motors.push((orig_off + delta_world, ang));
                    motor_map.insert(orig_mi, nmi);
                    pasted_motors.push(nmi);
                }
            }

            let mut servo_map = HashMap::new();
            let mut pasted_servos = Vec::new();
            for &(orig_si, orig_off, ang) in &clip.servos {
                if self.servos.len() < 8 {
                    let nsi = self.servos.len();
                    self.servos.push((orig_off + delta_world, ang));
                    servo_map.insert(orig_si, nsi);
                    pasted_servos.push(nsi);
                }
            }

            let mut hcsr04_map = HashMap::new();
            let mut pasted_hcsr04s = Vec::new();
            for &(orig_hi, orig_off, dist) in &clip.hcsr04s {
                if self.hcsr04s.len() < 8 {
                    let nhi = self.hcsr04s.len();
                    self.hcsr04s.push((orig_off + delta_world, dist));
                    hcsr04_map.insert(orig_hi, nhi);
                    pasted_hcsr04s.push(nhi);
                }
            }

            let mut scope_map = HashMap::new();
            let mut pasted_scopes = Vec::new();
            for (orig_si, sc) in &clip.scopes {
                if self.scopes.len() < 8 {
                    let nsi = self.scopes.len();
                    let mut nsc = sc.clone();
                    nsc.offset += delta_world;
                    self.scopes.push(nsc);
                    scope_map.insert(*orig_si, nsi);
                    pasted_scopes.push(nsi);
                }
            }

            let mut supply_map = HashMap::new();
            let mut pasted_supplies = Vec::new();
            for (orig_si, sb) in &clip.supplies {
                if self.supplies_bench.len() < 8 {
                    let nsi = self.supplies_bench.len();
                    let mut nsb = sb.clone();
                    nsb.offset += delta_world;
                    self.supplies_bench.push(nsb);
                    supply_map.insert(*orig_si, nsi);
                    pasted_supplies.push(nsi);
                }
            }

            let mut gen_map = HashMap::new();
            let mut pasted_gens = Vec::new();
            for (orig_gi, gb) in &clip.gens {
                if self.gens_bench.len() < 8 {
                    let ngi = self.gens_bench.len();
                    let mut ngb = gb.clone();
                    ngb.offset += delta_world;
                    self.gens_bench.push(ngb);
                    gen_map.insert(*orig_gi, ngi);
                    pasted_gens.push(ngi);
                }
            }

            for fp in &clip.free_parts {
                let nid = next_id;
                next_id = next_id.saturating_add(1);
                id_map.insert(fp.id, nid);
                let mut nfp = fp.clone();
                nfp.id = nid;
                nfp.x += delta_world.x;
                nfp.y += delta_world.y;
                new_free.push(nfp);
            }

            let mut tmp = self.board.clone();
            tmp.free_parts.extend(new_free.iter().cloned());
            let mut added_indices = Vec::new();
            for part in &clip.parts {
                let part_bi = tmp
                    .holes_of(part, &self.lib)
                    .ok()
                    .and_then(|hs| hs.into_iter().find_map(|h| h.board_idx()));
                let tb = part_bi
                    .and_then(|b| board_map.get(&b).copied())
                    .or_else(|| pasted_boards.first().map(|&b| b as u8))
                    .unwrap_or(0);
                if let Some(shifted) = self.shift_placed_copy(
                    part, tb, 0, 0, &id_map, &fpga_map, &uno_map, &l298n_map, &motor_map,
                    &servo_map, &hcsr04_map, &scope_map, &supply_map, &gen_map,
                ) {
                    if let Ok(idx) = tmp.add(shifted, &self.lib) {
                        added_indices.push(idx);
                    }
                }
            }

            self.remember(snap);
            self.board = tmp;
            self.hidden_boards = new_hidden;
            self.main_board_offset = new_main_off;
            self.extra_boards = new_extra;
            self.clipboard = Some(clip);
            self.clear_all_selections();
            self.multi_selected_boards = pasted_boards;
            self.multi_selected_fpgas = pasted_fpgas;
            self.multi_selected_unos = pasted_unos;
            self.multi_selected_l298n = pasted_l298n;
            self.multi_selected_motors = pasted_motors;
            self.multi_selected_servos = pasted_servos;
            self.multi_selected_hcsr04s = pasted_hcsr04s;
            self.multi_selected_scopes = pasted_scopes;
            self.multi_selected_supplies = pasted_supplies;
            self.multi_selected_gens = pasted_gens;
            self.multi_selected = added_indices;
            self.multi_selected_free = new_free.iter().map(|f| f.id).collect();
            if self.multi_selected_fpgas.len() == 1 { self.sel_kit = Some(self.multi_selected_fpgas[0]); self.active_fpga = self.multi_selected_fpgas[0]; }
            if self.multi_selected_unos.len() == 1 { self.sel_uno = Some(self.multi_selected_unos[0]); self.active_uno = self.multi_selected_unos[0]; }
            if self.multi_selected_boards.len() == 1 { self.sel_board = Some(self.multi_selected_boards[0]); }
            let total = self.multi_selected_boards.len()
                + self.multi_selected_fpgas.len()
                + self.multi_selected_unos.len()
                + self.multi_selected_l298n.len()
                + self.multi_selected_motors.len()
                + self.multi_selected_servos.len()
                + self.multi_selected_hcsr04s.len()
                + self.multi_selected_scopes.len()
                + self.multi_selected_supplies.len()
                + self.multi_selected_gens.len()
                + self.multi_selected.len()
                + self.multi_selected_free.len();
            self.touch();
            self.status = format!("Đã dán {total} mục tại vị trí con trỏ.");
            return;
        }

        let empty_map: HashMap<usize, usize> = HashMap::new();

        let free_delta = if clip.parts.is_empty() && !clip.free_parts.is_empty() {
            if let Some(hw) = hover_world {
                let cx = clip.free_parts.iter().map(|f| f.x).sum::<f32>() / clip.free_parts.len() as f32;
                let cy = clip.free_parts.iter().map(|f| f.y).sum::<f32>() / clip.free_parts.len() as f32;
                hw - Vec2::new(cx, cy)
            } else {
                Vec2::new(36.0, 36.0) * paste_count as f32
            }
        } else {
            Vec2::new(36.0, 36.0) * paste_count as f32
        };

        for fp in &clip.free_parts {
            let nid = next_id;
            next_id = next_id.saturating_add(1);
            id_map.insert(fp.id, nid);
            let mut nfp = fp.clone();
            nfp.id = nid;
            nfp.x += free_delta.x;
            nfp.y += free_delta.y;
            new_free.push(nfp);
        }

        // Determine bounding box of main-grid holes in copied parts
        let mut min_c = i16::MAX;
        let mut max_c = i16::MIN;
        let mut min_r = i16::MAX;
        let mut src_board: Option<u8> = None;
        for part in &clip.parts {
            if let Ok(hs) = self.board.holes_of(part, &self.lib) {
                for h in hs {
                    match h {
                        Hole::Main { col, row } => {
                            src_board.get_or_insert(0);
                            min_c = min_c.min(col as i16);
                            max_c = max_c.max(col as i16);
                            min_r = min_r.min(row as i16);
                        }
                        Hole::ExtMain { board, col, row } => {
                            src_board.get_or_insert(board);
                            min_c = min_c.min(col as i16);
                            max_c = max_c.max(col as i16);
                            min_r = min_r.min(row as i16);
                        }
                        Hole::Rail { idx, .. } => {
                            src_board.get_or_insert(0);
                            min_c = min_c.min(idx as i16);
                            max_c = max_c.max(idx as i16);
                        }
                        Hole::ExtRail { board, idx, .. } => {
                            src_board.get_or_insert(board);
                            min_c = min_c.min(idx as i16);
                            max_c = max_c.max(idx as i16);
                        }
                        _ => {}
                    }
                }
            }
        }
        if min_r == i16::MAX {
            min_r = 0;
        }
        let sb = src_board.unwrap_or(0);
        let span_c = if min_c <= max_c { (max_c - min_c + 2).max(2) } else { 2 };

        let mut candidates: Vec<(u8, i16, i16)> = Vec::new();
        if let Some(hh) = hover_hole {
            match hh {
                Hole::Main { col, row } if min_c <= max_c => {
                    candidates.push((0, col as i16 - min_c, row as i16 - min_r));
                }
                Hole::ExtMain { board, col, row } if min_c <= max_c => {
                    candidates.push((board, col as i16 - min_c, row as i16 - min_r));
                }
                _ => {}
            }
        }
        let k = paste_count as i16;
        candidates.push((sb, span_c * k, 0));
        candidates.push((sb, -(span_c * k), 0));
        candidates.push((sb, 0, 5));
        candidates.push((sb, 0, -5));
        for step in 2..=12 {
            candidates.push((sb, step * 2, 0));
            candidates.push((sb, -step * 2, 0));
        }

        let mut chosen_board: Option<(Board, Vec<usize>)> = None;
        if clip.parts.is_empty() {
            let mut b = self.board.clone();
            b.free_parts.extend(new_free.iter().cloned());
            chosen_board = Some((b, vec![]));
        } else {
            for (tb, dc, dr) in candidates {
                let mut tmp = self.board.clone();
                tmp.free_parts.extend(new_free.iter().cloned());
                let mut added_indices = Vec::new();
                let mut all_ok = true;
                for part in &clip.parts {
                    if let Some(shifted) = self.shift_placed_copy(
                        part, tb, dc, dr, &id_map, &empty_map, &empty_map, &empty_map, &empty_map,
                        &empty_map, &empty_map, &empty_map, &empty_map, &empty_map,
                    ) {
                        if let Ok(idx) = tmp.add(shifted, &self.lib) {
                            added_indices.push(idx);
                            continue;
                        }
                    }
                    all_ok = false;
                    break;
                }
                if all_ok {
                    chosen_board = Some((tmp, added_indices));
                    break;
                }
            }
        }

        if let Some((new_board, added_indices)) = chosen_board {
            self.remember(snap);
            self.board = new_board;
            self.clipboard = Some(clip);
            self.clear_all_selections();
            self.multi_selected = added_indices;
            self.multi_selected_free = new_free.iter().map(|f| f.id).collect();
            if self.multi_selected.len() == 1 && self.multi_selected_free.is_empty() {
                self.selected = Some(self.multi_selected[0]);
            } else if self.multi_selected_free.len() == 1 && self.multi_selected.is_empty() {
                self.sel_free = Some(self.multi_selected_free[0]);
            }
            let total = self.multi_selected.len() + self.multi_selected_free.len();
            self.touch();
            self.status = format!("Đã dán {total} linh kiện/dây dẫn.");
        } else {
            self.status = "Không đủ chỗ trống trên breadboard để dán mạch (hãy rê chuột tới chỗ trống rồi bấm Ctrl+V).".into();
        }
    }

    fn delete_selected(&mut self, hovered: Option<usize>) {
        self.delete_part(self.selected.or(hovered));
    }

    fn select_part(&mut self, part: Option<usize>, hole: Option<Hole>) {
        self.selected = part;
        if let (Some(i), Some(h)) = (part, hole) {
            if let Some(Placed::Dip { positions, col, flip, on }) = self.board.parts.get_mut(i) {
                let n = *positions as usize * 2;
                if let Some(p) = (1..=n).find(|&p| dip_pin_hole(n, *col, *flip, p) == h) {
                    let sw = if p <= *positions as usize { p } else { n + 1 - p };
                    on[sw - 1] = !on[sw - 1];
                    self.dirty_sol = true;
                }
            }
        }
    }

    fn move_part(&mut self, from: Hole, to: Hole) {
        let snap = self.board.clone();
        match self.board.move_part(from, to, &self.lib) {
            Ok(()) => {
                self.remember(snap);
                self.touch();
                self.status = "Đã dời linh kiện.".into();
            }
            Err(e) => {
                self.status = e;
            }
        }
    }

    fn click(&mut self, h: Hole) {
        let snap = self.board.clone();
        let before = serde_json::to_string(&self.board).unwrap_or_default();
        self.click_inner(h);
        if serde_json::to_string(&self.board).unwrap_or_default() != before {
            self.remember(snap);
        }
    }

    fn is_draggable_tool(t: Tool) -> bool {
        matches!(
            t,
            Tool::Resistor
                | Tool::CapNonPol
                | Tool::CapPol
                | Tool::Led
                | Tool::Diode
                | Tool::Zener
                | Tool::Ic
                | Tool::Pot
                | Tool::Dip
                | Tool::Button
                | Tool::SevenSeg
                | Tool::Lcd
                | Tool::LcdI2c
                | Tool::Lcd2004
                | Tool::Lcd2004I2c
                | Tool::BjtNpn
                | Tool::BjtPnp
                | Tool::Supply
                | Tool::Generator
                | Tool::Probe
        )
    }

    fn tool_short_name(t: Tool) -> &'static str {
        match t {
            Tool::Select => "Chọn",
            Tool::Wire => "Dây",
            Tool::Delete => "Xoá",
            Tool::Resistor => "Điện trở",
            Tool::CapNonPol => "Tụ không phân cực",
            Tool::CapPol => "Tụ phân cực",
            Tool::Led => "LED",
            Tool::Diode => "Diode",
            Tool::Zener => "Zener",
            Tool::Ic => "IC",
            Tool::Pot => "Biến trở",
            Tool::Dip => "DIP",
            Tool::Button => "Nút bấm",
            Tool::SevenSeg => "7 đoạn",
            Tool::Lcd => "LCD 16×2",
            Tool::LcdI2c => "LCD 16×2 I2C",
            Tool::Lcd2004 => "LCD 20×4",
            Tool::Lcd2004I2c => "LCD 20×4 I2C",
            Tool::BjtNpn => "BD139",
            Tool::BjtPnp => "BD140",
            Tool::Supply => "Nguồn 5V",
            Tool::Generator => "Máy phát",
            Tool::Probe => "Đầu đo",
        }
    }

    fn default_second_hole(t: Tool, h: Hole, rot: u8) -> Option<Hole> {
        let b = h.board_idx();
        let span: u8 = if matches!(t, Tool::Led | Tool::CapNonPol | Tool::CapPol) { 1 } else { 2 };
        // Điện trở / diode mặc định cắm dọc (qua rãnh giữa), LED / tụ mặc định nằm ngang.
        let main_rot = if matches!(t, Tool::Led | Tool::CapNonPol | Tool::CapPol) { rot & 3 } else { (rot + 1) & 3 };
        match (t, h.as_local(), b) {
            (Tool::Resistor | Tool::CapNonPol | Tool::CapPol | Tool::Led | Tool::Diode | Tool::Zener, Hole::Main { col, row }, Some(bi)) => {
                let (nc, nr) = match main_rot {
                    0 => (if col + span < COLS { col + span } else { col.saturating_sub(span) }, row),
                    1 => (col, if row < 5 { (row + 2).max(5) } else if row + 2 < ROWS { row + 2 } else { row.saturating_sub(2).min(4) }),
                    2 => (if col >= span { col - span } else { (col + span).min(COLS - 1) }, row),
                    _ => (col, if row >= 5 { row.saturating_sub(2).min(4) } else if row >= 2 { row - 2 } else { (row + 2).max(5) }),
                };
                Some(Hole::main_at(bi, nc, nr))
            }
            (Tool::Resistor | Tool::Diode | Tool::Zener, Hole::Rail { rail, idx }, Some(bi)) => {
                let col = (2 + idx + idx / 5).min(COLS - 1);
                let row = if rail < 2 { ROWS - 1 } else { 0 };
                Some(Hole::main_at(bi, col, row))
            }
            (Tool::CapNonPol | Tool::CapPol | Tool::Led, Hole::Rail { rail, idx }, Some(bi)) => {
                if (rot & 1) == 1 {
                    Some(Hole::rail_at(bi, rail ^ 1, idx))
                } else {
                    Some(Hole::rail_at(
                        bi,
                        rail,
                        if (rot & 2) != 0 {
                            if idx >= 4 { idx - 4 } else { idx + 4 }
                        } else if idx + 4 < RAIL_LEN {
                            idx + 4
                        } else {
                            idx.saturating_sub(4)
                        },
                    ))
                }
            }
            (Tool::Supply, Hole::Rail { rail, idx }, Some(bi)) => Some(Hole::rail_at(bi, rail ^ 1, idx)),
            (Tool::Supply | Tool::Generator, Hole::Main { col, row }, Some(bi)) => Some(Hole::main_at(
                bi,
                if col + 2 < COLS { col + 2 } else { col.saturating_sub(2) },
                row,
            )),
            (Tool::Generator, Hole::Rail { rail, idx }, Some(bi)) => Some(Hole::rail_at(bi, rail ^ 1, idx)),
            _ => None,
        }
    }

    fn drop_palette(&mut self, t: Tool, h: Hole) {
        self.tool = t;
        self.pending = None;
        self.pending_bends.clear();
        match t {
            Tool::Ic | Tool::Dip | Tool::Button | Tool::Pot | Tool::SevenSeg | Tool::Lcd | Tool::LcdI2c | Tool::Lcd2004 | Tool::Lcd2004I2c | Tool::BjtNpn | Tool::BjtPnp | Tool::Probe => {
                self.click(h);
            }
            Tool::Resistor | Tool::CapNonPol | Tool::CapPol | Tool::Led | Tool::Diode | Tool::Zener | Tool::Supply | Tool::Generator => {
                if let Some(b) = Self::default_second_hole(t, h, self.place_rot) {
                    let snap = self.board.clone();
                    self.pending = Some(h);
                    self.click_inner(b);
                    if self.pending.is_none() {
                        self.remember(snap);
                    }
                } else {
                    self.click(h);
                }
            }
            _ => {}
        }
        if self.pending.is_none() {
            self.tool = Tool::Select;
        }
    }

    fn click_inner(&mut self, h: Hole) {
        let lib = &self.lib.clone();
        let main_col_row = |hole: Hole| -> Option<(u8, u8, u8)> {
            match hole {
                Hole::Main { col, row } => Some((0, col, row)),
                Hole::ExtMain { board, col, row } => Some((board, col, row)),
                _ => None,
            }
        };
        let res: Result<(), String> = match self.tool {
            Tool::Select | Tool::Delete => return,
            Tool::Ic | Tool::Dip => {
                let Some((b, col, _)) = main_col_row(h) else {
                    self.status = "Đặt IC ở vùng lỗ giữa, không phải ray.".into();
                    return;
                };
                let enc_col = b as u16 * 64 + col as u16;
                let p = if self.tool == Tool::Ic {
                    Placed::Ic { kind: self.ic_kind.clone(), col: enc_col, flip: self.flip }
                } else {
                    Placed::Dip {
                        positions: self.dip_pos,
                        col: enc_col,
                        flip: self.flip,
                        on: vec![false; self.dip_pos as usize],
                    }
                };
                self.board.add(p, lib).map(|_| self.touch())
            }
            Tool::Button => match main_col_row(h) {
                Some((b, col, _)) => self.board.add(Placed::Button { col: b as u16 * 64 + col as u16, pressed: false }, lib).map(|_| self.touch()),
                None => Err("Đặt nút bấm lên vùng lỗ giữa.".into()),
            },
            Tool::Pot => match main_col_row(h) {
                Some((b, col, row)) => self.board.add(Placed::Pot { col: b as u16 * 64 + col as u16, row, ohms: 10_000.0, pos: 0.5 }, lib).map(|_| self.touch()),
                None => Err("Đặt biến trở lên vùng lỗ giữa.".into()),
            },
            Tool::SevenSeg => match main_col_row(h) {
                Some((b, col, _)) => self.board.add(Placed::SevenSeg { col: b as u16 * 64 + col as u16, color: self.led_color, common_anode: true }, lib).map(|_| self.touch()),
                None => Err("Đặt LED 7 đoạn lên vùng lỗ giữa.".into()),
            },
            Tool::Lcd | Tool::Lcd2004 => match main_col_row(h) {
                Some((b, col, row)) => self.board.add(
                    Placed::Lcd {
                        col: b as u16 * 64 + col as u16,
                        row,
                        size: if self.tool == Tool::Lcd2004 { LcdSize::C20x4 } else { LcdSize::C16x2 },
                        color: self.lcd_color,
                    },
                    lib,
                ).map(|_| self.touch()),
                None => Err("Đặt LCD (16 chân một hàng) lên vùng lỗ giữa.".into()),
            },
            Tool::LcdI2c | Tool::Lcd2004I2c => match main_col_row(h) {
                Some((b, col, row)) => self.board.add(
                    Placed::LcdI2c {
                        col: b as u16 * 64 + col as u16,
                        row,
                        addr: 0x27,
                        size: if self.tool == Tool::Lcd2004I2c { LcdSize::C20x4 } else { LcdSize::C16x2 },
                        color: self.lcd_color,
                        contrast: default_lcd_i2c_contrast(),
                    },
                    lib,
                ).map(|_| self.touch()),
                None => Err("Đặt LCD I2C (4 chân một hàng) lên vùng lỗ giữa.".into()),
            },
            Tool::BjtNpn | Tool::BjtPnp => match main_col_row(h) {
                Some((b, col, row)) => self.board.add(Placed::Bjt { col: b as u16 * 64 + col as u16, row, pnp: self.tool == Tool::BjtPnp }, lib).map(|_| self.touch()),
                None => Err("Đặt transistor lên vùng lỗ giữa.".into()),
            },
            Tool::Probe => {
                let ch = self.probe_ch;
                if let Some(i) = self.board.parts.iter().position(|p| matches!(p, Placed::Probe { ch: c, .. } if *c == ch)) {
                    self.board.parts.remove(i);
                let shift_map = |m: &mut HashMap<usize, Vec2>| {
                    let old = std::mem::take(m);
                    for (k, v) in old {
                        if k < i { m.insert(k, v); }
                        else if k > i { m.insert(k - 1, v); }
                    }
                };
                shift_map(&mut self.supply_offs);
                shift_map(&mut self.gen_offs);
                }
                self.board.add(Placed::Probe { hole: h, ch }, lib).map(|_| self.touch())
            }
            Tool::Wire | Tool::Resistor | Tool::CapNonPol | Tool::CapPol | Tool::Led | Tool::Diode | Tool::Zener | Tool::Supply | Tool::Generator => match self.pending.take() {
                None => {
                    self.pending_bends.clear();
                    self.pending = Some(h);
                    Ok(())
                }
                Some(a) => {
                    let bends = std::mem::take(&mut self.pending_bends);
                    let p = match self.tool {
                        Tool::Wire => Placed::Wire { a, b: h, color: self.wire_color, bends },
                        Tool::Resistor => Placed::Resistor { a, b: h, ohms: self.ohms },
                        Tool::CapNonPol => Placed::Capacitor { a, b: h, farads: self.cap_nonpol_f, polarized: false },
                        Tool::CapPol => Placed::Capacitor { a, b: h, farads: self.cap_pol_f, polarized: true },
                        Tool::Led => Placed::Led { anode: a, cathode: h, color: self.led_color },
                        Tool::Diode => Placed::Diode { anode: a, cathode: h, vf: self.diode_vf, vz: None },
                        Tool::Zener => Placed::Diode { anode: a, cathode: h, vf: self.diode_vf, vz: Some(self.zener_vz) },
                        Tool::Generator => Placed::Generator {
                            out: a,
                            gnd: h,
                            freq: self.gen_freq,
                            vpp: self.gen_vpp,
                            offset: self.gen_off,
                            on: true,
                            wave: self.gen_wave,
                        },
                        _ => Placed::Supply { plus: a, minus: h, volts: 5.0, on: false },
                    };
                    self.board.add(p, lib).map(|_| self.touch())
                }
            },
        };
        self.status = match res {
            Ok(()) => match (self.tool, self.pending) {
                (Tool::Wire, Some(_)) => "Dây: bấm lên bàn làm việc để đổi hướng (fillet), bấm lỗ đích để nối, chuột phải/Esc để huỷ.".into(),
                (Tool::Led, Some(_)) => "LED: bấm chân dài (anode) rồi chân ngắn (cathode).".into(),
                (Tool::CapPol, Some(_)) => "Tụ phân cực: đã chọn cực (+), bấm lỗ cho cực (−) (vạch xám).".into(),
                (Tool::CapNonPol, Some(_)) => "Tụ không phân cực: bấm lỗ thứ hai.".into(),
                (Tool::Diode, Some(_)) => "Diode: đã chọn Anode (+), bấm lỗ cho Cathode (đầu có vạch).".into(),
                (Tool::Zener, Some(_)) => "Diode Zener: đã chọn Anode (+), bấm lỗ cho Cathode (đầu có vạch).".into(),
                (Tool::Supply, Some(_)) => "Nguồn: đã chọn cực +, bấm lỗ cho cực −.".into(),
                (Tool::Generator, Some(_)) => "Máy phát: đã chọn đầu ra, bấm lỗ cho đầu GND.".into(),
                (_, Some(_)) => "Bấm lỗ thứ hai.".into(),
                _ => {
                    self.tool = Tool::Select;
                    String::new()
                }
            },
            Err(e) => e,
        };
    }

    const WIRE_COLOR_SHORTCUTS: [(egui::Key, &'static str, WireColor, &'static str); 10] = [
        (egui::Key::Num1, "1", WireColor::Blue, "Lam"),
        (egui::Key::Num2, "2", WireColor::Red, "Đỏ"),
        (egui::Key::Num3, "3", WireColor::Black, "Đen"),
        (egui::Key::Num4, "4", WireColor::Green, "Lục"),
        (egui::Key::Num5, "5", WireColor::Yellow, "Vàng"),
        (egui::Key::Num6, "6", WireColor::Orange, "Cam"),
        (egui::Key::Num7, "7", WireColor::White, "Trắng"),
        (egui::Key::Num8, "8", WireColor::Purple, "Tím"),
        (egui::Key::Num9, "9", WireColor::Brown, "Nâu"),
        (egui::Key::Num0, "0", WireColor::Gray, "Xám"),
    ];

    fn wire_col(c: WireColor) -> Color32 {
        match c {
            WireColor::Red => Color32::from_rgb(0xcc, 0x14, 0x14),
            WireColor::Black => Color32::from_rgb(0x40, 0x40, 0x40),
            WireColor::Blue => Color32::from_rgb(0x41, 0x8d, 0xd9),
            WireColor::Green => Color32::from_rgb(0x25, 0xcc, 0x35),
            WireColor::Yellow => Color32::from_rgb(0xf2, 0xc6, 0x00),
            WireColor::Orange => Color32::from_rgb(0xf2, 0x8a, 0x00),
            WireColor::White => Color32::from_rgb(0xf4, 0xf4, 0xf4),
            WireColor::Purple => Color32::from_rgb(0x9b, 0x59, 0xb6),
            WireColor::Brown => Color32::from_rgb(0x8b, 0x5a, 0x2b),
            WireColor::Gray => Color32::from_rgb(0x90, 0x98, 0xa2),
        }
    }

    fn led_rgb(c: LedColor) -> Color32 {
        match c {
            LedColor::Red => Color32::from_rgb(235, 50, 45),
            LedColor::Green => Color32::from_rgb(45, 200, 75),
            LedColor::Yellow => Color32::from_rgb(245, 205, 30),
            LedColor::Blue => Color32::from_rgb(55, 145, 250),
        }
    }

    fn darker(c: Color32, k: f32) -> Color32 {
        Color32::from_rgb(
            (c.r() as f32 * k) as u8,
            (c.g() as f32 * k) as u8,
            (c.b() as f32 * k) as u8,
        )
    }

    fn tool_icon(p: &egui::Painter, c: Pos2, t: Tool) {
        let ink = Color32::WHITE;
        let line = |pts: &[(f32, f32)]| {
            let v: Vec<Pos2> = pts.iter().map(|&(x, y)| c + Vec2::new(x, y)).collect();
            p.add(egui::Shape::line(v, Stroke::new(1.8_f32, ink)));
        };
        match t {
            Tool::Select => line(&[(-6.0, -8.0), (-6.0, 8.0), (-2.0, 4.0), (3.0, 9.0), (5.0, 7.0), (0.0, 2.0), (6.0, 2.0), (-6.0, -8.0)]),
            Tool::Wire => line(&[(-8.0, 6.0), (-3.0, -6.0), (4.0, -6.0), (8.0, 6.0)]),
            Tool::Delete => {
                line(&[(-6.0, -6.0), (6.0, 6.0)]);
                line(&[(6.0, -6.0), (-6.0, 6.0)]);
            }
            Tool::Resistor => line(&[(-10.0, 0.0), (-6.0, 0.0), (-4.0, -5.0), (-1.0, 5.0), (2.0, -5.0), (5.0, 5.0), (7.0, 0.0), (10.0, 0.0)]),
            Tool::CapNonPol => {
                p.line_segment([c + Vec2::new(-2.5, 2.0), c + Vec2::new(-2.5, 8.5)], Stroke::new(1.5_f32, Color32::from_rgb(165, 170, 178)));
                p.line_segment([c + Vec2::new(2.5, 2.0), c + Vec2::new(2.5, 8.5)], Stroke::new(1.5_f32, Color32::from_rgb(165, 170, 178)));
                p.circle_filled(c + Vec2::new(0.0, -1.5), 5.6, Color32::from_rgb(44, 86, 158));
                p.rect_filled(Rect::from_center_size(c + Vec2::new(0.0, 1.5), Vec2::new(8.2, 4.5)), 2.0, Color32::from_rgb(44, 86, 158));
            }
            Tool::CapPol => {
                p.line_segment([c + Vec2::new(-3.0, 4.0), c + Vec2::new(-3.0, 9.0)], Stroke::new(1.5_f32, Color32::from_rgb(165, 170, 178)));
                p.line_segment([c + Vec2::new(3.0, 4.0), c + Vec2::new(3.0, 9.0)], Stroke::new(1.5_f32, Color32::from_rgb(165, 170, 178)));
                p.rect_filled(Rect::from_center_size(c + Vec2::new(0.0, -0.5), Vec2::new(10.5, 12.0)), 2.5, Color32::from_rgb(40, 41, 45));
                p.rect_filled(Rect::from_center_size(c + Vec2::new(-3.2, -0.5), Vec2::new(2.3, 10.5)), 0.5, Color32::from_rgb(142, 145, 152));
                p.circle_filled(c + Vec2::new(0.0, -5.5), 4.0, Color32::from_rgb(198, 200, 204));
            }
            Tool::Led => {
                p.circle_filled(c, 5.5, Color32::from_rgb(235, 60, 60));
                p.circle_stroke(c, 5.5, Stroke::new(1.4_f32, ink));
            }
            Tool::Diode | Tool::Zener => {
                let is_zener = matches!(t, Tool::Zener);
                let body_c = if is_zener { Color32::from_rgb(228, 128, 56) } else { Color32::from_rgb(48, 50, 54) };
                let band_c = if is_zener { Color32::from_rgb(42, 44, 48) } else { Color32::from_rgb(176, 182, 190) };
                p.line_segment([c - Vec2::new(0.0, 9.0), c + Vec2::new(0.0, 9.0)], Stroke::new(1.5_f32, Color32::from_rgb(175, 180, 188)));
                p.rect_filled(Rect::from_center_size(c, Vec2::new(7.0, 11.0)), 1.0, body_c);
                p.rect_filled(Rect::from_center_size(c - Vec2::new(0.0, 3.0), Vec2::new(7.0, 2.0)), 0.0, band_c);
            }
            Tool::Ic => {
                p.rect_filled(Rect::from_center_size(c, Vec2::new(14.0, 10.0)), 1.5, Color32::from_rgb(45, 50, 58));
                p.rect_stroke(Rect::from_center_size(c, Vec2::new(14.0, 10.0)), 1.5, Stroke::new(1.2_f32, ink), StrokeKind::Inside);
            }
            Tool::Dip => {
                p.rect_filled(Rect::from_center_size(c, Vec2::new(14.0, 10.0)), 1.5, Color32::from_rgb(190, 40, 40));
            }
            Tool::Pot => {
                p.circle_stroke(c, 6.5, Stroke::new(1.6_f32, ink));
                line(&[(0.0, 0.0), (4.5, -4.5)]);
            }
            Tool::Button => {
                p.rect_stroke(Rect::from_center_size(c, Vec2::splat(12.0)), 2.0, Stroke::new(1.4_f32, ink), StrokeKind::Inside);
                p.circle_filled(c, 3.2, ink);
            }
            Tool::SevenSeg => {
                p.rect_filled(Rect::from_center_size(c, Vec2::new(11.0, 15.0)), 1.5, Color32::from_rgb(35, 38, 42));
                p.text(c, Align2::CENTER_CENTER, "8", FontId::monospace(12.0), Color32::from_rgb(255, 70, 70));
            }
            Tool::Lcd | Tool::Lcd2004 => {
                p.rect_filled(Rect::from_center_size(c, Vec2::new(16.0, 10.0)), 1.5, Color32::from_rgb(70, 160, 80));
            }
            Tool::LcdI2c | Tool::Lcd2004I2c => {
                p.rect_filled(Rect::from_center_size(c, Vec2::new(16.0, 10.0)), 1.5, Color32::from_rgb(50, 118, 175));
            }
            Tool::BjtNpn | Tool::BjtPnp => {
                p.rect_filled(Rect::from_center_size(c, Vec2::new(10.0, 13.0)), 1.5, Color32::from_rgb(42, 44, 48));
                p.circle_filled(c + Vec2::new(0.0, -3.5), 2.0, Color32::from_rgb(200, 205, 212));
            }
            Tool::Supply => line(&[(2.0, -9.0), (-5.0, 2.0), (1.0, 2.0), (-2.0, 10.0), (6.0, -2.0), (0.0, -2.0)]),
            Tool::Generator => line(&[(-10.0, 0.0), (-6.0, 0.0), (-6.0, -6.0), (0.0, -6.0), (0.0, 6.0), (6.0, 6.0), (6.0, 0.0), (10.0, 0.0)]),
            Tool::Probe => {
                p.circle_filled(c, 5.5, Color32::from_rgb(245, 195, 45));
                p.text(c, Align2::CENTER_CENTER, "P", FontId::proportional(9.5), Color32::BLACK);
            }
        }
    }

    fn resistor_bands(ohms: f64) -> [Color32; 4] {
        let code = |d: usize| -> Color32 {
            match d {
                0 => Color32::from_rgb(20, 20, 22),
                1 => Color32::from_rgb(130, 72, 32),
                2 => Color32::from_rgb(205, 32, 32),
                3 => Color32::from_rgb(235, 125, 20),
                4 => Color32::from_rgb(235, 205, 30),
                5 => Color32::from_rgb(45, 155, 55),
                6 => Color32::from_rgb(45, 100, 210),
                7 => Color32::from_rgb(155, 65, 190),
                8 => Color32::from_rgb(120, 125, 130),
                _ => Color32::from_rgb(240, 240, 240),
            }
        };
        let mut v = ohms.max(1.0);
        let mut mult = 0usize;
        while v >= 100.0 && mult < 7 {
            v /= 10.0;
            mult += 1;
        }
        let n = v.round() as usize;
        let d1 = (n / 10).min(9);
        let d2 = (n % 10).min(9);
        [code(d1), code(d2), code(mult), Color32::from_rgb(212, 175, 55)]
    }

    fn paint_ghost_preview(
        &self,
        p: &egui::Painter,
        geo: &bb_geo::Geo,
        at: &dyn Fn(Hole) -> Pos2,
        u: f32,
        t: Tool,
        h: Hole,
    ) {
        let bi = h.board_idx().unwrap_or(0);
        let local = h.as_local();
        let preview_part: Option<Placed> = match t {
            Tool::Ic => match local {
                Hole::Main { col, .. } => {
                    let n = self.lib.get(&self.ic_kind).map(|ic| ic.n_pins()).unwrap_or(14);
                    let span = if n == 3 { 3 } else { (n / 2) as u8 };
                    (col + span <= COLS).then(|| Placed::Ic {
                        kind: self.ic_kind.clone(),
                        col: bi as u16 * 64 + col as u16,
                        flip: self.flip,
                    })
                }
                _ => None,
            },
            Tool::Dip => match local {
                Hole::Main { col, .. } => (col + self.dip_pos <= COLS).then(|| Placed::Dip {
                    positions: self.dip_pos,
                    col: bi as u16 * 64 + col as u16,
                    flip: self.flip,
                    on: vec![false; self.dip_pos as usize],
                }),
                _ => None,
            },
            Tool::Button => match local {
                Hole::Main { col, .. } => (col + 3 <= COLS).then(|| Placed::Button {
                    col: bi as u16 * 64 + col as u16,
                    pressed: false,
                }),
                _ => None,
            },
            Tool::SevenSeg => match local {
                Hole::Main { col, .. } => (col + 5 <= COLS).then(|| Placed::SevenSeg {
                    col: bi as u16 * 64 + col as u16,
                    color: self.led_color,
                    common_anode: true,
                }),
                _ => None,
            },
            Tool::Pot => match local {
                Hole::Main { col, row } => (col + 3 <= COLS).then(|| Placed::Pot {
                    col: bi as u16 * 64 + col as u16,
                    row,
                    ohms: 10_000.0,
                    pos: 0.5,
                }),
                _ => None,
            },
            Tool::Lcd | Tool::Lcd2004 => match local {
                Hole::Main { col, row } => (col + 16 <= COLS).then(|| Placed::Lcd {
                    col: bi as u16 * 64 + col as u16,
                    row,
                    size: if t == Tool::Lcd2004 { LcdSize::C20x4 } else { LcdSize::C16x2 },
                    color: self.lcd_color,
                }),
                _ => None,
            },
            Tool::LcdI2c | Tool::Lcd2004I2c => match local {
                Hole::Main { col, row } => (col + 4 <= COLS).then(|| Placed::LcdI2c {
                    col: bi as u16 * 64 + col as u16,
                    row,
                    addr: 0x27,
                    size: if t == Tool::Lcd2004I2c { LcdSize::C20x4 } else { LcdSize::C16x2 },
                    color: self.lcd_color,
                    contrast: default_lcd_i2c_contrast(),
                }),
                _ => None,
            },
            Tool::BjtNpn | Tool::BjtPnp => match local {
                Hole::Main { col, row } => (col + 3 <= COLS).then(|| Placed::Bjt {
                    col: bi as u16 * 64 + col as u16,
                    row,
                    pnp: t == Tool::BjtPnp,
                }),
                _ => None,
            },
            Tool::Resistor => Self::default_second_hole(t, h, self.place_rot).map(|b| Placed::Resistor { a: h, b, ohms: self.ohms }),
            Tool::CapNonPol => Self::default_second_hole(t, h, self.place_rot).map(|b| Placed::Capacitor { a: h, b, farads: self.cap_nonpol_f, polarized: false }),
            Tool::CapPol => Self::default_second_hole(t, h, self.place_rot).map(|b| Placed::Capacitor { a: h, b, farads: self.cap_pol_f, polarized: true }),
            Tool::Led => Self::default_second_hole(t, h, self.place_rot).map(|b| Placed::Led { anode: h, cathode: b, color: self.led_color }),
            Tool::Diode => Self::default_second_hole(t, h, self.place_rot).map(|b| Placed::Diode { anode: h, cathode: b, vf: self.diode_vf, vz: None }),
            Tool::Zener => Self::default_second_hole(t, h, self.place_rot).map(|b| Placed::Diode { anode: h, cathode: b, vf: self.diode_vf, vz: Some(self.zener_vz) }),
            Tool::Supply => Self::default_second_hole(t, h, self.place_rot).map(|b| Placed::Supply { plus: h, minus: b, volts: 5.0, on: true }),
            Tool::Generator => Self::default_second_hole(t, h, self.place_rot).map(|b| Placed::Generator {
                out: h,
                gnd: b,
                freq: self.gen_freq,
                vpp: self.gen_vpp,
                offset: self.gen_off,
                on: true,
                wave: self.gen_wave,
            }),
            Tool::Probe => Some(Placed::Probe { hole: h, ch: self.probe_ch }),
            _ => None,
        };
        if let Some(part) = preview_part {
            let valid = self.board.clone().add(part.clone(), &self.lib).is_ok();
            self.paint_part_preview(p, at, u, &part, valid, None);
        } else {
            p.circle_stroke(at(h), (0.65 * u).max(2.5), Stroke::new(2.0_f32, Color32::from_rgb(235, 70, 70)));
        }
        let _ = geo;
    }

    fn part_anchor_hole(part: &Placed) -> Option<Hole> {
        match part {
            Placed::Wire { a, .. } => Some(*a),
            Placed::Resistor { a, .. } => Some(*a),
            Placed::Capacitor { a, .. } => Some(*a),
            Placed::Led { anode, .. } => Some(*anode),
            Placed::Diode { anode, .. } => Some(*anode),
            Placed::Ic { col, .. } => Some(Hole::main_at((*col / 64) as u8, (*col % 64) as u8, 4)),
            Placed::Dip { col, .. } => Some(Hole::main_at((*col / 64) as u8, (*col % 64) as u8, 4)),
            Placed::Button { col, .. } => Some(Hole::main_at((*col / 64) as u8, (*col % 64) as u8, 4)),
            Placed::SevenSeg { col, .. } => Some(Hole::main_at((*col / 64) as u8, (*col % 64) as u8, 2)),
            Placed::Pot { col, row, .. } => Some(Hole::main_at((*col / 64) as u8, (*col % 64) as u8, *row)),
            Placed::Lcd { col, row, .. } => Some(Hole::main_at((*col / 64) as u8, (*col % 64) as u8, *row)),
            Placed::LcdI2c { col, row, .. } => Some(Hole::main_at((*col / 64) as u8, (*col % 64) as u8, *row)),
            Placed::Bjt { col, row, .. } => Some(Hole::main_at((*col / 64) as u8, (*col % 64) as u8, *row)),
            Placed::Supply { plus, .. } => Some(*plus),
            Placed::Generator { out, .. } => Some(*out),
            Placed::Probe { hole, .. } => Some(*hole),
        }
    }

    fn fmt_farad(f: f64) -> String {
        if f >= 1.0 {
            format!("{f:.2} F")
        } else if f >= 1e-3 {
            format!("{:.2} mF", f * 1e3)
        } else if f >= 1e-6 {
            let u = f * 1e6;
            if (u.fract()).abs() < 1e-4 { format!("{u:.0} µF") } else { format!("{u:.2} µF") }
        } else if f >= 1e-9 {
            let n = f * 1e9;
            if (n.fract()).abs() < 1e-4 { format!("{n:.0} nF") } else { format!("{n:.2} nF") }
        } else {
            format!("{:.0} pF", f * 1e12)
        }
    }

    fn paint_capacitor_body(
        p: &egui::Painter,
        pa: Pos2,
        pb: Pos2,
        u: f32,
        polarized: bool,
        alpha: f32,
        warned: bool,
    ) -> Rect {
        let delta = pb - pa;
        let dist = delta.length();
        let dir = if dist > 1e-3 { delta / dist } else { Vec2::X };
        let up = Vec2::new(dir.y, -dir.x);
        let mid = pa.lerp(pb, 0.5);
        let leg_w = (u * 0.22).max(1.1);
        let leg_col = Color32::from_rgb(172, 178, 186).gamma_multiply(alpha);

        if polarized {
            let r = (1.12 * u).max(4.4);
            let body_h = 2.4 * u;
            let base_c = mid + up * (r + 0.56 * u);
            let top_c = base_c + up * body_h;
            let body_mid = base_c.lerp(top_c, 0.5);

            // Hai chân kim loại (+ ở pa, - ở pb) hở rõ phần terminal phía dưới
            let leg_a_top = pa + up * (0.60 * u + r * 0.45);
            let leg_b_top = pb + up * (0.60 * u + r * 0.45);
            p.line_segment([pa, leg_a_top], Stroke::new(leg_w, leg_col));
            p.line_segment([pb, leg_b_top], Stroke::new(leg_w, leg_col));

            let dark = if warned {
                Color32::from_rgb(120, 36, 36)
            } else {
                Color32::from_rgb(40, 41, 45)
            }
            .gamma_multiply(alpha);
            let rim = Color32::from_rgb(24, 25, 28).gamma_multiply(alpha);
            let stripe = Color32::from_rgb(142, 145, 152).gamma_multiply(alpha);
            let cap_top = Color32::from_rgb(202, 204, 208).gamma_multiply(alpha);

            // Đế tròn dưới + thân trụ đen
            p.line_segment([base_c - dir * (r * 0.45), base_c + dir * (r * 0.45)], Stroke::new(r * 1.15, rim));
            p.line_segment([base_c, top_c], Stroke::new(r * 2.0, dark));
            p.circle_filled(base_c, r * 0.98, dark);

            // Vạch xám cực âm (-) nằm dọc phía pb
            let s_off = dir * (r * 0.56);
            p.line_segment([base_c + s_off, top_c - up * (r * 0.15) + s_off], Stroke::new((r * 0.44).max(2.0), stripe));

            // Mặt trên kim loại sáng + viền đen
            p.circle_filled(top_c, r * 0.98, dark);
            p.circle_filled(top_c, r * 0.70, cap_top);
            // Dấu + nhỏ ở phía chân dương để dễ phân biệt
            let plus_c = body_mid - dir * (r * 0.45);
            let ps = (0.22 * u).max(1.5);
            p.line_segment([plus_c - dir * ps, plus_c + dir * ps], Stroke::new(1.2_f32, Color32::from_rgb(210, 214, 220).gamma_multiply(alpha)));
            p.line_segment([plus_c - up * ps, plus_c + up * ps], Stroke::new(1.2_f32, Color32::from_rgb(210, 214, 220).gamma_multiply(alpha)));

            Rect::from_two_pos(base_c, top_c).expand(r * 1.1).union(Rect::from_two_pos(pa, pb).expand(0.25 * u))
        } else {
            let leg_col = Color32::from_rgb(156, 160, 166).gamma_multiply(alpha);
            let leg_w = (u * 0.26).max(1.4);
            let leg_h = 0.68 * u;
            p.line_segment([pa, pa + up * leg_h], Stroke::new(leg_w, leg_col));
            p.line_segment([pb, pb + up * leg_h], Stroke::new(leg_w, leg_col));

            let blue = if warned {
                Color32::from_rgb(210, 75, 75)
            } else {
                Color32::from_rgb(46, 84, 148)
            }
            .gamma_multiply(alpha);

            let pt = |x: f32, y: f32| mid + dir * (x * u) + up * (y * u);
            let mut contour: Vec<Pos2> = vec![
                pt(-0.62, 0.56),
                pt(-0.52, 0.50),
                pt(-0.38, 0.55),
                pt(-0.20, 0.64),
                pt(0.0, 0.68),
                pt(0.20, 0.64),
                pt(0.38, 0.55),
                pt(0.52, 0.50),
                pt(0.62, 0.56),
                pt(0.68, 0.85),
                pt(0.84, 1.15),
                pt(1.02, 1.48),
            ];
            let dome_r = 1.06_f32;
            let dome_cy = 1.82_f32;
            let steps = 20usize;
            for i in 0..=steps {
                let th = -0.314 + (i as f32 / steps as f32) * (std::f32::consts::PI + 0.628);
                contour.push(pt(dome_r * th.cos(), dome_cy + dome_r * th.sin()));
            }
            contour.extend([pt(-1.02, 1.48), pt(-0.84, 1.15), pt(-0.68, 0.85)]);

            let body_c = pt(0.0, 1.58);
            let mut mesh = egui::Mesh::default();
            mesh.colored_vertex(body_c, blue);
            for &v in &contour {
                mesh.colored_vertex(v, blue);
            }
            let n = contour.len() as u32;
            for i in 0..n {
                mesh.add_triangle(0, 1 + i, 1 + (i + 1) % n);
            }
            p.add(egui::Shape::mesh(mesh));
            p.add(egui::Shape::closed_line(contour, Stroke::new(1.0_f32, blue)));

            // Vệt sáng bóng cong ở góc trên-trái thân tụ gốm
            let hi_col = Color32::from_rgba_unmultiplied(195, 214, 244, (130.0 * alpha) as u8);
            let hi_r = dome_r * 0.83;
            let hi_steps = 8usize;
            for i in 0..hi_steps {
                let t0 = i as f32 / hi_steps as f32;
                let t1 = (i + 1) as f32 / hi_steps as f32;
                let a0 = 2.15 + t0 * 0.92;
                let a1 = 2.15 + t1 * 0.92;
                let tm = (t0 + t1) * 0.5;
                let w = ((1.0 - (tm * 2.0 - 1.0).powi(2)) * 0.16 * u).max(0.9);
                p.line_segment(
                    [
                        pt(hi_r * a0.cos(), dome_cy + hi_r * a0.sin()),
                        pt(hi_r * a1.cos(), dome_cy + hi_r * a1.sin()),
                    ],
                    Stroke::new(w, hi_col),
                );
            }

            Rect::from_center_size(pt(0.0, 1.75), Vec2::splat(2.3 * u)).union(Rect::from_two_pos(pa, pb).expand(0.25 * u))
        }
    }

    fn paint_button_body(
        p: &egui::Painter,
        p0: Pos2,
        p1: Pos2,
        p2: Pos2,
        p3: Pos2,
        u: f32,
        pressed: bool,
        alpha: f32,
        outline: Option<Stroke>,
    ) -> Rect {
        let center = p0.lerp(p3, 0.5);
        let dx = p1 - p0;
        let dy = p2 - p0;
        let ry = if dy.length() > 1e-3 { dy.normalized() } else { Vec2::Y };
        let leg_col = Color32::from_rgb(185, 192, 200).gamma_multiply(alpha);
        let tip_col = Color32::from_rgb(160, 168, 178).gamma_multiply(alpha);
        for pp in [p0, p1, p2, p3] {
            let inward = if (pp - center).dot(ry) > 0.0 { -ry } else { ry };
            p.line_segment([pp, pp + inward * (0.48 * u)], Stroke::new((0.26 * u).max(1.5), leg_col));
            p.circle_filled(pp, (0.16 * u).max(1.0), tip_col);
        }

        let w = dx.length() + 0.36 * u;
        let h = (dy.length() - 0.68 * u).max(1.1 * u);
        let swap = dx.x.abs() < dx.y.abs();
        let rect = Rect::from_center_size(center, if swap { Vec2::new(h, w) } else { Vec2::new(w, h) });
        p.rect_filled(rect, 3.0, Color32::from_rgb(196, 200, 204).gamma_multiply(alpha));
        if let Some(st) = outline {
            p.rect_stroke(rect, 3.0, st, StrokeKind::Outside);
        } else {
            p.rect_stroke(rect, 3.0, Stroke::new(1.2_f32, Color32::from_rgb(122, 128, 134).gamma_multiply(alpha)), StrokeKind::Inside);
        }
        let inner = rect.shrink((0.16 * u).min(rect.height() * 0.14));
        p.rect_filled(inner, 2.0, Color32::from_rgb(56, 62, 70).gamma_multiply(alpha));
        let cap_r = (rect.width().min(rect.height()) * 0.32).max(2.5);
        let cap_col = if pressed { Color32::from_rgb(45, 183, 163) } else { Color32::from_rgb(26, 30, 34) }.gamma_multiply(alpha);
        p.circle_filled(rect.center(), cap_r, cap_col);
        p.circle_stroke(rect.center(), cap_r, Stroke::new(1.0_f32, Color32::from_rgb(90, 98, 108).gamma_multiply(alpha)));
        rect
    }

    fn paint_diode_body(
        p: &egui::Painter,
        pa: Pos2,
        pk: Pos2,
        u: f32,
        is_zener: bool,
        alpha: f32,
        warned: bool,
    ) -> Rect {
        let delta = pk - pa;
        let dist = delta.length();
        let dir = if dist > 1e-3 { delta / dist } else { Vec2::Y };
        let perp = Vec2::new(-dir.y, dir.x);
        let mid = pa.lerp(pk, 0.5);

        let lead_c = Color32::from_rgb(170, 175, 184).gamma_multiply(alpha);
        p.line_segment([pa, pk], Stroke::new((u * 0.22).max(1.0), lead_c));
        p.circle_filled(pa, (u * 0.22).max(1.0), Color32::from_rgb(150, 155, 164).gamma_multiply(alpha));
        p.circle_filled(pk, (u * 0.22).max(1.0), Color32::from_rgb(150, 155, 164).gamma_multiply(alpha));

        let body_len = (2.35 * u).min(dist * 0.72).max(u * 1.0);
        let half_l = body_len * 0.5;
        let half_w = (0.45 * u).max(1.7);

        let (base_body, band_base) = if is_zener {
            (Color32::from_rgb(228, 128, 56), Color32::from_rgb(42, 44, 48))
        } else {
            (Color32::from_rgb(48, 50, 54), Color32::from_rgb(176, 182, 190))
        };
        let body_c = (if warned { Color32::from_rgb(255, 130, 110) } else { base_body }).gamma_multiply(alpha);
        let edge_c = Self::darker(base_body, 0.65).gamma_multiply(alpha);
        let band_c = band_base.gamma_multiply(alpha);

        let quad = |c0: Pos2, c1: Pos2, hw: f32| -> Vec<Pos2> {
            vec![
                c0 - perp * hw,
                c0 + perp * hw,
                c1 + perp * hw,
                c1 - perp * hw,
            ]
        };

        let p0 = mid - dir * half_l;
        let p1 = mid + dir * half_l;
        p.add(egui::Shape::convex_polygon(quad(p0, p1, half_w), body_c, Stroke::new(1.0_f32, edge_c)));

        // Vạch cathode nằm gần đầu cathode (pk)
        let b0 = mid + dir * (half_l * 0.42);
        let b1 = mid + dir * (half_l * 0.68);
        p.add(egui::Shape::convex_polygon(quad(b0, b1, half_w * 0.96), band_c, Stroke::NONE));

        // Ánh sáng dọc thân trụ để tạo khối 3D
        let hi_c = Color32::from_rgba_unmultiplied(255, 255, 255, (55.0 * alpha) as u8);
        let hi_off = perp * (half_w * 0.45);
        p.line_segment([p0 - hi_off, p1 - hi_off], Stroke::new((half_w * 0.28).max(0.8), hi_c));

        Rect::from_center_size(mid, Vec2::new(body_len + 0.5 * u, half_w * 2.4 + 0.4 * u))
    }

    fn paint_free_part(
        &self,
        p: &egui::Painter,
        center: Pos2,
        rot: u8,
        u: f32,
        kind: &orion_core::breadboard::FreePartKind,
        free_id: Option<u16>,
        alpha: f32,
    ) -> (Rect, Vec<Pos2>) {
        use orion_core::breadboard::FreePartKind;
        let offs = Self::free_part_pin_offsets(kind, &self.lib);
        let pins: Vec<Pos2> = offs.iter().map(|&o| center + Self::rot_vec(o, rot) * u).collect();
        let cidx = free_id.and_then(|id| self.built.as_ref()?.free_map.get(&id)?.first().copied());

        // Vẽ chân kim loại tại các đầu nối
        let pin_r = (0.28 * u).max(1.5);
        for &pt in &pins {
            p.circle_filled(pt, pin_r + 0.8, Color32::from_rgb(70, 75, 84).gamma_multiply(alpha));
            p.circle_filled(pt, pin_r, Color32::from_rgb(205, 212, 222).gamma_multiply(alpha));
        }

        let body_rect = match kind {
            FreePartKind::Resistor { ohms } => {
                let (pa, pb) = (pins[0], pins[1]);
                let delta = pb - pa;
                let dist = delta.length();
                let dir = if dist > 1e-3 { delta / dist } else { Vec2::X };
                let perp = Vec2::new(-dir.y, dir.x);
                let mid = pa.lerp(pb, 0.5);
                p.line_segment([pa, pb], Stroke::new((u * 0.22).max(1.0), Color32::from_rgb(175, 180, 188).gamma_multiply(alpha)));
                let body_len = (2.4 * u).min(dist * 0.72).max(u * 1.0);
                let half = dir * (body_len * 0.5);
                let cap_w = (0.90 * u).max(3.4);
                let waist_w = (0.70 * u).max(2.6);
                let r_col = Color32::from_rgb(218, 192, 144).gamma_multiply(alpha);
                let r_edge = Self::darker(Color32::from_rgb(218, 192, 144), 0.72).gamma_multiply(alpha);
                p.line_segment([mid - half, mid + half], Stroke::new(waist_w + 1.2, r_edge));
                p.line_segment([mid - half, mid + half], Stroke::new(waist_w, r_col));
                for end in [-0.36_f32, 0.36] {
                    let c = mid + dir * (body_len * end);
                    p.circle_filled(c, cap_w * 0.52, r_edge);
                    p.circle_filled(c, cap_w * 0.46, r_col);
                }
                for (idx, bcol) in Self::resistor_bands(*ohms).into_iter().enumerate() {
                    let t = [-0.30, -0.10, 0.10, 0.31][idx];
                    let w = if idx == 0 || idx == 3 { cap_w * 0.44 } else { waist_w * 0.48 };
                    let bc = mid + dir * (body_len * t);
                    p.line_segment([bc - perp * w, bc + perp * w], Stroke::new((body_len * 0.095).max(1.3), bcol.gamma_multiply(alpha)));
                }
                let span = (pb - pa).abs() + Vec2::splat(cap_w + 0.6 * u);
                Rect::from_center_size(mid, span)
            }
            FreePartKind::Diode { vz, .. } => Self::paint_diode_body(p, pins[0], pins[1], u, vz.is_some(), alpha, false),
            FreePartKind::Capacitor { polarized, .. } => Self::paint_capacitor_body(p, pins[0], pins[1], u, *polarized, alpha, false),
            FreePartKind::Led { color } => {
                let (pa, pk) = (pins[0], pins[1]);
                let mid = pa.lerp(pk, 0.5);
                let dir = if (pk - pa).length() > 1e-3 { (pk - pa).normalized() } else { Vec2::X };
                let up = Vec2::new(dir.y, -dir.x);
                let dome_c = mid + up * (1.35 * u);
                let r = (0.86 * u).max(3.5);
                let leg_w = (u * 0.22).max(1.2);
                let leg_a_top = pa + up * (1.35 * u - r * 0.68);
                let leg_k_top = pk + up * (1.35 * u - r * 0.68);
                p.line_segment([pa, leg_a_top], Stroke::new(leg_w, Color32::from_rgb(185, 190, 198).gamma_multiply(alpha)));
                p.line_segment([pk, leg_k_top], Stroke::new(leg_w, Color32::from_rgb(155, 160, 168).gamma_multiply(alpha)));
                let bright = cidx.and_then(|ci| self.sol.led.get(&ci)).map(|l| l.brightness).unwrap_or(0.0) as f32;
                let base_c = Self::led_rgb(*color);
                if bright > 0.05 {
                    p.circle_filled(dome_c, u * (1.8 + 0.6 * bright), base_c.gamma_multiply(0.38 * bright));
                }
                let rim = Self::darker(base_c, 0.55).gamma_multiply(alpha);
                let body_c = (if bright > 0.05 { base_c } else { Self::darker(base_c, 0.52) }).gamma_multiply(alpha);
                // Đế phẳng + thân + vòm (giống LED trên breadboard)
                let collar_c = dome_c - up * (r * 0.68);
                p.line_segment([collar_c - dir * (r * 1.12), collar_c + dir * (r * 1.12)], Stroke::new(r * 0.50, rim));
                let body_a = dome_c - up * (r * 0.65);
                let body_b = dome_c + up * (r * 0.05);
                p.line_segment([body_a, body_b], Stroke::new(r * 1.92, body_c));
                p.circle_filled(dome_c + up * (r * 0.58), r * 0.96, body_c);
                p.circle_filled(dome_c + up * (r * 0.72) - dir * (r * 0.34), (0.20 * u).max(1.0), Color32::from_rgba_unmultiplied(255, 255, 255, 165));
                Rect::from_center_size(dome_c, Vec2::splat(r * 2.4)).union(Rect::from_two_pos(pa, pk).expand(0.3 * u))
            }
            FreePartKind::Button { pressed } => {
                Self::paint_button_body(p, pins[0], pins[1], pins[2], pins[3], u, *pressed, alpha, None)
            }
            FreePartKind::Pot { pos, .. } => {
                let sz = if (rot & 1) == 1 { Vec2::new(2.2 * u, 2.8 * u) } else { Vec2::new(2.8 * u, 2.2 * u) };
                let r = Rect::from_center_size(center, sz);
                p.rect_filled(r, 3.0, Color32::from_rgb(44, 98, 178).gamma_multiply(alpha));
                p.circle_filled(center, 0.72 * u, Color32::from_rgb(235, 238, 244).gamma_multiply(alpha));
                let ang = -2.2 + (*pos as f32) * 4.4;
                let tip = center + Vec2::new(ang.sin(), -ang.cos()) * (0.55 * u);
                p.line_segment([center, tip], Stroke::new(2.0_f32, Color32::from_rgb(40, 50, 68).gamma_multiply(alpha)));
                r
            }
            FreePartKind::Dip { positions, on } => {
                let w = (*positions as f32 + 0.5) * u;
                let h = 2.4 * u;
                let sz = if (rot & 1) == 1 { Vec2::new(h, w) } else { Vec2::new(w, h) };
                let r = Rect::from_center_size(center, sz);
                p.rect_filled(r, 2.5, Color32::from_rgb(195, 42, 42).gamma_multiply(alpha));
                p.rect_stroke(r, 2.5, Stroke::new(1.0_f32, Color32::from_rgb(120, 22, 22).gamma_multiply(alpha)), StrokeKind::Inside);
                let n = *positions as usize;
                let cx = (n.saturating_sub(1)) as f32 * 0.5;
                for sw in 0..n {
                    let is_on = on.get(sw).copied().unwrap_or(false);
                    let sc = center + Self::rot_vec(Vec2::new(sw as f32 - cx, 0.0), rot) * u;
                    let slot = Rect::from_center_size(sc, if (rot & 1) == 1 { Vec2::new(1.2 * u, 0.55 * u) } else { Vec2::new(0.55 * u, 1.2 * u) });
                    p.rect_filled(slot, 1.0, Color32::from_rgb(45, 14, 14).gamma_multiply(alpha));
                    let knob_off = Self::rot_vec(Vec2::new(0.0, if is_on { -0.28 * u } else { 0.28 * u }), rot);
                    p.rect_filled(Rect::from_center_size(sc + knob_off, Vec2::splat(0.45 * u)), 1.0, Color32::WHITE.gamma_multiply(alpha));
                }
                r
            }
            FreePartKind::Ic { kind } => {
                let ic_opt = self.lib.get(kind);
                let n = ic_opt.as_ref().map(|ic| ic.n_pins()).unwrap_or(14);
                if n == 3 {
                    let is_to220 = ic_opt.as_ref().is_some_and(|ic| ic.def.package == "TO220");
                    let sz = |w: f32, h: f32| if (rot & 1) == 1 { Vec2::new(h, w) } else { Vec2::new(w, h) };
                    let body_h = if is_to220 { 1.4 * u } else { 1.65 * u };
                    let body_c = center + Self::rot_vec(Vec2::new(0.0, if is_to220 { -0.9 * u } else { -1.0 * u }), rot);
                    let r = Rect::from_center_size(body_c, sz(2.85 * u, body_h));
                    let tab_h = if is_to220 { 1.2 * u } else { 0.45 * u };
                    let tab_c = body_c + Self::rot_vec(Vec2::new(0.0, -(r.height() * 0.5 + tab_h * 0.45)), rot);
                    let tab = Rect::from_center_size(tab_c, sz(if is_to220 { 2.6 * u } else { 1.4 * u }, tab_h));
                    p.rect_filled(tab, 1.5, Color32::from_rgb(175, 182, 190).gamma_multiply(alpha));
                    if is_to220 {
                        p.circle_filled(tab_c, (0.34 * u).max(1.5), Color32::from_rgb(24, 26, 30).gamma_multiply(alpha));
                    }
                    p.rect_filled(r, 2.0, Color32::from_rgb(36, 39, 44).gamma_multiply(alpha));
                    p.rect_stroke(r, 2.0, Stroke::new(1.0_f32, Color32::from_rgb(90, 96, 108).gamma_multiply(alpha)), StrokeKind::Inside);
                    let disp_kind = match kind.as_str() {
                        "AMS1117-3.3" => "AMS1117\n3.3V",
                        "AMS1117-5.0" => "AMS1117\n5V",
                        _ => kind.as_str(),
                    };
                    p.text(body_c, Align2::CENTER_CENTER, disp_kind, FontId::monospace((0.50 * u).max(5.5)), Color32::from_rgb(220, 225, 232).gamma_multiply(alpha));
                    r.union(tab)
                } else {
                    let half = (n / 2).max(2);
                    let w = (half as f32 + 0.4) * u;
                    let h = 2.5 * u;
                    let sz = if (rot & 1) == 1 { Vec2::new(h, w) } else { Vec2::new(w, h) };
                    let r = Rect::from_center_size(center, sz);
                    p.rect_filled(r, 2.0, Color32::from_rgb(38, 42, 48).gamma_multiply(alpha));
                    p.rect_stroke(r, 2.0, Stroke::new(1.0_f32, Color32::from_rgb(90, 96, 108).gamma_multiply(alpha)), StrokeKind::Inside);
                    let notch = center + Self::rot_vec(Vec2::new(-w * 0.5, 0.0), rot);
                    p.with_clip_rect(r).circle_filled(notch, (0.36 * u).max(1.5), Color32::from_rgb(20, 22, 26).gamma_multiply(alpha));
                    p.text(center, Align2::CENTER_CENTER, kind, FontId::monospace((0.75 * u).max(7.5)), Color32::from_rgb(220, 225, 232).gamma_multiply(alpha));
                    r
                }
            }
            FreePartKind::SevenSeg { color, .. } => {
                let sz = if (rot & 1) == 1 { Vec2::new(4.4 * u, 5.4 * u) } else { Vec2::new(5.4 * u, 4.4 * u) };
                let r = Rect::from_center_size(center, sz);
                p.rect_filled(r, 3.0, Color32::from_rgb(24, 26, 30).gamma_multiply(alpha));
                p.rect_stroke(r, 3.0, Stroke::new(1.2_f32, Color32::from_rgb(68, 74, 84).gamma_multiply(alpha)), StrokeKind::Inside);
                let seg_br: [f32; 8] = std::array::from_fn(|i| {
                    cidx.and_then(|ci| self.sol.led.get(&(ci + 1 + i)))
                        .map(|l| l.brightness as f32)
                        .unwrap_or(0.0)
                });
                Self::paint_seven_seg_face(p, center, 4.6 * u, 3.7 * u, rot, *color, alpha, seg_br);
                r
            }
            FreePartKind::Lcd { size, color } => {
                let lcd_view = cidx.and_then(|ci| self.sol.lcd.get(&ci));
                Self::paint_lcd_free(p, center, &pins, rot, u, alpha, *size, *color, lcd_view)
            }
            FreePartKind::LcdI2c { size, color, contrast, .. } => {
                let lcd_view = cidx.and_then(|ci| self.sol.lcd.get(&ci));
                Self::paint_lcd_i2c_free(p, center, &pins, rot, u, alpha, None, *size, *color, *contrast, lcd_view)
            }
            FreePartKind::Bjt { pnp } => {
                Self::paint_bjt_body(p, pins[0], pins[1], pins[2], u, *pnp, alpha, None)
            }
        };

        // Đảm bảo hitbox bao gồm cả các chân
        let mut hit = body_rect;
        for &pt in &pins {
            hit = hit.union(Rect::from_center_size(pt, Vec2::splat(0.8 * u)));
        }
        (hit, pins)
    }

    fn lerp_color32(a: Color32, b: Color32, t: f32) -> Color32 {
        let t = t.clamp(0.0, 1.0);
        Color32::from_rgb(
            (a.r() as f32 + (b.r() as f32 - a.r() as f32) * t).round() as u8,
            (a.g() as f32 + (b.g() as f32 - a.g() as f32) * t).round() as u8,
            (a.b() as f32 + (b.b() as f32 - a.b() as f32) * t).round() as u8,
        )
    }

    fn lcd_screen_color(color: LcdColor, lcd_view: Option<&orion_core::circuit::LcdView>) -> Color32 {
        match (color, lcd_view) {
            (LcdColor::Green, Some(v)) if v.powered && v.backlight => {
                let c = v.contrast_level.clamp(0.0, 1.0);
                if c <= 0.70 {
                    Self::lerp_color32(Color32::from_rgb(122, 166, 56), Color32::from_rgb(148, 196, 68), c / 0.70)
                } else {
                    Self::lerp_color32(Color32::from_rgb(148, 196, 68), Color32::from_rgb(138, 184, 60), (c - 0.70) / 0.30)
                }
            }
            (LcdColor::Green, Some(v)) if v.powered => Color32::from_rgb(118, 152, 62),
            (LcdColor::Green, _) => Color32::from_rgb(112, 142, 64),
            (LcdColor::Blue, Some(v)) if v.powered && v.backlight => {
                let c = v.contrast_level.clamp(0.0, 1.0);
                if c <= 0.70 {
                    Self::lerp_color32(Color32::from_rgb(20, 76, 158), Color32::from_rgb(36, 118, 212), c / 0.70)
                } else {
                    Self::lerp_color32(Color32::from_rgb(36, 118, 212), Color32::from_rgb(56, 142, 232), (c - 0.70) / 0.30)
                }
            }
            (LcdColor::Blue, Some(v)) if v.powered => Color32::from_rgb(26, 62, 118),
            (LcdColor::Blue, _) => Color32::from_rgb(24, 52, 98),
        }
    }

    fn paint_lcd_dot_matrix(
        p: &egui::Painter,
        screen: Rect,
        rot: u8,
        alpha: f32,
        size: LcdSize,
        color: LcdColor,
        lcd_view: Option<&orion_core::circuit::LcdView>,
    ) {
        let is_blue = color == LcdColor::Blue;
        let cols = size.cols();
        let rows = size.rows();
        let r_dir = Self::rot_vec(Vec2::X, rot);
        let d_dir = Self::rot_vec(Vec2::Y, rot);
        let scr_w = if (rot & 1) == 1 { screen.height() } else { screen.width() };
        let scr_h = if (rot & 1) == 1 { screen.width() } else { screen.height() };
        let avail_w = (scr_w * 0.89).max(1.0);
        let avail_h = (scr_h * 0.84).max(1.0);

        let w_units = cols as f32 + (cols.saturating_sub(1) as f32) * 0.18;
        let h_units = 1.6 * (rows as f32 + (rows.saturating_sub(1) as f32) * 0.16);
        let cell_w = (avail_w / w_units).min(avail_h / h_units);
        let cell_h = cell_w * 1.6;
        let gap_x = cell_w * 0.18;
        let gap_y = cell_h * 0.16;
        let total_w = cols as f32 * cell_w + (cols.saturating_sub(1) as f32) * gap_x;
        let total_h = rows as f32 * cell_h + (rows.saturating_sub(1) as f32) * gap_y;
        let origin = screen.center() - r_dir * (total_w * 0.5) - d_dir * (total_h * 0.5);

        let cell_pad_col = if is_blue {
            Color32::from_rgba_unmultiplied(18, 56, 122, (72.0 * alpha) as u8)
        } else {
            Color32::from_rgba_unmultiplied(92, 134, 42, (64.0 * alpha) as u8)
        };
        let off_dot_col = if is_blue {
            Color32::from_rgba_unmultiplied(45, 98, 175, (48.0 * alpha) as u8)
        } else {
            Color32::from_rgba_unmultiplied(78, 118, 34, (48.0 * alpha) as u8)
        };

        let active_view = lcd_view.filter(|v| v.powered && v.contrast > 0);
        let (on_col, over_block) = if let Some(v) = active_view {
            let c = v.contrast_level.clamp(0.0, 1.0);
            let intensity = if c < 0.70 {
                ((c - 0.12) / (0.70 - 0.12)).clamp(0.18, 1.0)
            } else {
                1.0
            };
            let base_on = if is_blue {
                let target = if v.backlight {
                    Color32::from_rgb(236, 246, 255)
                } else {
                    Color32::from_rgb(142, 182, 230)
                };
                Self::lerp_color32(Color32::from_rgb(45, 98, 175), target, intensity)
            } else if v.contrast >= 3 {
                Color32::from_rgb(12, 26, 10)
            } else {
                Self::lerp_color32(Color32::from_rgb(78, 118, 34), Color32::from_rgb(18, 38, 14), intensity)
            };
            let over = if v.contrast >= 3 {
                if c > 0.85 { ((c - 0.85) / 0.15).clamp(0.35, 1.0) } else { 1.0 }
            } else {
                0.0
            };
            (base_on.gamma_multiply(alpha), over)
        } else {
            (Color32::TRANSPARENT, 0.0)
        };
        let over_col = if over_block > 0.0 {
            Self::lerp_color32(off_dot_col, on_col, over_block)
        } else {
            off_dot_col
        };

        let blink_on = if active_view.is_some_and(|v| v.blink && v.cursor.is_some()) {
            ((p.ctx().input(|i| i.time) * 2.0) as i64) % 2 == 0
        } else {
            false
        };

        let cell_sz = if (rot & 1) == 1 { Vec2::new(cell_h, cell_w) } else { Vec2::new(cell_w, cell_h) };
        let pix_step_x = cell_w / 5.0;
        let pix_step_y = cell_h / 8.0;
        let dot_w = (pix_step_x * 0.80).max(0.6);
        let dot_h = (pix_step_y * 0.80).max(0.6);
        let dot_sz = if (rot & 1) == 1 { Vec2::new(dot_h, dot_w) } else { Vec2::new(dot_w, dot_h) };
        let draw_off_dots = pix_step_x >= 0.75;

        for row in 0..rows {
            for col in 0..cols {
                let cell_tl = origin + r_dir * (col as f32 * (cell_w + gap_x)) + d_dir * (row as f32 * (cell_h + gap_y));
                let cell_c = cell_tl + r_dir * (cell_w * 0.5) + d_dir * (cell_h * 0.5);
                p.rect_filled(Rect::from_center_size(cell_c, cell_sz), 0.0, cell_pad_col);

                let active_bm = active_view.map(|v| {
                    let mut bm = if v.contrast >= 3 && over_block >= 0.99 {
                        [0x1F; 8]
                    } else {
                        v.cell_bitmap(row, col)
                    };
                    if v.cursor == Some((row, col)) {
                        if v.cursor_on {
                            bm[7] = 0x1F;
                        }
                        if v.blink && blink_on {
                            bm = [0x1F; 8];
                        }
                    }
                    bm
                });

                if !draw_off_dots && active_bm.is_none() && over_block <= 0.0 {
                    continue;
                }
                for pr in 0..8usize {
                    let row_bits = active_bm.map_or(0, |bm| bm[pr]);
                    for pc in 0..5usize {
                        let on = active_bm.is_some() && ((row_bits >> (4 - pc)) & 1) != 0;
                        if on || draw_off_dots || over_block > 0.0 {
                            let pc_pos = cell_tl
                                + r_dir * ((pc as f32 + 0.5) * pix_step_x)
                                + d_dir * ((pr as f32 + 0.5) * pix_step_y);
                            p.rect_filled(
                                Rect::from_center_size(pc_pos, dot_sz),
                                0.0,
                                if on { on_col } else { over_col },
                            );
                        }
                    }
                }
            }
        }
    }

    fn paint_lcd_free(
        p: &egui::Painter,
        center: Pos2,
        pins: &[Pos2],
        rot: u8,
        u: f32,
        alpha: f32,
        size: LcdSize,
        color: LcdColor,
        lcd_view: Option<&orion_core::circuit::LcdView>,
    ) -> Rect {
        let r_dir = Self::rot_vec(Vec2::X, rot);
        let d_dir = Self::rot_vec(Vec2::Y, rot);
        let swap_sz = |w: f32, h: f32| if (rot & 1) == 1 { Vec2::new(h, w) } else { Vec2::new(w, h) };

        let (pcb_w, pcb_h, y_off) = match size {
            LcdSize::C16x2 => (18.0 * u, 6.4 * u, 0.75 * u),
            LcdSize::C20x4 => (21.4 * u, 10.8 * u, 0.75 * u),
        };
        let pcb_center = center + d_dir * y_off;
        let pcb = Rect::from_center_size(pcb_center, swap_sz(pcb_w, pcb_h));

        p.rect_filled(pcb, 3.5, Color32::from_rgb(92, 148, 96).gamma_multiply(alpha));
        p.rect_stroke(pcb, 3.5, Stroke::new(1.2_f32, Color32::from_rgb(62, 108, 66).gamma_multiply(alpha)), StrokeKind::Inside);

        let hx = pcb_w * 0.5 - 0.65 * u;
        let hy = pcb_h * 0.5 - 0.65 * u;
        let hole_r = (0.30 * u).max(1.6);
        for (sx, sy) in [(-1.0, -1.0), (1.0, -1.0), (-1.0, 1.0), (1.0, 1.0)] {
            let hc = pcb_center + Self::rot_vec(Vec2::new(sx * hx, sy * hy), rot);
            p.circle_filled(hc, hole_r, Color32::from_rgb(242, 244, 246).gamma_multiply(alpha));
            p.circle_stroke(hc, hole_r, Stroke::new(0.8_f32, Color32::from_rgb(160, 175, 162).gamma_multiply(alpha)));
        }

        let bezel_c = pcb_center + d_dir * (0.30 * u);
        let bezel_sz = swap_sz((pcb_w - 2.3 * u).max(4.0), (pcb_h - 2.1 * u).max(4.0));
        let bezel = Rect::from_center_size(bezel_c, bezel_sz);
        p.rect_filled(bezel.translate(d_dir * (0.14 * u)), 2.5, Color32::from_rgba_unmultiplied(20, 42, 22, (70.0 * alpha) as u8));
        p.rect_filled(bezel, 2.5, Color32::from_rgb(24, 26, 30).gamma_multiply(alpha));
        let rim_half = (pcb_w - 2.9 * u).max(2.0) * 0.5;
        let rim_off = (pcb_h - 2.3 * u).max(2.0) * 0.5;
        p.line_segment(
            [bezel_c - r_dir * rim_half - d_dir * rim_off, bezel_c + r_dir * rim_half - d_dir * rim_off],
            Stroke::new(1.0_f32, Color32::from_rgb(66, 70, 76).gamma_multiply(alpha)),
        );
        p.line_segment(
            [bezel_c - r_dir * rim_half + d_dir * rim_off, bezel_c + r_dir * rim_half + d_dir * rim_off],
            Stroke::new(1.0_f32, Color32::from_rgb(66, 70, 76).gamma_multiply(alpha)),
        );

        let screen = bezel.shrink2(swap_sz(0.45 * u, 0.45 * u));
        let scr_col = Self::lcd_screen_color(color, lcd_view);
        p.rect_filled(screen, 1.8, scr_col.gamma_multiply(alpha));

        let labels = ["GND", "VCC", "V0", "RS", "RW", "E", "D0", "D1", "D2", "D3", "D4", "D5", "D6", "D7", "A", "K"];
        let pad_r = (0.34 * u).max(1.8);
        let hole_inner_r = (0.15 * u).max(0.8);
        for (i, &pt) in pins.iter().enumerate() {
            p.circle_filled(pt, pad_r, Color32::from_rgb(208, 194, 134).gamma_multiply(alpha));
            p.circle_stroke(pt, pad_r, Stroke::new(0.7_f32, Color32::from_rgb(142, 132, 86).gamma_multiply(alpha)));
            p.circle_filled(pt, hole_inner_r, Color32::from_rgb(245, 246, 248).gamma_multiply(alpha));
            if u >= 7.0 {
                if let Some(lbl) = labels.get(i) {
                    let lp = pt + d_dir * (0.58 * u);
                    p.text(
                        lp,
                        Align2::CENTER_CENTER,
                        *lbl,
                        FontId::monospace((0.36 * u).max(4.5)),
                        Color32::from_rgb(240, 246, 240).gamma_multiply(alpha),
                    );
                }
            }
        }

        Self::paint_lcd_dot_matrix(p, screen, rot, alpha, size, color, lcd_view);
        pcb
    }

    fn paint_lcd_module(
        p: &egui::Painter,
        at: &dyn Fn(Hole) -> Pos2,
        ps: &[Hole],
        u: f32,
        alpha: f32,
        outline: Option<Stroke>,
        size: LcdSize,
        color: LcdColor,
        lcd_view: Option<&orion_core::circuit::LcdView>,
    ) -> Rect {
        let p0 = at(ps[0]);
        let p15 = at(ps[15]);
        let d = p15 - p0;
        let rot: u8 = if d.x.abs() >= d.y.abs() {
            if d.x >= 0.0 { 0 } else { 2 }
        } else if d.y >= 0.0 {
            1
        } else {
            3
        };
        let r_dir = Self::rot_vec(Vec2::X, rot);
        let d_dir = Self::rot_vec(Vec2::Y, rot);
        let swap_sz = |w: f32, h: f32| if (rot & 1) == 1 { Vec2::new(h, w) } else { Vec2::new(w, h) };

        let (pcb_w, pcb_h) = match size {
            LcdSize::C16x2 => ((p15 - p0).length() + 3.0 * u, 6.2 * u),
            LcdSize::C20x4 => ((p15 - p0).length() + 6.4 * u, 10.6 * u),
        };
        let pcb_center = p0.lerp(p15, 0.5) - d_dir * (pcb_h * 0.5 - 0.55 * u);
        let pcb = Rect::from_center_size(pcb_center, swap_sz(pcb_w, pcb_h));

        // Bo mạch xanh lá giống hình mẫu
        p.rect_filled(pcb, 3.5, Color32::from_rgb(92, 148, 96).gamma_multiply(alpha));
        let border = outline.unwrap_or_else(|| Stroke::new(1.2_f32, Color32::from_rgb(62, 108, 66).gamma_multiply(alpha)));
        p.rect_stroke(pcb, 3.5, border, if outline.is_some() { StrokeKind::Outside } else { StrokeKind::Inside });

        // 4 lỗ bắt vít ở 4 góc
        let hx = pcb_w * 0.5 - 0.65 * u;
        let hy = pcb_h * 0.5 - 0.65 * u;
        let hole_r = (0.30 * u).max(1.6);
        for (sx, sy) in [(-1.0, -1.0), (1.0, -1.0), (-1.0, 1.0), (1.0, 1.0)] {
            let hc = pcb_center + Self::rot_vec(Vec2::new(sx * hx, sy * hy), rot);
            p.circle_filled(hc, hole_r, Color32::from_rgb(242, 244, 246).gamma_multiply(alpha));
            p.circle_stroke(hc, hole_r, Stroke::new(0.8_f32, Color32::from_rgb(160, 175, 162).gamma_multiply(alpha)));
        }

        // Khung viền đen của màn hình LCD (kèm bóng nhẹ)
        let bezel_c = pcb_center - d_dir * (0.42 * u);
        let bezel_sz = swap_sz((pcb_w - 2.3 * u).max(4.0), (pcb_h - 2.1 * u).max(4.0));
        let bezel = Rect::from_center_size(bezel_c, bezel_sz);
        p.rect_filled(bezel.translate(d_dir * (0.14 * u)), 2.5, Color32::from_rgba_unmultiplied(20, 42, 22, (70.0 * alpha) as u8));
        p.rect_filled(bezel, 2.5, Color32::from_rgb(24, 26, 30).gamma_multiply(alpha));
        let rim_half = (pcb_w - 2.9 * u).max(2.0) * 0.5;
        let rim_off = (pcb_h - 2.3 * u).max(2.0) * 0.5;
        p.line_segment(
            [bezel_c - r_dir * rim_half - d_dir * rim_off, bezel_c + r_dir * rim_half - d_dir * rim_off],
            Stroke::new(1.0_f32, Color32::from_rgb(66, 70, 76).gamma_multiply(alpha)),
        );
        p.line_segment(
            [bezel_c - r_dir * rim_half + d_dir * rim_off, bezel_c + r_dir * rim_half + d_dir * rim_off],
            Stroke::new(1.0_f32, Color32::from_rgb(66, 70, 76).gamma_multiply(alpha)),
        );

        let screen = bezel.shrink2(swap_sz(0.45 * u, 0.45 * u));
        let scr_col = Self::lcd_screen_color(color, lcd_view);
        p.rect_filled(screen, 1.8, scr_col.gamma_multiply(alpha));

        // 16 điểm hàn đặt đúng tại vị trí nối dây at(ps[i])
        let labels = ["GND", "VCC", "V0", "RS", "RW", "E", "D0", "D1", "D2", "D3", "D4", "D5", "D6", "D7", "A", "K"];
        let pad_r = (0.34 * u).max(1.8);
        let hole_inner_r = (0.15 * u).max(0.8);
        for (i, &hp) in ps.iter().enumerate() {
            let pt = at(hp);
            p.circle_filled(pt, pad_r, Color32::from_rgb(208, 194, 134).gamma_multiply(alpha));
            p.circle_stroke(pt, pad_r, Stroke::new(0.7_f32, Color32::from_rgb(142, 132, 86).gamma_multiply(alpha)));
            p.circle_filled(pt, hole_inner_r, Color32::from_rgb(245, 246, 248).gamma_multiply(alpha));
            if u >= 7.0 {
                if let Some(lbl) = labels.get(i) {
                    let lp = pt - d_dir * (0.58 * u);
                    p.text(
                        lp,
                        Align2::CENTER_CENTER,
                        *lbl,
                        FontId::monospace((0.36 * u).max(4.5)),
                        Color32::from_rgb(240, 246, 240).gamma_multiply(alpha),
                    );
                }
            }
        }

        // Hiển thị ma trận điểm ảnh
        Self::paint_lcd_dot_matrix(p, screen, rot, alpha, size, color, lcd_view);

        pcb
    }

    fn paint_lcd_i2c_pcb(
        p: &egui::Painter,
        pcb_center: Pos2,
        pcb_w: f32,
        pcb_h: f32,
        rot: u8,
        u: f32,
        alpha: f32,
        outline: Option<Stroke>,
        left_pins: bool,
        size: LcdSize,
        color: LcdColor,
        contrast: f64,
        lcd_view: Option<&orion_core::circuit::LcdView>,
    ) -> Rect {
        let d_dir = Self::rot_vec(Vec2::Y, rot);
        let r_dir = Self::rot_vec(Vec2::X, rot);
        let swap_sz = |w: f32, h: f32| if (rot & 1) == 1 { Vec2::new(h, w) } else { Vec2::new(w, h) };
        let pcb = Rect::from_center_size(pcb_center, swap_sz(pcb_w, pcb_h));

        p.rect_filled(pcb, 3.5, Color32::from_rgb(92, 148, 96).gamma_multiply(alpha));
        let border = outline.unwrap_or_else(|| Stroke::new(1.2_f32, Color32::from_rgb(62, 108, 66).gamma_multiply(alpha)));
        p.rect_stroke(pcb, 3.5, border, if outline.is_some() { StrokeKind::Outside } else { StrokeKind::Inside });

        // 4 lỗ bắt vít ở 4 góc
        let hx = pcb_w * 0.5 - 0.65 * u;
        let hy = pcb_h * 0.5 - 0.65 * u;
        let hole_r = (0.30 * u).max(1.6);
        for (sx, sy) in [(-1.0, -1.0), (1.0, -1.0), (-1.0, 1.0), (1.0, 1.0)] {
            let hc = pcb_center + Self::rot_vec(Vec2::new(sx * hx, sy * hy), rot);
            p.circle_filled(hc, hole_r, Color32::from_rgb(242, 244, 246).gamma_multiply(alpha));
            p.circle_stroke(hc, hole_r, Stroke::new(0.8_f32, Color32::from_rgb(160, 175, 162).gamma_multiply(alpha)));
        }

        // 16 chấm hàn phía trên của module I2C
        for i in 0..16 {
            let x_off = -pcb_w * 0.5 + 1.9 * u + i as f32 * (pcb_w - 6.0 * u) / 15.0;
            let sp = pcb_center + r_dir * x_off - d_dir * (pcb_h * 0.5 - 0.45 * u);
            p.circle_filled(sp, (0.20 * u).max(1.2), Color32::from_rgb(218, 222, 226).gamma_multiply(alpha));
        }

        // Chiết áp chỉnh độ tương phản/sáng tối trên module I2C
        let trim_c = if left_pins {
            pcb_center + r_dir * (pcb_w * 0.5 - 2.35 * u) - d_dir * (pcb_h * 0.5 - 0.58 * u)
        } else {
            pcb_center + r_dir * (pcb_w * 0.5 - 2.35 * u) + d_dir * (pcb_h * 0.5 - 0.68 * u)
        };
        let trim_rect = Rect::from_center_size(trim_c, swap_sz(1.05 * u, 0.85 * u));
        p.rect_filled(trim_rect, 1.2, Color32::from_rgb(28, 92, 186).gamma_multiply(alpha));
        p.rect_stroke(trim_rect, 1.2, Stroke::new(0.7_f32, Color32::from_rgb(16, 52, 114).gamma_multiply(alpha)), StrokeKind::Inside);
        let screw_r = (0.30 * u).max(1.5);
        p.circle_filled(trim_c, screw_r, Color32::from_rgb(216, 220, 226).gamma_multiply(alpha));
        let ang = -2.2 + (contrast.clamp(0.0, 1.0) as f32) * 4.4;
        let dir1 = Self::rot_vec(Vec2::new(ang.cos(), ang.sin()), rot) * (screw_r * 0.72);
        let dir2 = Self::rot_vec(Vec2::new(-ang.sin(), ang.cos()), rot) * (screw_r * 0.50);
        let slot_stroke = Stroke::new((0.14 * u).max(0.9), Color32::from_rgb(54, 62, 74).gamma_multiply(alpha));
        p.line_segment([trim_c - dir1, trim_c + dir1], slot_stroke);
        p.line_segment([trim_c - dir2, trim_c + dir2], slot_stroke);

        // Khung viền đen & màn hình LCD
        let (bezel_c, bw, bh) = if left_pins {
            (pcb_center + r_dir * (0.55 * u) + d_dir * (0.05 * u), (pcb_w - 3.4 * u).max(4.0), (pcb_h - 2.2 * u).max(4.0))
        } else {
            (pcb_center - d_dir * (0.25 * u), (pcb_w - 2.6 * u).max(4.0), (pcb_h - 2.25 * u).max(4.0))
        };
        let bezel = Rect::from_center_size(bezel_c, swap_sz(bw, bh));
        p.rect_filled(bezel.translate(d_dir * (0.12 * u)), 2.5, Color32::from_rgba_unmultiplied(16, 36, 20, (70.0 * alpha) as u8));
        p.rect_filled(bezel, 2.5, Color32::from_rgb(24, 26, 30).gamma_multiply(alpha));
        let rim_half = (bw - 0.6 * u).max(2.0) * 0.5;
        let rim_off = (bh - 0.22 * u).max(2.0) * 0.5;
        p.line_segment(
            [bezel_c - r_dir * rim_half - d_dir * rim_off, bezel_c + r_dir * rim_half - d_dir * rim_off],
            Stroke::new(1.0_f32, Color32::from_rgb(66, 70, 76).gamma_multiply(alpha)),
        );
        p.line_segment(
            [bezel_c - r_dir * rim_half + d_dir * rim_off, bezel_c + r_dir * rim_half + d_dir * rim_off],
            Stroke::new(1.0_f32, Color32::from_rgb(66, 70, 76).gamma_multiply(alpha)),
        );

        let screen = bezel.shrink2(swap_sz(0.45 * u, 0.45 * u));
        let scr_col = Self::lcd_screen_color(color, lcd_view);
        p.rect_filled(screen, 1.8, scr_col.gamma_multiply(alpha));

        Self::paint_lcd_dot_matrix(p, screen, rot, alpha, size, color, lcd_view);
        pcb
    }

    fn paint_lcd_i2c_free(
        p: &egui::Painter,
        center: Pos2,
        pins: &[Pos2],
        rot: u8,
        u: f32,
        alpha: f32,
        outline: Option<Stroke>,
        size: LcdSize,
        color: LcdColor,
        contrast: f64,
        lcd_view: Option<&orion_core::circuit::LcdView>,
    ) -> Rect {
        let r_dir = Self::rot_vec(Vec2::X, rot);
        let d_dir = Self::rot_vec(Vec2::Y, rot);
        let swap_sz = |w: f32, h: f32| if (rot & 1) == 1 { Vec2::new(h, w) } else { Vec2::new(w, h) };
        let (pcb_w, pcb_h) = match size {
            LcdSize::C16x2 => (16.8 * u, 6.6 * u),
            LcdSize::C20x4 => (21.0 * u, 10.8 * u),
        };
        let pcb = Self::paint_lcd_i2c_pcb(p, center, pcb_w, pcb_h, rot, u, alpha, outline, true, size, color, contrast, lcd_view);
        let collar_c = center - r_dir * (pcb_w * 0.5 + 0.14 * u);
        let collar = Rect::from_center_size(collar_c, swap_sz(0.32 * u, 3.8 * u));
        p.rect_filled(collar, 1.2, Color32::from_rgb(28, 30, 34).gamma_multiply(alpha));
        let labels = ["GND", "VCC", "SDA", "SCL"];
        let pin_w = (0.26 * u).max(1.6);
        for (i, &pt) in pins.iter().enumerate() {
            // Chân male kim loại thò thẳng ra phía bên trái bo mạch
            let edge = pt + r_dir * (1.0 * u);
            p.line_segment([pt, edge], Stroke::new(pin_w, Color32::from_rgb(212, 216, 222).gamma_multiply(alpha)));
            p.circle_filled(pt, (0.14 * u).max(1.0), Color32::from_rgb(235, 238, 242).gamma_multiply(alpha));
            if u >= 5.0 {
                if let Some(lbl) = labels.get(i) {
                    p.text(
                        edge + r_dir * (0.95 * u),
                        Align2::CENTER_CENTER,
                        *lbl,
                        FontId::monospace((0.38 * u).max(4.8)),
                        Color32::from_rgb(240, 246, 240).gamma_multiply(alpha),
                    );
                }
            }
        }
        let _ = d_dir;
        pcb
    }

    fn paint_lcd_i2c_placed(
        p: &egui::Painter,
        at: &dyn Fn(Hole) -> Pos2,
        ps: &[Hole],
        u: f32,
        alpha: f32,
        outline: Option<Stroke>,
        size: LcdSize,
        color: LcdColor,
        contrast: f64,
        lcd_view: Option<&orion_core::circuit::LcdView>,
    ) -> Rect {
        let p0 = at(ps[0]);
        let (pcb_w, pcb_h) = match size {
            LcdSize::C16x2 => (16.8 * u, 6.6 * u),
            LcdSize::C20x4 => (21.0 * u, 10.8 * u),
        };
        let pcb_center = Pos2::new(p0.x + (pcb_w * 0.5 - 2.0 * u), p0.y - 1.0 * u - pcb_h * 0.5);
        let pcb = Self::paint_lcd_i2c_pcb(p, pcb_center, pcb_w, pcb_h, 0, u, alpha, outline, false, size, color, contrast, lcd_view);
        let collar = Rect::from_min_max(
            Pos2::new(p0.x - 0.38 * u, pcb.bottom() - 0.04 * u),
            Pos2::new(at(ps[3]).x + 0.38 * u, pcb.bottom() + 0.28 * u),
        );
        p.rect_filled(collar, 1.2, Color32::from_rgb(28, 30, 34).gamma_multiply(alpha));
        let labels = ["GND", "VCC", "SDA", "SCL"];
        let pin_w = (0.24 * u).max(1.4);
        for (i, &hp) in ps.iter().enumerate() {
            let pt = at(hp);
            let edge = Pos2::new(pt.x, pcb.bottom());
            // Cả 4 chân GND, VCC, SDA, SCL đều đi thẳng đứng xuống lỗ breadboard, không bẻ góc 90 độ
            p.line_segment([edge, pt], Stroke::new(pin_w, Color32::from_rgb(208, 212, 218).gamma_multiply(alpha)));
            p.circle_filled(pt, (0.22 * u).max(1.2), Color32::from_rgb(225, 228, 232).gamma_multiply(alpha));
            if u >= 5.0 {
                if let Some(lbl) = labels.get(i) {
                    p.text(
                        Pos2::new(pt.x, pcb.bottom() - 0.42 * u),
                        Align2::CENTER_CENTER,
                        *lbl,
                        FontId::monospace((0.36 * u).max(4.5)),
                        Color32::from_rgb(240, 246, 240).gamma_multiply(alpha),
                    );
                }
            }
        }
        pcb
    }

    fn paint_bjt_body(
        p: &egui::Painter,
        pe: Pos2,
        pc: Pos2,
        pb: Pos2,
        u: f32,
        pnp: bool,
        alpha: f32,
        outline: Option<Stroke>,
    ) -> Rect {
        let mid = pc;
        let dir = if (pb - pe).length() > 1e-3 { (pb - pe).normalized() } else { Vec2::X };
        let up = Vec2::new(dir.y, -dir.x);
        let leg_c = Color32::from_rgb(190, 196, 204).gamma_multiply(alpha);
        let leg_w = (0.24 * u).max(1.4);
        let body_bot = mid + up * (0.9 * u);
        for &pt in &[pe, pc, pb] {
            p.line_segment([pt, pt + up * (0.95 * u)], Stroke::new(leg_w, leg_c));
        }
        let body_c = body_bot + up * (1.35 * u);
        let horiz = dir.x.abs() >= dir.y.abs();
        let sz = if horiz { Vec2::new(2.6 * u, 2.7 * u) } else { Vec2::new(2.7 * u, 2.6 * u) };
        let body = Rect::from_center_size(body_c, sz);
        p.rect_filled(body, 2.0, Color32::from_rgb(38, 40, 44).gamma_multiply(alpha));
        if let Some(st) = outline {
            p.rect_stroke(body, 2.0, st, StrokeKind::Outside);
        } else {
            p.rect_stroke(body, 2.0, Stroke::new(1.0_f32, Color32::from_rgb(72, 76, 84).gamma_multiply(alpha)), StrokeKind::Inside);
        }
        // Lỗ bắt tản nhiệt ở phần trên thân TO-126
        let hole_c = body_c + up * (0.65 * u);
        p.circle_filled(hole_c, (0.42 * u).max(2.0), Color32::from_rgb(195, 200, 208).gamma_multiply(alpha));
        p.circle_filled(hole_c, (0.20 * u).max(1.0), Color32::from_rgb(240, 242, 245).gamma_multiply(alpha));
        if u >= 5.0 {
            let name = if pnp { "BD140" } else { "BD139" };
            p.text(
                body_c - up * (0.25 * u),
                Align2::CENTER_CENTER,
                name,
                FontId::monospace((0.52 * u).max(5.5)),
                Color32::from_rgb(222, 226, 232).gamma_multiply(alpha),
            );
            for (pt, lbl) in [(pe, "E"), (pc, "C"), (pb, "B")] {
                p.text(
                    pt + up * (1.12 * u),
                    Align2::CENTER_CENTER,
                    lbl,
                    FontId::monospace((0.36 * u).max(4.5)),
                    Color32::from_rgb(185, 195, 208).gamma_multiply(alpha),
                );
            }
        }
        body.union(Rect::from_two_pos(pe, pb).expand(0.3 * u))
    }

    /// Tạo đường polyline 2D với các góc bo tròn (fillet) tại các điểm uốn trung gian.
    fn filleted_wire_path(pts: &[Pos2], radius: f32) -> Vec<Pos2> {
        if pts.len() <= 2 {
            return pts.to_vec();
        }
        let mut out = Vec::with_capacity(pts.len() * 6);
        out.push(pts[0]);
        for i in 1..pts.len() - 1 {
            let prev = pts[i - 1];
            let curr = pts[i];
            let next = pts[i + 1];
            let v_in = prev - curr;
            let v_out = next - curr;
            let len_in = v_in.length();
            let len_out = v_out.length();
            if len_in < 1e-3 || len_out < 1e-3 {
                continue;
            }
            let d_in = v_in / len_in;
            let d_out = v_out / len_out;
            if d_in.dot(d_out) < -0.999 {
                out.push(curr);
                continue;
            }
            let trim = radius.min(len_in * 0.45).min(len_out * 0.45);
            if trim < 0.5 {
                out.push(curr);
                continue;
            }
            let p_start = curr + d_in * trim;
            let p_end = curr + d_out * trim;
            const STEPS: usize = 8;
            for k in 0..=STEPS {
                let t = k as f32 / STEPS as f32;
                let u1 = 1.0 - t;
                out.push(Pos2::new(
                    u1 * u1 * p_start.x + 2.0 * u1 * t * curr.x + t * t * p_end.x,
                    u1 * u1 * p_start.y + 2.0 * u1 * t * curr.y + t * t * p_end.y,
                ));
            }
        }
        out.push(*pts.last().unwrap());
        out
    }

    /// Bắt điểm nhẹ theo trục ngang/dọc so với điểm trước đó khi vẽ dây 2D.
    fn snap_wire_point(prev: Pos2, cur: Pos2, tol: f32) -> Pos2 {
        let dx = (cur.x - prev.x).abs();
        let dy = (cur.y - prev.y).abs();
        if dx <= tol && dy > tol {
            Pos2::new(prev.x, cur.y)
        } else if dy <= tol && dx > tol {
            Pos2::new(cur.x, prev.y)
        } else {
            cur
        }
    }

    fn paint_part_preview(
        &self,
        p: &egui::Painter,
        at: &dyn Fn(Hole) -> Pos2,
        u: f32,
        part: &Placed,
        valid: bool,
        to_screen: Option<&dyn Fn([f32; 2]) -> Pos2>,
    ) {
        let accent = if valid {
            Color32::from_rgb(0x2d, 0xb7, 0xa3)
        } else {
            Color32::from_rgb(235, 70, 70)
        };
        let outline = Stroke::new(2.0_f32, accent);
        let alpha = 0.68_f32;
        match part {
            Placed::Wire { a, b, color, bends } => {
                let (pa, pb) = (at(*a), at(*b));
                let col = Self::wire_col(*color).gamma_multiply(alpha);
                let dark = Self::darker(Self::wire_col(*color), 0.55).gamma_multiply(alpha);
                let mut pts = Vec::with_capacity(bends.len() + 2);
                pts.push(pa);
                if let Some(map) = to_screen {
                    for &w in bends {
                        pts.push(map(w));
                    }
                }
                pts.push(pb);
                let path = Self::filleted_wire_path(&pts, u * 1.6);
                p.add(egui::Shape::line(path.clone(), Stroke::new((u * 0.44).max(1.4), accent.gamma_multiply(0.55))));
                p.add(egui::Shape::line(path.clone(), Stroke::new((u * 0.36).max(1.2), dark)));
                p.add(egui::Shape::line(path, Stroke::new((u * 0.24).max(0.8), col)));
            }
            Placed::Resistor { a, b, ohms } => {
                let (pa, pb) = (at(*a), at(*b));
                let delta = pb - pa;
                let dist = delta.length();
                let dir = if dist > 1e-3 { delta / dist } else { Vec2::X };
                let perp = Vec2::new(-dir.y, dir.x);
                let mid = pa.lerp(pb, 0.5);
                p.line_segment([pa, pb], Stroke::new((u * 0.22).max(1.0), Color32::from_rgb(175, 180, 188).gamma_multiply(alpha)));
                let body_len = (2.4 * u).min(dist * 0.72).max(u * 1.0);
                let half = dir * (body_len * 0.5);
                let cap_w = (0.90 * u).max(3.4);
                let waist_w = (0.70 * u).max(2.6);
                let r_col = Color32::from_rgb(218, 192, 144).gamma_multiply(alpha);
                let r_edge = Self::darker(Color32::from_rgb(218, 192, 144), 0.72).gamma_multiply(alpha);
                p.line_segment([mid - half, mid + half], Stroke::new(waist_w + 1.2, r_edge));
                p.line_segment([mid - half, mid + half], Stroke::new(waist_w, r_col));
                for end in [-0.36_f32, 0.36] {
                    let c = mid + dir * (body_len * end);
                    p.circle_filled(c, cap_w * 0.52, r_edge);
                    p.circle_filled(c, cap_w * 0.46, r_col);
                }
                for (idx, bcol) in Self::resistor_bands(*ohms).into_iter().enumerate() {
                    let t = [-0.30, -0.10, 0.10, 0.31][idx];
                    let w = if idx == 0 || idx == 3 { cap_w * 0.44 } else { waist_w * 0.48 };
                    let bc = mid + dir * (body_len * t);
                    p.line_segment([bc - perp * w, bc + perp * w], Stroke::new((body_len * 0.095).max(1.3), bcol.gamma_multiply(alpha)));
                }
                let rect = Rect::from_center_size(mid, Vec2::new(body_len + 0.5 * u, cap_w + 0.4 * u));
                p.rect_stroke(rect.expand(1.5), 3.0, outline, StrokeKind::Outside);
            }
            Placed::Led { anode, cathode, color } => {
                let (pa, pk) = (at(*anode), at(*cathode));
                let mid = pa.lerp(pk, 0.5);
                let dome_c = mid - Vec2::new(0.0, 1.35 * u);
                let r = (0.86 * u).max(3.5);
                let leg_a_top = pa - Vec2::new(0.0, 1.35 * u - r * 0.68);
                let leg_k_top = pk - Vec2::new(0.0, 1.35 * u - r * 0.68);
                p.line_segment([pa, leg_a_top], Stroke::new((u * 0.22).max(1.2), Color32::from_rgb(185, 190, 198).gamma_multiply(alpha)));
                p.line_segment([pk, leg_k_top], Stroke::new((u * 0.22).max(1.2), Color32::from_rgb(155, 160, 168).gamma_multiply(alpha)));
                let base_c = Self::led_rgb(*color);
                let rim = Self::darker(base_c, 0.55).gamma_multiply(alpha);
                let body_c = base_c.gamma_multiply(alpha);
                let collar = Rect::from_center_size(dome_c + Vec2::new(0.0, r * 0.68), Vec2::new(r * 2.25, r * 0.50));
                p.rect_filled(collar, 2.5, rim);
                let body = Rect::from_center_size(dome_c + Vec2::new(0.0, r * 0.05), Vec2::new(r * 1.92, r * 1.40));
                p.rect_filled(body, 2.0, body_c);
                p.circle_filled(dome_c - Vec2::new(0.0, r * 0.58), r * 0.96, body_c);
                let dome_hit = body.union(collar).union(Rect::from_center_size(dome_c - Vec2::new(0.0, r * 0.58), Vec2::splat(r * 1.9)));
                p.rect_stroke(dome_hit.expand(1.5), 3.0, outline, StrokeKind::Outside);
            }
            Placed::Diode { anode, cathode, vz, .. } => {
                let rect = Self::paint_diode_body(p, at(*anode), at(*cathode), u, vz.is_some(), alpha, false);
                p.rect_stroke(rect.expand(1.5), 3.0, outline, StrokeKind::Outside);
            }
            Placed::Capacitor { a, b, polarized, .. } => {
                let rect = Self::paint_capacitor_body(p, at(*a), at(*b), u, *polarized, alpha, false);
                p.rect_stroke(rect.expand(1.5), 3.0, outline, StrokeKind::Outside);
            }
            Placed::Ic { kind, col, flip } => {
                let n = self.lib.get(kind).map(|ic| ic.n_pins()).unwrap_or(14);
                if n == 3 {
                    let p1 = at(dip_pin_hole(3, *col, *flip, 1));
                    let p3 = at(dip_pin_hole(3, *col, *flip, 3));
                    for q in 1..=3 {
                        let hp = at(dip_pin_hole(3, *col, *flip, q));
                        let dir_y = if *flip { -1.0 } else { 1.0 };
                        p.line_segment([hp, hp - Vec2::new(0.0, dir_y * 0.45 * u)], Stroke::new((0.20 * u).max(1.2), Color32::from_rgb(190, 196, 204).gamma_multiply(alpha)));
                    }
                    let dir_y = if *flip { 1.0 } else { -1.0 };
                    let c = Pos2::new((p1.x + p3.x) * 0.5, p1.y + dir_y * 0.7 * u);
                    let rect = Rect::from_center_size(c, Vec2::new(2.8 * u, 1.1 * u));
                    p.rect_filled(rect, 2.0, Color32::from_rgb(36, 39, 44).gamma_multiply(alpha));
                    p.rect_stroke(rect, 2.0, outline, StrokeKind::Outside);
                    if u >= 4.0 {
                        p.text(rect.center(), Align2::CENTER_CENTER, kind, FontId::monospace((0.55 * u).max(5.5)), Color32::from_rgb(230, 234, 240).gamma_multiply(0.85));
                    }
                    return;
                }
                let half = n / 2;
                let top_left = at(dip_pin_hole(n, *col, *flip, if *flip { half + 1 } else { 1 }));
                let bot_right = at(dip_pin_hole(n, *col, *flip, if *flip { 1 } else { half + 1 }));
                for q in 1..=n {
                    let hp = at(dip_pin_hole(n, *col, *flip, q));
                    let top_pin = if *flip { q > half } else { q <= half };
                    let dir_y = if top_pin { 1.0 } else { -1.0 };
                    p.line_segment([hp, hp + Vec2::new(0.0, dir_y * 0.28 * u)], Stroke::new((0.22 * u).max(1.2), Color32::from_rgb(190, 196, 204).gamma_multiply(alpha)));
                }
                let mut rect = Rect::from_two_pos(top_left, bot_right);
                rect = Rect::from_min_max(
                    Pos2::new(rect.left() - 0.45 * u, rect.top() + 0.18 * u),
                    Pos2::new(rect.right() + 0.45 * u, rect.bottom() - 0.18 * u),
                );
                p.rect_filled(rect, 3.0, Color32::from_rgb(40, 43, 48).gamma_multiply(alpha));
                p.rect_stroke(rect, 3.0, outline, StrokeKind::Outside);
                let notch_x = if *flip { rect.right() } else { rect.left() };
                p.with_clip_rect(rect).circle_filled(Pos2::new(notch_x, rect.center().y), (0.36 * u).max(1.5), Color32::from_rgb(24, 26, 30).gamma_multiply(alpha));
                if u >= 4.0 {
                    p.text(rect.center(), Align2::CENTER_CENTER, kind, FontId::monospace((0.72 * u).max(6.0)), Color32::from_rgb(230, 234, 240).gamma_multiply(0.85));
                }
            }
            Placed::Dip { positions, col, flip, on } => {
                let n = (*positions as usize) * 2;
                let p1 = at(dip_pin_hole(n, *col, *flip, 1));
                let pn = at(dip_pin_hole(n, *col, *flip, *positions as usize + 1));
                let rect = Rect::from_two_pos(p1, pn).expand2(Vec2::new(0.45 * u, 0.55 * u));
                p.rect_filled(rect, 3.0, Color32::from_rgb(47, 111, 181).gamma_multiply(alpha));
                p.rect_stroke(rect, 3.0, outline, StrokeKind::Outside);
                for sw in 0..*positions as usize {
                    let hp = at(dip_pin_hole(n, *col, *flip, sw + 1));
                    let slot = Rect::from_center_size(Pos2::new(hp.x, rect.center().y), Vec2::new((0.46 * u).max(3.0), (rect.height() * 0.44).max(4.0)));
                    p.rect_filled(slot, 1.0, Color32::from_rgb(138, 174, 212).gamma_multiply(alpha));
                    let is_on = on.get(sw).copied().unwrap_or(false);
                    let knob_y = if is_on { slot.bottom() - slot.height() * 0.26 } else { slot.top() + slot.height() * 0.26 };
                    let knob = Rect::from_center_size(Pos2::new(hp.x, knob_y), Vec2::new((slot.width() * 0.84).max(2.5), (slot.height() * 0.46).max(2.5)));
                    p.rect_filled(knob, 1.0, Color32::WHITE.gamma_multiply(alpha));
                }
            }
            Placed::Button { col, .. } => {
                let ps = button_pins(*col);
                Self::paint_button_body(p, at(ps[0]), at(ps[1]), at(ps[2]), at(ps[3]), u, false, alpha, Some(outline));
            }
            Placed::Pot { col, row, pos, .. } => {
                let ps = pot_pins(*col, *row);
                let p0 = at(ps[0]);
                let p1 = at(ps[1]);
                let p2 = at(ps[2]);
                let center = p1 - Vec2::new(0.0, 1.55 * u);
                for hp in [p0, p1, p2] {
                    p.line_segment([hp, center + Vec2::new(hp.x - center.x, 0.8 * u)], Stroke::new((0.20 * u).max(1.2), Color32::from_rgb(180, 186, 194).gamma_multiply(alpha)));
                }
                let r_outer = (1.55 * u).max(5.0);
                let r_inner = (1.02 * u).max(3.5);
                p.circle_filled(center, r_outer, Color32::from_rgb(44, 58, 72).gamma_multiply(alpha));
                p.circle_stroke(center, r_outer, outline);
                p.circle_filled(center, r_inner, Color32::from_rgb(112, 152, 198).gamma_multiply(alpha));
                let ang = -2.2 + (*pos as f32) * 4.4;
                p.line_segment([center, center + Vec2::new(ang.sin(), -ang.cos()) * (r_inner * 0.9)], Stroke::new((0.24 * u).max(1.5), Color32::from_rgb(30, 36, 42).gamma_multiply(alpha)));
            }
            Placed::SevenSeg { col, .. } => {
                let ps = seven_seg_pins(*col);
                let rect = Rect::from_two_pos(at(ps[5]), at(ps[4])).expand2(Vec2::new(0.55 * u, -0.30 * u));
                p.rect_filled(rect, 3.5, Color32::from_rgb(28, 31, 36).gamma_multiply(alpha));
                p.rect_stroke(rect, 3.5, outline, StrokeKind::Outside);
            }
            Placed::Lcd { col, row, size, color } => {
                let ps = lcd_pins(*col, *row);
                Self::paint_lcd_module(p, at, &ps, u, alpha, Some(outline), *size, *color, None);
            }
            Placed::LcdI2c { col, row, size, color, contrast, .. } => {
                let ps = lcd_i2c_pins(*col, *row);
                Self::paint_lcd_i2c_placed(p, at, &ps, u, alpha, Some(outline), *size, *color, *contrast, None);
            }
            Placed::Bjt { col, row, pnp } => {
                let ps = bjt_pins(*col, *row);
                Self::paint_bjt_body(p, at(ps[0]), at(ps[1]), at(ps[2]), u, *pnp, alpha, Some(outline));
            }
            Placed::Supply { plus, minus, volts, .. } => {
                let (pp, pm) = (at(*plus), at(*minus));
                p.circle_filled(pp, (0.48 * u).max(2.0), Color32::from_rgb(230, 55, 55).gamma_multiply(alpha));
                p.circle_filled(pm, (0.48 * u).max(2.0), Color32::from_rgb(45, 50, 58).gamma_multiply(alpha));
                if u >= 5.0 {
                    p.text(pp + Vec2::new(0.0, -0.8 * u), Align2::CENTER_CENTER, format!("+{volts}V"), FontId::proportional((0.6 * u).max(6.0)), Color32::from_rgb(210, 40, 40).gamma_multiply(alpha));
                }
            }
            Placed::Generator { out, gnd, .. } => {
                p.circle_filled(at(*out), (0.48 * u).max(2.0), Color32::from_rgb(235, 140, 45).gamma_multiply(alpha));
                p.circle_filled(at(*gnd), (0.48 * u).max(2.0), Color32::from_rgb(45, 50, 58).gamma_multiply(alpha));
            }
            Placed::Probe { hole, ch } => {
                let pp = at(*hole);
                let c = if *ch == 1 { Color32::from_rgb(245, 200, 45) } else { Color32::from_rgb(75, 165, 245) }.gamma_multiply(alpha);
                p.line_segment([pp, pp + Vec2::new(1.0 * u, -1.8 * u)], Stroke::new((u * 0.25).max(1.0), c));
                p.circle_filled(pp + Vec2::new(1.0 * u, -1.8 * u), (u * 0.75).max(2.0), c);
                p.circle_stroke(pp + Vec2::new(1.0 * u, -1.8 * u), (u * 0.75).max(2.0), outline);
            }
        }
        if let Ok(holes) = self.board.holes_of(part, &self.lib) {
            for h in holes {
                p.circle_stroke(at(h), (u * 0.48).max(2.0), outline);
            }
        }
    }

    fn draw_board(&mut self, ui: &mut egui::Ui) {
        if !ui.ctx().wants_keyboard_input()
            && ui.input_mut(|i| i.consume_key(egui::Modifiers::COMMAND, egui::Key::Z))
        {
            self.undo_last();
        }
        if ui.input(|i| i.key_pressed(egui::Key::Escape)) {
            self.tool = Tool::Select;
            self.pending = None;
        self.pending_bends.clear();
            self.clear_all_selections();
            self.clear_all_drags();
        }
        if !ui.ctx().wants_keyboard_input()
            && ui.input_mut(|i| i.consume_key(egui::Modifiers::NONE, egui::Key::R))
        {
            self.rotate_selected_part();
        }
        let Some(geo) = self.geo.clone() else {
            ui.colored_label(Color32::LIGHT_RED, "Không nạp được data/boards/breadboard830.json.");
            return;
        };
        if self.tex.is_none() {
            match geo.texture(ui.ctx(), 2.5) {
                Ok(t) => self.tex = Some(t),
                Err(e) => self.err = e,
            }
        }
        let top_off = if self.board.de2 && !self.sandbox { bb_geo::TOP } else { 0.0 };
        let embedded_lab5 = self.embedded && self.lab_sel == 2 && !self.exam_on;
        let wire_unit = 0.0;
        let padding = if self.sandbox { 0.0 } else { 10.0 };
        let avail_w = (ui.available_width() - 2.0 * padding).max(1.0);
        let attribution = egui::WidgetText::from(
            egui::RichText::new("Hình breadboard: RSR 03MB102 (CC BY-SA 3.0), xem assets/breadboard/ATTRIBUTION.md.").small(),
        )
        .into_galley(ui, Some(egui::TextWrapMode::Wrap), ui.available_width(), egui::TextStyle::Small);
        let footer = if self.sandbox { 0.0 } else { attribution.size().y + 2.0 * ui.spacing().item_spacing.y };
        let avail_h = (ui.available_height() - 2.0 * padding - footer).max(1.0);
        let fit_w = avail_w / geo.width;
        let fit_h = avail_h / (geo.height + top_off + wire_unit);
        let base = if embedded_lab5 { fit_w.min(2.0) } else { fit_w.min(fit_h) };

        let (bench_rect, bench_resp) = if self.sandbox {
            let bench_size = ui.available_size().max(Vec2::splat(1.0));
            ui.allocate_exact_size(bench_size, Sense::click_and_drag())
        } else {
            let scale = base * self.zoom;
            let header_height = (top_off + wire_unit) * scale;
            let board_height = if embedded_lab5 {
                geo.height * scale * 1.35
            } else {
                (avail_h - (top_off + wire_unit) * base).max(geo.height * base) * self.zoom
            };
            let size = Vec2::new(geo.width * scale, board_height + header_height);
            let bench_size = Vec2::new(
                ui.available_width().max(size.x + 2.0 * padding),
                size.y + 2.0 * padding,
            );
            ui.allocate_exact_size(bench_size, Sense::drag())
        };

        // Thu/phóng bằng con lăn chuột (không giới hạn thu nhỏ, neo tại vị trí con trỏ).
        let ptr_hover = ui.input(|i| i.pointer.hover_pos());
        let ptr_in_bench = ptr_hover.filter(|pt| bench_rect.contains(*pt));
        if ptr_in_bench.is_some() && (self.sandbox || ui.input(|i| i.modifiers.ctrl)) {
            let scroll_y = ui.input(|i| i.smooth_scroll_delta.y);
            if scroll_y.abs() > 0.0 {
                let old_zoom = self.zoom;
                let factor = (scroll_y * 0.0025).exp();
                let new_zoom = (old_zoom * factor).max(1e-4);
                if self.sandbox {
                    if let Some(ptr) = ptr_in_bench {
                        let old_scale = base * old_zoom;
                        let old_size_x = geo.width * old_scale;
                        let ratio = new_zoom / old_zoom;
                        let anchor = Pos2::new(bench_rect.center().x, bench_rect.top() + padding);
                        let old_min = Pos2::new(
                            anchor.x - old_size_x * 0.5 + self.board_offset.x,
                            anchor.y + self.board_offset.y,
                        );
                        let new_min = ptr - (ptr - old_min) * ratio;
                        let new_size_x = old_size_x * ratio;
                        self.board_offset = Vec2::new(
                            new_min.x - anchor.x + new_size_x * 0.5,
                            new_min.y - anchor.y,
                        );
                    }
                }
                self.zoom = new_zoom;
                ui.ctx().request_repaint();
            }
        }

        let scale = base * self.zoom;
        let header_height = (top_off + wire_unit) * scale;
        let board_height = if embedded_lab5 {
            geo.height * scale * 1.35
        } else if self.sandbox {
            geo.height * scale
        } else {
            (avail_h - (top_off + wire_unit) * base).max(geo.height * base) * self.zoom
        };
        let scale_y = board_height / geo.height;
        let size = Vec2::new(geo.width * scale, board_height + header_height);
        let board_rect = Rect::from_min_size(
            Pos2::new(bench_rect.center().x - size.x * 0.5, bench_rect.top() + padding)
                + if self.sandbox { self.board_offset } else { Vec2::ZERO },
            size,
        );
        if self.sandbox {
            let bp = ui.painter().with_clip_rect(bench_rect);
            bp.rect_filled(bench_rect, 0.0, crate::ui_kit::rgb(0xf8fafc));
            let step = 24.0;
            let ox = self.board_offset.x.rem_euclid(step);
            let oy = self.board_offset.y.rem_euclid(step);
            let mut gx = bench_rect.left() + ox;
            while gx < bench_rect.right() {
                let mut gy = bench_rect.top() + oy;
                while gy < bench_rect.bottom() {
                    bp.circle_filled(Pos2::new(gx, gy), 1.0, crate::ui_kit::rgb(0xdbe2ea));
                    gy += step;
                }
                gx += step;
            }
        } else {
            crate::ui_kit::wood(ui.painter(), bench_rect);
        }

        let resp = ui.interact(board_rect, ui.make_persistent_id("breadboard_canvas"), Sense::click_and_drag());
        let p = ui.painter().with_clip_rect(if self.sandbox { bench_rect } else { board_rect });
        let o = board_rect.min + Vec2::new(0.0, header_height - bb_geo::TOP * scale);
        let board_top = board_rect.top() + header_height;
        let u = geo.pitch * scale;
        let de10 = (self.sandbox || self.lab_sel == 2) && self.fpga_board == BoardKind::De10;
        let lcd = de10
            && self
                .lab
                .as_ref()
                .and_then(|lab| lab.exercises.get(self.ex))
                .is_some_and(|ex| ex.id == "tn3");
        let single_header = |h| match h {
            Hole::De2 { bank: 1, pin } if de10 => gpio_index(pin)
                .filter(|k| *k < 10)
                .map_or(h, |k| Hole::De2 { bank: 0, pin: pin_of_gpio(k + 20) }),
            _ => h,
        };
        let kit_scale = scale * (geo.pitch / 13.0);
        let kit_size = crate::de2_view::BOARD_SIZE * kit_scale;
        let fpga_rects: Vec<(usize, BoardKind, Rect)> = if self.sandbox {
            let mut v = vec![];
            if self.board.de2 {
                v.push((0, self.fpga_board, Rect::from_min_size(Pos2::new(o.x, board_top) + self.de2_offset * scale, kit_size)));
            }
            for (ei, ex) in self.extra_fpga.iter().enumerate() {
                v.push((ei + 1, ex.kind, Rect::from_min_size(Pos2::new(o.x, board_top) + ex.offset * scale, kit_size)));
            }
            v
        } else { vec![] };
        let uno_rects: Vec<(usize, crate::uno_view::ArduinoKind, Rect)> = if self.sandbox {
            let mut v = vec![];
            if self.board.uno {
                let sz = crate::uno_view::board_size(self.uno_kind) * kit_scale;
                v.push((0, self.uno_kind, Rect::from_min_size(Pos2::new(o.x, board_top) + self.uno_offset * scale, sz)));
            }
            for (ei, ex) in self.extra_unos.iter().enumerate() {
                let sz = crate::uno_view::board_size(ex.kind) * kit_scale;
                v.push((ei + 1, ex.kind, Rect::from_min_size(Pos2::new(o.x, board_top) + ex.offset * scale, sz)));
            }
            v
        } else { vec![] };
        let l298n_size = crate::mod_view::L298N_SIZE * kit_scale;
        let l298n_rects: Vec<(usize, Rect)> = if self.sandbox {
            self.l298n_boards.iter().enumerate().map(|(i, off)| {
                (i, Rect::from_min_size(Pos2::new(o.x, board_top) + *off * scale, l298n_size))
            }).collect()
        } else { vec![] };
        let motor_size = crate::mod_view::MOTOR_SIZE * kit_scale;
        let motor_rects: Vec<(usize, Rect, f32)> = if self.sandbox {
            self.motors.iter().enumerate().map(|(i, (off, ang))| {
                (i, Rect::from_min_size(Pos2::new(o.x, board_top) + *off * scale, motor_size), *ang)
            }).collect()
        } else { vec![] };
        let servo_size = crate::mod_view::SERVO_SIZE * kit_scale;
        let servo_rects: Vec<(usize, Rect, f32)> = if self.sandbox {
            self.servos.iter().enumerate().map(|(i, (off, ang))| {
                (i, Rect::from_min_size(Pos2::new(o.x, board_top) + *off * scale, servo_size), *ang)
            }).collect()
        } else { vec![] };
        let hcsr04_size = crate::mod_view::HCSR04_SIZE * kit_scale;
        let hcsr04_rects: Vec<(usize, Rect, f32)> = if self.sandbox {
            self.hcsr04s.iter().enumerate().map(|(i, (off, dist))| {
                (i, Rect::from_min_size(Pos2::new(o.x, board_top) + *off * scale, hcsr04_size), *dist)
            }).collect()
        } else { vec![] };
        let vom_size = crate::mod_view::VOM_SIZE * kit_scale;
        let vom_rects: Vec<(usize, Rect, bool, u8)> = if self.sandbox {
            self.voms.iter().enumerate().map(|(i, (off, pwr, mode))| {
                (i, Rect::from_min_size(Pos2::new(o.x, board_top) + *off * scale, vom_size), *pwr, *mode)
            }).collect()
        } else { vec![] };
        let scope_size = SCOPE_SIZE * kit_scale;
        let scope_rects: Vec<(usize, Rect)> = if self.sandbox {
            self.scopes.iter().enumerate().map(|(i, sc)| {
                (i, Rect::from_min_size(Pos2::new(o.x, board_top) + sc.offset * scale, scope_size))
            }).collect()
        } else { vec![] };
        let supply_bench_size = SUPPLY_BENCH_SIZE * kit_scale;
        let supply_bench_rects: Vec<(usize, Rect)> = if self.sandbox {
            self.supplies_bench.iter().enumerate().map(|(i, sb)| {
                (i, Rect::from_min_size(Pos2::new(o.x, board_top) + sb.offset * scale, supply_bench_size))
            }).collect()
        } else { vec![] };
        let gen_bench_size = GEN_BENCH_SIZE * kit_scale;
        let gen_bench_rects: Vec<(usize, Rect)> = if self.sandbox {
            self.gens_bench.iter().enumerate().map(|(i, gb)| {
                (i, Rect::from_min_size(Pos2::new(o.x, board_top) + gb.offset * scale, gen_bench_size))
            }).collect()
        } else { vec![] };
        let kit_pos = Pos2::new(o.x, board_top) + self.de2_offset * scale;
        let kit_rect = Rect::from_min_size(kit_pos, kit_size);
        let sandbox = self.sandbox;
        let fpga_board = self.fpga_board;
        let main_board_offset = self.main_board_offset;
        let extra_boards = self.extra_boards.clone();
        let board_origin = |bi: usize| -> Pos2 {
            let off = if bi == 0 {
                if sandbox { main_board_offset } else { Vec2::ZERO }
            } else {
                extra_boards.get(bi - 1).copied().unwrap_or(Vec2::ZERO)
            };
            Pos2::new(o.x, board_top) + off * scale
        };
        let hidden_boards = self.hidden_boards.clone();
        let is_hidden = |bi: usize| hidden_boards.get(bi).copied().unwrap_or(false);
        let extra_board_rects: Vec<Rect> = (1..=extra_boards.len())
            .map(|bi| if is_hidden(bi) { Rect::NOTHING } else { Rect::from_min_size(board_origin(bi), Vec2::new(size.x, board_height)) })
            .collect();
        let main_board_rect = if is_hidden(0) { Rect::NOTHING } else { Rect::from_min_size(board_origin(0), Vec2::new(size.x, board_height)) };
        let sel_board = self.sel_board;
        let free_templates: Vec<(u16, Placed, Vec<Hole>, Pos2, u8)> = self
            .board
            .free_parts
            .iter()
            .filter_map(|fp| {
                let (pl, pins) = fp.template(&self.lib)?;
                let center = Pos2::new(o.x + fp.x * scale, board_top + fp.y * scale);
                Some((fp.id, pl, pins, center, fp.rot))
            })
            .collect();
        let mut free_pin_screen: HashMap<(u16, u8), Pos2> = HashMap::new();
        for (id, _, pins, center, rot) in &free_templates {
            let xf = FreeXf::new(&geo, *center, *rot, pins, scale, scale_y);
            for (pi, h) in pins.iter().enumerate() {
                free_pin_screen.insert((*id, pi as u8), xf.map(*h));
            }
        }
        let free_pin_list: Vec<(u16, u8)> = free_pin_screen.keys().copied().collect();
        let at = |h: Hole| {
            let mapped = single_header(h);
            if sandbox {
                if let Hole::L298n { board, pin } = mapped {
                    if let (Some((_, lr)), Some(lp)) = (l298n_rects.iter().find(|(i, _)| *i == board as usize), crate::mod_view::l298n_pin_pos(pin)) {
                        return lr.min + lp.to_vec2() * kit_scale;
                    }
                }
                if let Hole::Motor { board, pin } = mapped {
                    if let (Some((_, mr, _)), Some(lp)) = (motor_rects.iter().find(|(i, _, _)| *i == board as usize), crate::mod_view::motor_pin_pos(pin)) {
                        return mr.min + lp.to_vec2() * kit_scale;
                    }
                }
                if let Hole::Servo { board, pin } = mapped {
                    if let (Some((_, sr, _)), Some(lp)) = (servo_rects.iter().find(|(i, _, _)| *i == board as usize), crate::mod_view::servo_pin_pos(pin)) {
                        return sr.min + lp.to_vec2() * kit_scale;
                    }
                }
                if let Hole::Hcsr04 { board, pin } = mapped {
                    if let (Some((_, hr, _)), Some(lp)) = (hcsr04_rects.iter().find(|(i, _, _)| *i == board as usize), crate::mod_view::hcsr04_pin_pos(pin)) {
                        return hr.min + lp.to_vec2() * kit_scale;
                    }
                }
                if let Hole::Vom { board, pin } = mapped {
                    if let (Some((_, vr, _, _)), Some(lp)) = (vom_rects.iter().find(|(i, _, _, _)| *i == board as usize), crate::mod_view::vom_pin_pos(pin)) {
                        return vr.min + lp.to_vec2() * kit_scale;
                    }
                }
                if let Hole::Scope { board, pin } = mapped {
                    if let (Some((_, sr)), Some(lp)) = (scope_rects.iter().find(|(i, _)| *i == board as usize), scope_pin_pos(pin)) {
                        return sr.min + lp.to_vec2() * kit_scale;
                    }
                }
                if let Hole::Supply { board, pin } = mapped {
                    if let (Some((_, sr)), Some(lp)) = (supply_bench_rects.iter().find(|(i, _)| *i == board as usize), supply_pin_pos(pin)) {
                        return sr.min + lp.to_vec2() * kit_scale;
                    }
                }
                if let Hole::Gen { board, pin } = mapped {
                    if let (Some((_, gr)), Some(lp)) = (gen_bench_rects.iter().find(|(i, _)| *i == board as usize), gen_pin_pos(pin)) {
                        return gr.min + lp.to_vec2() * kit_scale;
                    }
                }
                if let Hole::Free { id, pin } = mapped {
                    if let Some(&sp) = free_pin_screen.get(&(id, pin)) {
                        return sp;
                    }
                }
                if let Hole::Arduino { board, pin } = mapped {
                    if let Some((_, ukind, ur)) = uno_rects.iter().find(|(i, _, _)| *i == board as usize) {
                        if let Some(lp) = crate::uno_view::pin_pos(*ukind, pin) {
                            return ur.min + lp.to_vec2() * kit_scale;
                        }
                    }
                }
                if let Hole::De2 { bank, pin } = mapped {
                    let ki = (bank / 2) as usize;
                    let lb = bank % 2;
                    if let Some((_, kkind, kr)) = fpga_rects.iter().find(|(i, _, _)| *i == ki) {
                        let k_de10 = *kkind == BoardKind::De10;
                        let b = if k_de10 { 0 } else { lb };
                        if let Some(lp) = crate::de2_view::gpio_pin_pos(*kkind, b, pin.clamp(1, 40)) {
                            return kr.min + lp.to_vec2() * kit_scale;
                        }
                    }
                }
            }
            let bi = mapped.board_idx().unwrap_or(0) as usize;
            let (x, y) = geo.pos(mapped.as_local());
            if matches!(mapped, Hole::De2 { .. }) {
                Pos2::new(o.x + x * scale, o.y + y * scale)
            } else {
                let org = board_origin(bi);
                Pos2::new(org.x + x * scale, org.y + (y - bb_geo::TOP) * scale_y)
            }
        };
        let header_hole = |pin| match gpio_index(pin) {
            Some(k @ 20..=29) if lcd => Hole::De2 { bank: 1, pin: pin_of_gpio(k - 20) },
            _ => Hole::De2 { bank: 0, pin },
        };

        for bi in 0..=if sandbox { extra_boards.len() } else { 0 } {
            if is_hidden(bi) {
                continue;
            }
            let r = Rect::from_min_size(board_origin(bi), Vec2::new(size.x, board_height));
            if sel_board == Some(bi) || self.multi_selected_boards.contains(&bi) {
                p.rect_stroke(r.expand(3.0), 6.0, Stroke::new(2.5_f32, Color32::from_rgb(255, 235, 110)), StrokeKind::Outside);
            }
            match &self.tex {
                Some(t) => {
                    p.image(t.id(), r, Rect::from_min_max(Pos2::new(0.0, 0.0), Pos2::new(1.0, 1.0)), Color32::WHITE);
                }
                None => {
                    p.rect_filled(r, 6.0, Color32::from_rgb(217, 217, 217));
                }
            }
        }

        for &(li, lr) in &l298n_rects {
            if self.sel_l298n == Some(li) || self.multi_selected_l298n.contains(&li) {
                p.rect_stroke(lr.expand(3.0), 6.0, Stroke::new(2.5_f32, Color32::from_rgb(255, 235, 110)), StrokeKind::Outside);
            }
            let powered = self.sim_running && self.built.as_ref().and_then(|b| b.l298n.iter().find(|(bi, _, _)| *bi == li as u8)).is_some_and(|(_, nets, _)| {
                let gnd_ok = !self.sol.floating.get(nets[5]).copied().unwrap_or(true);
                let v12 = self.sol.v.get(nets[4]).copied().unwrap_or(0.0);
                let vg = self.sol.v.get(nets[5]).copied().unwrap_or(0.0);
                let v5 = self.sol.v.get(nets[6]).copied().unwrap_or(0.0);
                let v12_ok = !self.sol.floating.get(nets[4]).copied().unwrap_or(true) && (v12 - vg >= 3.0);
                let v5_ok = !self.sol.floating.get(nets[6]).copied().unwrap_or(true) && (v5 - vg >= 3.0);
                gnd_ok && (v12_ok || v5_ok)
            });
            crate::mod_view::paint_l298n(&p, lr, powered);
        }
        for &(mi, mr, ang) in &motor_rects {
            if self.sel_motor == Some(mi) || self.multi_selected_motors.contains(&mi) {
                p.rect_stroke(mr.expand(3.0), 6.0, Stroke::new(2.5_f32, Color32::from_rgb(255, 235, 110)), StrokeKind::Outside);
            }
            let volts = if self.sim_running {
                self.built.as_ref().and_then(|b| b.motor.iter().find(|(bi, _, _)| *bi == mi as u8)).map(|(_, np, nm)| {
                    self.sol.v.get(*np).copied().unwrap_or(0.0) - self.sol.v.get(*nm).copied().unwrap_or(0.0)
                }).unwrap_or(0.0)
            } else { 0.0 };
            crate::mod_view::paint_motor(&p, mr, ang, volts);
        }
        for &(si, sr, ang) in &servo_rects {
            if self.sel_servo == Some(si) || self.multi_selected_servos.contains(&si) {
                p.rect_stroke(sr.expand(3.0), 6.0, Stroke::new(2.5_f32, Color32::from_rgb(255, 235, 110)), StrokeKind::Outside);
            }
            let powered = self.sim_running && self.built.as_ref().and_then(|b| b.servo.iter().find(|(bi, _, _, _)| *bi == si as u8)).is_some_and(|(_, ng, nv, _)| {
                let gnd_ok = !self.sol.floating.get(*ng).copied().unwrap_or(true);
                let vcc_ok = !self.sol.floating.get(*nv).copied().unwrap_or(true);
                let dv = self.sol.v.get(*nv).copied().unwrap_or(0.0) - self.sol.v.get(*ng).copied().unwrap_or(0.0);
                gnd_ok && vcc_ok && dv >= 3.3
            });
            crate::mod_view::paint_servo(&p, sr, ang, powered);
        }
        for &(hi, hr, dist_cm) in &hcsr04_rects {
            if self.sel_hcsr04 == Some(hi) || self.multi_selected_hcsr04s.contains(&hi) {
                p.rect_stroke(hr.expand(3.0), 6.0, Stroke::new(2.5_f32, Color32::from_rgb(255, 235, 110)), StrokeKind::Outside);
            }
            let powered = self.sim_running && self.built.as_ref().and_then(|b| b.hcsr04.iter().find(|(bi, _, _, _, _, _)| *bi == hi as u8)).is_some_and(|(_, nv, _, _, ng, _)| {
                let gnd_ok = !self.sol.floating.get(*ng).copied().unwrap_or(true);
                let vcc_ok = !self.sol.floating.get(*nv).copied().unwrap_or(true);
                let dv = self.sol.v.get(*nv).copied().unwrap_or(0.0) - self.sol.v.get(*ng).copied().unwrap_or(0.0);
                gnd_ok && vcc_ok && dv >= 3.3
            });
            crate::mod_view::paint_hcsr04(&p, hr, dist_cm, powered);
        }
        let mut over_scope_control = false;
        for &(vi, vr, pwr, mode) in &vom_rects {
            if self.sel_vom == Some(vi) || self.multi_selected_voms.contains(&vi) {
                p.rect_stroke(vr.expand(3.0), 6.0, Stroke::new(2.5_f32, Color32::from_rgb(255, 235, 110)), StrokeKind::Outside);
            }
            let disp = self.compute_vom_display(vi, pwr, mode);
            let (pwr_clicked, sel_clicked, over_vom_ctrl) = crate::mod_view::paint_vom(ui, &p, vr, vi, &disp);
            if over_vom_ctrl {
                over_scope_control = true;
            }
            if pwr_clicked {
                if let Some(v) = self.voms.get_mut(vi) {
                    v.1 = !v.1;
                }
            }
            if sel_clicked {
                if let Some(v) = self.voms.get_mut(vi) {
                    v.2 = (v.2 + 1) % 2;
                }
            }
        }
        let sim_trace_snapshot = self.sim.as_ref().map(|s| (s.probes.clone(), s.trace.clone(), s.t));
        for si in 0..scope_rects.len() {
            let (_, sr) = scope_rects[si];
            if self.sel_scope == Some(si) || self.multi_selected_scopes.contains(&si) {
                p.rect_stroke(sr.expand(3.0), 6.0, Stroke::new(2.5_f32, Color32::from_rgb(255, 235, 110)), StrokeKind::Outside);
            }
            let over_sc = self.paint_scope_bench(ui, &p, sr, si, kit_scale, sim_trace_snapshot.as_ref());
            if over_sc { over_scope_control = true; }
        }
        for si in 0..supply_bench_rects.len() {
            let (_, sr) = supply_bench_rects[si];
            if self.sel_supply_bench == Some(si) || self.multi_selected_supplies.contains(&si) {
                p.rect_stroke(sr.expand(3.0), 6.0, Stroke::new(2.5_f32, Color32::from_rgb(255, 235, 110)), StrokeKind::Outside);
            }
            if self.paint_supply_bench(ui, &p, sr, si, kit_scale) {
                over_scope_control = true;
            }
        }
        for gi in 0..gen_bench_rects.len() {
            let (_, gr) = gen_bench_rects[gi];
            if self.sel_gen_bench == Some(gi) || self.multi_selected_gens.contains(&gi) {
                p.rect_stroke(gr.expand(3.0), 6.0, Stroke::new(2.5_f32, Color32::from_rgb(255, 235, 110)), StrokeKind::Outside);
            }
            if self.paint_gen_bench(ui, &p, gr, gi, kit_scale) {
                over_scope_control = true;
            }
        }
        let mut over_uno_control = false;
        let mut reset_uno_idx: Option<usize> = None;
        for &(ui_idx, ukind, ur) in &uno_rects {
            if self.sel_uno == Some(ui_idx) || self.multi_selected_unos.contains(&ui_idx) {
                p.rect_stroke(ur.expand(3.0), 6.0, Stroke::new(2.5_f32, Color32::from_rgb(255, 235, 110)), StrokeKind::Outside);
            }
            if uno_rects.len() > 1 && u >= 3.0 {
                p.text(Pos2::new(ur.left() + 6.0, ur.top() - 4.0), Align2::LEFT_BOTTOM, format!("{} #{}", ukind.name(), ui_idx + 1), FontId::proportional((u * 0.85).clamp(8.0, 13.0)), crate::ui_kit::MUTED);
            }
            let sim_ref = if ui_idx == 0 { self.uno_sim.as_ref() } else { self.extra_unos.get(ui_idx - 1).and_then(|e| e.sim.as_ref()) };
            let (on, led_l, tx, rx) = match sim_ref {
                Some(us) if self.sim_running => (true, us.led_l(), us.tx_flash, us.rx_flash),
                _ => (false, false, 0.0, 0.0),
            };
            ui.push_id(("uno_paint", ui_idx), |ui| {
                let (rst, over_u) = crate::uno_view::paint_on_canvas(ui, &p, ur, ukind, on, led_l, tx, rx);
                if over_u { over_uno_control = true; }
                if rst && self.sim_running { reset_uno_idx = Some(ui_idx); }
            });
        }
        if let Some(ui_idx) = reset_uno_idx {
            self.load_sandbox_uno_idx(ui_idx);
        }
        let mut over_kit_control = false;
        if self.sandbox && !fpga_rects.is_empty() {
            let mut step_ki = None;
            for &(ki, kkind, kr) in &fpga_rects {
                if self.sel_kit == Some(ki) || self.multi_selected_fpgas.contains(&ki) {
                    p.rect_stroke(kr.expand(3.0), 6.0, Stroke::new(2.5_f32, Color32::from_rgb(255, 235, 110)), StrokeKind::Outside);
                }
                if fpga_rects.len() > 1 && u >= 3.0 {
                    p.text(Pos2::new(kr.left() + 6.0, kr.top() - 4.0), Align2::LEFT_BOTTOM, format!("Kit #{} ({})", ki + 1, kkind.device()), FontId::proportional((u * 0.85).clamp(8.0, 13.0)), crate::ui_kit::MUTED);
                }
                let (inputs, outs, ports, has_sim) = if ki == 0 {
                    let ports = self.cosim.as_ref().map(|c| c.live.ports.as_slice()).or_else(|| self.sv_sim.as_ref().map(|s| s.ports.as_slice())).unwrap_or_default();
                    (&self.lab5_inputs, &self.lab5_outs, ports, self.cosim.is_some() || self.sv_sim.is_some())
                } else {
                    let ex = &self.extra_fpga[ki - 1];
                    let ports = ex.sv_sim.as_ref().map(|s| s.ports.as_slice()).unwrap_or_default();
                    (&ex.inputs, &ex.outs, ports, ex.sv_sim.is_some())
                };
                let lcd_view = if ki == 0 { self.cosim.as_ref().and_then(|c| c.sim.sol.lcd.values().next()) } else { None };
                let (kit_input, _, over_ctrl) = ui.push_id(("fpga_paint", ki), |ui| {
                    crate::de2_view::paint_on_canvas(ui, &p, kr, kkind, inputs, ports, outs, lcd_view, Some(self.sim_running), self.sim_running && has_sim)
                }).inner;
                if over_ctrl { over_kit_control = true; }
                let old_inputs = (inputs.sw, inputs.key);
                let mut_inputs = if ki == 0 { &mut self.lab5_inputs } else { &mut self.extra_fpga[ki - 1].inputs };
                for sw in kit_input.toggled {
                    mut_inputs.toggle_sw(sw);
                }
                mut_inputs.key = 15 & !kit_input.keys;
                if old_inputs != (mut_inputs.sw, mut_inputs.key) && has_sim {
                    step_ki = Some(ki);
                }
                let banks_k = if kkind == BoardKind::De10 { 1 } else { 2u8 };
                for lb in 0..banks_k {
                    for pin in 1..=40u8 {
                        let pp = at(Hole::De2 { bank: (ki as u8) * 2 + lb, pin });
                        let col = match pin {
                            DE2_VCC5 => Some(Color32::from_rgb(0xcc, 0x14, 0x14)),
                            DE2_VCC33 => Some(Color32::from_rgb(0xf2, 0x8a, 0x00)),
                            12 | 30 => Some(Color32::from_rgb(70, 90, 190)),
                            _ => None,
                        };
                        if let Some(c) = col {
                            p.circle_stroke(pp, (0.38 * u).max(1.5), Stroke::new((1.2 * self.zoom).clamp(0.8, 2.0), c));
                        }
                    }
                }
            }
            if let Some(ki) = step_ki {
                self.step_fpga_idx(ki, 0);
            }
        } else if self.board.de2 {
            p.text(
                Pos2::new(resp.rect.right() - 4.0, o.y + 4.0),
                Align2::RIGHT_TOP,
                if de10 { "DE10 · HEADER MÔ PHỎNG" } else { "KIT DE2 (nhìn từ trên xuống)" },
                FontId::proportional((u * 0.8).max(1.0)),
                Color32::from_gray(150),
            );
            for bank in 0..if de10 { 1 } else { 2u8 } {
                let (p1, p40) = (at(Hole::De2 { bank, pin: 1 }), at(Hole::De2 { bank, pin: 40 }));
                let r = Rect::from_min_max(Pos2::new(p1.x - 0.9 * u, p1.y - 0.9 * u), Pos2::new(p40.x + 0.9 * u, p40.y + 0.9 * u));
                p.rect_filled(r, 2.0, Color32::from_rgb(28, 28, 32));
                for pin in 1..=40u8 {
                    let pp = at(Hole::De2 { bank, pin });
                    let col = match pin {
                        DE2_VCC5 => Color32::from_rgb(0xcc, 0x14, 0x14),
                        DE2_VCC33 => Color32::from_rgb(0xf2, 0x8a, 0x00),
                        12 | 30 => Color32::from_rgb(70, 90, 190),
                        _ => Color32::from_rgb(214, 190, 80),
                    };
                    p.rect_filled(Rect::from_center_size(pp, Vec2::splat(0.62 * u)), 1.0, col);
                }
            }
        }

        let mut button_rects: Vec<(usize, Rect)> = vec![];
        let mut dip_switch_rects: Vec<(usize, usize, Rect)> = vec![];
        let mut part_rects = Vec::new();
        let mut wire_paths = Vec::new();
        let parts = self.board.parts.clone();
        const FREE_BASE: usize = 1_000_000;
        let mut items: Vec<(usize, Placed, Option<usize>)> =
            parts.iter().cloned().enumerate().map(|(i, p)| (i, p, None)).collect();
        for (k, (id, pl, _, _, _)) in free_templates.iter().enumerate() {
            items.push((FREE_BASE + *id as usize, pl.clone(), Some(k)));
        }
        let warn_parts: Vec<usize> = self.sol.warnings.iter().filter_map(|w| w.part).collect();

        let mut sup_volts: Option<(usize, f64)> = None;
        let mut sup_toggle: Option<usize> = None;
        let mut sup_select: Option<usize> = None;
        let mut sup_drag: Option<(usize, Vec2)> = None;
        let mut gen_edit: Option<(usize, f64, f64, f64)> = None;
        let mut gen_toggle: Option<usize> = None;
        let mut gen_select: Option<usize> = None;
        let mut gen_wave_set: Option<(usize, u8)> = None;
        let mut gen_drag: Option<(usize, Vec2)> = None;
        let mut sup_seen = 0usize;
        let mut gen_seen = 0usize;
        for pass in 0..2 {
            for (bi, part, fk) in items.iter().map(|(b, p, k)| (*b, p, *k)) {
                let rot: u8 = fk.map(|k| free_templates[k].4 & 3).unwrap_or(0);
                let r_dir = Self::rot_vec(Vec2::X, rot);
                let d_dir = Self::rot_vec(Vec2::Y, rot);
                let free_xf = fk.map(|k| {
                    let (_, _, pins, center, r) = &free_templates[k];
                    FreeXf::new(&geo, *center, *r, pins, scale, scale_y)
                });
                let at_outer = &at;
                let at = |h: Hole| match &free_xf {
                    Some(x) => x.map(h),
                    None => at_outer(h),
                };
                let cidx = if bi >= FREE_BASE {
                    self.built
                        .as_ref()
                        .and_then(|b| b.free_map.get(&((bi - FREE_BASE) as u16)))
                        .and_then(|v| v.first().copied())
                } else {
                    self.built.as_ref().and_then(|b| b.part_map.get(bi)).and_then(|v| v.first().copied())
                };
                let is_wire = matches!(part, Placed::Wire { .. } | Placed::Supply { .. } | Placed::Generator { .. } | Placed::Probe { .. });
                if is_wire != (pass == 0) {
                    continue;
                }
                let warned = warn_parts.contains(&bi);
                match part {
                    Placed::Wire { a, b, color, bends } => {
                        let (pa, pb) = (at(*a), at(*b));
                        let col = Self::wire_col(*color);
                        let dark = Self::darker(col, 0.55);
                        let mut pts = Vec::with_capacity(bends.len() + 2);
                        pts.push(pa);
                        for &[wx, wy] in bends {
                            pts.push(Pos2::new(o.x, board_top) + Vec2::new(wx, wy) * scale);
                        }
                        pts.push(pb);
                        let path = Self::filleted_wire_path(&pts, u * 1.6);
                        p.add(egui::Shape::line(path.clone(), Stroke::new((u * 0.40).max(1.2), dark)));
                        p.add(egui::Shape::line(path.clone(), Stroke::new((u * 0.26).max(0.8), col)));
                        p.circle_filled(pa, (0.28 * u).max(1.0), dark);
                        p.circle_filled(pb, (0.28 * u).max(1.0), dark);
                        wire_paths.push((bi, path));
                    }
                    Placed::Resistor { a, b, ohms } => {
                        let (pa, pb) = (at(*a), at(*b));
                        let delta = pb - pa;
                        let dist = delta.length();
                        let dir = if dist > 1e-3 { delta / dist } else { Vec2::X };
                        let perp = Vec2::new(-dir.y, dir.x);
                        let mid = pa.lerp(pb, 0.5);
                        // Chân kim loại + đầu cắm
                        p.line_segment([pa, pb], Stroke::new((u * 0.22).max(1.0), Color32::from_rgb(175, 180, 188)));
                        p.circle_filled(pa, (u * 0.22).max(1.0), Color32::from_rgb(155, 160, 168));
                        p.circle_filled(pb, (u * 0.22).max(1.0), Color32::from_rgb(155, 160, 168));
                        // Thân điện trở (2 đầu phình + eo giữa)
                        let body_len = (2.4 * u).min(dist * 0.72).max(u * 1.0);
                        let half = dir * (body_len * 0.5);
                        let cap_w = (0.90 * u).max(3.4);
                        let waist_w = (0.70 * u).max(2.6);
                        let r_col = if warned { Color32::from_rgb(255, 150, 130) } else { Color32::from_rgb(218, 192, 144) };
                        let r_edge = Self::darker(r_col, 0.72);
                        p.line_segment([mid - half, mid + half], Stroke::new(waist_w + 1.2, r_edge));
                        p.line_segment([mid - half, mid + half], Stroke::new(waist_w, r_col));
                        for end in [-0.36_f32, 0.36] {
                            let c = mid + dir * (body_len * end);
                            p.circle_filled(c, cap_w * 0.52, r_edge);
                            p.circle_filled(c, cap_w * 0.46, r_col);
                        }
                        let bands = Self::resistor_bands(*ohms);
                        for (idx, bcol) in bands.into_iter().enumerate() {
                            let t = [-0.30, -0.10, 0.10, 0.31][idx];
                            let w = if idx == 0 || idx == 3 { cap_w * 0.44 } else { waist_w * 0.48 };
                            let bc = mid + dir * (body_len * t);
                            p.line_segment(
                                [bc - perp * w, bc + perp * w],
                                Stroke::new((body_len * 0.095).max(1.3), bcol),
                            );
                        }
                        let rect = Rect::from_center_size(mid, Vec2::new(body_len + 0.5 * u, cap_w + 0.4 * u));
                        part_rects.push((bi, rect));
                    }
                    Placed::Led { anode, cathode, color } => {
                        let (pa, pk) = (at(*anode), at(*cathode));
                        let mid = pa.lerp(pk, 0.5);
                        let dome_c = mid - d_dir * (1.35 * u);
                        let r = (0.86 * u).max(3.5);
                        // Hai chân LED thẳng
                        let leg_a_top = pa - d_dir * (1.35 * u - r * 0.68);
                        let leg_k_top = pk - d_dir * (1.35 * u - r * 0.68);
                        p.line_segment([pa, leg_a_top], Stroke::new((u * 0.22).max(1.2), Color32::from_rgb(185, 190, 198)));
                        p.line_segment([pk, leg_k_top], Stroke::new((u * 0.22).max(1.2), Color32::from_rgb(155, 160, 168)));
                        let bright = cidx.and_then(|ci| self.sol.led.get(&ci)).map(|l| l.brightness).unwrap_or(0.0) as f32;
                        let base_c = Self::led_rgb(*color);
                        if bright > 0.05 {
                            p.circle_filled(dome_c, u * (1.8 + 0.6 * bright), base_c.gamma_multiply(0.38 * bright));
                        }
                        let rim = Self::darker(base_c, 0.55);
                        let body_c = if bright > 0.05 { base_c } else { Self::darker(base_c, 0.52) };
                        let swap_sz = |w: f32, h: f32| if (rot & 1) == 1 { Vec2::new(h, w) } else { Vec2::new(w, h) };
                        // Đế phẳng dưới + thân vòm cao
                        let collar = Rect::from_center_size(dome_c + d_dir * (r * 0.68), swap_sz(r * 2.25, r * 0.50));
                        p.rect_filled(collar, 2.5, rim);
                        let body = Rect::from_center_size(dome_c + d_dir * (r * 0.05), swap_sz(r * 1.92, r * 1.40));
                        p.rect_filled(body, 2.0, body_c);
                        let cap_c = dome_c - d_dir * (r * 0.58);
                        p.circle_filled(cap_c, r * 0.96, body_c);
                        p.circle_filled(dome_c + Self::rot_vec(Vec2::new(-r * 0.34, -r * 0.72), rot), (0.20 * u).max(1.0), Color32::from_rgba_unmultiplied(255, 255, 255, 165));
                        let dome_hit = body.union(collar).union(Rect::from_center_size(cap_c, Vec2::splat(r * 1.9)));
                        part_rects.push((bi, dome_hit));
                    }
                    Placed::Diode { anode, cathode, vz, .. } => {
                        let rect = Self::paint_diode_body(&p, at(*anode), at(*cathode), u, vz.is_some(), 1.0, warned);
                        part_rects.push((bi, rect));
                    }
                    Placed::Capacitor { a, b, polarized, .. } => {
                        let rect = Self::paint_capacitor_body(&p, at(*a), at(*b), u, *polarized, 1.0, warned);
                        part_rects.push((bi, rect));
                    }
                    Placed::Ic { kind, col, flip } => {
                        let ic_opt = self.lib.get(kind);
                        let n = ic_opt.as_ref().map(|ic| ic.n_pins()).unwrap_or(14);
                        if n == 3 {
                            let is_to220 = ic_opt.as_ref().is_some_and(|ic| ic.def.package == "TO220");
                            let swap_sz = |w: f32, h: f32| if (rot & 1) == 1 { Vec2::new(h, w) } else { Vec2::new(w, h) };
                            let p1 = at(dip_pin_hole(3, *col, *flip, 1));
                            let p3 = at(dip_pin_hole(3, *col, *flip, 3));
                            let dir_y = if *flip { 1.0 } else { -1.0 };
                            for q in 1..=3 {
                                let hp = at(dip_pin_hole(3, *col, *flip, q));
                                let pad = hp + d_dir * (dir_y * 0.55 * u);
                                p.line_segment([hp, pad], Stroke::new((0.22 * u).max(1.2), Color32::from_rgb(190, 196, 204)));
                            }
                            let c = (p1 + p3.to_vec2()) * 0.5 + d_dir * (dir_y * 1.15 * u);
                            let body_h = if is_to220 { 1.45 * u } else { 1.65 * u };
                            let rect = Rect::from_center_size(c, swap_sz(2.85 * u, body_h));
                            let tab_h = if is_to220 { 1.25 * u } else { 0.45 * u };
                            let tab_c = c + d_dir * (dir_y * (body_h * 0.5 + tab_h * 0.45));
                            let tab = Rect::from_center_size(tab_c, swap_sz(if is_to220 { 2.65 * u } else { 1.4 * u }, tab_h));
                            p.rect_filled(tab, 1.5, Color32::from_rgb(175, 182, 190));
                            p.rect_stroke(tab, 1.5, Stroke::new(1.0_f32, Color32::from_rgb(120, 126, 134)), StrokeKind::Inside);
                            if is_to220 {
                                p.circle_filled(tab_c, (0.36 * u).max(1.5), Color32::from_rgb(24, 26, 30));
                                p.circle_stroke(tab_c, (0.36 * u).max(1.5), Stroke::new(0.8_f32, Color32::from_rgb(120, 126, 134)));
                            }
                            p.rect_filled(rect, 2.0, Color32::from_rgb(36, 39, 44));
                            p.rect_stroke(rect, 2.0, Stroke::new(1.3_f32, if warned { Color32::LIGHT_RED } else { Color32::from_rgb(72, 76, 84) }), StrokeKind::Inside);
                            if u >= 4.0 {
                                let disp_kind = match kind.as_str() {
                                    "AMS1117-3.3" => "AMS1117\n3.3V",
                                    "AMS1117-5.0" => "AMS1117\n5V",
                                    _ => kind.as_str(),
                                };
                                p.text(rect.center(), Align2::CENTER_CENTER, disp_kind, FontId::monospace((0.50 * u).max(5.5)), Color32::from_rgb(230, 234, 240));
                            }
                            part_rects.push((bi, rect.union(tab)));
                            continue;
                        }
                        let half = n / 2;
                        let top_left = at(dip_pin_hole(n, *col, *flip, if *flip { half + 1 } else { 1 }));
                        let bot_right = at(dip_pin_hole(n, *col, *flip, if *flip { 1 } else { half + 1 }));
                        let swap_sz = |w: f32, h: f32| if (rot & 1) == 1 { Vec2::new(h, w) } else { Vec2::new(w, h) };
                        // Vẽ chân kim loại cho tất cả các chân
                        for q in 1..=n {
                            let hp = at(dip_pin_hole(n, *col, *flip, q));
                            let top_pin = if *flip { q > half } else { q <= half };
                            let dir_y = if top_pin { 1.0 } else { -1.0 };
                            let pad = hp + d_dir * (dir_y * 0.28 * u);
                            p.line_segment([hp, pad], Stroke::new((0.22 * u).max(1.2), Color32::from_rgb(190, 196, 204)));
                            p.rect_filled(
                                Rect::from_center_size(hp + d_dir * (dir_y * 0.16 * u), swap_sz((0.36 * u).max(1.5), (0.24 * u).max(1.2))),
                                0.5,
                                Color32::from_rgb(165, 172, 180),
                            );
                        }
                        let mut rect = Rect::from_two_pos(top_left, bot_right);
                        rect = rect.expand2(swap_sz(0.45 * u, -0.18 * u));
                        p.rect_filled(rect, 3.0, Color32::from_rgb(40, 43, 48));
                        p.rect_stroke(rect, 3.0, Stroke::new(1.3_f32, if warned { Color32::LIGHT_RED } else { Color32::from_rgb(72, 76, 84) }), StrokeKind::Inside);
                        // Khuyết bán nguyệt đầu IC + chấm chân 1
                        let body_hw = if (rot & 1) == 1 { rect.height() * 0.5 } else { rect.width() * 0.5 };
                        let body_hh = if (rot & 1) == 1 { rect.width() * 0.5 } else { rect.height() * 0.5 };
                        let notch_pos = rect.center() + r_dir * (if *flip { body_hw } else { -body_hw });
                        p.with_clip_rect(rect).circle_filled(notch_pos, (0.36 * u).max(1.5), Color32::from_rgb(24, 26, 30));
                        let dot_local = if *flip {
                            Vec2::new(body_hw - 0.45 * u, -body_hh + 0.42 * u)
                        } else {
                            Vec2::new(-body_hw + 0.45 * u, body_hh - 0.42 * u)
                        };
                        p.circle_filled(rect.center() + Self::rot_vec(dot_local, rot), (0.18 * u).max(1.0), Color32::from_rgb(225, 228, 232));
                        if u >= 4.0 {
                            p.text(rect.center(), Align2::CENTER_CENTER, kind, FontId::monospace((0.72 * u).max(6.0)), Color32::from_rgb(230, 234, 240));
                        }
                        part_rects.push((bi, rect));
                    }
                    Placed::Dip { positions, col, flip, on } => {
                        let n = (*positions as usize) * 2;
                        let swap_sz = |w: f32, h: f32| if (rot & 1) == 1 { Vec2::new(h, w) } else { Vec2::new(w, h) };
                        for q in 1..=n {
                            let hp = at(dip_pin_hole(n, *col, *flip, q));
                            let top_pin = if *flip { q > *positions as usize } else { q <= *positions as usize };
                            let dir_y = if top_pin { 1.0 } else { -1.0 };
                            p.line_segment([hp, hp + d_dir * (dir_y * 0.25 * u)], Stroke::new((0.20 * u).max(1.2), Color32::from_rgb(190, 196, 204)));
                        }
                        let p1 = at(dip_pin_hole(n, *col, *flip, 1));
                        let pn = at(dip_pin_hole(n, *col, *flip, *positions as usize + 1));
                        let rect = Rect::from_two_pos(p1, pn).expand2(swap_sz(0.45 * u, 0.55 * u));
                        // Vỏ xanh dương
                        p.rect_filled(rect, 3.0, Color32::from_rgb(47, 111, 181));
                        p.rect_stroke(rect, 3.0, Stroke::new(1.3_f32, Color32::from_rgb(30, 78, 133)), StrokeKind::Inside);
                        let body_hw = if (rot & 1) == 1 { rect.height() * 0.5 } else { rect.width() * 0.5 };
                        let body_hh = if (rot & 1) == 1 { rect.width() * 0.5 } else { rect.height() * 0.5 };
                        if u >= 5.0 {
                            let on_pos = rect.center() + Self::rot_vec(Vec2::new(-body_hw + 0.35 * u, body_hh - 0.35 * u), rot);
                            p.text(on_pos, Align2::CENTER_CENTER, "ON", FontId::proportional((0.46 * u).max(5.5)), Color32::from_rgb(220, 235, 250));
                        }
                        for sw in 0..*positions as usize {
                            let pin_top = dip_pin_hole(n, *col, *flip, sw + 1);
                            let hp = at(pin_top);
                            let lx = (hp - rect.center()).dot(r_dir);
                            let sc = rect.center() + r_dir * lx;
                            let slot_h = (body_hh * 2.0 * 0.44).max(4.0);
                            let slot_w = (0.46 * u).max(3.0);
                            let slot = Rect::from_center_size(sc, swap_sz(slot_w, slot_h));
                            p.rect_filled(slot, 1.0, Color32::from_rgb(138, 174, 212));
                            p.rect_stroke(slot, 1.0, Stroke::new(0.8_f32, Color32::from_rgb(35, 78, 128)), StrokeKind::Inside);
                            let is_on = on.get(sw).copied().unwrap_or(false);
                            let knob_off = if is_on { slot_h * 0.24 } else { -slot_h * 0.24 };
                            let knob = Rect::from_center_size(
                                sc + d_dir * knob_off,
                                swap_sz((slot_w * 0.84).max(2.5), (slot_h * 0.46).max(2.5)),
                            );
                            p.rect_filled(knob, 1.0, Color32::WHITE);
                            if u >= 5.0 {
                                p.text(
                                    sc - d_dir * (slot_h * 0.5 + 0.32 * u),
                                    Align2::CENTER_CENTER,
                                    format!("{}", sw + 1),
                                    FontId::proportional((0.45 * u).max(5.0)),
                                    Color32::from_rgb(230, 240, 255),
                                );
                            }
                            dip_switch_rects.push((bi, sw, slot.expand2(swap_sz(0.18 * u, 0.35 * u))));
                        }
                        part_rects.push((bi, rect));
                    }
                    Placed::Button { col, pressed } => {
                        let ps = button_pins(*col);
                        let rect = Self::paint_button_body(&p, at(ps[0]), at(ps[1]), at(ps[2]), at(ps[3]), u, *pressed, 1.0, None);
                        button_rects.push((bi, rect));
                        part_rects.push((bi, rect));
                    }
                    Placed::Pot { col, row, pos, .. } => {
                        let ps = pot_pins(*col, *row);
                        let p0 = at(ps[0]);
                        let p1 = at(ps[1]);
                        let p2 = at(ps[2]);
                        let center = p1 - d_dir * (1.55 * u);
                        for hp in [p0, p1, p2] {
                            let lx = (hp - center).dot(r_dir);
                            p.line_segment([hp, center + r_dir * lx + d_dir * (0.8 * u)], Stroke::new((0.20 * u).max(1.2), Color32::from_rgb(180, 186, 194)));
                        }
                        let r_outer = (1.55 * u).max(5.0);
                        let r_inner = (1.02 * u).max(3.5);
                        p.circle_filled(center, r_outer, Color32::from_rgb(44, 58, 72));
                        p.circle_stroke(center, r_outer, Stroke::new(1.2_f32, Color32::from_rgb(28, 36, 46)));
                        p.circle_filled(center, r_inner, Color32::from_rgb(112, 152, 198));
                        let ang = -2.2 + (*pos as f32) * 4.4;
                        p.line_segment(
                            [center, center + Vec2::new(ang.sin(), -ang.cos()) * (r_inner * 0.9)],
                            Stroke::new((0.24 * u).max(1.5), Color32::from_rgb(30, 36, 42)),
                        );
                        part_rects.push((bi, Rect::from_center_size(center, Vec2::splat(r_outer * 2.1))));
                    }
                    Placed::SevenSeg { col, color, .. } => {
                        let ps = seven_seg_pins(*col);
                        let tl = at(ps[5]);
                        let br = at(ps[4]);
                        let swap_sz = |w: f32, h: f32| if (rot & 1) == 1 { Vec2::new(h, w) } else { Vec2::new(w, h) };
                        let rect = Rect::from_two_pos(tl, br).expand2(swap_sz(0.55 * u, -0.30 * u));
                        let body_hh = if (rot & 1) == 1 { rect.width() * 0.5 } else { rect.height() * 0.5 };
                        let body_hw = if (rot & 1) == 1 { rect.height() * 0.5 } else { rect.width() * 0.5 };
                        for &pin_h in &ps {
                            let pp = at(pin_h);
                            let dy = (pp - rect.center()).dot(d_dir);
                            let edge_pt = pp - d_dir * (dy - dy.signum() * body_hh);
                            p.line_segment([pp, edge_pt], Stroke::new((0.22 * u).max(1.2), Color32::from_rgb(180, 186, 194)));
                            p.circle_filled(pp, (0.15 * u).max(0.9), Color32::from_rgb(155, 160, 168));
                        }
                        p.rect_filled(rect, 3.5, Color32::from_rgb(24, 26, 30));
                        p.rect_stroke(rect, 3.5, Stroke::new(1.3_f32, Color32::from_rgb(68, 74, 84)), StrokeKind::Inside);
                        let seg_br: [f32; 8] = std::array::from_fn(|i| {
                            cidx.and_then(|ci| self.sol.led.get(&(ci + 1 + i)))
                                .map(|l| l.brightness as f32)
                                .unwrap_or(0.0)
                        });
                        let face_w = (body_hw * 2.0 - 0.8 * u).max(2.0);
                        let face_h = (body_hh * 2.0 - 0.9 * u).max(4.0);
                        Self::paint_seven_seg_face(&p, rect.center(), face_w, face_h, rot, *color, 1.0, seg_br);
                        part_rects.push((bi, rect));
                    }
                    Placed::Lcd { col, row, size, color } => {
                        let ps = lcd_pins(*col, *row);
                        let lcd_view = cidx.and_then(|ci| self.sol.lcd.get(&ci));
                        let pcb = Self::paint_lcd_module(&p, &at, &ps, u, 1.0, None, *size, *color, lcd_view);
                        part_rects.push((bi, pcb));
                    }
                    Placed::LcdI2c { col, row, size, color, contrast, .. } => {
                        let ps = lcd_i2c_pins(*col, *row);
                        let lcd_view = cidx.and_then(|ci| self.sol.lcd.get(&ci));
                        let pcb = Self::paint_lcd_i2c_placed(&p, &at, &ps, u, 1.0, None, *size, *color, *contrast, lcd_view);
                        part_rects.push((bi, pcb));
                    }
                    Placed::Bjt { col, row, pnp } => {
                        let ps = bjt_pins(*col, *row);
                        let r = Self::paint_bjt_body(&p, at(ps[0]), at(ps[1]), at(ps[2]), u, *pnp, 1.0, None);
                        part_rects.push((bi, r));
                    }
                    Placed::Supply { plus, minus, volts, on } => {
                        let (pp, pm) = (at(*plus), at(*minus));
                        p.circle_filled(pp, (0.48 * u).max(2.0), if *on { Color32::from_rgb(230, 55, 55) } else { Color32::from_rgb(130, 60, 60) });
                        p.circle_filled(pm, (0.48 * u).max(2.0), Color32::from_rgb(45, 50, 58));
                        let rect = Rect::from_two_pos(pp, pm).expand(0.4 * u);
                        if !self.sandbox {
                            if u >= 5.0 {
                                p.text(pp + Vec2::new(0.0, -0.8 * u), Align2::CENTER_CENTER, format!("+{volts}V"), FontId::proportional((0.6 * u).max(6.0)), Color32::from_rgb(210, 40, 40));
                            }
                            part_rects.push((bi, rect));
                        } else {
                            let w = (24.0 * u).max(8.0);
                            let k = w / 271.0;
                            let size_p = Vec2::new(271.0, 219.0) * k;
                            let off = self.supply_offs.get(&bi).copied().unwrap_or_else(|| Vec2::new(sup_seen as f32 * 220.0, 0.0));
                            sup_seen += 1;
                            let min = Pos2::new(o.x, board_top + board_height + 1.5 * u) + off * scale;
                            let sp = |x: f32, y: f32| min + Vec2::new(x, y) * k;
                            let panel = Rect::from_min_size(min, size_p);
                            let id = ui.id().with(("supply_panel", bi));
                            let body = ui.interact(panel, id.with("body"), Sense::click_and_drag());
                            if body.clicked() || body.drag_started() {
                                sup_select = Some(bi);
                            }
                            if body.dragged() {
                                sup_drag = Some((bi, body.drag_delta()));
                                ui.ctx().set_cursor_icon(egui::CursorIcon::Grabbing);
                            }
                            let sw_rect = Rect::from_min_max(sp(11.0, 188.0), sp(74.0, 210.0));
                            let sw = ui.interact(sw_rect, id.with("sw"), Sense::click());
                            if sw.clicked() {
                                sup_toggle = Some(bi);
                            }
                            let (kc, kr) = (sp(217.0, 50.0), 31.0 * k);
                            let kn = ui.interact(Rect::from_center_size(kc, Vec2::splat(2.0 * kr)), id.with("knob"), Sense::click_and_drag());
                            if kn.dragged() {
                                let d = kn.drag_delta();
                                let dv = (d.x - d.y) as f64 * 30.0 / (6.0 * kr as f64);
                                sup_volts = Some((bi, ((*volts + dv).clamp(0.0, 30.0) * 100.0).round() / 100.0));
                                ui.ctx().set_cursor_icon(egui::CursorIcon::ResizeHorizontal);
                            } else if kn.hovered() {
                                ui.ctx().set_cursor_icon(egui::CursorIcon::ResizeHorizontal);
                            }
                            // dây nối từ cực jack đến lỗ trên breadboard
                            for (jack, hole, col) in [(sp(123.0, 201.0), pp, Color32::from_rgb(190, 30, 30)), (sp(148.0, 201.0), pm, Color32::from_rgb(40, 40, 44))] {
                                let mid = jack.lerp(hole, 0.5) + Vec2::new(0.0, (jack.y - hole.y).abs().min(6.0 * u) * 0.35);
                                let path: Vec<Pos2> = (0..=14)
                                    .map(|s| {
                                        let t = s as f32 / 14.0;
                                        let u1 = 1.0 - t;
                                        Pos2::new(u1 * u1 * jack.x + 2.0 * u1 * t * mid.x + t * t * hole.x, u1 * u1 * jack.y + 2.0 * u1 * t * mid.y + t * t * hole.y)
                                    })
                                    .collect();
                                p.add(egui::Shape::line(path, Stroke::new((u * 0.3).max(1.5), col)));
                            }
                            // thân máy
                            p.rect_filled(panel, 6.0 * k, Color32::from_rgb(0xdc, 0xdc, 0xdc));
                            p.rect_stroke(panel, 6.0 * k, Stroke::new(1.5_f32 * k.max(0.7), Color32::from_rgb(0xc4, 0xc4, 0xc4)), StrokeKind::Inside);
                            p.rect_filled(Rect::from_min_max(sp(0.0, 178.0), sp(271.0, 219.0)), 0.0, Color32::from_rgb(0xd2, 0xd2, 0xd2));
                            let current = cidx.and_then(|c| self.sol.supply_i.get(&c).copied()).unwrap_or(0.0);
                            let screens = [(13.0, format!("{:.2} V", volts)), (96.0, format!("{:.2} A", current))];
                            for (y, text) in screens {
                                let r = Rect::from_min_max(sp(10.0, y), sp(171.0, y + 73.0));
                                p.rect_filled(r, 3.0 * k, Color32::from_rgb(0x55, 0x58, 0x5a));
                                let inner = r.shrink(5.0 * k);
                                p.rect_filled(inner, 1.0, if *on { Color32::from_rgb(0xdd, 0xe5, 0xe8) } else { Color32::from_rgb(0xc9, 0xce, 0xd2) });
                                if *on {
                                    p.text(Pos2::new(inner.left() + 12.0 * k, inner.center().y), Align2::LEFT_CENTER, text, FontId::proportional(34.0 * k), Color32::from_rgb(0x4a, 0x4d, 0x50));
                                }
                            }
                            // núm xoay
                            let knobs = [(sp(217.0, 50.0), (*volts / 30.0).clamp(0.0, 1.0) as f32, "0", "30 V"), (sp(217.0, 135.0), 1.0, "0", "5 A")];
                            for (c, f, lo, hi) in knobs {
                                p.circle_filled(c, kr, Color32::from_rgb(0xbd, 0xbd, 0xbd));
                                p.circle_stroke(c, kr, Stroke::new(2.0_f32 * k, Color32::from_rgb(0x55, 0x55, 0x55)));
                                for t in 0..48 {
                                    let a = t as f32 / 48.0 * std::f32::consts::TAU;
                                    let d = Vec2::angled(a);
                                    p.line_segment([c + d * (kr * 0.86), c + d * kr], Stroke::new(1.2_f32 * k.max(0.8), Color32::from_rgb(0x44, 0x44, 0x44)));
                                }
                                p.circle_filled(c, kr * 0.78, Color32::from_rgb(0xc4, 0xc4, 0xc4));
                                let a = (135.0 + f * 270.0).to_radians();
                                p.circle_filled(c + Vec2::angled(a) * (kr * 0.62), 3.2 * k, Color32::from_rgb(0x22, 0x22, 0x22));
                                let ty = c.y + kr + 8.0 * k;
                                p.text(Pos2::new(c.x - kr, ty), Align2::CENTER_CENTER, lo, FontId::proportional(8.0 * k), Color32::from_rgb(0x33, 0x33, 0x33));
                                p.text(Pos2::new(c.x + kr, ty), Align2::CENTER_CENTER, hi, FontId::proportional(8.0 * k), Color32::from_rgb(0x33, 0x33, 0x33));
                            }
                            // đèn VC / CC
                            p.circle_filled(sp(247.0, 19.0), 4.0 * k, if *on { Color32::from_rgb(0x6a, 0xd8, 0x4a) } else { Color32::from_rgb(0xc8, 0xc8, 0xc8) });
                            p.circle_filled(sp(247.0, 104.0), 4.0 * k, Color32::from_rgb(0xc8, 0xc8, 0xc8));
                            p.text(sp(254.0, 19.0), Align2::LEFT_CENTER, "VC", FontId::proportional(8.0 * k), Color32::from_rgb(0x33, 0x33, 0x33));
                            p.text(sp(254.0, 104.0), Align2::LEFT_CENTER, "CC", FontId::proportional(8.0 * k), Color32::from_rgb(0x33, 0x33, 0x33));
                            // công tắc ON/OFF
                            p.rect_filled(sw_rect, 11.0 * k, Color32::from_rgb(0xc4, 0xc4, 0xc4));
                            let knob_w = 32.0 * k;
                            let kx = if *on { sw_rect.right() - knob_w } else { sw_rect.left() };
                            p.rect_filled(Rect::from_min_size(Pos2::new(kx, sw_rect.top()), Vec2::new(knob_w, sw_rect.height())), 11.0 * k, Color32::from_rgb(0x4a, 0x4a, 0x4a));
                            let tx = if *on { sw_rect.left() + 14.0 * k } else { sw_rect.right() - 14.0 * k };
                            p.text(Pos2::new(tx, sw_rect.center().y), Align2::CENTER_CENTER, if *on { "ON" } else { "OFF" }, FontId::proportional(9.0 * k), Color32::from_rgb(0x33, 0x33, 0x33));
                            // jack cắm
                            for (c, col) in [(sp(123.0, 201.0), Color32::from_rgb(0xb0, 0x28, 0x24)), (sp(148.0, 201.0), Color32::from_rgb(0x4a, 0x4a, 0x4a))] {
                                p.circle_filled(c, 10.0 * k, col);
                                p.circle_stroke(c, 10.0 * k, Stroke::new(1.5_f32 * k, Color32::from_rgb(0x30, 0x30, 0x30)));
                                p.circle_filled(c, 4.0 * k, Color32::from_rgb(0x20, 0x20, 0x20));
                            }
                            p.text(sp(232.0, 195.0), Align2::CENTER_CENTER, "VOLTAGE", FontId::proportional(8.0 * k), Color32::from_rgb(0xb0, 0xb0, 0xb0));
                            p.text(sp(232.0, 206.0), Align2::CENTER_CENTER, "SUPPLY", FontId::proportional(8.0 * k), Color32::from_rgb(0xb0, 0xb0, 0xb0));
                            part_rects.push((bi, panel));
                        }
                    }
                    Placed::Generator { out, gnd, freq, vpp, offset, on, wave } => {
                        let (po, pg) = (at(*out), at(*gnd));
                        p.circle_filled(po, (0.48 * u).max(2.0), Color32::from_rgb(240, 150, 30));
                        p.circle_filled(pg, (0.48 * u).max(2.0), Color32::from_rgb(45, 50, 58));
                        if !self.sandbox {
                            part_rects.push((bi, Rect::from_two_pos(po, pg).expand(0.4 * u)));
                        } else {
                            let sup_w = 24.0 * u;
                            let w = (36.0 * u).max(12.0);
                            let k = w / 807.0;
                            let size_p = Vec2::new(807.0, 514.0) * k;
                            let off = self.gen_offs.get(&bi).copied().unwrap_or_else(|| Vec2::new(gen_seen as f32 * 300.0, 0.0));
                            gen_seen += 1;
                            let min = Pos2::new(o.x + sup_w + 2.0 * u, board_top + board_height + 1.5 * u) + off * scale;
                            let sp = |x: f32, y: f32| min + Vec2::new(x, y) * k;
                            let panel = Rect::from_min_size(min, size_p);
                            let id = ui.id().with(("gen_panel", bi));
                            let body = ui.interact(panel, id.with("body"), Sense::click_and_drag());
                            if body.clicked() || body.drag_started() {
                                gen_select = Some(bi);
                            }
                            if body.dragged() {
                                gen_drag = Some((bi, body.drag_delta()));
                                ui.ctx().set_cursor_icon(egui::CursorIcon::Grabbing);
                            }
                            let sw_rect = Rect::from_min_max(sp(18.0, 459.0), sp(126.0, 504.0));
                            if ui.interact(sw_rect, id.with("sw"), Sense::click()).clicked() {
                                gen_toggle = Some(bi);
                            }
                            let kr = 52.0 * k;
                            let kcs = [sp(376.0, 82.0), sp(376.0, 226.0), sp(376.0, 370.0)];
                            let fracs = [
                                (((*freq).max(1.0).log10() / 6.0).clamp(0.0, 1.0)) as f32,
                                ((*vpp / 10.0).clamp(0.0, 1.0)) as f32,
                                (((*offset + 5.0) / 10.0).clamp(0.0, 1.0)) as f32,
                            ];
                            for (ki, kc) in kcs.iter().enumerate() {
                                let kn = ui.interact(Rect::from_center_size(*kc, Vec2::splat(2.0 * kr)), id.with(("knob", ki)), Sense::click_and_drag());
                                if kn.dragged() {
                                    let d = kn.drag_delta();
                                    let nf = (fracs[ki] as f64 + (d.x - d.y) as f64 / (6.0 * kr as f64)).clamp(0.0, 1.0);
                                    let mut nv = (*freq, *vpp, *offset);
                                    match ki {
                                        0 => nv.0 = (10f64.powf(6.0 * nf) * 100.0).round() / 100.0,
                                        1 => nv.1 = (nf * 10.0 * 100.0).round() / 100.0,
                                        _ => nv.2 = ((nf * 10.0 - 5.0) * 100.0).round() / 100.0,
                                    }
                                    gen_edit = Some((bi, nv.0.clamp(1.0, 1_000_000.0), nv.1, nv.2));
                                    ui.ctx().set_cursor_icon(egui::CursorIcon::ResizeHorizontal);
                                } else if kn.hovered() {
                                    ui.ctx().set_cursor_icon(egui::CursorIcon::ResizeHorizontal);
                                }
                            }
                            for wi in 0..3usize {
                                let r = Rect::from_min_size(sp(484.0 + 106.0 * wi as f32, 41.0), Vec2::splat(84.0 * k));
                                if ui.interact(r, id.with(("wave", wi)), Sense::click()).clicked() {
                                    gen_wave_set = Some((bi, wi as u8));
                                }
                            }
                            // dây từ jack đến lỗ
                            for (jack, hole, col) in [(sp(381.0, 482.0), po, Color32::from_rgb(190, 30, 30)), (sp(424.0, 482.0), pg, Color32::from_rgb(40, 40, 44))] {
                                let mid = jack.lerp(hole, 0.5) + Vec2::new(0.0, (jack.y - hole.y).abs().min(6.0 * u) * 0.35);
                                let path: Vec<Pos2> = (0..=14)
                                    .map(|s| {
                                        let t = s as f32 / 14.0;
                                        let u1 = 1.0 - t;
                                        Pos2::new(u1 * u1 * jack.x + 2.0 * u1 * t * mid.x + t * t * hole.x, u1 * u1 * jack.y + 2.0 * u1 * t * mid.y + t * t * hole.y)
                                    })
                                    .collect();
                                p.add(egui::Shape::line(path, Stroke::new((u * 0.3).max(1.5), col)));
                            }
                            let dark = Color32::from_rgb(0x33, 0x33, 0x33);
                            let grey = Color32::from_rgb(0x99, 0x99, 0x99);
                            p.rect_filled(panel, 8.0 * k, Color32::from_rgb(0xdc, 0xdc, 0xdc));
                            p.rect_stroke(panel, 8.0 * k, Stroke::new(2.0_f32 * k.max(0.6), Color32::from_rgb(0xc4, 0xc4, 0xc4)), StrokeKind::Inside);
                            p.rect_filled(Rect::from_min_max(sp(0.0, 446.0), sp(807.0, 514.0)), 0.0, Color32::from_rgb(0xd2, 0xd2, 0xd2));
                            let fmt_f = |f: f64| if f >= 1e6 { format!("{:.2} MHz", f / 1e6) } else if f >= 1e3 { format!("{:.2} kHz", f / 1e3) } else { format!("{f:.2} Hz") };
                            let texts = [fmt_f(*freq), format!("{:.2} V", vpp), format!("{:.2} V", offset)];
                            for (si, text) in texts.into_iter().enumerate() {
                                let y = 22.0 + 144.0 * si as f32;
                                let r = Rect::from_min_max(sp(18.0, y), sp(297.0, y + 124.0));
                                p.rect_filled(r, 5.0 * k, Color32::from_rgb(0x55, 0x58, 0x5a));
                                let inner = r.shrink(9.0 * k);
                                p.rect_filled(inner, 1.0, if *on { Color32::from_rgb(0xdd, 0xe5, 0xe8) } else { Color32::from_rgb(0xc9, 0xce, 0xd2) });
                                if *on {
                                    p.text(Pos2::new(inner.left() + 18.0 * k, inner.center().y), Align2::LEFT_CENTER, text, FontId::proportional(52.0 * k), Color32::from_rgb(0x4a, 0x4d, 0x50));
                                }
                            }
                            let labels = [("1 Hz", "1 MHz"), ("0", "10 V"), ("-5 V", "+5 V")];
                            for (ki, kc) in kcs.iter().enumerate() {
                                let c = *kc;
                                p.circle_filled(c, kr, Color32::from_rgb(0xbd, 0xbd, 0xbd));
                                p.circle_stroke(c, kr, Stroke::new(3.0_f32 * k, Color32::from_rgb(0x55, 0x55, 0x55)));
                                for t in 0..56 {
                                    let d = Vec2::angled(t as f32 / 56.0 * std::f32::consts::TAU);
                                    p.line_segment([c + d * (kr * 0.86), c + d * kr], Stroke::new(1.6_f32 * k.max(0.6), Color32::from_rgb(0x44, 0x44, 0x44)));
                                }
                                p.circle_filled(c, kr * 0.78, Color32::from_rgb(0xc4, 0xc4, 0xc4));
                                let a = (135.0 + fracs[ki] * 270.0).to_radians();
                                p.circle_filled(c + Vec2::angled(a) * (kr * 0.68), 4.5 * k, Color32::from_rgb(0x22, 0x22, 0x22));
                                let ty = c.y + kr * 0.95;
                                p.text(Pos2::new(c.x - kr * 0.95, ty), Align2::CENTER_CENTER, labels[ki].0, FontId::proportional(13.0 * k), dark);
                                p.text(Pos2::new(c.x + kr * 0.95, ty), Align2::CENTER_CENTER, labels[ki].1, FontId::proportional(13.0 * k), dark);
                            }
                            // nút chọn dạng sóng
                            for wi in 0..3usize {
                                let r = Rect::from_min_size(sp(484.0 + 106.0 * wi as f32, 41.0), Vec2::splat(84.0 * k));
                                let selected = *wave as usize == wi;
                                p.rect_filled(r, 6.0 * k, if selected { Color32::from_rgb(0xe8, 0xf3, 0xfb) } else { Color32::from_rgb(0xc4, 0xc4, 0xc4) });
                                p.rect_stroke(r, 6.0 * k, Stroke::new(2.0_f32 * k.max(0.7), if selected { Color32::from_rgb(0x5a, 0xb4, 0xea) } else { Color32::from_rgb(0x77, 0x77, 0x77) }), StrokeKind::Inside);
                                let c = r.center();
                                let s = 27.0 * k;
                                let col = if selected { Color32::from_rgb(0x3b, 0x9b, 0xe0) } else { Color32::from_rgb(0x44, 0x44, 0x44) };
                                let pts: Vec<Pos2> = match wi {
                                    0 => vec![(-0.8, -0.9), (0.0, -0.9), (0.0, 0.9), (0.8, 0.9)].into_iter().map(|(x, y): (f32, f32)| c + Vec2::new(x, y) * s).collect(),
                                    1 => (0..=24).map(|t| { let x = -1.0 + t as f32 / 12.0; c + Vec2::new(x * 0.9, -(x * std::f32::consts::PI).sin() * 0.9) * s }).collect(),
                                    _ => vec![(-1.0, 0.8), (-0.5, -0.9), (0.5, 0.9), (1.0, -0.8)].into_iter().map(|(x, y): (f32, f32)| c + Vec2::new(x, y) * s).collect(),
                                };
                                p.add(egui::Shape::line(pts, Stroke::new(3.0_f32 * k.max(0.7), col)));
                            }
                            // biểu tượng biên độ / offset
                            let sine = |cx: f32, cy: f32, amp: f32| -> Vec<Pos2> { (0..=30).map(|t| { let x = t as f32 / 30.0; sp(cx + x * 110.0, cy - (x * std::f32::consts::TAU).sin() * amp) }).collect() };
                            let st = Stroke::new(3.5_f32 * k.max(0.6), grey);
                            let thin = Stroke::new(2.0_f32 * k.max(0.6), grey);
                            p.line_segment([sp(547.0, 185.0), sp(718.0, 185.0)], thin);
                            p.line_segment([sp(547.0, 270.0), sp(718.0, 270.0)], thin);
                            p.add(egui::Shape::line(sine(560.0, 228.0, 38.0), st));
                            p.line_segment([sp(705.0, 192.0), sp(705.0, 263.0)], thin);
                            p.line_segment([sp(705.0, 192.0), sp(699.0, 204.0)], thin);
                            p.line_segment([sp(705.0, 192.0), sp(711.0, 204.0)], thin);
                            p.line_segment([sp(705.0, 263.0), sp(699.0, 251.0)], thin);
                            p.line_segment([sp(705.0, 263.0), sp(711.0, 251.0)], thin);
                            p.line_segment([sp(547.0, 372.0), sp(718.0, 372.0)], thin);
                            p.add(egui::Shape::line(sine(560.0, 372.0, 38.0), st));
                            for (y0, dy) in [(335.0f32, 1.0f32), (410.0, -1.0)] {
                                let tip = sp(705.0, y0);
                                let base = sp(705.0, y0 + dy * 20.0);
                                p.line_segment([tip, base], thin);
                                let _ = base;
                            }
                            p.add(egui::Shape::convex_polygon(vec![sp(705.0, 340.0), sp(698.0, 355.0), sp(712.0, 355.0)], grey, Stroke::NONE));
                            p.add(egui::Shape::convex_polygon(vec![sp(705.0, 405.0), sp(698.0, 390.0), sp(712.0, 390.0)], grey, Stroke::NONE));
                            // công tắc ON/OFF
                            p.rect_filled(sw_rect, 22.0 * k, Color32::from_rgb(0xc4, 0xc4, 0xc4));
                            let knob_w = 58.0 * k;
                            let kx = if *on { sw_rect.right() - knob_w } else { sw_rect.left() };
                            p.rect_filled(Rect::from_min_size(Pos2::new(kx, sw_rect.top()), Vec2::new(knob_w, sw_rect.height())), 22.0 * k, Color32::from_rgb(0x4a, 0x4a, 0x4a));
                            let tx = if *on { sw_rect.left() + 26.0 * k } else { sw_rect.right() - 26.0 * k };
                            p.text(Pos2::new(tx, sw_rect.center().y), Align2::CENTER_CENTER, if *on { "ON" } else { "OFF" }, FontId::proportional(16.0 * k), dark);
                            for (c, col) in [(sp(381.0, 482.0), Color32::from_rgb(0xb0, 0x28, 0x24)), (sp(424.0, 482.0), Color32::from_rgb(0x4a, 0x4a, 0x4a))] {
                                p.circle_filled(c, 19.0 * k, col);
                                p.circle_stroke(c, 19.0 * k, Stroke::new(2.5_f32 * k, Color32::from_rgb(0x30, 0x30, 0x30)));
                                p.circle_filled(c, 7.0 * k, Color32::from_rgb(0x20, 0x20, 0x20));
                            }
                            p.text(sp(683.0, 473.0), Align2::CENTER_CENTER, "FUNCTION", FontId::proportional(13.0 * k), Color32::from_rgb(0xb0, 0xb0, 0xb0));
                            p.text(sp(683.0, 491.0), Align2::CENTER_CENTER, "GENERATOR", FontId::proportional(13.0 * k), Color32::from_rgb(0xb0, 0xb0, 0xb0));
                            let ic: Vec<Pos2> = (0..=24).map(|t| { let x = t as f32 / 24.0; sp(734.0 + x * 60.0, 482.0 - (x * std::f32::consts::TAU).sin() * 14.0) }).collect();
                            p.add(egui::Shape::line(ic, Stroke::new(2.0_f32 * k.max(0.6), Color32::from_rgb(0xb0, 0xb0, 0xb0))));
                            part_rects.push((bi, panel));
                        }
                    }
                    Placed::Probe { hole, ch } => {
                        let pp = at(*hole);
                        let c = if *ch == 1 { Color32::from_rgb(245, 200, 45) } else { Color32::from_rgb(75, 165, 245) };
                        part_rects.push((bi, Rect::from_center_size(pp + Vec2::new(u, -1.8 * u), Vec2::splat((1.5 * u).max(4.0)))));
                        p.line_segment([pp, pp + Vec2::new(1.0 * u, -1.8 * u)], Stroke::new((u * 0.25).max(1.0), c));
                        p.circle_filled(pp + Vec2::new(1.0 * u, -1.8 * u), (u * 0.75).max(2.0), c);
                        if u >= 4.0 {
                            p.text(pp + Vec2::new(1.0 * u, -1.8 * u), Align2::CENTER_CENTER, format!("{ch}"), FontId::proportional((u * 0.8).max(6.0)), Color32::BLACK);
                        }
                    }
                }
            }
        }

        let mut free_rects: Vec<(u16, Rect)> = Vec::new();
        part_rects.retain(|(bi, rect)| {
            if *bi >= FREE_BASE {
                free_rects.push(((*bi - FREE_BASE) as u16, *rect));
                false
            } else {
                true
            }
        });
        for (id, r) in free_rects.iter_mut() {
            for pi in 0..64u8 {
                match free_pin_screen.get(&(*id, pi)) {
                    Some(pt) => *r = r.union(Rect::from_center_size(*pt, Vec2::splat(0.9 * u))),
                    None => break,
                }
            }
        }

        if let Some(bi) = gen_select {
            self.selected = Some(bi);
            self.sel_board = None;
        }
        if let Some((bi, delta)) = gen_drag {
            if scale > 0.0 {
                let idx = self.board.parts[..bi].iter().filter(|p| matches!(p, Placed::Generator { .. })).count();
                let entry = self.gen_offs.entry(bi).or_insert_with(|| Vec2::new(idx as f32 * 300.0, 0.0));
                *entry += delta / scale;
            }
        }
        if let Some((bi, wv)) = gen_wave_set {
            self.gen_wave = wv;
            if let Some(Placed::Generator { wave, .. }) = self.board.parts.get_mut(bi) {
                *wave = wv;
            }
            self.touch();
        }
        if let Some((bi, f, v, off)) = gen_edit {
            if let Some(Placed::Generator { freq, vpp, offset, .. }) = self.board.parts.get_mut(bi) {
                *freq = f;
                *vpp = v;
                *offset = off;
            }
            self.touch();
        }
        if let Some(bi) = gen_toggle {
            if let Some(Placed::Generator { on, .. }) = self.board.parts.get_mut(bi) {
                *on = !*on;
            }
            if self.sim_running {
                self.run = self.board.parts.iter().any(|p| matches!(p, Placed::Generator { on: true, .. }));
            }
            self.touch();
        }
        if let Some(bi) = sup_select {
            self.selected = Some(bi);
            self.sel_board = None;
        }
        if let Some((bi, delta)) = sup_drag {
            if scale > 0.0 {
                let idx = self.board.parts[..bi].iter().filter(|p| matches!(p, Placed::Supply { .. })).count();
                let entry = self.supply_offs.entry(bi).or_insert_with(|| Vec2::new(idx as f32 * 220.0, 0.0));
                *entry += delta / scale;
            }
        }
        if let Some((bi, v)) = sup_volts {
            if let Some(Placed::Supply { volts, .. }) = self.board.parts.get_mut(bi) {
                *volts = v;
            }
            self.touch();
        }
        if let Some(bi) = sup_toggle {
            if let Some(Placed::Supply { on, .. }) = self.board.parts.get_mut(bi) {
                *on = !*on;
            }
            self.touch();
        }

        let mut over_button = false;
        if self.tool == Tool::Select {
            let down_pos = if resp.is_pointer_button_down_on() {
                resp.interact_pointer_pos()
            } else if self.sandbox && bench_resp.is_pointer_button_down_on() {
                bench_resp.interact_pointer_pos()
            } else {
                None
            };
            for (bi, rect) in &button_rects {
                let want = down_pos.map(|pp| rect.expand(0.4 * u).contains(pp)).unwrap_or(false);
                if want {
                    over_button = true;
                }
                if *bi >= FREE_BASE {
                    let fid = (*bi - FREE_BASE) as u16;
                    if let Some(orion_core::breadboard::FreePart { kind: orion_core::breadboard::FreePartKind::Button { pressed }, .. }) =
                        self.board.free_parts.iter_mut().find(|f| f.id == fid)
                    {
                        if *pressed != want {
                            *pressed = want;
                            self.dirty_sol = true;
                        }
                    }
                } else if let Some(Placed::Button { pressed, .. }) = self.board.parts.get_mut(*bi) {
                    if *pressed != want {
                        *pressed = want;
                        self.dirty_sol = true;
                    }
                }
            }
        }

        if let Some(h) = self.pending {
            p.circle_stroke(at(h), (u * 0.7).max(2.0), Stroke::new(2.0_f32, Color32::from_rgb(255, 140, 0)));
        }

        let n_boards = if self.sandbox { 1 + self.extra_boards.len() as u8 } else { 1 };
        let nearest_hole = |pp: Pos2| {
            let mut best: Option<(f32, Hole)> = None;
            let mut consider = |h: Hole| {
                let mut delta = at(h) - pp;
                if !matches!(h, Hole::De2 { .. }) {
                    delta.y *= scale / scale_y;
                }
                let d = delta.length();
                if d < (u * 0.55).max(3.5) && best.is_none_or(|(bd, _)| d < bd) {
                    best = Some((d, h));
                }
            };
            for &h in &self.holes {
                match h {
                    Hole::De2 { .. } if !self.sandbox && !self.board.de2 => {}
                    Hole::De2 { .. } if self.sandbox => {}
                    Hole::De2 { bank: 1, .. } if de10 => {}
                    Hole::De2 { bank: 0, pin } if de10 => consider(header_hole(pin)),
                    Hole::De2 { .. } => consider(h),
                    Hole::Main { col, row } => {
                        for b in 0..n_boards {
                            if !self.is_board_hidden(b as usize) {
                                consider(Hole::main_at(b, col, row));
                            }
                        }
                    }
                    Hole::Rail { rail, idx } => {
                        for b in 0..n_boards {
                            if !self.is_board_hidden(b as usize) {
                                consider(Hole::rail_at(b, rail, idx));
                            }
                        }
                    }
                    _ => consider(h),
                }
            }
            if self.sandbox {
                for &(ki, kkind, _) in &fpga_rects {
                    let banks_k = if kkind == BoardKind::De10 { 1 } else { 2u8 };
                    for lb in 0..banks_k {
                        for pin in 1..=40u8 {
                            consider(Hole::De2 { bank: (ki as u8) * 2 + lb, pin });
                        }
                    }
                }
                for &(ui_idx, ukind, _) in &uno_rects {
                    for &pin in crate::uno_view::all_pins(ukind) {
                        consider(Hole::Arduino { board: ui_idx as u8, pin });
                    }
                }
                for &(li, _) in &l298n_rects {
                    for pin in 0..=12u8 {
                        consider(Hole::L298n { board: li as u8, pin });
                    }
                }
                for &(mi, _, _) in &motor_rects {
                    for pin in 0..=1u8 {
                        consider(Hole::Motor { board: mi as u8, pin });
                    }
                }
                for &(si, _, _) in &servo_rects {
                    for pin in 0..3u8 {
                        consider(Hole::Servo { board: si as u8, pin });
                    }
                }
                for &(hi, _, _) in &hcsr04_rects {
                    for pin in 0..4u8 {
                        consider(Hole::Hcsr04 { board: hi as u8, pin });
                    }
                }
                for &(vi, _, _, _) in &vom_rects {
                    for pin in 0..3u8 {
                        consider(Hole::Vom { board: vi as u8, pin });
                    }
                }
                for &(si, _) in &scope_rects {
                    for pin in 0..4u8 {
                        consider(Hole::Scope { board: si as u8, pin });
                    }
                }
                for &(si, _) in &supply_bench_rects {
                    for pin in 0..2u8 {
                        consider(Hole::Supply { board: si as u8, pin });
                    }
                }
                for &(gi, _) in &gen_bench_rects {
                    for pin in 0..2u8 {
                        consider(Hole::Gen { board: gi as u8, pin });
                    }
                }
            }
            for &(id, pin) in &free_pin_list {
                consider(Hole::Free { id, pin });
            }
            best.map(|x| x.1)
        };
        let nearest_main_hole = |pp: Pos2| -> Option<Hole> {
            let mut best: Option<(f32, Hole)> = None;
            for b in 0..n_boards {
                if is_hidden(b as usize) {
                    continue;
                }
                for col in 0..COLS {
                    for row in 0..ROWS {
                        let h = Hole::main_at(b, col, row);
                        let mut delta = at(h) - pp;
                        delta.y *= scale / scale_y;
                        let d = delta.length();
                        if d < (u * 3.0).max(16.0) && best.is_none_or(|(bd, _)| d < bd) {
                            best = Some((d, h));
                        }
                    }
                }
            }
            best.map(|x| x.1)
        };

        let drag_ptr = if self.palette_drag.is_some() || self.palette_drag_fpga.is_some() || self.palette_drag_bb || self.palette_drag_uno.is_some() || self.palette_drag_l298n || self.palette_drag_motor || self.palette_drag_servo || self.palette_drag_hcsr04 || self.palette_drag_vom || self.palette_drag_scope || self.palette_drag_supply || self.palette_drag_gen {
            ui.input(|i| i.pointer.latest_pos())
        } else {
            None
        };
        let canvas_hover_pos = if self.sandbox { ptr_in_bench } else { resp.hover_pos() };
        let active_ptr = if self.palette_drag.is_some() {
            drag_ptr.filter(|pt| if self.sandbox { bench_rect.contains(*pt) } else { board_rect.contains(*pt) })
        } else {
            canvas_hover_pos
        };
        let wire_hit_at = |pos: Pos2| {
            wire_paths
                .iter()
                .rev()
                .find(|(_, path)| dist_to_polyline(path, pos) <= (0.35 * u).max(3.0))
                .map(|(i, _)| *i)
        };
        let part_body_hit = canvas_hover_pos.and_then(|pos| {
            part_rects
                .iter()
                .rev()
                .find(|(_, rect)| rect.contains(pos))
                .map(|(i, _)| *i)
                .or_else(|| wire_hit_at(pos))
        });
        let suppress_hole_hover = self.tool == Tool::Select
            && self.drag.is_none()
            && self.drag_part.is_none()
            && self.pending.is_none()
            && self.palette_drag.is_none()
            && (part_body_hit.is_some() || over_button);
        let hover = canvas_hover_pos.and_then(&nearest_hole);
        let ghost_hole = active_ptr.and_then(|pt| {
            nearest_hole(pt).or_else(|| if self.palette_drag.is_some() { nearest_main_hole(pt) } else { None })
        });
        let press_pos = ui.input(|i| i.pointer.press_origin()).or(canvas_hover_pos);
        let press_body_hit = press_pos.and_then(|pos| {
            part_rects
                .iter()
                .rev()
                .find(|(_, rect)| rect.contains(pos))
                .map(|(i, _)| *i)
                .or_else(|| wire_hit_at(pos))
        });
        let press_hole = press_pos.and_then(&nearest_hole);
        let ghost_tool = self.palette_drag.or_else(|| if self.drag.is_none() && self.drag_part.is_none() && Self::is_draggable_tool(self.tool) { Some(self.tool) } else { None });
        if let (Some(gt), Some(gh)) = (ghost_tool, ghost_hole) {
            self.paint_ghost_preview(&p, &geo, &at, u, gt, gh);
        }

        if suppress_hole_hover {
            if let Some(bi) = part_body_hit {
                let icon = if self.selected == Some(bi) {
                    egui::CursorIcon::Grab
                } else {
                    egui::CursorIcon::PointingHand
                };
                ui.ctx().set_cursor_icon(icon);
                let hstroke = Stroke::new(1.6_f32, Color32::from_rgb(45, 183, 163));
                for (_, rect) in part_rects.iter().filter(|(part, _)| *part == bi) {
                    p.rect_stroke(rect.expand(1.5), 3.0, hstroke, StrokeKind::Outside);
                }
                if let Some(part) = self.board.parts.get(bi) {
                    let txt = match part {
                        Placed::Resistor { ohms, .. } => Some(if *ohms >= 1_000_000.0 {
                            format!("Điện trở {:.2} MΩ · Bấm để chỉnh", ohms / 1_000_000.0)
                        } else if *ohms >= 1000.0 {
                            format!("Điện trở {} kΩ · Bấm để chỉnh", ohms / 1000.0)
                        } else {
                            format!("Điện trở {ohms:.0} Ω · Bấm để chỉnh")
                        }),
                        Placed::Capacitor { farads, polarized, .. } => {
                            let kind = if *polarized { "Tụ phân cực" } else { "Tụ không phân cực" };
                            let v_txt = self.built.as_ref().and_then(|b| b.part_map.get(bi)).and_then(|idxs| idxs.first()).and_then(|&ci| self.sol.cap.get(&ci)).map(|c| format!(" · {:.2} V", c.voltage)).unwrap_or_default();
                            Some(format!("{kind} {}{v_txt} · Bấm để chỉnh", Self::fmt_farad(*farads)))
                        }
                        Placed::Diode { vf, vz, .. } => {
                            let name = match vz {
                                Some(v) => format!("Diode Zener ({v:.1} V)"),
                                None => format!("Diode thường (Vf = {vf:.2} V)"),
                            };
                            let st_txt = self.built.as_ref().and_then(|b| b.part_map.get(bi)).and_then(|idxs| idxs.first()).and_then(|&ci| self.sol.diode.get(&ci)).map(|d| match d.mode {
                                orion_core::circuit::DiodeMode::Forward => format!(" · Dẫn thuận {:.1} mA", d.current * 1e3),
                                orion_core::circuit::DiodeMode::Reverse => format!(" · Ổn áp {:.1} mA", (-d.current) * 1e3),
                                orion_core::circuit::DiodeMode::Off => " · Ngắt".into(),
                            }).unwrap_or_default();
                            Some(format!("{name}{st_txt} · Bấm để chỉnh"))
                        }
                        _ => None,
                    };
                    if let Some(txt) = txt {
                        if self.sandbox && !resp.hovered() {
                            bench_resp.clone().on_hover_text(txt);
                        } else {
                            resp.clone().on_hover_text(txt);
                        }
                    }
                }
            }
        } else if let Some(h) = hover {
            p.circle_stroke(at(h), (u * 0.55).max(2.0), Stroke::new(1.5_f32, Color32::from_rgb(255, 140, 0)));
            let pin_tag = self.pin_label_at(single_header(h), de10);
            if let Some(tag) = &pin_tag {
                let hp = at(h);
                let tp = ui.ctx().layer_painter(egui::LayerId::new(egui::Order::Tooltip, egui::Id::new("bb_pin_badge")));
                let galley = tp.layout_no_wrap(tag.clone(), FontId::proportional(12.0), Color32::WHITE);
                let pad = Vec2::new(8.0, 4.0);
                let sz = galley.size() + pad * 2.0;
                let badge = Rect::from_center_size(Pos2::new(hp.x, hp.y - sz.y * 0.5 - (0.65 * u).max(8.0)), sz);
                tp.rect_filled(badge, 4.0, Color32::from_rgb(56, 69, 86));
                tp.galley(badge.min + pad, galley, Color32::WHITE);
            }
            let mut tip = match single_header(h) {
                Hole::De2 { pin, .. } if de10 => gpio_index(pin).map_or_else(
                    || format!("Nguồn mô phỏng · {}", de2_pin_label(0, pin)),
                    |bit| format!("GPIO[{bit}]"),
                ),
                _ => h.name(),
            };
            if let Some(tag) = pin_tag {
                tip = format!("{tag} ({tip})");
            }
            if let (Some(b), true) = (self.built.as_ref(), !self.sol.v.is_empty()) {
                if let Some(n) = b.net_at(h) {
                    if let (Some(&v), Some(&lv), Some(&fl)) = (
                        self.sol.v.get(n),
                        self.sol.level.get(n),
                        self.sol.floating.get(n),
                    ) {
                        tip += &format!(
                            "\n{:.2} V — mức {}{}",
                            v,
                            match lv {
                                Logic::L0 => "0",
                                Logic::L1 => "1",
                                _ => "không xác định (x)",
                            },
                            if fl { " (thả nổi)" } else { "" }
                        );
                    }
                }
            }
            if self.sandbox && !resp.hovered() {
                bench_resp.clone().on_hover_text(tip);
            } else {
                resp.clone().on_hover_text(tip);
            }
        }

        let mut palette_dropped = false;
        if self.palette_drag_bb {
            ui.ctx().set_cursor_icon(egui::CursorIcon::Grabbing);
            if ui.input(|i| i.pointer.secondary_clicked() || i.key_pressed(egui::Key::Escape)) {
                self.palette_drag_bb = false;
                palette_dropped = true;
                ui.ctx().request_repaint();
            } else if !ui.input(|i| i.pointer.primary_down()) {
                self.palette_drag_bb = false;
                palette_dropped = true;
                if let Some(pos) = drag_ptr.filter(|pt| bench_rect.contains(*pt)) {
                    let bb_size = Vec2::new(size.x, board_height);
                    let rel = (pos - bb_size * 0.5 - Pos2::new(o.x, board_top)) / scale;
                    if self.is_board_hidden(0) {
                        self.set_board_hidden(0, false);
                        self.main_board_offset = rel;
                        self.status = "Đã đặt lại Breadboard #1.".into();
                    } else if let Some(bi) = (1..=self.extra_boards.len()).find(|b| self.is_board_hidden(*b)) {
                        self.set_board_hidden(bi, false);
                        self.extra_boards[bi - 1] = rel;
                        self.status = format!("Đã thêm Breadboard #{} lên bàn.", bi + 1);
                    } else if self.extra_boards.len() < 254 {
                        self.extra_boards.push(rel);
                        let bi = self.extra_boards.len();
                        self.set_board_hidden(bi, false);
                        self.status = format!("Đã thêm Breadboard #{} lên bàn.", bi + 1);
                    } else {
                        self.status = "Đã đạt giới hạn số lượng breadboard trên bàn.".into();
                    }
                }
                ui.ctx().request_repaint();
            } else if let Some(pos) = drag_ptr {
                if bench_rect.contains(pos) {
                    let preview = Rect::from_center_size(pos, Vec2::new(size.x, board_height));
                    p.rect_filled(preview, 6.0, Color32::from_rgba_unmultiplied(240, 240, 236, 130));
                    p.rect_stroke(preview, 6.0, Stroke::new(2.0_f32, crate::ui_kit::ACCENT), StrokeKind::Inside);
                } else {
                    let tp = ui.ctx().layer_painter(egui::LayerId::new(egui::Order::Tooltip, egui::Id::new("bb_drag_ghost")));
                    let galley = tp.layout_no_wrap("Breadboard 830".into(), FontId::proportional(13.0), Color32::WHITE);
                    let chip_rect = Rect::from_min_size(pos + Vec2::new(14.0, 14.0), Vec2::new(galley.size().x + 20.0, 28.0));
                    tp.rect_filled(chip_rect, 7.0, Color32::from_rgba_unmultiplied(15, 22, 34, 225));
                    crate::ui_kit::paint_gradient_border(&tp, chip_rect.shrink(0.5), 7.0, 1.3_f32, 0.95);
                    tp.galley(Pos2::new(chip_rect.left() + 10.0, chip_rect.center().y - galley.size().y * 0.5), galley, Color32::WHITE);
                }
            }
        }
        if self.palette_drag_l298n {
            ui.ctx().set_cursor_icon(egui::CursorIcon::Grabbing);
            if ui.input(|i| i.pointer.secondary_clicked() || i.key_pressed(egui::Key::Escape)) {
                self.palette_drag_l298n = false;
                palette_dropped = true;
            } else if !ui.input(|i| i.pointer.primary_down()) {
                self.palette_drag_l298n = false;
                palette_dropped = true;
                if let Some(pos) = drag_ptr.filter(|pt| bench_rect.contains(*pt)) {
                    if self.l298n_boards.len() < 8 {
                        let off = (pos - l298n_size * 0.5 - Pos2::new(o.x, board_top)) / scale;
                        self.l298n_boards.push(off);
                        self.status = format!("Đã đặt Module L298N #{}.", self.l298n_boards.len());
                    }
                }
            } else if let Some(pos) = drag_ptr.filter(|pt| bench_rect.contains(*pt)) {
                let preview = Rect::from_center_size(pos, l298n_size);
                p.rect_filled(preview, 4.0, Color32::from_rgba_unmultiplied(168, 32, 26, 110));
                p.rect_stroke(preview, 4.0, Stroke::new(2.0_f32, crate::ui_kit::ACCENT), StrokeKind::Inside);
            }
        }
        if self.palette_drag_motor {
            ui.ctx().set_cursor_icon(egui::CursorIcon::Grabbing);
            if ui.input(|i| i.pointer.secondary_clicked() || i.key_pressed(egui::Key::Escape)) {
                self.palette_drag_motor = false;
                palette_dropped = true;
            } else if !ui.input(|i| i.pointer.primary_down()) {
                self.palette_drag_motor = false;
                palette_dropped = true;
                if let Some(pos) = drag_ptr.filter(|pt| bench_rect.contains(*pt)) {
                    if self.motors.len() < 8 {
                        let off = (pos - motor_size * 0.5 - Pos2::new(o.x, board_top)) / scale;
                        self.motors.push((off, 0.0));
                        self.status = format!("Đã đặt Động cơ DC #{}.", self.motors.len());
                    }
                }
            } else if let Some(pos) = drag_ptr.filter(|pt| bench_rect.contains(*pt)) {
                let preview = Rect::from_center_size(pos, motor_size);
                p.rect_filled(preview, 4.0, Color32::from_rgba_unmultiplied(230, 214, 60, 110));
                p.rect_stroke(preview, 4.0, Stroke::new(2.0_f32, crate::ui_kit::ACCENT), StrokeKind::Inside);
            }
        }
        if self.palette_drag_servo {
            ui.ctx().set_cursor_icon(egui::CursorIcon::Grabbing);
            if ui.input(|i| i.pointer.secondary_clicked() || i.key_pressed(egui::Key::Escape)) {
                self.palette_drag_servo = false;
                palette_dropped = true;
            } else if !ui.input(|i| i.pointer.primary_down()) {
                self.palette_drag_servo = false;
                palette_dropped = true;
                if let Some(pos) = drag_ptr.filter(|pt| bench_rect.contains(*pt)) {
                    if self.servos.len() < 8 {
                        let off = (pos - servo_size * 0.5 - Pos2::new(o.x, board_top)) / scale;
                        self.servos.push((off, 90.0));
                        self.status = format!("Đã đặt Servo SG90 #{}.", self.servos.len());
                    }
                }
            } else if let Some(pos) = drag_ptr.filter(|pt| bench_rect.contains(*pt)) {
                let preview = Rect::from_center_size(pos, servo_size);
                p.rect_filled(preview, 4.0, Color32::from_rgba_unmultiplied(70, 120, 176, 110));
                p.rect_stroke(preview, 4.0, Stroke::new(2.0_f32, crate::ui_kit::ACCENT), StrokeKind::Inside);
            }
        }
        if self.palette_drag_hcsr04 {
            ui.ctx().set_cursor_icon(egui::CursorIcon::Grabbing);
            if ui.input(|i| i.pointer.secondary_clicked() || i.key_pressed(egui::Key::Escape)) {
                self.palette_drag_hcsr04 = false;
                palette_dropped = true;
            } else if !ui.input(|i| i.pointer.primary_down()) {
                self.palette_drag_hcsr04 = false;
                palette_dropped = true;
                if let Some(pos) = drag_ptr.filter(|pt| bench_rect.contains(*pt)) {
                    if self.hcsr04s.len() < 8 {
                        let off = (pos - hcsr04_size * 0.5 - Pos2::new(o.x, board_top)) / scale;
                        self.hcsr04s.push((off, 25.0));
                        self.status = format!("Đã đặt Cảm biến HC-SR04 #{}.", self.hcsr04s.len());
                    }
                }
            } else if let Some(pos) = drag_ptr.filter(|pt| bench_rect.contains(*pt)) {
                let preview = Rect::from_center_size(pos, hcsr04_size);
                p.rect_filled(preview, 4.0, Color32::from_rgba_unmultiplied(24, 53, 99, 110));
                p.rect_stroke(preview, 4.0, Stroke::new(2.0_f32, crate::ui_kit::ACCENT), StrokeKind::Inside);
            }
        }
        if self.palette_drag_vom {
            ui.ctx().set_cursor_icon(egui::CursorIcon::Grabbing);
            if ui.input(|i| i.pointer.secondary_clicked() || i.key_pressed(egui::Key::Escape)) {
                self.palette_drag_vom = false;
                palette_dropped = true;
            } else if !ui.input(|i| i.pointer.primary_down()) {
                self.palette_drag_vom = false;
                palette_dropped = true;
                if let Some(pos) = drag_ptr.filter(|pt| bench_rect.contains(*pt)) {
                    if self.voms.len() < 8 {
                        let off = (pos - vom_size * 0.5 - Pos2::new(o.x, board_top)) / scale;
                        self.voms.push((off, true, 0));
                        self.status = format!("Đã đặt VOM #{}.", self.voms.len());
                    }
                }
            } else if let Some(pos) = drag_ptr.filter(|pt| bench_rect.contains(*pt)) {
                let preview = Rect::from_center_size(pos, vom_size);
                p.rect_filled(preview, 4.0, Color32::from_rgba_unmultiplied(34, 37, 43, 120));
                p.rect_stroke(preview, 4.0, Stroke::new(2.0_f32, crate::ui_kit::ACCENT), StrokeKind::Inside);
            }
        }
        if self.palette_drag_scope {
            ui.ctx().set_cursor_icon(egui::CursorIcon::Grabbing);
            if ui.input(|i| i.pointer.secondary_clicked() || i.key_pressed(egui::Key::Escape)) {
                self.palette_drag_scope = false;
                palette_dropped = true;
            } else if !ui.input(|i| i.pointer.primary_down()) {
                self.palette_drag_scope = false;
                palette_dropped = true;
                if let Some(pos) = drag_ptr.filter(|pt| bench_rect.contains(*pt)) {
                    if self.scopes.len() < 8 {
                        let off = (pos - scope_size * 0.5 - Pos2::new(o.x, board_top)) / scale;
                        self.scopes.push(ScopeBench::new(off));
                        self.dirty_sol = true;
                        self.status = format!("Đã đặt Máy hiện sóng #{}.", self.scopes.len());
                    }
                }
            } else if let Some(pos) = drag_ptr.filter(|pt| bench_rect.contains(*pt)) {
                let preview = Rect::from_center_size(pos, scope_size);
                p.rect_filled(preview, 6.0, Color32::from_rgba_unmultiplied(220, 224, 232, 130));
                p.rect_stroke(preview, 6.0, Stroke::new(2.0_f32, crate::ui_kit::ACCENT), StrokeKind::Inside);
            }
        }
        if self.palette_drag_supply {
            ui.ctx().set_cursor_icon(egui::CursorIcon::Grabbing);
            if ui.input(|i| i.pointer.secondary_clicked() || i.key_pressed(egui::Key::Escape)) {
                self.palette_drag_supply = false;
                palette_dropped = true;
            } else if !ui.input(|i| i.pointer.primary_down()) {
                self.palette_drag_supply = false;
                palette_dropped = true;
                if let Some(pos) = drag_ptr.filter(|pt| bench_rect.contains(*pt)) {
                    if self.supplies_bench.len() < 8 {
                        let off = (pos - supply_bench_size * 0.5 - Pos2::new(o.x, board_top)) / scale;
                        self.supplies_bench.push(SupplyBench::new(off));
                        self.dirty_sol = true;
                        self.status = format!("Đã đặt Nguồn DC #{}.", self.supplies_bench.len());
                    }
                }
            } else if let Some(pos) = drag_ptr.filter(|pt| bench_rect.contains(*pt)) {
                let preview = Rect::from_center_size(pos, supply_bench_size);
                p.rect_filled(preview, 6.0, Color32::from_rgba_unmultiplied(220, 224, 232, 130));
                p.rect_stroke(preview, 6.0, Stroke::new(2.0_f32, crate::ui_kit::ACCENT), StrokeKind::Inside);
            }
        }
        if self.palette_drag_gen {
            ui.ctx().set_cursor_icon(egui::CursorIcon::Grabbing);
            if ui.input(|i| i.pointer.secondary_clicked() || i.key_pressed(egui::Key::Escape)) {
                self.palette_drag_gen = false;
                palette_dropped = true;
            } else if !ui.input(|i| i.pointer.primary_down()) {
                self.palette_drag_gen = false;
                palette_dropped = true;
                if let Some(pos) = drag_ptr.filter(|pt| bench_rect.contains(*pt)) {
                    if self.gens_bench.len() < 8 {
                        let off = (pos - gen_bench_size * 0.5 - Pos2::new(o.x, board_top)) / scale;
                        self.gens_bench.push(GenBench::new(off));
                        self.dirty_sol = true;
                        self.status = format!("Đã đặt Máy phát xung #{}.", self.gens_bench.len());
                    }
                }
            } else if let Some(pos) = drag_ptr.filter(|pt| bench_rect.contains(*pt)) {
                let preview = Rect::from_center_size(pos, gen_bench_size);
                p.rect_filled(preview, 6.0, Color32::from_rgba_unmultiplied(220, 224, 232, 130));
                p.rect_stroke(preview, 6.0, Stroke::new(2.0_f32, crate::ui_kit::ACCENT), StrokeKind::Inside);
            }
        }
        if let Some(ukind) = self.palette_drag_uno {
            ui.ctx().set_cursor_icon(egui::CursorIcon::Grabbing);
            if ui.input(|i| i.pointer.secondary_clicked() || i.key_pressed(egui::Key::Escape)) {
                self.palette_drag_uno = None;
                palette_dropped = true;
                ui.ctx().request_repaint();
            } else if !ui.input(|i| i.pointer.primary_down()) {
                self.palette_drag_uno = None;
                palette_dropped = true;
                if let Some(pos) = drag_ptr.filter(|pt| bench_rect.contains(*pt)) {
                    let usz = crate::uno_view::board_size(ukind) * kit_scale;
                    let off = (pos - usz * 0.5 - Pos2::new(o.x, board_top)) / scale;
                    self.add_uno(ukind, Some(off));
                }
                ui.ctx().request_repaint();
            } else if let Some(pos) = drag_ptr {
                let usz = crate::uno_view::board_size(ukind) * kit_scale;
                if bench_rect.contains(pos) {
                    let preview = Rect::from_center_size(pos, usz);
                    p.rect_filled(preview, 6.0, Color32::from_rgba_unmultiplied(44, 98, 148, 110));
                    p.rect_stroke(preview, 6.0, Stroke::new(2.0_f32, crate::ui_kit::ACCENT), StrokeKind::Inside);
                } else {
                    let tp = ui.ctx().layer_painter(egui::LayerId::new(egui::Order::Tooltip, egui::Id::new("bb_uno_drag_ghost")));
                    let galley = tp.layout_no_wrap(ukind.name().into(), FontId::proportional(13.0), Color32::WHITE);
                    let chip_rect = Rect::from_min_size(pos + Vec2::new(14.0, 14.0), Vec2::new(galley.size().x + 20.0, 28.0));
                    tp.rect_filled(chip_rect, 7.0, Color32::from_rgba_unmultiplied(15, 22, 34, 225));
                    crate::ui_kit::paint_gradient_border(&tp, chip_rect.shrink(0.5), 7.0, 1.3_f32, 0.95);
                    tp.galley(Pos2::new(chip_rect.left() + 10.0, chip_rect.center().y - galley.size().y * 0.5), galley, Color32::WHITE);
                }
            }
        }
        if let Some(kind) = self.palette_drag_fpga {
            ui.ctx().set_cursor_icon(egui::CursorIcon::Grabbing);
            if ui.input(|i| i.pointer.secondary_clicked() || i.key_pressed(egui::Key::Escape)) {
                self.palette_drag_fpga = None;
                palette_dropped = true;
                ui.ctx().request_repaint();
            } else if !ui.input(|i| i.pointer.primary_down()) {
                self.palette_drag_fpga = None;
                palette_dropped = true;
                if let Some(pos) = drag_ptr.filter(|pt| bench_rect.contains(*pt)) {
                    let off = (pos - kit_size * 0.5 - Pos2::new(o.x, board_top)) / scale;
                    self.add_fpga(kind, Some(off));
                }
                ui.ctx().request_repaint();
            } else if let Some(pos) = drag_ptr {
                if bench_rect.contains(pos) {
                    let preview = Rect::from_center_size(pos, kit_size);
                    p.rect_filled(preview, 6.0, Color32::from_rgba_unmultiplied(15, 70, 55, 110));
                    p.rect_stroke(preview, 6.0, Stroke::new(2.0_f32, crate::ui_kit::ACCENT), StrokeKind::Inside);
                } else {
                    let tp = ui.ctx().layer_painter(egui::LayerId::new(egui::Order::Tooltip, egui::Id::new("bb_fpga_drag_ghost")));
                    let label = format!("Kit {}", kind.device());
                    let galley = tp.layout_no_wrap(label, FontId::proportional(13.0), Color32::WHITE);
                    let chip_rect = Rect::from_min_size(pos + Vec2::new(14.0, 14.0), Vec2::new(galley.size().x + 20.0, 28.0));
                    tp.rect_filled(chip_rect, 7.0, Color32::from_rgba_unmultiplied(15, 22, 34, 225));
                    crate::ui_kit::paint_gradient_border(&tp, chip_rect.shrink(0.5), 7.0, 1.3_f32, 0.95);
                    tp.galley(Pos2::new(chip_rect.left() + 10.0, chip_rect.center().y - galley.size().y * 0.5), galley, Color32::WHITE);
                }
            }
        }

        if let Some(dt) = self.palette_drag {
            ui.ctx().set_cursor_icon(egui::CursorIcon::Grabbing);
            if ui.input(|i| i.pointer.secondary_clicked() || i.key_pressed(egui::Key::Escape)) {
                self.palette_drag = None;
                palette_dropped = true;
                ui.ctx().request_repaint();
            } else if !ui.input(|i| i.pointer.primary_down()) {
                self.palette_drag = None;
                palette_dropped = true;
                if let Some(h) = ghost_hole {
                    self.drop_palette(dt, h);
                } else if self.sandbox {
                    if let Some(pos) = drag_ptr.filter(|pt| bench_rect.contains(*pt)) {
                        let world = (pos - Pos2::new(o.x, board_top)) / scale;
                        self.drop_free_part(dt, world);
                    }
                }
                ui.ctx().request_repaint();
            } else if ghost_hole.is_none() {
                if let Some(pos) = drag_ptr {
                    if self.sandbox && bench_rect.contains(pos) {
                        if let Some(kind) = self.tool_to_free_kind(dt) {
                            let fpv = orion_core::breadboard::FreePart { id: u16::MAX, kind, x: 0.0, y: 0.0, rot: self.place_rot & 3 };
                            if let Some((pl, pins)) = fpv.template(&self.lib) {
                                let xf = FreeXf::new(&geo, pos, fpv.rot, &pins, scale, scale_y);
                                self.paint_part_preview(&p, &|h| xf.map(h), u, &pl, true, None);
                            }
                        }
                    } else {
                        let tp = ui.ctx().layer_painter(egui::LayerId::new(egui::Order::Tooltip, egui::Id::new("bb_palette_drag_ghost")));
                        let label = if dt == Tool::Ic { self.ic_kind.as_str() } else { Self::tool_short_name(dt) };
                        let galley = tp.layout_no_wrap(label.to_string(), FontId::proportional(13.0), Color32::WHITE);
                        let chip_rect = Rect::from_min_size(pos + Vec2::new(14.0, 14.0), Vec2::new(28.0 + galley.size().x + 12.0, 28.0));
                        tp.rect_filled(chip_rect, 7.0, Color32::from_rgba_unmultiplied(15, 22, 34, 225));
                        crate::ui_kit::paint_gradient_border(&tp, chip_rect.shrink(0.5), 7.0, 1.3_f32, 0.95);
                        Self::tool_icon(&tp, Pos2::new(chip_rect.left() + 14.0, chip_rect.center().y), dt);
                        tp.galley(Pos2::new(chip_rect.left() + 27.0, chip_rect.center().y - galley.size().y * 0.5), galley, Color32::WHITE);
                    }
                }
            }
        }

        if self.paste_preview {
            if self.clipboard.is_none()
                || ui.input(|i| i.pointer.secondary_clicked() || i.key_pressed(egui::Key::Escape))
            {
                self.paste_preview = false;
                palette_dropped = true;
                self.status = "Đã huỷ dán mạch.".into();
                ui.ctx().request_repaint();
            } else {
                ui.ctx().set_cursor_icon(egui::CursorIcon::Grabbing);
                let cursor_pos = ui.input(|i| i.pointer.latest_pos()).or(canvas_hover_pos);
                let hover_world = cursor_pos.map(|pt| (pt - Pos2::new(o.x, board_top)) / scale);
                let paste_hole = hover.or_else(|| cursor_pos.and_then(|pt| nearest_main_hole(pt)));
                let clicked_place = resp.clicked_by(egui::PointerButton::Primary)
                    || (self.sandbox && bench_resp.clicked_by(egui::PointerButton::Primary))
                    || ui.input(|i| i.pointer.primary_clicked());
                let in_area = cursor_pos.is_some_and(|pt| {
                    if self.sandbox { bench_rect.contains(pt) } else { board_rect.contains(pt) }
                });
                if clicked_place && in_area {
                    self.paste_clipboard(paste_hole, hover_world);
                    self.paste_preview = false;
                    palette_dropped = true;
                    ui.ctx().request_repaint();
                } else if let Some(clip) = self.clipboard.clone() {
                    let preview_fill = Color32::from_rgba_unmultiplied(59, 130, 246, 48);
                    let preview_stroke = Stroke::new(2.0_f32, Color32::from_rgb(59, 130, 246));
                    let draw_box = |off: Vec2, sz: Vec2, label: &str| {
                        let r = Rect::from_min_size(Pos2::new(o.x, board_top) + off * scale, sz);
                        p.rect_filled(r, 6.0, preview_fill);
                        p.rect_stroke(r, 6.0, preview_stroke, StrokeKind::Inside);
                        if !label.is_empty() {
                            p.text(
                                r.center(),
                                Align2::CENTER_CENTER,
                                label,
                                FontId::proportional((13.0 * self.zoom).clamp(10.0, 18.0)),
                                Color32::from_rgb(30, 64, 175),
                            );
                        }
                    };

                    let has_world_items = !clip.boards.is_empty()
                        || !clip.fpgas.is_empty()
                        || !clip.unos.is_empty()
                        || !clip.l298ns.is_empty()
                        || !clip.motors.is_empty()
                        || !clip.servos.is_empty()
                        || !clip.hcsr04s.is_empty()
                        || !clip.scopes.is_empty()
                        || !clip.supplies.is_empty()
                        || !clip.gens.is_empty();

                    if has_world_items && self.sandbox {
                        if let Some(hw) = hover_world {
                            let mut min_x = f32::MAX;
                            let mut max_x = f32::MIN;
                            let mut min_y = f32::MAX;
                            let mut max_y = f32::MIN;
                            let mut expand = |off: Vec2, sz: Vec2| {
                                min_x = min_x.min(off.x);
                                max_x = max_x.max(off.x + sz.x);
                                min_y = min_y.min(off.y);
                                max_y = max_y.max(off.y + sz.y);
                            };
                            let ks = geo.pitch / 13.0;
                            for &(_, off) in &clip.boards { expand(off, clip.board_size); }
                            for &(_, _, off, _, _) in &clip.fpgas { expand(off, clip.kit_size); }
                            for &(_, ukind, off, _) in &clip.unos { expand(off, crate::uno_view::board_size(ukind) * ks); }
                            for &(_, off) in &clip.l298ns { expand(off, crate::mod_view::L298N_SIZE * ks); }
                            for &(_, off, _) in &clip.motors { expand(off, crate::mod_view::MOTOR_SIZE * ks); }
                            for &(_, off, _) in &clip.servos { expand(off, crate::mod_view::SERVO_SIZE * ks); }
                            for &(_, off, _) in &clip.hcsr04s { expand(off, crate::mod_view::HCSR04_SIZE * ks); }
                            for (_, sc) in &clip.scopes { expand(sc.offset, SCOPE_SIZE * ks); }
                            for (_, sb) in &clip.supplies { expand(sb.offset, SUPPLY_BENCH_SIZE * ks); }
                            for (_, gb) in &clip.gens { expand(gb.offset, GEN_BENCH_SIZE * ks); }
                            for fp in &clip.free_parts { expand(Vec2::new(fp.x - 20.0, fp.y - 20.0), Vec2::new(40.0, 40.0)); }
                            let group_center = Vec2::new((min_x + max_x) * 0.5, (min_y + max_y) * 0.5);
                            let dw = hw - group_center;
                            for &(_, off) in &clip.boards {
                                draw_box(off + dw, Vec2::new(clip.board_size.x * scale, clip.board_size.y * scale), "Breadboard");
                            }
                            for &(_, kind, off, _, _) in &clip.fpgas {
                                draw_box(off + dw, clip.kit_size * scale, &format!("Kit {}", kind.device()));
                            }
                            for &(_, ukind, off, _) in &clip.unos {
                                draw_box(off + dw, crate::uno_view::board_size(ukind) * kit_scale, ukind.name());
                            }
                            for &(_, off) in &clip.l298ns { draw_box(off + dw, l298n_size, "L298N"); }
                            for &(_, off, _) in &clip.motors { draw_box(off + dw, motor_size, "Motor"); }
                            for &(_, off, _) in &clip.servos { draw_box(off + dw, servo_size, "Servo"); }
                            for &(_, off, _) in &clip.hcsr04s { draw_box(off + dw, hcsr04_size, "HC-SR04"); }
                            for (_, sc) in &clip.scopes { draw_box(sc.offset + dw, scope_size, "Oscilloscope"); }
                            for (_, sb) in &clip.supplies { draw_box(sb.offset + dw, supply_bench_size, "Nguồn DC"); }
                            for (_, gb) in &clip.gens { draw_box(gb.offset + dw, gen_bench_size, "Máy phát xung"); }
                            let at_shifted = |h: Hole| at(h) + dw * scale;
                            let to_screen_shifted = |w: [f32; 2]| Pos2::new(o.x, board_top) + (Vec2::new(w[0], w[1]) + dw) * scale;
                            for part in &clip.parts {
                                self.paint_part_preview(&p, &at_shifted, u, part, true, Some(&to_screen_shifted));
                            }
                            for fp in &clip.free_parts {
                                if let Some((pl, pins)) = fp.template(&self.lib) {
                                    let center = Pos2::new(o.x, board_top) + (Vec2::new(fp.x, fp.y) + dw) * scale;
                                    let xf = FreeXf::new(&geo, center, fp.rot, &pins, scale, scale_y);
                                    self.paint_part_preview(&p, &|h| xf.map(h), u, &pl, true, None);
                                }
                            }
                        }
                    } else if clip.parts.is_empty() && !clip.free_parts.is_empty() {
                        if let Some(hw) = hover_world {
                            let cx = clip.free_parts.iter().map(|f| f.x).sum::<f32>() / clip.free_parts.len() as f32;
                            let cy = clip.free_parts.iter().map(|f| f.y).sum::<f32>() / clip.free_parts.len() as f32;
                            let dw = hw - Vec2::new(cx, cy);
                            for fp in &clip.free_parts {
                                if let Some((pl, pins)) = fp.template(&self.lib) {
                                    let center = Pos2::new(o.x, board_top) + (Vec2::new(fp.x, fp.y) + dw) * scale;
                                    let xf = FreeXf::new(&geo, center, fp.rot, &pins, scale, scale_y);
                                    self.paint_part_preview(&p, &|h| xf.map(h), u, &pl, true, None);
                                }
                            }
                        }
                    } else if let Some(hh) = paste_hole {
                        let mut min_c = i16::MAX;
                        let mut min_r = i16::MAX;
                        for part in &clip.parts {
                            if let Ok(hs) = self.board.holes_of(part, &self.lib) {
                                for h in hs {
                                    match h {
                                        Hole::Main { col, row } | Hole::ExtMain { col, row, .. } => {
                                            min_c = min_c.min(col as i16);
                                            min_r = min_r.min(row as i16);
                                        }
                                        _ => {}
                                    }
                                }
                            }
                        }
                        if min_r == i16::MAX { min_r = 0; }
                        let target = match hh {
                            Hole::Main { col, row } if min_c < i16::MAX => Some((0u8, col as i16 - min_c, row as i16 - min_r)),
                            Hole::ExtMain { board, col, row } if min_c < i16::MAX => Some((board, col as i16 - min_c, row as i16 - min_r)),
                            _ => None,
                        };
                        if let Some((tb, dc, dr)) = target {
                            let empty_id_map: HashMap<u16, u16> = HashMap::new();
                            let empty_map: HashMap<usize, usize> = HashMap::new();
                            for part in &clip.parts {
                                if let Some(shifted) = self.shift_placed_copy(
                                    part, tb, dc, dr, &empty_id_map, &empty_map, &empty_map, &empty_map,
                                    &empty_map, &empty_map, &empty_map, &empty_map, &empty_map, &empty_map,
                                ) {
                                    let valid = self.board.clone().add(shifted.clone(), &self.lib).is_ok();
                                    let to_screen_cur = |w: [f32; 2]| Pos2::new(o.x, board_top) + Vec2::new(w[0], w[1]) * scale;
                                    self.paint_part_preview(&p, &at, u, &shifted, valid, Some(&to_screen_cur));
                                }
                            }
                        }
                    }
                    ui.ctx().request_repaint();
                }
            }
        }

        if let (Some(h0), Some(pp)) = (self.pending, canvas_hover_pos) {
            let c = if self.tool == Tool::Wire { Self::wire_col(self.wire_color) } else { Color32::from_rgb(255, 170, 60) };
            if self.tool == Tool::Wire {
                let mut pts = Vec::with_capacity(self.pending_bends.len() + 2);
                pts.push(at(h0));
                for &[wx, wy] in &self.pending_bends {
                    let sp = Pos2::new(o.x, board_top) + Vec2::new(wx, wy) * scale;
                    pts.push(sp);
                }
                let prev = *pts.last().unwrap();
                let snap_tol = (u * 0.45).clamp(5.0, 10.0);
                let tgt = hover.map(|h| at(h)).unwrap_or_else(|| Self::snap_wire_point(prev, pp, snap_tol));
                pts.push(tgt);
                let path = Self::filleted_wire_path(&pts, u * 1.6);
                p.add(egui::Shape::line(path, Stroke::new((u * 0.3).max(1.2), c.gamma_multiply(0.75))));
                for &sp in &pts[1..pts.len() - 1] {
                    p.circle_filled(sp, (u * 0.22).max(2.0), c.gamma_multiply(0.85));
                }
            } else {
                let tgt = hover.map(|h| at(h)).unwrap_or(pp);
                p.line_segment([at(h0), tgt], Stroke::new((u * 0.3).max(1.2), c.gamma_multiply(0.7)));
            }
        }

        let mut moved = None;
        let mut part_move: Option<(usize, Hole, Hole)> = None;
        let mut part_detach: Option<(usize, Vec2)> = None;
        let any_drag_started = resp.drag_started() || (self.sandbox && bench_resp.drag_started());
        let any_dragged = resp.dragged() || (self.sandbox && bench_resp.dragged());
        let any_drag_stopped = resp.drag_stopped() || (self.sandbox && bench_resp.drag_stopped());
        let shift_down = ui.input(|i| i.modifiers.shift);
        if any_drag_started && shift_down && !self.paste_preview && self.palette_drag.is_none() && self.palette_drag_fpga.is_none() && !self.palette_drag_bb && self.palette_drag_uno.is_none() && !self.palette_drag_l298n && !self.palette_drag_motor && !self.palette_drag_servo && !self.palette_drag_hcsr04 && !self.palette_drag_vom && !self.palette_drag_scope && !self.palette_drag_supply && !self.palette_drag_gen && !over_uno_control && !over_kit_control && !over_scope_control && !over_button {
            if let Some(p0) = press_pos.or(canvas_hover_pos) {
                self.box_select = Some((p0, p0));
            }
        }
        if let Some((start, mut cur)) = self.box_select {
            ui.ctx().set_cursor_icon(egui::CursorIcon::Crosshair);
            cur = ui.input(|i| i.pointer.latest_pos()).or(canvas_hover_pos).unwrap_or(cur);
            let sel_rect = Rect::from_two_pos(start, cur);
            p.rect_filled(sel_rect, 2.0, Color32::from_rgba_unmultiplied(59, 130, 246, 36));
            p.rect_stroke(sel_rect, 2.0, Stroke::new(1.5_f32, Color32::from_rgb(59, 130, 246)), StrokeKind::Inside);
            if any_drag_stopped || !ui.input(|i| i.pointer.primary_down()) {
                self.box_select = None;
                self.clear_all_selections();
                for i in 0..self.board.parts.len() {
                    let hit_rect = part_rects.iter().any(|(pi, r)| *pi == i && r.intersects(sel_rect));
                    let hit_wire = wire_paths.iter().any(|(pi, path)| *pi == i && Self::polyline_intersects_rect(path, sel_rect));
                    if hit_rect || hit_wire {
                        self.multi_selected.push(i);
                    }
                }
                for &(fid, r) in &free_rects {
                    if r.intersects(sel_rect) {
                        self.multi_selected_free.push(fid);
                    }
                }
                if self.sandbox {
                    if !is_hidden(0) && main_board_rect.intersects(sel_rect) {
                        self.multi_selected_boards.push(0);
                    }
                    for (idx, r) in extra_board_rects.iter().enumerate() {
                        let bi = idx + 1;
                        if !is_hidden(bi) && r.intersects(sel_rect) {
                            self.multi_selected_boards.push(bi);
                        }
                    }
                    for &(ki, _, kr) in &fpga_rects {
                        if kr.intersects(sel_rect) { self.multi_selected_fpgas.push(ki); }
                    }
                    for &(ui_idx, _, ur) in &uno_rects {
                        if ur.intersects(sel_rect) { self.multi_selected_unos.push(ui_idx); }
                    }
                    for &(li, lr) in &l298n_rects {
                        if lr.intersects(sel_rect) { self.multi_selected_l298n.push(li); }
                    }
                    for &(mi, mr, _) in &motor_rects {
                        if mr.intersects(sel_rect) { self.multi_selected_motors.push(mi); }
                    }
                    for &(si, sr, _) in &servo_rects {
                        if sr.intersects(sel_rect) { self.multi_selected_servos.push(si); }
                    }
                    for &(hi, hr, _) in &hcsr04_rects {
                        if hr.intersects(sel_rect) { self.multi_selected_hcsr04s.push(hi); }
                    }
                    for &(vi, vr, _, _) in &vom_rects {
                        if vr.intersects(sel_rect) { self.multi_selected_voms.push(vi); }
                    }
                    for &(si, sr) in &scope_rects {
                        if sr.intersects(sel_rect) { self.multi_selected_scopes.push(si); }
                    }
                    for &(si, sr) in &supply_bench_rects {
                        if sr.intersects(sel_rect) { self.multi_selected_supplies.push(si); }
                    }
                    for &(gi, gr) in &gen_bench_rects {
                        if gr.intersects(sel_rect) { self.multi_selected_gens.push(gi); }
                    }
                }
                let count = self.multi_selected.len()
                    + self.multi_selected_free.len()
                    + self.multi_selected_boards.len()
                    + self.multi_selected_fpgas.len()
                    + self.multi_selected_unos.len()
                    + self.multi_selected_l298n.len()
                    + self.multi_selected_motors.len()
                    + self.multi_selected_servos.len()
                    + self.multi_selected_hcsr04s.len()
                    + self.multi_selected_voms.len()
                    + self.multi_selected_scopes.len()
                    + self.multi_selected_supplies.len()
                    + self.multi_selected_gens.len();
                if count == 1 {
                    if let Some(&i) = self.multi_selected.first() { self.selected = Some(i); }
                    if let Some(&fid) = self.multi_selected_free.first() { self.sel_free = Some(fid); }
                    if let Some(&bi) = self.multi_selected_boards.first() { self.sel_board = Some(bi); }
                    if let Some(&ki) = self.multi_selected_fpgas.first() { self.sel_kit = Some(ki); self.active_fpga = ki; }
                    if let Some(&ui_idx) = self.multi_selected_unos.first() { self.sel_uno = Some(ui_idx); self.active_uno = ui_idx; }
                    if let Some(&li) = self.multi_selected_l298n.first() { self.sel_l298n = Some(li); }
                    if let Some(&mi) = self.multi_selected_motors.first() { self.sel_motor = Some(mi); }
                    if let Some(&si) = self.multi_selected_servos.first() { self.sel_servo = Some(si); }
                    if let Some(&hi) = self.multi_selected_hcsr04s.first() { self.sel_hcsr04 = Some(hi); }
                    if let Some(&vi) = self.multi_selected_voms.first() { self.sel_vom = Some(vi); }
                    if let Some(&si) = self.multi_selected_scopes.first() { self.sel_scope = Some(si); }
                    if let Some(&si) = self.multi_selected_supplies.first() { self.sel_supply_bench = Some(si); }
                    if let Some(&gi) = self.multi_selected_gens.first() { self.sel_gen_bench = Some(gi); }
                }
                if count > 0 {
                    self.status = format!("Đã chọn {count} mục (Ctrl+C để sao chép).");
                }
            } else {
                self.box_select = Some((start, cur));
            }
        } else if self.tool == Tool::Select {
            let can_body_drag = |idx: usize| {
                self.board.parts.get(idx).is_some_and(|part| {
                    !matches!(part, Placed::Button { .. })
                        && !(self.sandbox && matches!(part, Placed::Supply { .. } | Placed::Generator { .. }))
                })
            };
            let body_target = press_body_hit.filter(|&bi| can_body_drag(bi) && !over_button);
            let selected_pin_target = self.selected.filter(|&s| {
                can_body_drag(s)
                    && press_hole
                        .and_then(|h| self.board.part_at(h, &self.lib))
                        == Some(s)
                    && !matches!(
                        self.board.parts.get(s),
                        Some(Placed::Wire { .. } | Placed::Resistor { .. } | Placed::Capacitor { .. } | Placed::Led { .. } | Placed::Diode { .. })
                    )
            });
            let free_pin_press = press_hole.is_some_and(|h| matches!(h, Hole::Free { .. }));
            if any_drag_started && self.drag_part.is_none() && self.drag_free.is_none() {
                if let (Some(bi), Some(p0)) = (body_target.or(selected_pin_target), press_pos) {
                    if let Some(anchor) = self.board.parts.get(bi).and_then(Self::part_anchor_hole) {
                        self.selected = Some(bi);
                        self.sel_free = None;
                        self.drag_part = Some(DragPart { idx: bi, press_pos: p0, anchor });
                    }
                } else if !free_pin_press && press_pos.is_some_and(|pt| free_rects.iter().any(|(_, r)| r.contains(pt))) {
                    if let (Some(pt), Some((fid, _))) = (press_pos, press_pos.and_then(|pt| free_rects.iter().rev().find(|(_, r)| r.contains(pt)).copied())) {
                        if let Some(fp) = self.board.free_parts.iter().find(|f| f.id == fid) {
                            let center = Pos2::new(o.x, board_top) + Vec2::new(fp.x, fp.y) * scale;
                            self.clear_all_selections();
                            self.sel_free = Some(fid);
                            let off = if scale > 0.0 { (pt - center) / scale } else { Vec2::ZERO };
                            self.drag_free = Some((fid, off));
                        }
                    }
                } else if let Some(h) = press_hole.or(hover) {
                    if let Some(i) = self.board.part_at(h, &self.lib) {
                        if !matches!(self.board.parts[i], Placed::Button { .. } | Placed::Supply { .. } | Placed::Generator { .. } | Placed::Probe { .. }) {
                            self.drag = Some(h);
                        }
                    }
                } else if self.sandbox && !over_uno_control && !over_kit_control && !over_scope_control && !over_button {
                    if let Some(pt) = canvas_hover_pos {
                        if let Some(&(ui_idx, _, _)) = uno_rects.iter().rev().find(|(_, _, r)| r.contains(pt)) {
                            self.uno_drag = Some(ui_idx);
                            self.sel_uno = Some(ui_idx);
                            self.active_uno = ui_idx;
                            self.sel_kit = None;
                            self.sel_board = None;
                            self.selected = None;
                        } else if let Some(&(ki, _, _)) = fpga_rects.iter().rev().find(|(_, _, r)| r.contains(pt)) {
                            self.de2_drag = Some(ki);
                            self.sel_kit = Some(ki);
                            self.active_fpga = ki;
                            self.sel_uno = None;
                            self.sel_board = None;
                            self.selected = None;
                        } else if let Some(&(li, _)) = l298n_rects.iter().rev().find(|(_, r)| r.contains(pt)) {
                            self.drag_l298n = Some(li);
                            self.sel_l298n = Some(li);
                            self.sel_motor = None;
                            self.sel_uno = None;
                            self.sel_kit = None;
                            self.sel_board = None;
                            self.selected = None;
                        } else if let Some(&(mi, _, _)) = motor_rects.iter().rev().find(|(_, r, _)| r.contains(pt)) {
                            self.drag_motor = Some(mi);
                            self.sel_motor = Some(mi);
                            self.sel_servo = None;
                            self.sel_hcsr04 = None;
        self.sel_vom = None;
                            self.sel_scope = None;
                            self.sel_l298n = None;
                            self.sel_uno = None;
                            self.sel_kit = None;
                            self.sel_board = None;
                            self.selected = None;
                        } else if let Some(&(si, _, _)) = servo_rects.iter().rev().find(|(_, r, _)| r.contains(pt)) {
                            self.drag_servo = Some(si);
                            self.sel_servo = Some(si);
                            self.sel_hcsr04 = None;
        self.sel_vom = None;
                            self.sel_motor = None;
                            self.sel_scope = None;
                            self.sel_l298n = None;
                            self.sel_uno = None;
                            self.sel_kit = None;
                            self.sel_board = None;
                            self.selected = None;
                        } else if let Some(&(hi, _, _)) = hcsr04_rects.iter().rev().find(|(_, r, _)| r.contains(pt)) {
                            self.drag_hcsr04 = Some(hi);
                            self.sel_hcsr04 = Some(hi);
                            self.sel_vom = None;
                            self.sel_servo = None;
                            self.sel_motor = None;
                            self.sel_scope = None;
                            self.sel_l298n = None;
                            self.sel_uno = None;
                            self.sel_kit = None;
                            self.sel_board = None;
                            self.selected = None;
                        } else if let Some(&(vi, _, _, _)) = vom_rects.iter().rev().find(|(_, r, _, _)| r.contains(pt)) {
                            self.drag_vom = Some(vi);
                            self.sel_vom = Some(vi);
                            self.sel_hcsr04 = None;
                            self.sel_servo = None;
                            self.sel_motor = None;
                            self.sel_scope = None;
                            self.sel_l298n = None;
                            self.sel_uno = None;
                            self.sel_kit = None;
                            self.sel_board = None;
                            self.selected = None;
                        } else if let Some(&(si, _)) = scope_rects.iter().rev().find(|(_, r)| r.contains(pt)) {
                            self.drag_scope = Some(si);
                            self.sel_scope = Some(si);
                            self.sel_supply_bench = None;
                            self.sel_gen_bench = None;
                            self.sel_motor = None;
                            self.sel_l298n = None;
                            self.sel_uno = None;
                            self.sel_kit = None;
                            self.sel_board = None;
                            self.selected = None;
                        } else if let Some(&(si, _)) = supply_bench_rects.iter().rev().find(|(_, r)| r.contains(pt)) {
                            self.drag_supply_bench = Some(si);
                            self.sel_supply_bench = Some(si);
                            self.sel_gen_bench = None;
                            self.sel_scope = None;
                            self.sel_motor = None;
                            self.sel_l298n = None;
                            self.sel_uno = None;
                            self.sel_kit = None;
                            self.sel_board = None;
                            self.selected = None;
                        } else if let Some(&(gi, _)) = gen_bench_rects.iter().rev().find(|(_, r)| r.contains(pt)) {
                            self.drag_gen_bench = Some(gi);
                            self.sel_gen_bench = Some(gi);
                            self.sel_supply_bench = None;
                            self.sel_scope = None;
                            self.sel_motor = None;
                            self.sel_l298n = None;
                            self.sel_uno = None;
                            self.sel_kit = None;
                            self.sel_board = None;
                            self.selected = None;
                        } else if let Some(idx) = extra_board_rects.iter().rposition(|r| r.contains(pt)) {
                            self.drag_bb = Some(idx + 1);
                            self.sel_board = Some(idx + 1);
                            self.selected = None;
                        } else if main_board_rect.contains(pt) {
                            self.drag_bb = Some(0);
                            self.sel_board = Some(0);
                            self.selected = None;
                        }
                    }
                }
            }
            if let Some(dp) = self.drag_part {
                if dp.idx >= self.board.parts.len() {
                    self.drag_part = None;
                } else {
                    ui.ctx().set_cursor_icon(egui::CursorIcon::Grabbing);
                    let cur_pos = ui.input(|i| i.pointer.latest_pos()).or(canvas_hover_pos);
                    let tgt_hole = cur_pos.and_then(|cp| nearest_main_hole(at(dp.anchor) + (cp - dp.press_pos)));
                    let mut free_drop: Option<Vec2> = None;
                    if let Some(th) = tgt_hole {
                        if let Ok(preview) = self.board.preview_translate_part(dp.idx, dp.anchor, th) {
                            let valid = self.board.can_place_moved(dp.idx, &preview, &self.lib);
                            let to_screen_cur = |w: [f32; 2]| Pos2::new(o.x, board_top) + Vec2::new(w[0], w[1]) * scale;
                            self.paint_part_preview(&p, &at, u, &preview, valid, Some(&to_screen_cur));
                        } else if let Some(cp) = cur_pos {
                            p.circle_stroke(cp, (u * 0.85).max(3.0), Stroke::new(2.0_f32, Color32::from_rgb(235, 70, 70)));
                        }
                    } else if let Some(cp) = cur_pos {
                        let free_preview = if self.sandbox && scale > 0.0 && bench_rect.contains(cp) {
                            Self::placed_to_free(&self.board.parts[dp.idx], &geo).and_then(|(kind, rot)| {
                                let orig_center = orion_core::breadboard::ordered_pins(&self.board.parts[dp.idx], &self.lib)
                                    .filter(|pins| !pins.is_empty())
                                    .map(|pins| {
                                        let sum = pins.iter().fold(Vec2::ZERO, |acc, &h| acc + at(h).to_vec2());
                                        (sum / pins.len() as f32).to_pos2()
                                    })
                                    .unwrap_or(cp);
                                let center_screen = orig_center + (cp - dp.press_pos);
                                let world = (center_screen - Pos2::new(o.x, board_top)) / scale;
                                let fpv = orion_core::breadboard::FreePart { id: u16::MAX, kind, x: world.x, y: world.y, rot };
                                fpv.template(&self.lib).map(|(pl, pins)| (world, center_screen, fpv.rot, pl, pins))
                            })
                        } else {
                            None
                        };
                        if let Some((world, center_screen, rot, pl, pins)) = free_preview {
                            let xf = FreeXf::new(&geo, center_screen, rot, &pins, scale, scale_y);
                            self.paint_part_preview(&p, &|h| xf.map(h), u, &pl, true, None);
                            free_drop = Some(world);
                        } else {
                            p.circle_stroke(cp, (u * 0.85).max(3.0), Stroke::new(2.0_f32, Color32::from_rgb(235, 70, 70)));
                        }
                    }
                    if any_drag_stopped || !ui.input(|i| i.pointer.primary_down()) {
                        self.drag_part = None;
                        if let Some(th) = tgt_hole.filter(|t| *t != dp.anchor) {
                            part_move = Some((dp.idx, dp.anchor, th));
                        } else if let Some(world) = free_drop {
                            part_detach = Some((dp.idx, world));
                        }
                    }
                }
            } else if let Some(g) = self.drag {
                ui.ctx().set_cursor_icon(egui::CursorIcon::Grabbing);
                if let Some(th) = hover {
                    if let Ok((idx, preview)) = self.board.preview_move_part(g, th, &self.lib) {
                        let valid = self.board.can_place_moved(idx, &preview, &self.lib);
                        let to_screen_cur = |w: [f32; 2]| Pos2::new(o.x, board_top) + Vec2::new(w[0], w[1]) * scale;
                        self.paint_part_preview(&p, &at, u, &preview, valid, Some(&to_screen_cur));
                    }
                } else if let Some(tp) = canvas_hover_pos {
                    p.line_segment([at(g), tp], Stroke::new((u * 0.25).max(1.2), Color32::from_rgb(0x2d, 0xb7, 0xa3)));
                    p.circle_stroke(tp, (u * 0.8).max(2.5), Stroke::new(2.0_f32, Color32::from_rgb(0x2d, 0xb7, 0xa3)));
                }
                if any_drag_stopped || !ui.input(|i| i.pointer.primary_down()) {
                    self.drag = None;
                    moved = hover.filter(|&t| t != g).map(|t| (g, t));
                }
            } else if let Some(bi) = self.drag_bb {
                ui.ctx().set_cursor_icon(egui::CursorIcon::Grabbing);
                let delta = if bench_resp.dragged() { bench_resp.drag_delta() } else { resp.drag_delta() };
                if scale > 0.0 {
                    if bi == 0 {
                        self.main_board_offset += delta / scale;
                    } else if let Some(off) = self.extra_boards.get_mut(bi - 1) {
                        *off += delta / scale;
                    }
                }
                if any_drag_stopped || !ui.input(|i| i.pointer.primary_down()) {
                    self.drag_bb = None;
                }
            } else if let Some(ki) = self.de2_drag {
                ui.ctx().set_cursor_icon(egui::CursorIcon::Grabbing);
                let delta = if bench_resp.dragged() { bench_resp.drag_delta() } else { resp.drag_delta() };
                if scale > 0.0 {
                    if ki == 0 {
                        self.de2_offset += delta / scale;
                    } else if let Some(ex) = self.extra_fpga.get_mut(ki - 1) {
                        ex.offset += delta / scale;
                    }
                }
                if any_drag_stopped || !ui.input(|i| i.pointer.primary_down()) {
                    self.de2_drag = None;
                }
            } else if let Some(ui_idx) = self.uno_drag {
                ui.ctx().set_cursor_icon(egui::CursorIcon::Grabbing);
                let delta = if bench_resp.dragged() { bench_resp.drag_delta() } else { resp.drag_delta() };
                if scale > 0.0 {
                    if ui_idx == 0 {
                        self.uno_offset += delta / scale;
                    } else if let Some(ex) = self.extra_unos.get_mut(ui_idx - 1) {
                        ex.offset += delta / scale;
                    }
                }
                if any_drag_stopped || !ui.input(|i| i.pointer.primary_down()) {
                    self.uno_drag = None;
                }
            } else if let Some(li) = self.drag_l298n {
                ui.ctx().set_cursor_icon(egui::CursorIcon::Grabbing);
                let delta = if bench_resp.dragged() { bench_resp.drag_delta() } else { resp.drag_delta() };
                if scale > 0.0 {
                    if let Some(off) = self.l298n_boards.get_mut(li) { *off += delta / scale; }
                }
                if any_drag_stopped || !ui.input(|i| i.pointer.primary_down()) { self.drag_l298n = None; }
            } else if let Some((fid, off)) = self.drag_free {
                ui.ctx().set_cursor_icon(egui::CursorIcon::Grabbing);
                let mut snap: Option<(Placed, bool)> = None;
                if let Some(pt) = ui.input(|i| i.pointer.latest_pos()) {
                    if scale > 0.0 {
                        let world = (pt - Pos2::new(o.x, board_top)) / scale - off;
                        let old_center = self
                            .board
                            .free_parts
                            .iter()
                            .find(|f| f.id == fid)
                            .map(|f| Pos2::new(o.x + f.x * scale, board_top + f.y * scale));
                        let pin0_delta = match (old_center, free_pin_screen.get(&(fid, 0))) {
                            (Some(c), Some(pp)) => *pp - c,
                            _ => Vec2::ZERO,
                        };
                        if let Some(fp) = self.board.free_parts.iter_mut().find(|f| f.id == fid) {
                            fp.x = world.x;
                            fp.y = world.y;
                        }
                        let pin0_now = Pos2::new(o.x + world.x * scale, board_top + world.y * scale) + pin0_delta;
                        if let Some(h) = nearest_main_hole(pin0_now) {
                            if let Some(placed) = self.free_snap_placed(fid, h) {
                                let valid = self.board.clone().add(placed.clone(), &self.lib).is_ok();
                                snap = Some((placed, valid));
                            }
                        }
                    }
                }
                if let Some((placed, valid)) = &snap {
                    self.paint_part_preview(&p, &at, u, placed, *valid, None);
                }
                if any_drag_stopped || !ui.input(|i| i.pointer.primary_down()) {
                    self.drag_free = None;
                    if let Some((placed, true)) = snap {
                        match self.snap_free_to_board(fid, placed) {
                            Ok(()) => self.status = "Đã gắn linh kiện vào breadboard (tự snap vào lỗ).".into(),
                            Err(e) => self.status = e,
                        }
                    }
                }
            } else if let Some(mi) = self.drag_motor {
                ui.ctx().set_cursor_icon(egui::CursorIcon::Grabbing);
                let delta = if bench_resp.dragged() { bench_resp.drag_delta() } else { resp.drag_delta() };
                if scale > 0.0 {
                    if let Some((off, _)) = self.motors.get_mut(mi) { *off += delta / scale; }
                }
                if any_drag_stopped || !ui.input(|i| i.pointer.primary_down()) { self.drag_motor = None; }
            } else if let Some(si) = self.drag_servo {
                ui.ctx().set_cursor_icon(egui::CursorIcon::Grabbing);
                let delta = if bench_resp.dragged() { bench_resp.drag_delta() } else { resp.drag_delta() };
                if scale > 0.0 {
                    if let Some((off, _)) = self.servos.get_mut(si) { *off += delta / scale; }
                }
                if any_drag_stopped || !ui.input(|i| i.pointer.primary_down()) { self.drag_servo = None; }
            } else if let Some(hi) = self.drag_hcsr04 {
                ui.ctx().set_cursor_icon(egui::CursorIcon::Grabbing);
                let delta = if bench_resp.dragged() { bench_resp.drag_delta() } else { resp.drag_delta() };
                if scale > 0.0 {
                    if let Some((off, _)) = self.hcsr04s.get_mut(hi) { *off += delta / scale; }
                }
                if any_drag_stopped || !ui.input(|i| i.pointer.primary_down()) { self.drag_hcsr04 = None; }
            } else if let Some(vi) = self.drag_vom {
                ui.ctx().set_cursor_icon(egui::CursorIcon::Grabbing);
                let delta = if bench_resp.dragged() { bench_resp.drag_delta() } else { resp.drag_delta() };
                if scale > 0.0 {
                    if let Some((off, _, _)) = self.voms.get_mut(vi) { *off += delta / scale; }
                }
                if any_drag_stopped || !ui.input(|i| i.pointer.primary_down()) { self.drag_vom = None; }
            } else if let Some(si) = self.drag_scope {
                ui.ctx().set_cursor_icon(egui::CursorIcon::Grabbing);
                let delta = if bench_resp.dragged() { bench_resp.drag_delta() } else { resp.drag_delta() };
                if scale > 0.0 {
                    if let Some(sc) = self.scopes.get_mut(si) { sc.offset += delta / scale; }
                }
                if any_drag_stopped || !ui.input(|i| i.pointer.primary_down()) { self.drag_scope = None; }
            } else if let Some(si) = self.drag_supply_bench {
                ui.ctx().set_cursor_icon(egui::CursorIcon::Grabbing);
                let delta = if bench_resp.dragged() { bench_resp.drag_delta() } else { resp.drag_delta() };
                if scale > 0.0 {
                    if let Some(sb) = self.supplies_bench.get_mut(si) { sb.offset += delta / scale; }
                }
                if any_drag_stopped || !ui.input(|i| i.pointer.primary_down()) { self.drag_supply_bench = None; }
            } else if let Some(gi) = self.drag_gen_bench {
                ui.ctx().set_cursor_icon(egui::CursorIcon::Grabbing);
                let delta = if bench_resp.dragged() { bench_resp.drag_delta() } else { resp.drag_delta() };
                if scale > 0.0 {
                    if let Some(gb) = self.gens_bench.get_mut(gi) { gb.offset += delta / scale; }
                }
                if any_drag_stopped || !ui.input(|i| i.pointer.primary_down()) { self.drag_gen_bench = None; }
            } else if self.sandbox && any_dragged && self.palette_drag.is_none() && self.palette_drag_fpga.is_none() && !self.palette_drag_bb && self.palette_drag_uno.is_none() && !self.palette_drag_l298n && !self.palette_drag_motor && !self.palette_drag_servo && !self.palette_drag_hcsr04 && !self.palette_drag_vom && !self.palette_drag_scope && !self.palette_drag_supply && !self.palette_drag_gen && hover.is_none() && !over_kit_control && !over_uno_control && !over_scope_control && !over_button {
                let delta = if resp.dragged() { resp.drag_delta() } else { bench_resp.drag_delta() };
                self.board_offset += delta;
            }
        }

        let hovered_part = part_body_hit
            .or_else(|| hover.and_then(|h| self.board.part_at(h, &self.lib)))
            .or_else(|| {
                canvas_hover_pos.and_then(|pos| {
                    wire_paths
                        .iter()
                        .rev()
                        .find(|(_, path)| dist_to_polyline(path, pos) <= (0.35 * u).max(3.0))
                        .map(|(i, _)| *i)
                })
            });

        let delete_key = !ui.ctx().wants_keyboard_input()
            && ui.input_mut(|i| {
                i.consume_key(egui::Modifiers::NONE, egui::Key::Backspace)
                    || i.consume_key(egui::Modifiers::NONE, egui::Key::Delete)
            });

        if !ui.ctx().wants_keyboard_input() {
            let copy_triggered = ui.input_mut(|i| {
                let ev = i.events.iter().any(|e| matches!(e, egui::Event::Copy));
                if ev {
                    i.events.retain(|e| !matches!(e, egui::Event::Copy));
                }
                let key = i.consume_key(egui::Modifiers::COMMAND, egui::Key::C)
                    || (i.modifiers.command && i.key_pressed(egui::Key::C));
                ev || key
            });
            if copy_triggered {
                self.copy_selection();
                if self.clipboard.is_some() {
                    // Đảm bảo egui-winit (khi tắt arboard) luôn có chuỗi khác rỗng
                    // để Ctrl+V phát ra Event::Paste thay vì bị nuốt mất phím V.
                    ui.ctx().copy_text("orion:circuit".to_string());
                }
                ui.ctx().request_repaint();
            }
            let paste_triggered = ui.input_mut(|i| {
                let ev = i.events.iter().any(|e| matches!(e, egui::Event::Paste(_)));
                if ev {
                    i.events.retain(|e| !matches!(e, egui::Event::Paste(_)));
                }
                let key = i.consume_key(egui::Modifiers::COMMAND, egui::Key::V)
                    || (i.modifiers.command && i.key_pressed(egui::Key::V));
                ev || key
            });
            if paste_triggered {
                if self.sim_running {
                    self.status = "Đang chạy mô phỏng — bấm Stop để dán mạch.".into();
                } else if self.clipboard.is_some() {
                    self.clear_all_drags();
                    self.pending = None;
        self.pending_bends.clear();
                    self.paste_preview = true;
                    self.status = "Di chuyển chuột để chọn vị trí dán — bấm chuột trái để đặt, Esc/chuột phải để huỷ.".into();
                } else {
                    self.status = "Clipboard trống — chọn mạch rồi bấm Ctrl+C trước.".into();
                }
                ui.ctx().request_repaint();
            }
            if let Some(idx) = self.selected {
                if let Some(Placed::Wire { color, .. }) = self.board.parts.get_mut(idx) {
                    let picked = ui.input_mut(|i| {
                        Self::WIRE_COLOR_SHORTCUTS.iter().find_map(|&(key, _, c, name)| {
                            i.consume_key(egui::Modifiers::NONE, key).then_some((c, name))
                        })
                    });
                    if let Some((c, name)) = picked {
                        *color = c;
                        self.dirty_sol = true;
                        self.dirty_checks = true;
                        self.status = format!("Đã đổi màu dây: {name}");
                        ui.ctx().request_repaint();
                    }
                }
            }
        }

        if let Some(next) = &self.guide_next {
            if let Ok(holes) = self.board.holes_of(next, &self.lib) {
                let r = (u * 0.85).max(3.0);
                let col = Color32::from_rgb(255, 170, 40);
                for h in holes {
                    p.circle_stroke(at(h), r, Stroke::new(2.5_f32, col));
                }
            }
        }

        let primary_clicked = resp.clicked_by(egui::PointerButton::Primary)
            || (self.sandbox && bench_resp.clicked_by(egui::PointerButton::Primary));
        let secondary_clicked = resp.secondary_clicked()
            || (self.sandbox && bench_resp.secondary_clicked());

        if palette_dropped {
            // Đã xử lý kéo thả trong khung hình này.
        } else if delete_key && self.tool == Tool::Wire && self.pending.is_some() && !self.pending_bends.is_empty() {
            self.pending_bends.pop();
            self.status = "Đã bỏ điểm uốn cuối — bấm tiếp để đổi hướng hoặc bấm lỗ đích để nối.".into();
            ui.ctx().request_repaint();
        } else if delete_key
            && (!self.multi_selected.is_empty()
                || !self.multi_selected_free.is_empty()
                || !self.multi_selected_boards.is_empty()
                || !self.multi_selected_fpgas.is_empty()
                || !self.multi_selected_unos.is_empty()
                || !self.multi_selected_l298n.is_empty()
                || !self.multi_selected_motors.is_empty()
                || !self.multi_selected_servos.is_empty()
                || !self.multi_selected_hcsr04s.is_empty()
                || !self.multi_selected_scopes.is_empty()
                || !self.multi_selected_supplies.is_empty()
                || !self.multi_selected_gens.is_empty())
        {
            self.delete_multi_selected();
            ui.ctx().request_repaint();
        } else if delete_key && self.selected.is_none() && self.sel_free.is_some() {
            if let Some(fid) = self.sel_free { self.delete_free_part(fid); }
            ui.ctx().request_repaint();
        } else if delete_key && self.selected.is_none() && self.sel_l298n.is_some() {
            if let Some(li) = self.sel_l298n { self.delete_l298n(li); }
            ui.ctx().request_repaint();
        } else if delete_key && self.selected.is_none() && self.sel_motor.is_some() {
            if let Some(mi) = self.sel_motor { self.delete_motor(mi); }
            ui.ctx().request_repaint();
        } else if delete_key && self.selected.is_none() && self.sel_servo.is_some() {
            if let Some(si) = self.sel_servo { self.delete_servo(si); }
            ui.ctx().request_repaint();
        } else if delete_key && self.selected.is_none() && self.sel_hcsr04.is_some() {
            if let Some(hi) = self.sel_hcsr04 { self.delete_hcsr04(hi); }
            ui.ctx().request_repaint();
        } else if delete_key && self.selected.is_none() && self.sel_vom.is_some() {
            if let Some(vi) = self.sel_vom { self.delete_vom(vi); }
            ui.ctx().request_repaint();
        } else if delete_key && self.selected.is_none() && self.sel_scope.is_some() {
            if let Some(si) = self.sel_scope { self.delete_scope(si); }
            ui.ctx().request_repaint();
        } else if delete_key && self.selected.is_none() && self.sel_supply_bench.is_some() {
            if let Some(si) = self.sel_supply_bench { self.delete_supply_bench(si); }
            ui.ctx().request_repaint();
        } else if delete_key && self.selected.is_none() && self.sel_gen_bench.is_some() {
            if let Some(gi) = self.sel_gen_bench { self.delete_gen_bench(gi); }
            ui.ctx().request_repaint();
        } else if delete_key && self.selected.is_none() && self.sel_uno.is_some() {
            if let Some(ui_idx) = self.sel_uno { self.delete_uno(ui_idx); }
            ui.ctx().request_repaint();
        } else if delete_key && self.selected.is_none() && self.sel_kit.is_some() {
            if let Some(ki) = self.sel_kit { self.delete_kit(ki); }
            ui.ctx().request_repaint();
        } else if delete_key && self.selected.is_none() && self.sel_board.is_some() {
            self.delete_board(self.sel_board.unwrap_or(0));
            ui.ctx().request_repaint();
        } else if delete_key {
            self.delete_selected(hovered_part);
            ui.ctx().request_repaint();
        } else if secondary_clicked {
            if self.pending.take().is_none() {
                if hovered_part.is_none() && self.sandbox {
                    if let Some(ui_idx) = canvas_hover_pos.and_then(|pt| uno_rects.iter().rev().find(|(_, _, r)| r.contains(pt)).map(|(i, _, _)| *i)) {
                        self.delete_uno(ui_idx);
                    } else if let Some(ki) = canvas_hover_pos.and_then(|pt| fpga_rects.iter().rev().find(|(_, _, r)| r.contains(pt)).map(|(i, _, _)| *i)) {
                        self.delete_kit(ki);
                    } else if let Some(li) = canvas_hover_pos.and_then(|pt| l298n_rects.iter().rev().find(|(_, r)| r.contains(pt)).map(|(i, _)| *i)) {
                        self.delete_l298n(li);
                    } else if let Some(mi) = canvas_hover_pos.and_then(|pt| motor_rects.iter().rev().find(|(_, r, _)| r.contains(pt)).map(|(i, _, _)| *i)) {
                        self.delete_motor(mi);
                    } else if let Some(si) = canvas_hover_pos.and_then(|pt| servo_rects.iter().rev().find(|(_, r, _)| r.contains(pt)).map(|(i, _, _)| *i)) {
                        self.delete_servo(si);
                    } else if let Some(hi) = canvas_hover_pos.and_then(|pt| hcsr04_rects.iter().rev().find(|(_, r, _)| r.contains(pt)).map(|(i, _, _)| *i)) {
                        self.delete_hcsr04(hi);
                    } else if let Some(vi) = canvas_hover_pos.and_then(|pt| vom_rects.iter().rev().find(|(_, r, _, _)| r.contains(pt)).map(|(i, _, _, _)| *i)) {
                        self.delete_vom(vi);
                    } else if let Some(si) = canvas_hover_pos.and_then(|pt| scope_rects.iter().rev().find(|(_, r)| r.contains(pt)).map(|(i, _)| *i)) {
                        self.delete_scope(si);
                    } else if let Some(si) = canvas_hover_pos.and_then(|pt| supply_bench_rects.iter().rev().find(|(_, r)| r.contains(pt)).map(|(i, _)| *i)) {
                        self.delete_supply_bench(si);
                    } else if let Some(gi) = canvas_hover_pos.and_then(|pt| gen_bench_rects.iter().rev().find(|(_, r)| r.contains(pt)).map(|(i, _)| *i)) {
                        self.delete_gen_bench(gi);
                    } else if let Some(fid) = canvas_hover_pos.and_then(|pt| free_rects.iter().rev().find(|(_, r)| r.contains(pt)).map(|(id, _)| *id)) {
                        self.delete_free_part(fid);
                    } else {
                        self.delete_part(hovered_part);
                    }
                } else {
                    self.delete_part(hovered_part);
                }
            }
            ui.ctx().request_repaint();
        } else if let Some((pi, world)) = part_detach {
            self.detach_part_to_free(pi, world, &geo);
        } else if let Some((pi, anchor, to)) = part_move {
            let snap = self.board.clone();
            match self.board.translate_part(pi, anchor, to, &self.lib) {
                Ok(()) => {
                    self.remember(snap);
                    self.touch();
                    self.selected = Some(pi);
                    self.status = "Đã dời linh kiện sang vị trí mới.".into();
                }
                Err(e) => self.status = e,
            }
        } else if let Some((from, to)) = moved {
            self.move_part(from, to);
        } else if primary_clicked {
            self.sel_board = None;
            self.sel_kit = None;
            self.sel_uno = None;
            self.sel_l298n = None;
            self.sel_motor = None;
            self.sel_servo = None;
            self.sel_hcsr04 = None;
        self.sel_vom = None;
            self.sel_scope = None;
            self.sel_supply_bench = None;
            self.sel_gen_bench = None;
            self.sel_free = None;
            let locked_by_sim = self.sandbox && self.sim_running;
            match self.tool {
                Tool::Select => {
                    let dip_hit = canvas_hover_pos.and_then(|pos| {
                        dip_switch_rects.iter().find(|(_, _, r)| r.contains(pos)).map(|&(bi, sw, _)| (bi, sw))
                    });
                    if let Some((bi, sw)) = dip_hit {
                        if bi >= FREE_BASE {
                            let fid = (bi - FREE_BASE) as u16;
                            self.clear_all_selections();
                            self.sel_free = Some(fid);
                            if let Some(orion_core::breadboard::FreePart { kind: orion_core::breadboard::FreePartKind::Dip { on, .. }, .. }) =
                                self.board.free_parts.iter_mut().find(|f| f.id == fid)
                            {
                                if let Some(v) = on.get_mut(sw) {
                                    *v = !*v;
                                }
                            }
                            self.touch();
                        } else {
                        self.selected = Some(bi);
                        if let Some(Placed::Dip { on, .. }) = self.board.parts.get_mut(bi) {
                            if let Some(v) = on.get_mut(sw) {
                                *v = !*v;
                                self.touch();
                            }
                        }
                        }
                    } else if ui.input(|i| i.modifiers.shift) {
                        if let Some(bi) = part_body_hit.or(hovered_part) {
                            if let Some(s) = self.selected.take() {
                                if !self.multi_selected.contains(&s) {
                                    self.multi_selected.push(s);
                                }
                            }
                            if let Some(pos) = self.multi_selected.iter().position(|&x| x == bi) {
                                self.multi_selected.remove(pos);
                            } else {
                                self.multi_selected.push(bi);
                            }
                        } else if let Some(fid) = canvas_hover_pos.and_then(|pt| free_rects.iter().rev().find(|(_, r)| r.contains(pt)).map(|(id, _)| *id)) {
                            if let Some(s) = self.sel_free.take() {
                                if !self.multi_selected_free.contains(&s) {
                                    self.multi_selected_free.push(s);
                                }
                            }
                            if let Some(pos) = self.multi_selected_free.iter().position(|&x| x == fid) {
                                self.multi_selected_free.remove(pos);
                            } else {
                                self.multi_selected_free.push(fid);
                            }
                        } else if self.sandbox {
                            if let Some(pt) = canvas_hover_pos {
                                let toggle = |vec: &mut Vec<usize>, single: &mut Option<usize>, val: usize| {
                                    if let Some(s) = single.take() {
                                        if !vec.contains(&s) { vec.push(s); }
                                    }
                                    if let Some(pos) = vec.iter().position(|&x| x == val) {
                                        vec.remove(pos);
                                    } else {
                                        vec.push(val);
                                    }
                                };
                                if let Some(&(ui_idx, _, _)) = uno_rects.iter().rev().find(|(_, _, r)| r.contains(pt)) {
                                    toggle(&mut self.multi_selected_unos, &mut self.sel_uno, ui_idx);
                                } else if let Some(&(ki, _, _)) = fpga_rects.iter().rev().find(|(_, _, r)| r.contains(pt)) {
                                    toggle(&mut self.multi_selected_fpgas, &mut self.sel_kit, ki);
                                } else if let Some(&(li, _)) = l298n_rects.iter().rev().find(|(_, r)| r.contains(pt)) {
                                    toggle(&mut self.multi_selected_l298n, &mut self.sel_l298n, li);
                                } else if let Some(&(mi, _, _)) = motor_rects.iter().rev().find(|(_, r, _)| r.contains(pt)) {
                                    toggle(&mut self.multi_selected_motors, &mut self.sel_motor, mi);
                                } else if let Some(&(si, _, _)) = servo_rects.iter().rev().find(|(_, r, _)| r.contains(pt)) {
                                    toggle(&mut self.multi_selected_servos, &mut self.sel_servo, si);
                                } else if let Some(&(hi, _, _)) = hcsr04_rects.iter().rev().find(|(_, r, _)| r.contains(pt)) {
                                    toggle(&mut self.multi_selected_hcsr04s, &mut self.sel_hcsr04, hi);
                                } else if let Some(&(vi, _, _, _)) = vom_rects.iter().rev().find(|(_, r, _, _)| r.contains(pt)) {
                                    toggle(&mut self.multi_selected_voms, &mut self.sel_vom, vi);
                                } else if let Some(&(si, _)) = scope_rects.iter().rev().find(|(_, r)| r.contains(pt)) {
                                    toggle(&mut self.multi_selected_scopes, &mut self.sel_scope, si);
                                } else if let Some(&(si, _)) = supply_bench_rects.iter().rev().find(|(_, r)| r.contains(pt)) {
                                    toggle(&mut self.multi_selected_supplies, &mut self.sel_supply_bench, si);
                                } else if let Some(&(gi, _)) = gen_bench_rects.iter().rev().find(|(_, r)| r.contains(pt)) {
                                    toggle(&mut self.multi_selected_gens, &mut self.sel_gen_bench, gi);
                                } else {
                                    let hit_bi = extra_board_rects
                                        .iter()
                                        .rposition(|r| r.contains(pt))
                                        .map(|idx| idx + 1)
                                        .or_else(|| main_board_rect.contains(pt).then_some(0));
                                    if let Some(bi) = hit_bi {
                                        toggle(&mut self.multi_selected_boards, &mut self.sel_board, bi);
                                    }
                                }
                            }
                        }
                    } else if over_button {
                        self.multi_selected.clear();
                        self.multi_selected_free.clear();
                        self.select_part(hovered_part, None);
                    } else if let Some(bi) = part_body_hit {
                        self.multi_selected.clear();
                        self.multi_selected_free.clear();
                        self.sel_free = None;
                        self.select_part(Some(bi), None);
                    } else if let Some(h) = hover {
                        if locked_by_sim {
                            self.status = "Đang chạy mô phỏng — bấm Stop để nối dây/sửa mạch.".into();
                        } else {
                            self.multi_selected.clear();
                            self.multi_selected_free.clear();
                            self.selected = None;
                            self.sel_free = None;
                            self.tool = Tool::Wire;
                            self.click(h);
                        }
                    } else if let Some(fid) = canvas_hover_pos.and_then(|pt| free_rects.iter().rev().find(|(_, r)| r.contains(pt)).map(|(id, _)| *id)) {
                        self.clear_all_selections();
                        self.sel_free = Some(fid);
                    } else {
                        self.multi_selected.clear();
                        self.multi_selected_free.clear();
                        self.select_part(hovered_part, hover);
                        if hovered_part.is_none() && self.sandbox {
                            if let Some(pt) = canvas_hover_pos {
                                if !over_uno_control && uno_rects.iter().rev().any(|(_, _, r)| r.contains(pt)) {
                                    if let Some(&(ui_idx, _, _)) = uno_rects.iter().rev().find(|(_, _, r)| r.contains(pt)) {
                                        self.sel_uno = Some(ui_idx);
                                        self.active_uno = ui_idx;
                                    }
                                } else if !over_kit_control && fpga_rects.iter().rev().any(|(_, _, r)| r.contains(pt)) {
                                    if let Some(&(ki, _, _)) = fpga_rects.iter().rev().find(|(_, _, r)| r.contains(pt)) {
                                        self.sel_kit = Some(ki);
                                        self.active_fpga = ki;
                                    }
                                } else if let Some(&(li, _)) = l298n_rects.iter().rev().find(|(_, r)| r.contains(pt)) {
                                    self.sel_l298n = Some(li);
                                } else if let Some(&(mi, _, _)) = motor_rects.iter().rev().find(|(_, r, _)| r.contains(pt)) {
                                    self.sel_motor = Some(mi);
                                } else if let Some(&(si, _, _)) = servo_rects.iter().rev().find(|(_, r, _)| r.contains(pt)) {
                                    self.sel_servo = Some(si);
                                } else if let Some(&(hi, _, _)) = hcsr04_rects.iter().rev().find(|(_, r, _)| r.contains(pt)) {
                                    self.sel_hcsr04 = Some(hi);
                                } else if !over_scope_control && vom_rects.iter().rev().any(|(_, r, _, _)| r.contains(pt)) {
                                    if let Some(&(vi, _, _, _)) = vom_rects.iter().rev().find(|(_, r, _, _)| r.contains(pt)) {
                                        self.sel_vom = Some(vi);
                                    }
                                } else if !over_scope_control && scope_rects.iter().rev().any(|(_, r)| r.contains(pt)) {
                                    if let Some(&(si, _)) = scope_rects.iter().rev().find(|(_, r)| r.contains(pt)) {
                                        self.sel_scope = Some(si);
                                    }
                                } else if !over_scope_control && supply_bench_rects.iter().rev().any(|(_, r)| r.contains(pt)) {
                                    if let Some(&(si, _)) = supply_bench_rects.iter().rev().find(|(_, r)| r.contains(pt)) {
                                        self.sel_supply_bench = Some(si);
                                    }
                                } else if !over_scope_control && gen_bench_rects.iter().rev().any(|(_, r)| r.contains(pt)) {
                                    if let Some(&(gi, _)) = gen_bench_rects.iter().rev().find(|(_, r)| r.contains(pt)) {
                                        self.sel_gen_bench = Some(gi);
                                    }
                                } else if main_board_rect.contains(pt) {
                                    self.sel_board = Some(0);
                                } else if let Some(k) = extra_board_rects.iter().position(|r| r.contains(pt)) {
                                    self.sel_board = Some(k + 1);
                                }
                            }
                        }
                    }
                }
                Tool::Delete if locked_by_sim => {
                    self.status = "Đang chạy mô phỏng — bấm Stop để xoá linh kiện.".into();
                }
                Tool::Delete if hovered_part.is_some() => self.delete_part(hovered_part),
                Tool::Delete if self.sandbox && canvas_hover_pos.is_some_and(|pt| uno_rects.iter().any(|(_, _, r)| r.contains(pt))) => {
                    if let Some(ui_idx) = canvas_hover_pos.and_then(|pt| uno_rects.iter().rev().find(|(_, _, r)| r.contains(pt)).map(|(i, _, _)| *i)) {
                        self.delete_uno(ui_idx);
                    }
                }
                Tool::Delete if self.sandbox && canvas_hover_pos.is_some_and(|pt| fpga_rects.iter().any(|(_, _, r)| r.contains(pt))) => {
                    if let Some(ki) = canvas_hover_pos.and_then(|pt| fpga_rects.iter().rev().find(|(_, _, r)| r.contains(pt)).map(|(i, _, _)| *i)) {
                        self.delete_kit(ki);
                    }
                }
                Tool::Delete if self.sandbox && canvas_hover_pos.is_some_and(|pt| l298n_rects.iter().any(|(_, r)| r.contains(pt))) => {
                    if let Some(li) = canvas_hover_pos.and_then(|pt| l298n_rects.iter().rev().find(|(_, r)| r.contains(pt)).map(|(i, _)| *i)) {
                        self.delete_l298n(li);
                    }
                }
                Tool::Delete if self.sandbox && canvas_hover_pos.is_some_and(|pt| motor_rects.iter().any(|(_, r, _)| r.contains(pt))) => {
                    if let Some(mi) = canvas_hover_pos.and_then(|pt| motor_rects.iter().rev().find(|(_, r, _)| r.contains(pt)).map(|(i, _, _)| *i)) {
                        self.delete_motor(mi);
                    }
                }
                Tool::Delete if self.sandbox && canvas_hover_pos.is_some_and(|pt| scope_rects.iter().any(|(_, r)| r.contains(pt))) => {
                    if let Some(si) = canvas_hover_pos.and_then(|pt| scope_rects.iter().rev().find(|(_, r)| r.contains(pt)).map(|(i, _)| *i)) {
                        self.delete_scope(si);
                    }
                }
                Tool::Delete if self.sandbox && canvas_hover_pos.is_some_and(|pt| supply_bench_rects.iter().any(|(_, r)| r.contains(pt))) => {
                    if let Some(si) = canvas_hover_pos.and_then(|pt| supply_bench_rects.iter().rev().find(|(_, r)| r.contains(pt)).map(|(i, _)| *i)) {
                        self.delete_supply_bench(si);
                    }
                }
                Tool::Delete if self.sandbox && canvas_hover_pos.is_some_and(|pt| gen_bench_rects.iter().any(|(_, r)| r.contains(pt))) => {
                    if let Some(gi) = canvas_hover_pos.and_then(|pt| gen_bench_rects.iter().rev().find(|(_, r)| r.contains(pt)).map(|(i, _)| *i)) {
                        self.delete_gen_bench(gi);
                    }
                }
                Tool::Delete if canvas_hover_pos.is_some_and(|pt| free_rects.iter().any(|(_, r)| r.contains(pt))) => {
                    if let Some(fid) = canvas_hover_pos.and_then(|pt| free_rects.iter().rev().find(|(_, r)| r.contains(pt)).map(|(id, _)| *id)) {
                        self.delete_free_part(fid);
                    }
                }
                Tool::Delete if hover.is_some() => self.status = "Không có linh kiện ở lỗ này.".into(),
                Tool::Delete => {}
                _ => {
                    if locked_by_sim {
                        self.status = "Đang chạy mô phỏng — bấm Stop để nối dây/sửa mạch.".into();
                    } else if let Some(h) = hover {
                        self.click(h);
                    } else if self.tool == Tool::Wire {
                        if let Some(h0) = self.pending {
                            if let Some(pt) = canvas_hover_pos.filter(|p| bench_rect.contains(*p)) {
                                let prev_screen = self
                                    .pending_bends
                                    .last()
                                    .map(|&[wx, wy]| Pos2::new(o.x, board_top) + Vec2::new(wx, wy) * scale)
                                    .unwrap_or_else(|| at(h0));
                                let snap_tol = (u * 0.45).clamp(5.0, 10.0);
                                let snapped = Self::snap_wire_point(prev_screen, pt, snap_tol);
                                let world = (snapped - Pos2::new(o.x, board_top)) / scale;
                                self.pending_bends.push([world.x, world.y]);
                                self.status = "Đã thêm điểm uốn dây (fillet) — bấm tiếp để đổi hướng hoặc bấm lỗ đích để nối.".into();
                            }
                        }
                    } else if self.sandbox && self.pending.is_none() {
                        if let Some(pt) = canvas_hover_pos.filter(|p| bench_rect.contains(*p)) {
                            let world = (pt - Pos2::new(o.x, board_top)) / scale;
                            let t = self.tool;
                            if self.drop_free_part(t, world) {
                                self.tool = Tool::Select;
                            }
                        }
                    }
                }
            }
            ui.ctx().request_repaint();
        }

        let highlight_stroke = Stroke::new(2.0_f32, Color32::from_rgb(255, 235, 110));
        let mut draw_part_sel = |i: usize| {
            if i < self.board.parts.len() {
                for (_, rect) in part_rects.iter().filter(|(part, _)| *part == i) {
                    p.rect_stroke(rect.expand(2.0), 3.0, highlight_stroke, StrokeKind::Outside);
                }
                if let Some((_, path)) = wire_paths.iter().find(|(part, _)| *part == i) {
                    p.add(egui::Shape::line(path.clone(), highlight_stroke));
                }
                if let Ok(holes) = self.board.holes_of(&self.board.parts[i], &self.lib) {
                    for h in holes {
                        p.circle_stroke(at(h), (0.55 * u).max(3.0), highlight_stroke);
                    }
                }
            }
        };
        if let Some(i) = self.selected {
            draw_part_sel(i);
        }
        for &i in &self.multi_selected {
            if self.selected != Some(i) {
                draw_part_sel(i);
            }
        }

        if let Some(fid) = self.sel_free {
            if let Some((_, rect)) = free_rects.iter().find(|(id, _)| *id == fid) {
                p.rect_stroke(rect.expand(2.5), 3.5, highlight_stroke, StrokeKind::Outside);
            }
        }
        for &fid in &self.multi_selected_free {
            if self.sel_free != Some(fid) {
                if let Some((_, rect)) = free_rects.iter().find(|(id, _)| *id == fid) {
                    p.rect_stroke(rect.expand(2.5), 3.5, highlight_stroke, StrokeKind::Outside);
                }
            }
        }
        if self.sandbox {
            p.galley(
                Pos2::new(bench_rect.left() + 8.0, bench_rect.bottom() - attribution.size().y - 6.0),
                attribution,
                crate::ui_kit::MUTED,
            );
        } else {
            ui.label(attribution);
        }
    }

    pub fn show_with_exam(&mut self, ctx: &egui::Context, exam_info: Option<(u64, String)>) -> bool {
        let mut return_to_exam = false;
        self.refresh();
        if !ctx.wants_keyboard_input() {
            if ctx.input_mut(|i| i.consume_key(egui::Modifiers::COMMAND | egui::Modifiers::SHIFT, egui::Key::S)) {
                self.status = self.save_as();
            } else if ctx.input_mut(|i| i.consume_key(egui::Modifiers::COMMAND, egui::Key::S)) {
                self.status = self.save();
            } else if ctx.input_mut(|i| i.consume_key(egui::Modifiers::COMMAND, egui::Key::O)) {
                self.status = self.load();
            }
        }
        if self.exam_on {
            if let Some((remaining, title)) = exam_info {
                egui::TopBottomPanel::top("bb_exam_bar").frame(crate::ui_kit::bar_frame()).show(ctx, |ui| {
                    ui.horizontal_wrapped(|ui| {
                        crate::ui_kit::chip(ui, "ĐANG THI THỬ", crate::ui_kit::Kind::Warn);
                        ui.label(egui::RichText::new(crate::ui_kit::overbar(&title)).strong());
                        ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                            if crate::ui_kit::action_button(ui, crate::ui_kit::ActionRole::Grade, "Về đề thi / Nộp bài", true).clicked() {
                                return_to_exam = true;
                            }
                            crate::ui_kit::timer_pill(ui, remaining, 30 * 60);
                        });
                    });
                });
            }
        }

        egui::TopBottomPanel::top("bb_tools")
            .frame(crate::ui_kit::bar_frame())
            .show(ctx, |ui| {
                self.sandbox_toolbar_ui(ui);
            });

        let now = ctx.input(|i| i.time);
        if self.sandbox && self.sim_running {
            let started = self.sim_started_at.get_or_insert_with(std::time::Instant::now);
            self.sim_elapsed = started.elapsed().as_secs_f64();
        }
        let dt_sim = if self.sandbox && self.sim_running {
            let d = (self.sim_elapsed - self.last_sim_elapsed).clamp(0.0, 0.25);
            self.last_sim_elapsed = self.sim_elapsed;
            d
        } else {
            (now - self.last_tick).clamp(0.0, 0.1)
        };
        if self.run || (self.sandbox && self.sim_running) {
            if self.sandbox && self.sim_running {
                let max_gen_hz = self
                    .board
                    .parts
                    .iter()
                    .filter_map(|p| match p {
                        Placed::Generator { freq, on: true, .. } => Some(*freq),
                        _ => None,
                    })
                    .chain(self.gens_bench.iter().filter(|g| g.on).map(|g| g.freq))
                    .fold(0.0_f64, f64::max);
                if let Some(sim) = &mut self.sim {
                    let max_hz = max_gen_hz.max(sim.max_pwm_hz());
                    if max_hz > 0.0 && dt_sim > 0.0 {
                        let has_non_square = self.board.parts.iter().any(|p| matches!(p, Placed::Generator { wave, on: true, .. } if *wave != 0))
                            || self.gens_bench.iter().any(|g| g.on && g.wave != 0);
                        let samples_per_cycle = if has_non_square {
                            64.0
                        } else {
                            2.0
                        };
                        let max_dt_for_budget = 2500.0 / (max_hz * samples_per_cycle);
                        let step_dt = dt_sim.min(max_dt_for_budget);
                        sim.step_to(sim.t + step_dt);
                        self.sol = sim.sol.clone();
                        sim.apply_avg_to_sol(&mut self.sol);
                    } else if sim.has_capacitors() && dt_sim > 0.0 {
                        sim.step_to(sim.t + dt_sim);
                        self.sol = sim.sol.clone();
                    } else {
                        sim.t = self.sim_elapsed;
                    }
                }
            } else if self.run {
                let dt = (now - self.last_tick).clamp(0.0, 0.1);
                if dt > 0.0 {
                    self.advance(0, dt * 0.001);
                }
            }
            ctx.request_repaint();
        }
        self.last_tick = now;
        if self.sandbox && self.sim_running {
            let has_fpga = self.cosim.is_some() || self.sv_sim.is_some() || self.extra_fpga.iter().any(|e| e.sv_sim.is_some());
            if has_fpga && dt_sim > 0.0 {
                for ki in 0..=(self.extra_fpga.len()) {
                    let cycles = if ki == 0 && self.cosim.is_some() {
                        (dt_sim * 50_000_000.0 / self.co_accel.max(1) as f64) as u64
                    } else {
                        (dt_sim * 1000.0).max(1.0) as u64
                    };
                    if cycles > 0 { self.step_fpga_idx(ki, cycles); }
                }
            }
            ctx.request_repaint();
        }
        self.last_tick_fpga = now;
        if self.sandbox && self.sim_running && self.board.uno {
            let any_uno = self.uno_sim.is_some() || self.extra_unos.iter().any(|e| e.sim.is_some());
            if any_uno && dt_sim > 0.0 {
                let dt_ms = dt_sim * 1000.0;
                if let Some(u) = &mut self.uno_sim { u.step(dt_ms); }
                for ex in &mut self.extra_unos {
                    if let Some(u) = &mut ex.sim { u.step(dt_ms); }
                }
                self.apply_uno_pins();
            }
        }
        self.last_tick_uno = now;
        if self.sandbox && self.sim_running && !self.motors.is_empty() {
            let dt = dt_sim as f32;
            let mut spinning = false;
            if let Some(built) = &self.built {
                for &(mb, np, nm) in &built.motor {
                    let vd = if let Some(sim) = &self.sim {
                        (sim.net_avg_v(np) - sim.net_avg_v(nm)) as f32
                    } else {
                        (self.sol.v.get(np).copied().unwrap_or(0.0) - self.sol.v.get(nm).copied().unwrap_or(0.0)) as f32
                    };
                    if vd.abs() >= 0.5 {
                        if let Some((_, ang)) = self.motors.get_mut(mb as usize) {
                            *ang += vd * 2.2 * dt;
                            spinning = true;
                        }
                    }
                }
            }
            if spinning { ctx.request_repaint(); }
        }
        if self.sandbox && self.sim_running && !self.servos.is_empty() {
            let dt = dt_sim as f32;
            let mut moving = false;
            if let Some(built) = &self.built {
                for &(sb, ng, nv, ns) in &built.servo {
                    let gnd_ok = !self.sol.floating.get(ng).copied().unwrap_or(true);
                    let vcc_ok = !self.sol.floating.get(nv).copied().unwrap_or(true);
                    let dv = self.sol.v.get(nv).copied().unwrap_or(0.0) - self.sol.v.get(ng).copied().unwrap_or(0.0);
                    if !(gnd_ok && vcc_ok && dv >= 3.3) {
                        continue;
                    }
                    let mut target_us: Option<f64> = None;
                    for &(ui, pin, pi) in &built.arduino {
                        let drv_net = built.circuit.parts.get(pi).and_then(|p| match p {
                            orion_core::circuit::Part::Driver { net, .. } => Some(*net),
                            _ => None,
                        });
                        if drv_net == Some(ns) {
                            let (kind, uno_ref) = if ui == 0 {
                                (self.uno_kind, self.uno_sim.as_ref())
                            } else {
                                match self.extra_unos.get(ui as usize - 1) {
                                    Some(ex) => (ex.kind, ex.sim.as_ref()),
                                    None => continue,
                                }
                            };
                            let lp = if kind != crate::uno_view::ArduinoKind::Mega && (54..=61).contains(&pin) {
                                (pin - 40) as usize
                            } else {
                                pin as usize
                            };
                            if let Some(u) = uno_ref {
                                if lp < 70 {
                                    if let Some(us) = u.pin_servo_us[lp] {
                                        target_us = Some(us);
                                        break;
                                    }
                                    if let Some(duty) = u.pin_pwm[lp] {
                                        let freq = orion_core::uno_sim::UnoSim::pwm_freq(kind == crate::uno_view::ArduinoKind::Mega, lp);
                                        if (35.0..=70.0).contains(&freq) {
                                            target_us = Some((duty as f64 / 255.0) * (1_000_000.0 / freq));
                                            break;
                                        }
                                    }
                                }
                            }
                        }
                    }
                    if let Some(us) = target_us {
                        let target_deg = (((us - 544.0) / (2400.0 - 544.0)) * 180.0).clamp(0.0, 180.0) as f32;
                        if let Some((_, ang)) = self.servos.get_mut(sb as usize) {
                            let diff = target_deg - *ang;
                            if diff.abs() > 0.25 {
                                let step = (500.0 * dt).min(diff.abs());
                                *ang += diff.signum() * step;
                                moving = true;
                            } else {
                                *ang = target_deg;
                            }
                        }
                    }
                }
            }
            if moving { ctx.request_repaint(); }
        }
        self.last_frame = now;

        if !self.sandbox && self.sim.as_ref().map(|s| s.probes.iter().any(|&(ch, _)| ch < 100)).unwrap_or(false) {
            egui::TopBottomPanel::bottom("scope").resizable(true).default_height(190.0).show(ctx, |ui| {
                self.scope_ui(ui);
            });
        }

        if self.sandbox {
            if self.drawer_open {
                egui::SidePanel::right("bb_drawer")
                    .resizable(true)
                    .default_width(310.0)
                    .width_range(270.0..=420.0)
                    .frame(
                        egui::Frame::new()
                            .fill(crate::ui_kit::SURFACE)
                            .stroke(Stroke::new(1.0_f32, crate::ui_kit::BORDER))
                            .inner_margin(egui::Margin::same(12)),
                    )
                    .show(ctx, |ui| self.sandbox_drawer_ui(ui));
            }
            if self.code_open && (self.board.de2 || self.board.uno) {
                self.sandbox_code_ui(ctx);
            }
            self.sandbox_inspector_ui(ctx);
        }

        if !self.sandbox || !self.sol.warnings.is_empty() {
            egui::TopBottomPanel::bottom("bb_warnings")
                .frame(
                    egui::Frame::new()
                        .fill(crate::ui_kit::SURFACE)
                        .stroke(Stroke::new(1.0_f32, crate::ui_kit::BORDER))
                        .inner_margin(egui::Margin::symmetric(14, 8)),
                )
                .show(ctx, |ui| {
                    self.warnings_bar_ui(ui);
                });
        }

        if self.sandbox {
            egui::CentralPanel::default()
                .frame(egui::Frame::new().fill(crate::ui_kit::rgb(0xf8fafc)))
                .show(ctx, |ui| {
                    self.draw_board(ui);
                });
        } else {
            crate::ui_kit::central_panel(ctx).show(ctx, |ui| {
                egui::ScrollArea::both().auto_shrink([false, false]).show(ui, |ui| {
                    self.draw_board(ui);
                });
            });
        }
        return_to_exam
    }

    fn sandbox_toolbar_ui(&mut self, ui: &mut egui::Ui) {
        ui.horizontal_wrapped(|ui| {
            ui.spacing_mut().item_spacing = egui::vec2(6.0, 4.0);
            for (t, label, tip) in [
                (Tool::Select, "Chọn", "Chọn linh kiện / kéo bàn mạch (bấm lỗ để nối dây)"),
                (Tool::Wire, "Dây", "Nối dây giữa 2 lỗ"),
                (Tool::Delete, "Xoá", "Bấm lên linh kiện/dây để xoá"),
            ] {
                let on = self.tool == t;
                let role = if on { crate::ui_kit::ActionRole::ToggleOn } else { crate::ui_kit::ActionRole::Ghost };
                if crate::ui_kit::table_button(ui, role, label, true).on_hover_text(tip).clicked() {
                    self.tool = t;
                    self.pending = None;
        self.pending_bends.clear();
                }
            }
            ui.separator();
            if crate::ui_kit::icon_button(ui, crate::ui_kit::Icon::Undo, crate::ui_kit::ButtonKind::Ghost, "Hoàn tác (Ctrl+Z)").clicked() {
                self.undo_last();
            }
            if crate::ui_kit::table_button(ui, crate::ui_kit::ActionRole::Ghost, "Xoay (R)", true)
                .on_hover_text("Xoay linh kiện đang chọn hoặc góc đặt 90° (phím R)")
                .clicked()
            {
                self.rotate_selected_part();
            }
            if crate::ui_kit::table_button(ui, crate::ui_kit::ActionRole::Ghost, "Xoá hết", true).clicked() {
                let snap = self.board.clone();
                self.remember(snap);
                self.board = Board::default();
                self.main_board_offset = Vec2::ZERO;
                self.extra_boards.clear();
                self.hidden_boards = vec![true];
                self.extra_fpga.clear();
                self.extra_unos.clear();
                self.l298n_boards.clear();
                self.motors.clear();
                self.supply_offs.clear();
                self.gen_offs.clear();
                self.cosim = None;
                self.sv_sim = None;
                self.uno_sim = None;
                self.co_rx = None;
                self.code_open = false;
                self.uno_code_open = false;
                self.selected = None;
                self.sel_board = None;
                self.sel_kit = None;
                self.sel_uno = None;
                self.pending = None;
        self.pending_bends.clear();
                self.run = false;
                self.current_project_path = None;
                self.touch();
                self.status = "Đã xoá sạch bàn làm việc (Ctrl+Z để hoàn tác linh kiện).".into();
            }
            ui.separator();
            let save_tip = if let Some(p) = &self.current_project_path {
                format!("Lưu dự án ({}) (Ctrl+S)", p.display())
            } else {
                "Lưu dự án… (Ctrl+S)".into()
            };
            if crate::ui_kit::icon_button(ui, crate::ui_kit::Icon::Save, crate::ui_kit::ButtonKind::Warm, &save_tip).clicked() {
                self.status = self.save();
            }
            if crate::ui_kit::table_button(ui, crate::ui_kit::ActionRole::Ghost, "Lưu thành…", true)
                .on_hover_text("Đặt tên và lưu dự án vào thư mục bất kỳ (Ctrl+Shift+S)")
                .clicked()
            {
                self.status = self.save_as();
            }
            if crate::ui_kit::icon_button(ui, crate::ui_kit::Icon::Folder, crate::ui_kit::ButtonKind::Ghost, "Mở dự án… (Ctrl+O)").clicked() {
                self.status = self.load();
            }
            if let Some(p) = &self.current_project_path {
                let name = p
                    .file_name()
                    .and_then(|s| s.to_str())
                    .unwrap_or("dự án");
                ui.label(egui::RichText::new(name).small().color(crate::ui_kit::MUTED))
                    .on_hover_text(p.display().to_string());
            }
            ui.separator();
            ui.label("Zoom:");
            ui.spacing_mut().slider_width = 64.0;
            ui.add(
                egui::Slider::new(&mut self.zoom, 0.05..=4.0)
                    .clamping(egui::SliderClamping::Never)
                    .show_value(false),
            );
            ui.monospace(format!("{:.0}%", self.zoom * 100.0));
            if (self.zoom - 1.0).abs() > 0.01 {
                if crate::ui_kit::table_button(ui, crate::ui_kit::ActionRole::Ghost, "100%", true).clicked() {
                    self.zoom = 1.0;
                }
            }
            if self.board_offset != Vec2::ZERO {
                if crate::ui_kit::table_button(ui, crate::ui_kit::ActionRole::Ghost, "Về giữa", true).clicked() {
                    self.board_offset = Vec2::ZERO;
                }
            }

            ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                let drawer_label = if self.drawer_open { "Linh kiện »" } else { "« Linh kiện" };
                let drawer_role = if self.drawer_open { crate::ui_kit::ActionRole::ToggleOn } else { crate::ui_kit::ActionRole::Info };
                if crate::ui_kit::action_button(ui, drawer_role, drawer_label, true).clicked() {
                    self.drawer_open = !self.drawer_open;
                }
                let sim_label = if self.sim_running { "■ Stop" } else { "▶ Start" };
                let sim_role = if self.sim_running {
                    crate::ui_kit::ActionRole::Danger
                } else {
                    crate::ui_kit::ActionRole::Primary
                };
                if crate::ui_kit::action_button(ui, sim_role, sim_label, true)
                    .on_hover_text(if self.sim_running { "Dừng mô phỏng để nối dây / sửa mạch" } else { "Bắt đầu chạy mô phỏng mạch" })
                    .clicked()
                {
                    self.sim_running = !self.sim_running;
                    self.pending = None;
        self.pending_bends.clear();
                    if self.sim_running {
                        self.sim_started_at = Some(std::time::Instant::now());
                        self.sim_elapsed = 0.0;
                        self.last_sim_elapsed = 0.0;
                        self.tool = Tool::Select;
                        self.dirty_sol = true;
                        self.refresh();
                        for ki in 0..((self.board.de2 as usize) + self.extra_fpga.len()) {
                            let ctx = ui.ctx().clone();
                            self.load_sandbox_fpga_idx(&ctx, ki);
                        }
                        if self.board.uno {
                            self.load_sandbox_uno();
                        }
                        self.run = self.board.parts.iter().any(|p| matches!(p, Placed::Generator { on: true, .. }));
                        self.status = "Đang chạy mô phỏng.".into();
                    } else {
                        self.run = false;
                        self.sim_started_at = None;
                        self.sim_elapsed = 0.0;
                        self.last_sim_elapsed = 0.0;
                        self.cosim = None;
                        self.sv_sim = None;
                        for ex in &mut self.extra_fpga { ex.sv_sim = None; }
                        self.uno_sim = None;
                        for ex in &mut self.extra_unos { ex.sim = None; }
                        self.co_rx = None;
                        self.sol = Solution::default();
                        self.status = "Đã dừng mô phỏng — có thể nối dây và sửa mạch.".into();
                    }
                }
                if self.board.uno || self.board.de2 {
                    let code_role = if self.code_open { crate::ui_kit::ActionRole::Primary } else { crate::ui_kit::ActionRole::Ghost };
                    if crate::ui_kit::action_button(ui, code_role, "</> Code", true).on_hover_text("Mở trình soạn code cho Arduino và kit FPGA").clicked() {
                        self.code_open = !self.code_open;
                        if self.code_open {
                            if self.uno_code_open && !self.board.uno {
                                self.uno_code_open = false;
                            } else if !self.uno_code_open && !self.board.de2 {
                                self.uno_code_open = true;
                            }
                        }
                    }
                }
                let total_secs = self.sim_elapsed.floor() as u64;
                let mins = total_secs / 60;
                let secs = total_secs % 60;
                let clock_txt = if self.sim_running {
                    format!("⏱ {:02}:{:02} ({:.1}s)", mins, secs, self.sim_elapsed)
                } else {
                    "⏱ 00:00".to_string()
                };
                let clock_col = if self.sim_running {
                    crate::ui_kit::ACCENT
                } else {
                    crate::ui_kit::MUTED
                };
                egui::Frame::new()
                    .fill(if self.sim_running {
                        Color32::from_rgba_unmultiplied(45, 183, 163, 28)
                    } else {
                        Color32::from_rgba_unmultiplied(128, 138, 150, 20)
                    })
                    .corner_radius(6.0)
                    .inner_margin(egui::Margin::symmetric(8, 4))
                    .show(ui, |ui| {
                        ui.colored_label(clock_col, egui::RichText::new(clock_txt).monospace().strong());
                    })
                    .response
                    .on_hover_text("Đồng hồ thời gian thực của mô phỏng (tính sự kiện mạch theo giây)");
                if self.board.parts.iter().any(|p| matches!(p, Placed::Generator { on: true, .. })) {
                    let run_role = if self.run { crate::ui_kit::ActionRole::ToggleOn } else { crate::ui_kit::ActionRole::Ghost };
                    if crate::ui_kit::table_button(ui, run_role, if self.run { "Dừng" } else { "Chạy chậm" }, true).clicked() {
                        self.run = !self.run;
                    }
                    if crate::ui_kit::table_button(ui, crate::ui_kit::ActionRole::Ghost, "+1T", true).clicked() {
                        self.advance(2, 0.0);
                    }
                    if crate::ui_kit::table_button(ui, crate::ui_kit::ActionRole::Ghost, "+½T", true).clicked() {
                        self.advance(1, 0.0);
                    }
                }
            });
        });

        let has_opts = matches!(
            self.tool,
            Tool::Resistor
                | Tool::CapNonPol
                | Tool::CapPol
                | Tool::Led
                | Tool::Zener
                | Tool::Generator
                | Tool::Probe
                | Tool::Dip
                | Tool::Lcd
                | Tool::LcdI2c
                | Tool::Lcd2004
                | Tool::Lcd2004I2c
        )
            || !self.status.is_empty()
            || !self.err.is_empty();
        if has_opts {
            ui.add_space(4.0);
            ui.horizontal_wrapped(|ui| {
                ui.spacing_mut().item_spacing = egui::vec2(8.0, 2.0);
                match self.tool {
                    Tool::Resistor => {
                        crate::ui_kit::muted(ui, "Điện trở:");
                        for o in [100.0, 220.0, 330.0, 1000.0, 10_000.0] {
                            let label = if o >= 1000.0 { format!("{} kΩ", o / 1000.0) } else { format!("{o} Ω") };
                            ui.selectable_value(&mut self.ohms, o, label);
                        }
                    }
                    Tool::CapNonPol => {
                        crate::ui_kit::muted(ui, "Tụ không phân cực:");
                        for (lbl, f) in [("100 pF", 100e-12), ("1 nF", 1e-9), ("10 nF", 10e-9), ("100 nF", 100e-9), ("1 µF", 1e-6)] {
                            ui.selectable_value(&mut self.cap_nonpol_f, f, lbl);
                        }
                    }
                    Tool::CapPol => {
                        crate::ui_kit::muted(ui, "Tụ phân cực:");
                        for (lbl, f) in [("1 µF", 1e-6), ("10 µF", 10e-6), ("47 µF", 47e-6), ("100 µF", 100e-6), ("470 µF", 470e-6), ("1000 µF", 1000e-6)] {
                            ui.selectable_value(&mut self.cap_pol_f, f, lbl);
                        }
                    }
                    Tool::Led => {
                        crate::ui_kit::muted(ui, "Màu LED:");
                        for (c, n) in [(LedColor::Red, "Đỏ"), (LedColor::Green, "Xanh lá"), (LedColor::Yellow, "Vàng"), (LedColor::Blue, "Xanh dương")] {
                            ui.selectable_value(&mut self.led_color, c, n);
                        }
                    }
                    Tool::Lcd | Tool::LcdI2c | Tool::Lcd2004 | Tool::Lcd2004I2c => {
                        crate::ui_kit::muted(ui, "Màu LCD:");
                        for (c, n) in [(LcdColor::Green, "Xanh lá"), (LcdColor::Blue, "Xanh dương")] {
                            ui.selectable_value(&mut self.lcd_color, c, n);
                        }
                    }
                    Tool::Zener => {
                        crate::ui_kit::muted(ui, "Vz Zener:");
                        for v in [3.3, 5.1, 9.1, 12.0] {
                            ui.selectable_value(&mut self.zener_vz, v, format!("{v:.1} V"));
                        }
                    }
                    Tool::Generator => {
                        crate::ui_kit::muted(ui, "Máy phát:");
                        ui.add(egui::DragValue::new(&mut self.gen_freq).range(1.0..=100_000.0).speed(10.0).suffix(" Hz"));
                        ui.add(egui::DragValue::new(&mut self.gen_vpp).range(0.0..=20.0).speed(0.1).prefix("Vpp ").suffix(" V"));
                        ui.add(egui::DragValue::new(&mut self.gen_off).range(-10.0..=10.0).speed(0.1).prefix("Offset ").suffix(" V"));
                    }
                    Tool::Probe => {
                        crate::ui_kit::muted(ui, "Kênh đo:");
                        ui.selectable_value(&mut self.probe_ch, 1, "CH1 (Vàng)");
                        ui.selectable_value(&mut self.probe_ch, 2, "CH2 (Lam)");
                    }
                    Tool::Dip => {
                        crate::ui_kit::muted(ui, "Số chân DIP:");
                        for n in [4u8, 8, 10] {
                            ui.selectable_value(&mut self.dip_pos, n, n.to_string());
                        }
                    }
                    _ => {}
                }
                if !self.status.is_empty() || !self.err.is_empty() {
                    let status_col = if !self.err.is_empty() {
                        Color32::LIGHT_RED
                    } else if ui.visuals().dark_mode {
                        Color32::LIGHT_YELLOW
                    } else {
                        Color32::from_rgb(180, 83, 9)
                    };
                    ui.colored_label(
                        status_col,
                        format!("{}{}", self.err, self.status),
                    );
                }
            });
        }
    }

    fn sandbox_drawer_ui(&mut self, ui: &mut egui::Ui) {
        ui.horizontal(|ui| {
            ui.label(egui::RichText::new("Linh kiện").size(16.0).strong());
            ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                let cats = ["Tất cả", "Cơ bản", "IC Logic (74LS/74HC)", "Nhập / Xuất", "Nguồn & FPGA", "IC Tương tự & Công suất"];
                egui::ComboBox::from_id_salt("drawer_cat")
                    .selected_text(cats[self.drawer_cat])
                    .width(140.0)
                    .show_ui(ui, |ui| {
                        for (idx, name) in cats.iter().enumerate() {
                            ui.selectable_value(&mut self.drawer_cat, idx, *name);
                        }
                    });
            });
        });
        ui.add_space(6.0);
        ui.add(
            egui::TextEdit::singleline(&mut self.drawer_search)
                .desired_width(f32::INFINITY)
                .hint_text("Tìm linh kiện (VD: 74LS00, LED, FPGA)..."),
        );
        ui.add_space(8.0);

        #[derive(Clone, Copy, PartialEq, Eq)]
        enum SpecialCard {
            None,
            Breadboard,
            FpgaDe2,
            FpgaDe10,
            ArduinoUno,
            ArduinoNano,
            ArduinoMega,
            L298n,
            Motor,
            Servo,
            Hcsr04,
            Vom,
            Scope,
            SupplyBench,
            GenBench,
        }

        struct Item {
            cat: usize,
            tool: Tool,
            special: SpecialCard,
            label: String,
            sub: String,
            ic: Option<String>,
        }

        let mut items: Vec<Item> = vec![
            Item { cat: 1, tool: Tool::Resistor, special: SpecialCard::None, label: "Điện trở".into(), sub: "Điện trở".into(), ic: None },
            Item { cat: 1, tool: Tool::CapNonPol, special: SpecialCard::None, label: "Tụ không phân cực".into(), sub: "Tụ điện".into(), ic: None },
            Item { cat: 1, tool: Tool::CapPol, special: SpecialCard::None, label: "Tụ phân cực".into(), sub: "Tụ điện".into(), ic: None },
            Item { cat: 1, tool: Tool::Diode, special: SpecialCard::None, label: "Diode thường".into(), sub: "Diode chỉnh lưu".into(), ic: None },
            Item { cat: 1, tool: Tool::Zener, special: SpecialCard::None, label: "Diode Zener".into(), sub: "Diode ổn áp".into(), ic: None },
            Item { cat: 3, tool: Tool::Led, special: SpecialCard::None, label: "LED".into(), sub: "Đèn LED".into(), ic: None },
            Item { cat: 3, tool: Tool::Button, special: SpecialCard::None, label: "Nút bấm".into(), sub: "Nút nhấn".into(), ic: None },
            Item { cat: 1, tool: Tool::Pot, special: SpecialCard::None, label: "Biến trở".into(), sub: "Biến trở xoay".into(), ic: None },
            Item { cat: 3, tool: Tool::Dip, special: SpecialCard::None, label: "DIP Switch".into(), sub: "Công tắc gạt".into(), ic: None },
            Item { cat: 3, tool: Tool::SevenSeg, special: SpecialCard::None, label: "LED 7 đoạn".into(), sub: "LED 7 đoạn".into(), ic: None },
            Item { cat: 3, tool: Tool::Lcd, special: SpecialCard::None, label: "LCD 16×2".into(), sub: "Màn hình LCD 1602".into(), ic: None },
            Item { cat: 3, tool: Tool::LcdI2c, special: SpecialCard::None, label: "LCD 16×2 I2C".into(), sub: "LCD 1602 giao tiếp I2C".into(), ic: None },
            Item { cat: 3, tool: Tool::Lcd2004, special: SpecialCard::None, label: "LCD 20×4".into(), sub: "Màn hình LCD 2004".into(), ic: None },
            Item { cat: 3, tool: Tool::Lcd2004I2c, special: SpecialCard::None, label: "LCD 20×4 I2C".into(), sub: "LCD 2004 giao tiếp I2C".into(), ic: None },
            Item { cat: 1, tool: Tool::BjtNpn, special: SpecialCard::None, label: "BD139 (NPN)".into(), sub: "Transistor NPN".into(), ic: None },
            Item { cat: 1, tool: Tool::BjtPnp, special: SpecialCard::None, label: "BD140 (PNP)".into(), sub: "Transistor PNP".into(), ic: None },
            Item { cat: 1, tool: Tool::Select, special: SpecialCard::Breadboard, label: "Breadboard 830".into(), sub: "Bảng mạch cắm".into(), ic: None },
            Item { cat: 4, tool: Tool::Select, special: SpecialCard::FpgaDe2, label: "Kit FPGA (DE2)".into(), sub: "Kit FPGA".into(), ic: None },
            Item { cat: 4, tool: Tool::Select, special: SpecialCard::FpgaDe10, label: "Kit FPGA (DE10)".into(), sub: "Kit FPGA".into(), ic: None },
            Item { cat: 4, tool: Tool::Select, special: SpecialCard::ArduinoUno, label: "Arduino Uno".into(), sub: "Vi điều khiển".into(), ic: None },
            Item { cat: 4, tool: Tool::Select, special: SpecialCard::ArduinoNano, label: "Arduino Nano".into(), sub: "Vi điều khiển".into(), ic: None },
            Item { cat: 4, tool: Tool::Select, special: SpecialCard::ArduinoMega, label: "Arduino Mega".into(), sub: "Vi điều khiển".into(), ic: None },
            Item { cat: 3, tool: Tool::Select, special: SpecialCard::L298n, label: "Module L298N".into(), sub: "Module cầu H".into(), ic: None },
            Item { cat: 3, tool: Tool::Select, special: SpecialCard::Motor, label: "Động cơ DC".into(), sub: "Động cơ DC".into(), ic: None },
            Item { cat: 3, tool: Tool::Select, special: SpecialCard::Servo, label: "Servo SG90".into(), sub: "Động cơ Servo".into(), ic: None },
            Item { cat: 3, tool: Tool::Select, special: SpecialCard::Hcsr04, label: "HC-SR04".into(), sub: "Cảm biến siêu âm".into(), ic: None },
            Item { cat: 4, tool: Tool::Select, special: SpecialCard::SupplyBench, label: "Nguồn DC".into(), sub: "Bộ nguồn DC".into(), ic: None },
            Item { cat: 4, tool: Tool::Select, special: SpecialCard::GenBench, label: "Máy phát xung".into(), sub: "Máy phát xung".into(), ic: None },
            Item { cat: 4, tool: Tool::Select, special: SpecialCard::Scope, label: "Máy hiện sóng".into(), sub: "Máy hiện sóng".into(), ic: None },
            Item { cat: 4, tool: Tool::Select, special: SpecialCard::Vom, label: "VOM".into(), sub: "Đồng hồ vạn năng".into(), ic: None },
        ];

        let mut ic_keys: Vec<String> = self.lib.ics.keys().cloned().collect();
        ic_keys.sort();
        for k in ic_keys {
            let ic_def = &self.lib.ics[&k].def;
            let cat = if matches!(ic_def.family.as_str(), "TIMER" | "ANALOG" | "COMP" | "OPTO" | "REG" | "DRIVER") {
                5
            } else {
                2
            };
            items.push(Item {
                cat,
                tool: Tool::Ic,
                special: SpecialCard::None,
                label: k.clone(),
                sub: ic_def.title.clone(),
                ic: Some(k),
            });
        }

        let q = self.drawer_search.trim().to_lowercase();
        let filtered: Vec<Item> = items
            .into_iter()
            .filter(|it| self.drawer_cat == 0 || it.cat == self.drawer_cat)
            .filter(|it| q.is_empty() || it.label.to_lowercase().contains(&q) || it.sub.to_lowercase().contains(&q))
            .collect();

        egui::ScrollArea::vertical().auto_shrink([false, false]).show(ui, |ui| {
            let avail = ui.available_width();
            let gap = 8.0;
            let card_w = ((avail - gap) * 0.5).max(112.0);
            let card_h = 86.0;
            for pair in filtered.chunks(2) {
                ui.horizontal(|ui| {
                    ui.spacing_mut().item_spacing = egui::vec2(gap, gap);
                    for it in pair {
                        let active = match it.special {
                            SpecialCard::FpgaDe2 => self.board.de2 && self.fpga_board == BoardKind::De2,
                            SpecialCard::FpgaDe10 => self.board.de2 && self.fpga_board == BoardKind::De10,
                            SpecialCard::ArduinoUno => self.board.uno && self.uno_kind == crate::uno_view::ArduinoKind::Uno,
                            SpecialCard::ArduinoNano => self.board.uno && self.uno_kind == crate::uno_view::ArduinoKind::Nano,
                            SpecialCard::ArduinoMega => self.board.uno && self.uno_kind == crate::uno_view::ArduinoKind::Mega,
                            SpecialCard::L298n | SpecialCard::Motor | SpecialCard::Servo | SpecialCard::Hcsr04 | SpecialCard::Vom | SpecialCard::Scope | SpecialCard::SupplyBench | SpecialCard::GenBench => false,
                            SpecialCard::Breadboard => false,
                            SpecialCard::None => self.tool == it.tool && it.ic.as_ref().is_none_or(|k| &self.ic_kind == k),
                        };

                        let (rect, mut resp) = ui.allocate_exact_size(Vec2::new(card_w, card_h), Sense::click_and_drag());
                        let bg = if active {
                            crate::ui_kit::ACCENT_SOFT
                        } else if resp.hovered() {
                            crate::ui_kit::SURFACE2
                        } else {
                            crate::ui_kit::rgb(0xf8fafc)
                        };
                        let border = if active {
                            crate::ui_kit::ACCENT
                        } else if resp.hovered() {
                            crate::ui_kit::ACCENT.gamma_multiply(0.55)
                        } else {
                            crate::ui_kit::BORDER
                        };
                        let p = ui.painter();
                        p.rect_filled(rect, 8.0, bg);
                        p.rect_stroke(rect, 8.0, Stroke::new(if active { 1.6_f32 } else { 1.0_f32 }, border), StrokeKind::Inside);

                        let ic_center = Pos2::new(rect.center().x, rect.top() + 26.0);
                        let special_tag = match it.special {
                            SpecialCard::None => 0,
                            SpecialCard::Breadboard => 1,
                            SpecialCard::FpgaDe2 => 2,
                            SpecialCard::FpgaDe10 => 3,
                            SpecialCard::ArduinoUno => 4,
                            SpecialCard::ArduinoNano => 5,
                            SpecialCard::ArduinoMega => 6,
                            SpecialCard::L298n => 7,
                            SpecialCard::Motor => 8,
                            SpecialCard::Servo => 12,
                            SpecialCard::Hcsr04 => 13,
                            SpecialCard::Vom => 14,
                            SpecialCard::Scope => 9,
                            SpecialCard::SupplyBench => 10,
                            SpecialCard::GenBench => 11,
                        };
                        let ic_pins = it.ic.as_deref().and_then(|k| self.lib.get(k)).map(|ic| ic.n_pins()).unwrap_or(0);
                        Self::paint_drawer_thumb(
                            p,
                            ic_center,
                            it.tool,
                            it.ic.as_deref(),
                            ic_pins,
                            special_tag,
                            self.led_color,
                        );

                        p.text(
                            Pos2::new(rect.center().x, rect.top() + 56.0),
                            Align2::CENTER_CENTER,
                            &it.label,
                            FontId::proportional(12.5),
                            if active { crate::ui_kit::ACCENT } else { crate::ui_kit::TEXT },
                        );
                        let sub_short: String = if it.sub.chars().count() > 20 {
                            format!("{}…", it.sub.chars().take(19).collect::<String>())
                        } else {
                            it.sub.clone()
                        };
                        p.text(
                            Pos2::new(rect.center().x, rect.top() + 72.0),
                            Align2::CENTER_CENTER,
                            sub_short,
                            FontId::proportional(10.5),
                            crate::ui_kit::MUTED,
                        );

                        resp = resp.on_hover_text(format!("{} — {}\nBấm để chọn hoặc kéo thả lên bàn mạch", it.label, it.sub));
                        match it.special {
                            SpecialCard::Breadboard => {
                                if resp.drag_started() {
                                    self.palette_drag_bb = true;
                                }
                                if resp.clicked() {
                                    if self.is_board_hidden(0) {
                                        self.set_board_hidden(0, false);
                                        self.main_board_offset = Vec2::ZERO;
                                        self.status = "Đã đặt Breadboard #1 lên bàn.".into();
                                    } else {
                                        self.board_offset = Vec2::ZERO;
                                        self.status = "Đã đưa breadboard về giữa bàn.".into();
                                    }
                                }
                            }
                            SpecialCard::FpgaDe2 | SpecialCard::FpgaDe10 => {
                                let kind = if it.special == SpecialCard::FpgaDe10 {
                                    BoardKind::De10
                                } else {
                                    BoardKind::De2
                                };
                                if resp.drag_started() {
                                    self.palette_drag_fpga = Some(kind);
                                }
                                if resp.clicked() {
                                    self.add_fpga(kind, None);
                                }
                            }
                            SpecialCard::ArduinoUno | SpecialCard::ArduinoNano | SpecialCard::ArduinoMega => {
                                let akind = match it.special {
                                    SpecialCard::ArduinoNano => crate::uno_view::ArduinoKind::Nano,
                                    SpecialCard::ArduinoMega => crate::uno_view::ArduinoKind::Mega,
                                    _ => crate::uno_view::ArduinoKind::Uno,
                                };
                                if resp.drag_started() {
                                    self.palette_drag_uno = Some(akind);
                                }
                                if resp.clicked() {
                                    self.add_uno(akind, None);
                                }
                            }
                            SpecialCard::L298n => {
                                if resp.drag_started() { self.palette_drag_l298n = true; }
                                if resp.clicked() && self.l298n_boards.len() < 8 {
                                    let k = self.l298n_boards.len() as f32;
                                    self.l298n_boards.push(Vec2::new(260.0 + k * 24.0, 260.0));
                                    self.status = format!("Đã đặt Module L298N #{}.", self.l298n_boards.len());
                                }
                            }
                            SpecialCard::Motor => {
                                if resp.drag_started() { self.palette_drag_motor = true; }
                                if resp.clicked() && self.motors.len() < 8 {
                                    let k = self.motors.len() as f32;
                                    self.motors.push((Vec2::new(500.0 + k * 24.0, 260.0), 0.0));
                                    self.status = format!("Đã đặt Động cơ DC #{}.", self.motors.len());
                                }
                            }
                            SpecialCard::Servo => {
                                if resp.drag_started() { self.palette_drag_servo = true; }
                                if resp.clicked() && self.servos.len() < 8 {
                                    let k = self.servos.len() as f32;
                                    self.servos.push((Vec2::new(500.0 + k * 24.0, 260.0), 90.0));
                                    self.status = format!("Đã đặt Servo SG90 #{}.", self.servos.len());
                                }
                            }
                            SpecialCard::Hcsr04 => {
                                if resp.drag_started() { self.palette_drag_hcsr04 = true; }
                                if resp.clicked() && self.hcsr04s.len() < 8 {
                                    let k = self.hcsr04s.len() as f32;
                                    self.hcsr04s.push((Vec2::new(520.0 + k * 24.0, 260.0), 25.0));
                                    self.status = format!("Đã đặt Cảm biến HC-SR04 #{}.", self.hcsr04s.len());
                                }
                            }
                            SpecialCard::Vom => {
                                if resp.drag_started() { self.palette_drag_vom = true; }
                                if resp.clicked() && self.voms.len() < 8 {
                                    let k = self.voms.len() as f32;
                                    self.voms.push((Vec2::new(560.0 + k * 24.0, 260.0), true, 0));
                                    self.status = format!("Đã đặt VOM #{}.", self.voms.len());
                                }
                            }
                            SpecialCard::Scope => {
                                if resp.drag_started() { self.palette_drag_scope = true; }
                                if resp.clicked() && self.scopes.len() < 8 {
                                    let k = self.scopes.len() as f32;
                                    self.scopes.push(ScopeBench::new(Vec2::new(260.0 + k * 28.0, 260.0)));
                                    self.dirty_sol = true;
                                    self.status = format!("Đã đặt Máy hiện sóng #{}.", self.scopes.len());
                                }
                            }
                            SpecialCard::SupplyBench => {
                                if resp.drag_started() { self.palette_drag_supply = true; }
                                if resp.clicked() && self.supplies_bench.len() < 8 {
                                    let k = self.supplies_bench.len() as f32;
                                    self.supplies_bench.push(SupplyBench::new(Vec2::new(20.0 + k * 28.0, 260.0)));
                                    self.dirty_sol = true;
                                    self.status = format!("Đã đặt Nguồn DC #{}.", self.supplies_bench.len());
                                }
                            }
                            SpecialCard::GenBench => {
                                if resp.drag_started() { self.palette_drag_gen = true; }
                                if resp.clicked() && self.gens_bench.len() < 8 {
                                    let k = self.gens_bench.len() as f32;
                                    self.gens_bench.push(GenBench::new(Vec2::new(295.0 + k * 28.0, 260.0)));
                                    self.dirty_sol = true;
                                    self.status = format!("Đã đặt Máy phát xung #{}.", self.gens_bench.len());
                                }
                            }
                            SpecialCard::None => {
                                let apply = |bb: &mut Bb| {
                                    bb.tool = it.tool;
                                    bb.pending = None;
                                    if matches!(it.tool, Tool::Lcd | Tool::Lcd2004) {
                                        bb.lcd_color = LcdColor::Green;
                                    } else if matches!(it.tool, Tool::LcdI2c | Tool::Lcd2004I2c) {
                                        bb.lcd_color = LcdColor::Blue;
                                    }
                                    if let Some(ic) = &it.ic {
                                        bb.ic_kind = ic.clone();
                                    }
                                };
                                if Self::is_draggable_tool(it.tool) && resp.drag_started() {
                                    apply(self);
                                    self.palette_drag = Some(it.tool);
                                }
                                if resp.clicked() {
                                    apply(self);
                                }
                            }
                        }
                    }
                });
                ui.add_space(gap);
            }
        });
    }

    fn paint_drawer_thumb(
        p: &egui::Painter,
        c: Pos2,
        tool: Tool,
        ic: Option<&str>,
        ic_pins: usize,
        special_tag: u8,
        led_color: LedColor,
    ) {
        let pin_col = Color32::from_rgb(175, 180, 188);
        match special_tag {
            1 => {
                // Breadboard 830
                let r = Rect::from_center_size(c, Vec2::new(42.0, 24.0));
                p.rect_filled(r, 3.0, Color32::from_rgb(242, 242, 238));
                p.rect_stroke(r, 3.0, Stroke::new(1.0_f32, crate::ui_kit::BORDER), StrokeKind::Inside);
                p.line_segment([Pos2::new(r.left() + 3.0, r.top() + 4.0), Pos2::new(r.right() - 3.0, r.top() + 4.0)], Stroke::new(1.1_f32, Color32::from_rgb(220, 60, 60)));
                p.line_segment([Pos2::new(r.left() + 3.0, r.bottom() - 4.0), Pos2::new(r.right() - 3.0, r.bottom() - 4.0)], Stroke::new(1.1_f32, Color32::from_rgb(60, 120, 220)));
                p.line_segment([Pos2::new(r.left() + 3.0, c.y), Pos2::new(r.right() - 3.0, c.y)], Stroke::new(1.2_f32, Color32::from_rgb(212, 212, 206)));
                for ix in 0..7 {
                    let x = r.left() + 6.0 + ix as f32 * 5.0;
                    p.circle_filled(Pos2::new(x, c.y - 3.5), 0.7, Color32::from_gray(110));
                    p.circle_filled(Pos2::new(x, c.y + 3.5), 0.7, Color32::from_gray(110));
                }
                return;
            }
            2 | 3 => {
                // Kit FPGA DE2 (xanh dương đậm) / DE10 (xanh lá đậm)
                let is_de10 = special_tag == 3;
                let r = Rect::from_center_size(c, Vec2::new(40.0, 26.0));
                let pcb_c = if is_de10 { Color32::from_rgb(25, 58, 45) } else { Color32::from_rgb(32, 58, 82) };
                let border_c = if is_de10 { Color32::from_rgb(70, 130, 100) } else { Color32::from_rgb(78, 114, 146) };
                p.rect_filled(r, 3.0, pcb_c);
                p.rect_stroke(r, 3.0, Stroke::new(1.0_f32, border_c), StrokeKind::Inside);
                // Chip FPGA chính giữa
                p.rect_filled(Rect::from_center_size(c + Vec2::new(-2.0, -1.0), Vec2::splat(11.0)), 1.5, Color32::from_rgb(32, 36, 42));
                // Thanh GPIO bên phải
                p.rect_filled(Rect::from_center_size(Pos2::new(r.right() - 4.5, c.y), Vec2::new(3.5, 16.0)), 0.8, Color32::from_rgb(20, 24, 28));
                // Hàng LED & công tắc phía dưới
                for i in 0..5 {
                    p.circle_filled(Pos2::new(r.left() + 6.0 + i as f32 * 4.2, r.bottom() - 4.2), 1.0, Color32::from_rgb(235, 70, 60));
                }
                // 7-seg nhỏ góc trên trái
                p.rect_filled(Rect::from_min_size(Pos2::new(r.left() + 3.5, r.top() + 3.5), Vec2::new(7.0, 5.0)), 0.8, Color32::from_rgb(20, 22, 26));
                return;
            }
            4 | 6 => {
                // Arduino Uno / Mega
                let is_mega = special_tag == 6;
                let w = if is_mega { 44.0 } else { 38.0 };
                let r = Rect::from_center_size(c + Vec2::new(2.0, 0.0), Vec2::new(w, 25.0));
                p.rect_filled(r, 3.0, Color32::from_rgb(0x2c, 0x62, 0x94));
                p.rect_stroke(r, 3.0, Stroke::new(1.0_f32, Color32::from_rgb(0x1d, 0x45, 0x6b)), StrokeKind::Inside);
                // Cổng USB bạc (trên trái) & Jack nguồn đen (dưới trái)
                p.rect_filled(Rect::from_center_size(Pos2::new(r.left() - 1.5, r.top() + 6.5), Vec2::new(7.5, 6.0)), 1.0, Color32::from_rgb(212, 216, 220));
                p.rect_filled(Rect::from_center_size(Pos2::new(r.left() - 0.5, r.bottom() - 6.0), Vec2::new(6.0, 5.0)), 1.0, Color32::from_rgb(44, 48, 54));
                // Header chân cắm trên & dưới
                p.rect_filled(Rect::from_center_size(Pos2::new(r.center().x + 2.0, r.top() + 2.5), Vec2::new(w - 14.0, 2.5)), 0.5, Color32::from_rgb(32, 35, 40));
                p.rect_filled(Rect::from_center_size(Pos2::new(r.center().x + 3.0, r.bottom() - 2.5), Vec2::new(w - 16.0, 2.5)), 0.5, Color32::from_rgb(32, 35, 40));
                // Chip vi điều khiển
                if is_mega {
                    p.rect_filled(Rect::from_center_size(r.center() + Vec2::new(2.0, 0.0), Vec2::splat(9.0)), 1.0, Color32::from_rgb(38, 42, 48));
                    p.rect_filled(Rect::from_center_size(Pos2::new(r.right() - 2.5, r.center().y), Vec2::new(2.5, 14.0)), 0.5, Color32::from_rgb(32, 35, 40));
                } else {
                    p.rect_filled(Rect::from_center_size(r.center() + Vec2::new(4.0, 3.0), Vec2::new(15.0, 5.0)), 1.0, Color32::from_rgb(38, 42, 48));
                }
                return;
            }
            5 => {
                // Arduino Nano
                let r = Rect::from_center_size(c + Vec2::new(1.5, 0.0), Vec2::new(36.0, 16.0));
                p.rect_filled(r, 2.5, Color32::from_rgb(0x1c, 0x5c, 0x94));
                p.rect_stroke(r, 2.5, Stroke::new(1.0_f32, Color32::from_rgb(0x12, 0x3e, 0x66)), StrokeKind::Inside);
                // Cổng mini-USB bạc bên trái
                p.rect_filled(Rect::from_center_size(Pos2::new(r.left() - 1.5, c.y), Vec2::new(6.0, 7.0)), 1.0, Color32::from_rgb(212, 216, 220));
                // Chip chính giữa
                p.rect_filled(Rect::from_center_size(c + Vec2::new(2.0, 0.0), Vec2::splat(7.5)), 1.0, Color32::from_rgb(38, 42, 48));
                // Hàng chân 2 bên
                for i in 0..8 {
                    let x = r.left() + 5.5 + i as f32 * 3.8;
                    p.circle_filled(Pos2::new(x, r.top() + 2.0), 0.9, Color32::from_rgb(208, 194, 134));
                    p.circle_filled(Pos2::new(x, r.bottom() - 2.0), 0.9, Color32::from_rgb(208, 194, 134));
                }
                return;
            }
            7 => {
                // Module L298N
                let r = Rect::from_center_size(c, Vec2::new(28.0, 27.0));
                p.rect_filled(r, 2.5, Color32::from_rgb(0xa8, 0x20, 0x1a));
                p.rect_stroke(r, 2.5, Stroke::new(1.0_f32, Color32::from_rgb(0x78, 0x14, 0x10)), StrokeKind::Inside);
                // Tản nhiệt đen trên cùng
                p.rect_filled(Rect::from_center_size(Pos2::new(c.x, r.top() + 6.0), Vec2::new(15.0, 8.0)), 1.0, Color32::from_rgb(40, 43, 48));
                // Domino xanh dương trái, phải, dưới
                p.rect_filled(Rect::from_center_size(Pos2::new(r.left() + 3.0, c.y + 2.0), Vec2::new(4.5, 7.5)), 0.8, Color32::from_rgb(0x2d, 0x78, 0xc4));
                p.rect_filled(Rect::from_center_size(Pos2::new(r.right() - 3.0, c.y + 2.0), Vec2::new(4.5, 7.5)), 0.8, Color32::from_rgb(0x2d, 0x78, 0xc4));
                p.rect_filled(Rect::from_center_size(Pos2::new(r.left() + 7.5, r.bottom() - 3.0), Vec2::new(9.0, 4.2)), 0.8, Color32::from_rgb(0x2d, 0x78, 0xc4));
                // Tụ tròn bạc
                p.circle_filled(c + Vec2::new(-3.0, 2.5), 2.3, Color32::from_rgb(212, 216, 220));
                p.circle_filled(c + Vec2::new(4.0, 4.0), 2.3, Color32::from_rgb(212, 216, 220));
                return;
            }
            8 => {
                // Động cơ DC (hộp số vàng + thân bạc + trục trắng)
                // Trục trắng ngang
                p.rect_filled(Rect::from_center_size(c + Vec2::new(-8.0, 0.0), Vec2::new(5.0, 14.0)), 1.5, Color32::from_rgb(232, 235, 240));
                // Hộp số vàng
                let gear = Rect::from_center_size(c + Vec2::new(-5.0, 0.0), Vec2::new(16.0, 12.0));
                p.rect_filled(gear, 2.0, Color32::from_rgb(0xe6, 0xd6, 0x3c));
                p.rect_stroke(gear, 2.0, Stroke::new(0.9_f32, Color32::from_rgb(0xb8, 0xa6, 0x24)), StrokeKind::Inside);
                // Đĩa quay trắng trên hộp số
                p.circle_filled(gear.center() + Vec2::new(-1.0, 0.0), 3.6, Color32::from_rgb(245, 246, 248));
                p.circle_stroke(gear.center() + Vec2::new(-1.0, 0.0), 3.6, Stroke::new(0.8_f32, Color32::from_rgb(136, 142, 150)));
                // Thân motor bạc + nắp đen
                p.rect_filled(Rect::from_center_size(c + Vec2::new(8.5, 0.0), Vec2::new(11.0, 9.5)), 1.0, Color32::from_rgb(216, 220, 226));
                p.rect_filled(Rect::from_center_size(c + Vec2::new(15.0, 0.0), Vec2::new(3.5, 9.5)), 1.0, Color32::from_rgb(44, 48, 54));
                return;
            }
            9 => {
                // Máy hiện sóng (vỏ xám sáng + màn hình đen + sóng)
                let r = Rect::from_center_size(c, Vec2::new(42.0, 26.0));
                p.rect_filled(r, 3.0, Color32::from_rgb(228, 232, 238));
                p.rect_stroke(r, 3.0, Stroke::new(1.0_f32, Color32::from_rgb(130, 140, 152)), StrokeKind::Inside);
                let scr = Rect::from_min_size(Pos2::new(r.left() + 3.0, r.top() + 3.5), Vec2::new(24.0, 19.0));
                p.rect_filled(scr, 1.5, Color32::from_rgb(12, 16, 22));
                // Sóng vàng
                let pts = [
                    Pos2::new(scr.left() + 2.0, scr.center().y),
                    Pos2::new(scr.left() + 6.0, scr.top() + 4.0),
                    Pos2::new(scr.left() + 12.0, scr.bottom() - 4.0),
                    Pos2::new(scr.left() + 18.0, scr.top() + 4.0),
                    Pos2::new(scr.right() - 2.0, scr.center().y),
                ];
                p.add(egui::Shape::line(pts.to_vec(), Stroke::new(1.3_f32, Color32::from_rgb(245, 200, 75))));
                // Núm vặn bên phải
                p.circle_filled(Pos2::new(r.right() - 7.5, r.top() + 8.0), 2.5, Color32::from_rgb(90, 98, 110));
                p.circle_filled(Pos2::new(r.right() - 7.5, r.bottom() - 8.0), 2.5, Color32::from_rgb(90, 98, 110));
                return;
            }
            10 => {
                // Nguồn DC (vỏ xám sáng + OLED xanh ngọc + 2 cọc +/-)
                let r = Rect::from_center_size(c, Vec2::new(42.0, 26.0));
                p.rect_filled(r, 3.0, Color32::from_rgb(228, 232, 238));
                p.rect_stroke(r, 3.0, Stroke::new(1.0_f32, Color32::from_rgb(130, 140, 152)), StrokeKind::Inside);
                let scr = Rect::from_min_size(Pos2::new(r.left() + 3.0, r.top() + 4.0), Vec2::new(22.0, 18.0));
                p.rect_filled(scr, 1.5, Color32::from_rgb(12, 16, 22));
                p.text(scr.center(), Align2::CENTER_CENTER, "5V", FontId::monospace(8.5), Color32::from_rgb(45, 212, 191));
                p.circle_filled(Pos2::new(r.right() - 9.0, r.bottom() - 6.5), 2.4, Color32::from_rgb(215, 50, 50));
                p.circle_filled(Pos2::new(r.right() - 4.0, r.bottom() - 6.5), 2.4, Color32::from_rgb(35, 38, 44));
                return;
            }
            11 => {
                // Máy phát xung (vỏ xám sáng + OLED vàng + sóng vuông)
                let r = Rect::from_center_size(c, Vec2::new(42.0, 26.0));
                p.rect_filled(r, 3.0, Color32::from_rgb(228, 232, 238));
                p.rect_stroke(r, 3.0, Stroke::new(1.0_f32, Color32::from_rgb(130, 140, 152)), StrokeKind::Inside);
                let scr = Rect::from_min_size(Pos2::new(r.left() + 3.0, r.top() + 4.0), Vec2::new(24.0, 18.0));
                p.rect_filled(scr, 1.5, Color32::from_rgb(12, 16, 22));
                let pts = [
                    Pos2::new(scr.left() + 3.0, scr.center().y + 3.0),
                    Pos2::new(scr.left() + 3.0, scr.center().y - 3.0),
                    Pos2::new(scr.left() + 10.0, scr.center().y - 3.0),
                    Pos2::new(scr.left() + 10.0, scr.center().y + 3.0),
                    Pos2::new(scr.left() + 17.0, scr.center().y + 3.0),
                    Pos2::new(scr.left() + 17.0, scr.center().y - 3.0),
                    Pos2::new(scr.right() - 3.0, scr.center().y - 3.0),
                ];
                p.add(egui::Shape::line(pts.to_vec(), Stroke::new(1.3_f32, Color32::from_rgb(245, 200, 75))));
                p.circle_filled(Pos2::new(r.right() - 7.5, r.top() + 8.5), 2.4, Color32::from_rgb(235, 140, 45));
                p.circle_filled(Pos2::new(r.right() - 7.5, r.bottom() - 6.5), 2.4, Color32::from_rgb(35, 38, 44));
                return;
            }
            12 => {
                // Servo SG90 (thân xanh dương + cần trắng chữ thập)
                let body = Rect::from_center_size(c + Vec2::new(-3.0, 0.0), Vec2::new(22.0, 14.0));
                p.rect_filled(body, 2.0, Color32::from_rgb(0x46, 0x78, 0xb0));
                p.rect_stroke(body, 2.0, Stroke::new(0.9_f32, Color32::from_rgb(0x30, 0x58, 0x86)), StrokeKind::Inside);
                let hc = c + Vec2::new(-1.0, 0.0);
                p.rect_filled(Rect::from_center_size(hc, Vec2::new(16.0, 3.5)), 1.5, Color32::from_rgb(0xec, 0xee, 0xf2));
                p.rect_filled(Rect::from_center_size(hc, Vec2::new(3.5, 14.0)), 1.5, Color32::from_rgb(0xec, 0xee, 0xf2));
                p.circle_filled(hc, 2.4, Color32::from_rgb(0xd8, 0xdc, 0xe2));
                p.rect_filled(Rect::from_center_size(c + Vec2::new(13.0, 0.0), Vec2::new(6.0, 8.0)), 1.0, Color32::from_rgb(0x24, 0x26, 0x29));
                return;
            }
            13 => {
                // HC-SR04 (PCB xanh đậm + 2 mắt siêu âm bạc)
                let r = Rect::from_center_size(c, Vec2::new(40.0, 22.0));
                p.rect_filled(r, 2.5, Color32::from_rgb(0x18, 0x35, 0x63));
                p.rect_stroke(r, 2.5, Stroke::new(1.0_f32, Color32::from_rgb(0x0f, 0x22, 0x42)), StrokeKind::Inside);
                for dx in [-10.5_f32, 10.5_f32] {
                    let mc = c + Vec2::new(dx, 0.0);
                    p.circle_filled(mc, 7.2, Color32::from_rgb(0xd4, 0xd6, 0xd9));
                    p.circle_filled(mc, 5.2, Color32::from_rgb(0x9e, 0x9e, 0x36));
                    p.circle_filled(mc, 3.6, Color32::from_rgb(0x88, 0x8a, 0x8e));
                }
                for i in 0..4 {
                    p.line_segment(
                        [Pos2::new(c.x - 4.5 + i as f32 * 3.0, r.bottom()), Pos2::new(c.x - 4.5 + i as f32 * 3.0, r.bottom() + 4.0)],
                        Stroke::new(1.2_f32, Color32::from_rgb(0xc8, 0xcc, 0xd2)),
                    );
                }
                return;
            }
            14 => {
                // VOM (Đồng hồ vạn năng True RMS)
                let r = Rect::from_center_size(c, Vec2::new(24.0, 36.0));
                p.rect_filled(r, 3.0, Color32::from_rgb(0xe2, 0xa4, 0x1e));
                p.rect_stroke(r, 3.0, Stroke::new(1.0_f32, Color32::from_rgb(0x9c, 0x6d, 0x0b)), StrokeKind::Inside);
                let face = r.shrink(2.0);
                p.rect_filled(face, 2.0, Color32::from_rgb(0x22, 0x25, 0x2b));
                let lcd = Rect::from_min_size(r.min + Vec2::new(4.0, 4.5), Vec2::new(16.0, 10.0));
                p.rect_filled(lcd, 1.5, Color32::from_rgb(0xc2, 0xd1, 0xb8));
                p.rect_filled(Rect::from_min_size(r.min + Vec2::new(4.0, 16.5), Vec2::new(7.5, 3.2)), 1.0, Color32::from_rgb(0x2e, 0x76, 0xd4));
                p.rect_filled(Rect::from_center_size(r.min + Vec2::new(12.0, 23.0), Vec2::new(5.5, 4.2)), 1.2, Color32::from_rgb(0xc8, 0x2e, 0x24));
                for (dx, col) in [(-5.5_f32, Color32::from_rgb(0xd4, 0x36, 0x2c)), (0.0_f32, Color32::from_rgb(0xd8, 0xdc, 0xe2)), (5.5_f32, Color32::from_rgb(0xd4, 0x36, 0x2c))] {
                    p.circle_filled(Pos2::new(c.x + dx, r.bottom() - 4.5), 2.0, col);
                    p.circle_filled(Pos2::new(c.x + dx, r.bottom() - 4.5), 0.9, Color32::from_rgb(0x16, 0x18, 0x1c));
                }
                return;
            }
            _ => {}
        }

        if ic.is_some() {
            if ic_pins == 3 {
                // 3-pin regulator (LM7805 / AMS1117): tản nhiệt bạc + thân đen + 3 chân
                for dx in [-6.0_f32, 0.0, 6.0] {
                    p.line_segment([c + Vec2::new(dx, 3.0), c + Vec2::new(dx, 12.0)], Stroke::new(1.8_f32, pin_col));
                }
                let tab = Rect::from_center_size(c + Vec2::new(0.0, -7.5), Vec2::new(18.0, 8.0));
                p.rect_filled(tab, 1.5, Color32::from_rgb(175, 182, 190));
                p.circle_filled(tab.center(), 2.1, Color32::from_rgb(30, 34, 40));
                let body = Rect::from_center_size(c + Vec2::new(0.0, -1.0), Vec2::new(20.0, 10.0));
                p.rect_filled(body, 1.5, Color32::from_rgb(36, 39, 44));
                return;
            }
            // DIP IC: thân đen + chân kim loại 2 hàng + khuyết bên trái
            for i in 0..5 {
                let x = c.x - 12.0 + i as f32 * 6.0;
                p.line_segment([Pos2::new(x, c.y - 11.0), Pos2::new(x, c.y + 11.0)], Stroke::new(1.8_f32, pin_col));
            }
            let r = Rect::from_center_size(c, Vec2::new(34.0, 16.0));
            p.rect_filled(r, 2.0, Color32::from_rgb(38, 42, 48));
            p.rect_stroke(r, 2.0, Stroke::new(1.0_f32, Color32::from_rgb(80, 86, 96)), StrokeKind::Inside);
            p.with_clip_rect(r).circle_filled(Pos2::new(r.left(), c.y), 2.5, Color32::from_rgb(20, 22, 26));
            p.text(c, Align2::CENTER_CENTER, "IC", FontId::monospace(9.5), Color32::from_gray(225));
            return;
        }

        match tool {
            Tool::Resistor => {
                // Thân điện trở màu be + 2 chân + 4 vòng màu
                p.line_segment([c - Vec2::new(18.0, 0.0), c + Vec2::new(18.0, 0.0)], Stroke::new(2.0_f32, pin_col));
                let r_col = Color32::from_rgb(218, 192, 144);
                let r_edge = Self::darker(r_col, 0.72);
                p.line_segment([c - Vec2::new(10.0, 0.0), c + Vec2::new(10.0, 0.0)], Stroke::new(8.2_f32, r_edge));
                p.line_segment([c - Vec2::new(10.0, 0.0), c + Vec2::new(10.0, 0.0)], Stroke::new(6.8_f32, r_col));
                for end in [-7.5_f32, 7.5] {
                    p.circle_filled(c + Vec2::new(end, 0.0), 4.6, r_edge);
                    p.circle_filled(c + Vec2::new(end, 0.0), 3.9, r_col);
                }
                for (dx, col) in [
                    (-6.5_f32, Color32::from_rgb(205, 32, 32)),
                    (-2.2, Color32::from_rgb(205, 32, 32)),
                    (2.2, Color32::from_rgb(130, 72, 32)),
                    (6.5, Color32::from_rgb(212, 175, 55)),
                ] {
                    p.line_segment([c + Vec2::new(dx, -3.5), c + Vec2::new(dx, 3.5)], Stroke::new(2.0_f32, col));
                }
            }
            Tool::CapNonPol => {
                // Tụ gốm xanh giọt nước + 2 chân
                p.line_segment([c + Vec2::new(-3.5, 1.0), c + Vec2::new(-3.5, 12.0)], Stroke::new(1.8_f32, pin_col));
                p.line_segment([c + Vec2::new(3.5, 1.0), c + Vec2::new(3.5, 12.0)], Stroke::new(1.8_f32, pin_col));
                let blue = Color32::from_rgb(44, 86, 158);
                let rim = Self::darker(blue, 0.72);
                p.circle_filled(c + Vec2::new(0.0, -3.5), 7.2, rim);
                p.circle_filled(c + Vec2::new(0.0, -3.5), 6.4, blue);
                p.rect_filled(Rect::from_center_size(c + Vec2::new(0.0, 0.5), Vec2::new(10.0, 5.5)), 2.2, blue);
                p.circle_filled(c + Vec2::new(-2.2, -5.8), 1.6, Color32::from_rgba_unmultiplied(255, 255, 255, 140));
            }
            Tool::CapPol => {
                // Tụ hóa đen + vạch xám âm + nắp bạc + 2 chân
                p.line_segment([c + Vec2::new(-3.8, 4.0), c + Vec2::new(-3.8, 12.5)], Stroke::new(1.8_f32, pin_col));
                p.line_segment([c + Vec2::new(3.8, 4.0), c + Vec2::new(3.8, 12.5)], Stroke::new(1.8_f32, pin_col));
                p.rect_filled(Rect::from_center_size(c + Vec2::new(0.0, -1.5), Vec2::new(13.5, 15.0)), 2.5, Color32::from_rgb(40, 41, 45));
                p.rect_filled(Rect::from_center_size(c + Vec2::new(3.8, -1.5), Vec2::new(3.0, 13.0)), 0.5, Color32::from_rgb(142, 145, 152));
                p.circle_filled(c + Vec2::new(0.0, -8.5), 5.0, Color32::from_rgb(202, 204, 208));
            }
            Tool::Diode | Tool::Zener => {
                // Diode nằm ngang giống trên mạch
                let is_zener = matches!(tool, Tool::Zener);
                let body_c = if is_zener { Color32::from_rgb(228, 128, 56) } else { Color32::from_rgb(48, 50, 54) };
                let band_c = if is_zener { Color32::from_rgb(42, 44, 48) } else { Color32::from_rgb(176, 182, 190) };
                p.line_segment([c - Vec2::new(18.0, 0.0), c + Vec2::new(18.0, 0.0)], Stroke::new(2.0_f32, pin_col));
                p.rect_filled(Rect::from_center_size(c, Vec2::new(18.0, 8.5)), 1.5, body_c);
                p.rect_filled(Rect::from_center_size(c + Vec2::new(5.0, 0.0), Vec2::new(3.2, 8.3)), 0.0, band_c);
            }
            Tool::Led => {
                // LED có đế, thân trụ, vòm tròn và 2 chân kim loại
                p.line_segment([c + Vec2::new(-3.2, 4.0), c + Vec2::new(-3.2, 12.5)], Stroke::new(1.8_f32, pin_col));
                p.line_segment([c + Vec2::new(3.2, 4.0), c + Vec2::new(3.2, 11.0)], Stroke::new(1.8_f32, Color32::from_rgb(155, 160, 168)));
                let base_c = Self::led_rgb(led_color);
                let rim = Self::darker(base_c, 0.58);
                p.rect_filled(Rect::from_center_size(c + Vec2::new(0.0, 3.0), Vec2::new(14.0, 3.5)), 1.2, rim);
                p.rect_filled(Rect::from_center_size(c + Vec2::new(0.0, -1.5), Vec2::new(11.6, 8.0)), 1.0, base_c);
                p.circle_filled(c + Vec2::new(0.0, -5.5), 5.8, base_c);
                p.circle_filled(c + Vec2::new(-2.0, -6.8), 1.5, Color32::from_rgba_unmultiplied(255, 255, 255, 165));
            }
            Tool::Button => {
                // Nút nhấn thân vuông bạc + nút tròn đen giữa + 4 chân góc
                for (dx, dy) in [(-11.0, -6.0), (11.0, -6.0), (-11.0, 6.0), (11.0, 6.0)] {
                    p.line_segment([c + Vec2::new(dx * 0.7, dy), c + Vec2::new(dx, dy)], Stroke::new(1.8_f32, pin_col));
                }
                let r = Rect::from_center_size(c, Vec2::splat(19.0));
                p.rect_filled(r, 2.5, Color32::from_rgb(196, 200, 204));
                p.rect_stroke(r, 2.5, Stroke::new(1.0_f32, Color32::from_rgb(120, 126, 138)), StrokeKind::Inside);
                p.circle_filled(c, 5.5, Color32::from_rgb(26, 30, 34));
            }
            Tool::Pot => {
                // Biến trở: viền xanh đậm + núm xanh nhạt + vạch chỉ + 3 chân
                for dx in [-6.0_f32, 0.0, 6.0] {
                    p.line_segment([c + Vec2::new(dx, 5.0), c + Vec2::new(dx, 13.0)], Stroke::new(1.8_f32, pin_col));
                }
                let center = c + Vec2::new(0.0, -2.0);
                p.circle_filled(center, 10.5, Color32::from_rgb(44, 58, 72));
                p.circle_filled(center, 7.2, Color32::from_rgb(112, 152, 198));
                p.line_segment([center, center + Vec2::new(4.5, -4.5)], Stroke::new(2.0_f32, Color32::from_rgb(30, 36, 42)));
            }
            Tool::Dip => {
                // DIP Switch xanh dương + 4 thanh gạt trắng
                let r = Rect::from_center_size(c, Vec2::new(28.0, 17.0));
                p.rect_filled(r, 2.5, Color32::from_rgb(47, 111, 181));
                p.rect_stroke(r, 2.5, Stroke::new(1.0_f32, Color32::from_rgb(30, 76, 128)), StrokeKind::Inside);
                for i in 0..4 {
                    let x = c.x - 8.4 + i as f32 * 5.6;
                    let slot = Rect::from_center_size(Pos2::new(x, c.y), Vec2::new(3.2, 9.5));
                    p.rect_filled(slot, 0.8, Color32::from_rgb(138, 174, 212));
                    let ky = if i % 2 == 0 { slot.top() + 2.5 } else { slot.bottom() - 2.5 };
                    p.rect_filled(Rect::from_center_size(Pos2::new(x, ky), Vec2::new(2.6, 3.8)), 0.8, Color32::WHITE);
                }
            }
            Tool::Wire => {
                // Dây nối cong màu đỏ + 2 đầu chân cắm
                let pa = c + Vec2::new(-14.0, 7.0);
                let pb = c + Vec2::new(14.0, 7.0);
                let mid = c + Vec2::new(0.0, -11.0);
                let pts: Vec<Pos2> = (0..=10)
                    .map(|k| {
                        let t = k as f32 / 10.0;
                        let u1 = 1.0 - t;
                        Pos2::new(
                            u1 * u1 * pa.x + 2.0 * u1 * t * mid.x + t * t * pb.x,
                            u1 * u1 * pa.y + 2.0 * u1 * t * mid.y + t * t * pb.y,
                        )
                    })
                    .collect();
                p.add(egui::Shape::line(pts.clone(), Stroke::new(4.2_f32, Color32::from_rgb(120, 30, 30))));
                p.add(egui::Shape::line(pts, Stroke::new(2.6_f32, Color32::from_rgb(225, 65, 65))));
                p.circle_filled(pa, 2.0, pin_col);
                p.circle_filled(pb, 2.0, pin_col);
            }
            Tool::SevenSeg => {
                // LED 7 đoạn nền đen + 7 thanh đỏ
                let r = Rect::from_center_size(c, Vec2::new(18.0, 24.0));
                p.rect_filled(r, 2.5, Color32::from_rgb(28, 31, 36));
                p.rect_stroke(r, 2.5, Stroke::new(1.0_f32, Color32::from_rgb(68, 74, 84)), StrokeKind::Inside);
                Self::paint_seven_seg_face(p, c, 15.0, 20.0, 0, LedColor::Red, 1.0, [1.0; 8]);
            }
            Tool::Lcd => {
                // LCD 16x2: bo xanh lá + khung đen + màn hình xanh lá mạ + hàng chân trên
                let r = Rect::from_center_size(c, Vec2::new(40.0, 22.0));
                p.rect_filled(r, 2.5, Color32::from_rgb(92, 148, 96));
                p.rect_stroke(r, 2.5, Stroke::new(1.0_f32, Color32::from_rgb(62, 108, 66)), StrokeKind::Inside);
                let bezel = Rect::from_center_size(c + Vec2::new(0.0, 1.5), Vec2::new(33.0, 13.5));
                p.rect_filled(bezel, 1.5, Color32::from_rgb(42, 46, 50));
                p.rect_filled(bezel.shrink(2.0), 1.0, Color32::from_rgb(122, 174, 58));
                for i in 0..8 {
                    p.circle_filled(Pos2::new(r.left() + 6.0 + i as f32 * 4.0, r.top() + 2.2), 0.9, Color32::from_rgb(208, 194, 134));
                }
            }
            Tool::LcdI2c => {
                let r = Rect::from_center_size(c, Vec2::new(40.0, 22.0));
                p.rect_filled(r, 2.5, Color32::from_rgb(92, 148, 96));
                p.rect_stroke(r, 2.5, Stroke::new(1.0_f32, Color32::from_rgb(62, 108, 66)), StrokeKind::Inside);
                let bezel = Rect::from_center_size(c + Vec2::new(1.5, 1.0), Vec2::new(31.0, 13.5));
                p.rect_filled(bezel, 1.5, Color32::from_rgb(42, 46, 50));
                p.rect_filled(bezel.shrink(2.0), 1.0, Color32::from_rgb(32, 95, 178));
                for i in 0..4 {
                    let py = r.top() + 5.5 + i as f32 * 3.5;
                    p.line_segment([Pos2::new(r.left() - 3.0, py), Pos2::new(r.left() + 1.0, py)], Stroke::new(1.4_f32, Color32::from_rgb(205, 210, 215)));
                }
            }
            Tool::Lcd2004 => {
                let r = Rect::from_center_size(c, Vec2::new(44.0, 28.0));
                p.rect_filled(r, 2.5, Color32::from_rgb(92, 148, 96));
                p.rect_stroke(r, 2.5, Stroke::new(1.0_f32, Color32::from_rgb(62, 108, 66)), StrokeKind::Inside);
                let bezel = Rect::from_center_size(c + Vec2::new(0.0, 1.5), Vec2::new(37.0, 19.5));
                p.rect_filled(bezel, 1.5, Color32::from_rgb(42, 46, 50));
                let scr = bezel.shrink(2.0);
                p.rect_filled(scr, 1.0, Color32::from_rgb(122, 174, 58));
                for row in 0..4 {
                    let ry = scr.top() + 2.4 + row as f32 * 3.6;
                    p.line_segment([Pos2::new(scr.left() + 2.5, ry), Pos2::new(scr.right() - 2.5, ry)], Stroke::new(1.1_f32, Color32::from_rgba_unmultiplied(36, 72, 22, 150)));
                }
                for i in 0..8 {
                    p.circle_filled(Pos2::new(r.left() + 8.0 + i as f32 * 4.0, r.top() + 2.2), 0.9, Color32::from_rgb(208, 194, 134));
                }
            }
            Tool::Lcd2004I2c => {
                let r = Rect::from_center_size(c, Vec2::new(44.0, 28.0));
                p.rect_filled(r, 2.5, Color32::from_rgb(92, 148, 96));
                p.rect_stroke(r, 2.5, Stroke::new(1.0_f32, Color32::from_rgb(62, 108, 66)), StrokeKind::Inside);
                let bezel = Rect::from_center_size(c + Vec2::new(1.5, 1.0), Vec2::new(35.0, 19.5));
                p.rect_filled(bezel, 1.5, Color32::from_rgb(42, 46, 50));
                let scr = bezel.shrink(2.0);
                p.rect_filled(scr, 1.0, Color32::from_rgb(32, 95, 178));
                for row in 0..4 {
                    let ry = scr.top() + 2.4 + row as f32 * 3.6;
                    p.line_segment([Pos2::new(scr.left() + 2.5, ry), Pos2::new(scr.right() - 2.5, ry)], Stroke::new(1.1_f32, Color32::from_rgba_unmultiplied(190, 224, 255, 150)));
                }
                for i in 0..4 {
                    let py = r.top() + 8.5 + i as f32 * 3.5;
                    p.line_segment([Pos2::new(r.left() - 3.0, py), Pos2::new(r.left() + 1.0, py)], Stroke::new(1.4_f32, Color32::from_rgb(205, 210, 215)));
                }
                p.circle_filled(Pos2::new(r.right() - 4.0, r.top() + 2.5), 1.6, Color32::from_rgb(28, 92, 186));
            }
            Tool::BjtNpn | Tool::BjtPnp => {
                let b = Rect::from_center_size(c - Vec2::new(0.0, 2.0), Vec2::new(16.0, 18.0));
                p.rect_filled(b, 1.5, Color32::from_rgb(38, 40, 44));
                p.circle_filled(c - Vec2::new(0.0, 6.0), 2.5, Color32::from_rgb(205, 210, 216));
                for dx in [-4.5, 0.0, 4.5] {
                    p.line_segment([Pos2::new(c.x + dx, b.bottom()), Pos2::new(c.x + dx, b.bottom() + 6.5)], Stroke::new(1.8_f32, Color32::from_rgb(190, 196, 204)));
                }
                p.text(c + Vec2::new(0.0, 1.0), Align2::CENTER_CENTER, if tool == Tool::BjtPnp { "140" } else { "139" }, FontId::monospace(7.5), Color32::from_rgb(222, 226, 232));
            }
            _ => {
                p.circle_filled(c, 13.0, Color32::from_rgb(36, 44, 58));
                Self::tool_icon(p, c, tool);
            }
        }
    }

    fn auto_scale_scope(&mut self, si: usize) {
        let Some(sc) = self.scopes.get_mut(si) else { return };
        let Some(sim) = &self.sim else { return };
        let base_tag = 100u8 + (si as u8) * 4;
        let idx_of = |pin: u8| -> Option<usize> {
            sim.probes.iter().position(|&(ch, _)| ch == base_tag + pin)
        };
        let (i1, i2, itrig, ignd) = (idx_of(0), idx_of(1), idx_of(2), idx_of(3));
        let get_v = |vs: &[f64], ch_i: Option<usize>| -> f32 {
            let vg = ignd.and_then(|g| vs.get(g).copied()).unwrap_or(0.0);
            let vc = ch_i.and_then(|c| vs.get(c).copied()).unwrap_or(0.0);
            (vc - vg) as f32
        };
        let t_last = sim.trace.last().map(|(t, _)| *t).unwrap_or(sim.t);
        let recent: Vec<&(f64, Vec<f64>)> = sim.trace.iter().rev().take(2000).filter(|(t, _)| *t >= t_last - 2.5).collect();
        for (ch_i, v_div_out, pos_out) in [(i1, &mut sc.v_div_1, &mut sc.pos_1), (i2, &mut sc.v_div_2, &mut sc.pos_2)] {
            if let Some(ci) = ch_i {
                let (mut vmin, mut vmax) = (f32::MAX, f32::MIN);
                for (_, vs) in &recent {
                    let v = get_v(vs, Some(ci));
                    vmin = vmin.min(v);
                    vmax = vmax.max(v);
                }
                if vmin < vmax {
                    let vpp = (vmax - vmin).max(0.2);
                    *v_div_out = SCOPE_V_DIVS.iter().copied().find(|&vd| vd * 4.2 >= vpp).unwrap_or(10.0);
                    let mid = (vmin + vmax) * 0.5;
                    *pos_out = (-mid / *v_div_out).clamp(-3.0, 3.0);
                }
            }
        }
        if let Some(ti) = i1.or(i2).or(itrig) {
            let (mut vmin, mut vmax) = (f32::MAX, f32::MIN);
            for (_, vs) in &recent {
                let v = get_v(vs, Some(ti));
                vmin = vmin.min(v);
                vmax = vmax.max(v);
            }
            let mid = if vmin < vmax { (vmin + vmax) * 0.5 } else { 2.5 };
            sc.trig_level = mid;
            let mut crossings = Vec::new();
            let mut prev: Option<f32> = None;
            for (t, vs) in recent.iter().rev() {
                let v = get_v(vs, Some(ti));
                if let Some(pv) = prev {
                    if pv <= mid && v > mid {
                        crossings.push(*t);
                    }
                }
                prev = Some(v);
            }
            if crossings.len() >= 2 {
                let period = (crossings.last().unwrap() - crossings.first().unwrap()) / (crossings.len() - 1) as f64;
                let target_sd = (period * 3.0 / 10.0) as f32;
                sc.sec_per_div = *SCOPE_SEC_DIVS.iter().min_by(|a, b| ((*a - target_sd).abs()).total_cmp(&((*b - target_sd).abs()))).unwrap_or(&0.001);
            }
        }
        sc.pos_x = 0.0;
        self.status = "Scope: Đã tự động căn chỉnh (Auto).".into();
    }

    fn paint_seven_seg_face(
        p: &egui::Painter,
        center: Pos2,
        face_w: f32,
        face_h: f32,
        rot: u8,
        color: LedColor,
        alpha: f32,
        seg_br: [f32; 8],
    ) {
        let base_c = Self::led_rgb(color);
        let off_c = Color32::from_rgb(76, 80, 86).gamma_multiply(alpha);
        let seg_color = |br: f32| -> Color32 {
            if br > 0.05 {
                let t = (0.35 * br).clamp(0.0, 0.45);
                Color32::from_rgb(
                    (base_c.r() as f32 + (255.0 - base_c.r() as f32) * t) as u8,
                    (base_c.g() as f32 + (255.0 - base_c.g() as f32) * t) as u8,
                    (base_c.b() as f32 + (255.0 - base_c.b() as f32) * t) as u8,
                )
                .gamma_multiply(alpha)
            } else {
                off_c
            }
        };

        let h = (face_h * 0.80).max(6.0);
        let w = (face_w * 0.62).min(h * 0.60).max(4.0);
        let cx = -face_w * 0.09;
        let t = (w * 0.21).clamp(0.8, w * 0.24);
        let ht = t * 0.5;
        let gap = (t * 0.20).clamp(0.25, w * 0.05);
        let skew = w * 0.13;

        let x_l = cx - w * 0.5;
        let x_r = cx + w * 0.5;
        let y_t = -h * 0.5;
        let y_b = h * 0.5;

        let pt = |lx: f32, ly: f32| {
            let sx = lx + (-ly / h) * skew;
            center + Self::rot_vec(Vec2::new(sx, ly), rot)
        };
        let poly = |pts: &[(f32, f32)], br: f32| {
            let v: Vec<Pos2> = pts.iter().map(|&(x, y)| pt(x, y)).collect();
            p.add(egui::Shape::convex_polygon(v, seg_color(br), Stroke::NONE));
        };

        // a (trên)
        poly(&[(x_l + gap, y_t), (x_r - gap, y_t), (x_r - t - gap, y_t + t), (x_l + t + gap, y_t + t)], seg_br[0]);
        // b (phải trên)
        poly(&[(x_r - t, y_t + t + gap), (x_r, y_t + gap), (x_r, -ht - gap), (x_r - ht, -gap), (x_r - t, -ht - gap)], seg_br[1]);
        // c (phải dưới)
        poly(&[(x_r - ht, gap), (x_r, ht + gap), (x_r, y_b - gap), (x_r - t, y_b - t - gap), (x_r - t, ht + gap)], seg_br[2]);
        // d (dưới)
        poly(&[(x_l + t + gap, y_b - t), (x_r - t - gap, y_b - t), (x_r - gap, y_b), (x_l + gap, y_b)], seg_br[3]);
        // e (trái dưới)
        poly(&[(x_l + ht, gap), (x_l + t, ht + gap), (x_l + t, y_b - t - gap), (x_l, y_b - gap), (x_l, ht + gap)], seg_br[4]);
        // f (trái trên)
        poly(&[(x_l, y_t + gap), (x_l + t, y_t + t + gap), (x_l + t, -ht - gap), (x_l + ht, -gap), (x_l, -ht - gap)], seg_br[5]);
        // g (giữa)
        poly(&[(x_l + ht + gap, 0.0), (x_l + t + gap, -ht), (x_r - t - gap, -ht), (x_r - ht - gap, 0.0), (x_r - t - gap, ht), (x_l + t + gap, ht)], seg_br[6]);
        // dp (chấm thập phân)
        let dp_r = (t * 0.56).max(1.2);
        p.circle_filled(pt(x_r + t * 0.95, y_b - dp_r * 0.85), dp_r, seg_color(seg_br[7]));
    }

    fn seven_seg_props_ui(ui: &mut egui::Ui, color: &mut LedColor, common_anode: &mut bool, changed: &mut bool) {
        ui.horizontal(|ui| {
            ui.label("Màu:");
            for (c, n) in [
                (LedColor::Red, "Đỏ"),
                (LedColor::Green, "Lục"),
                (LedColor::Yellow, "Vàng"),
                (LedColor::Blue, "Lam"),
            ] {
                let dot_c = Self::led_rgb(c);
                let selected = *color == c;
                let resp = ui.selectable_label(selected, n);
                let p = ui.painter();
                p.circle_filled(Pos2::new(resp.rect.left() + 4.0, resp.rect.top() + 4.0), 3.0, dot_c);
                if resp.clicked() {
                    *color = c;
                    *changed = true;
                }
            }
        });
        ui.horizontal(|ui| {
            ui.label("Dạng:");
            if ui.selectable_value(common_anode, true, "Anode chung").clicked() {
                *changed = true;
            }
            if ui.selectable_value(common_anode, false, "Cathode chung").clicked() {
                *changed = true;
            }
        });
    }

    fn lcd_props_ui(
        ui: &mut egui::Ui,
        size: LcdSize,
        color: &mut LcdColor,
        i2c: Option<(&mut u8, &mut f64)>,
        is_free: bool,
        color_changed: &mut bool,
        addr_changed: &mut bool,
        contrast_changed: &mut bool,
    ) {
        let base = if i2c.is_some() {
            format!("{} I2C", size.label())
        } else {
            size.label().to_string()
        };
        let title = if is_free {
            format!("{base} (ngoài mạch)")
        } else {
            base
        };
        ui.label(egui::RichText::new(title).strong());

        ui.horizontal(|ui| {
            ui.label("Màu màn hình:");
            for (c, name, dot_c) in [
                (LcdColor::Green, "Xanh lá", Color32::from_rgb(122, 186, 62)),
                (LcdColor::Blue, "Xanh dương", Color32::from_rgb(36, 118, 212)),
            ] {
                let selected = *color == c;
                let resp = ui.selectable_label(selected, format!("   {name}"));
                ui.painter().circle_filled(Pos2::new(resp.rect.left() + 8.0, resp.rect.center().y), 4.0, dot_c);
                if resp.clicked() && *color != c {
                    *color = c;
                    *color_changed = true;
                }
            }
        });

        if let Some((addr, contrast)) = i2c {
            ui.add_space(4.0);
            ui.label("Độ sáng tối (chiết áp I2C):");
            ui.horizontal(|ui| {
                let mut pct = (*contrast * 100.0).round();
                if ui
                    .add(egui::Slider::new(&mut pct, 0.0..=100.0).fixed_decimals(0).suffix("%"))
                    .changed()
                {
                    *contrast = (pct / 100.0).clamp(0.0, 1.0);
                    *contrast_changed = true;
                }
                if ui.small_button("Mặc định").clicked() {
                    *contrast = default_lcd_i2c_contrast();
                    *contrast_changed = true;
                }
            });
            let (hint, hint_col) = match orion_core::circuit::i2c_contrast_bucket(*contrast) {
                0 => ("Quá tối / không thấy chữ", crate::ui_kit::MUTED),
                1 => ("Chữ mờ", Color32::from_rgb(217, 119, 6)),
                2 => ("Hiển thị rõ nét", Color32::from_rgb(34, 150, 72)),
                _ => ("Quá sáng / hiện ô khối", Color32::from_rgb(217, 119, 6)),
            };
            ui.colored_label(hint_col, hint);

            ui.add_space(2.0);
            ui.horizontal(|ui| {
                ui.label("Địa chỉ I2C:");
                for a in [0x27u8, 0x26, 0x20, 0x3F] {
                    if ui.selectable_label(*addr == a, format!("0x{a:02X}")).clicked() && *addr != a {
                        *addr = a;
                        *addr_changed = true;
                    }
                }
            });
        }
    }

    fn sync_lcd_i2c_contrast(&mut self, circuit_idx: Option<usize>, new_contrast: f64) {
        let Some(ci) = circuit_idx else { return };
        let clamped = new_contrast.clamp(0.0, 1.0);
        if let Some(sim) = &mut self.sim {
            if let Some(Part::LcdI2c { contrast, .. }) = sim.circuit.parts.get_mut(ci) {
                *contrast = clamped;
            }
            if !self.sandbox || self.sim_running {
                sim.resolve();
                self.sol = sim.sol.clone();
            }
        }
        if let Some(co) = &mut self.cosim {
            if let Some(Part::LcdI2c { contrast, .. }) = co.sim.circuit.parts.get_mut(ci) {
                *contrast = clamped;
            }
            co.sim.resolve();
        }
        self.dirty_checks = true;
    }

    fn sandbox_inspector_ui(&mut self, ctx: &egui::Context) {
        let avail = ctx.available_rect();
        let screen = ctx.screen_rect();
        let rx = -(screen.right() - avail.right()) - 12.0;
        let ty = (avail.top() - screen.top()) + 12.0;

        if self.selected.is_none() {
            if let Some(fid) = self.sel_free {
                if let Some(fp_idx) = self.board.free_parts.iter().position(|f| f.id == fid) {
                    let mut delete_it = false;
                    let mut changed = false;
                    let mut lcd_color_changed = false;
                    let mut lcd_contrast_update: Option<f64> = None;
                    let cidx = self
                        .built
                        .as_ref()
                        .and_then(|b| b.free_map.get(&fid))
                        .and_then(|idxs| idxs.first())
                        .copied();
                    let diode_info = cidx.and_then(|ci| self.sol.diode.get(&ci).copied());
                    egui::Window::new("Thuộc tính linh kiện")
                        .collapsible(false)
                        .resizable(false)
                        .anchor(egui::Align2::RIGHT_TOP, egui::vec2(rx, ty))
                        .show(ctx, |ui| {
                            use orion_core::breadboard::FreePartKind;
                            let fp = &mut self.board.free_parts[fp_idx];
                            match &mut fp.kind {
                                FreePartKind::Resistor { ohms } => {
                                    ui.label(egui::RichText::new("Điện trở (ngoài mạch)").strong());
                                    ui.add(egui::DragValue::new(ohms).range(1.0..=10_000_000.0).speed(10.0).suffix(" Ω"));
                                    ui.horizontal_wrapped(|ui| {
                                        for (lbl, o) in [("220Ω", 220.0), ("330Ω", 330.0), ("1kΩ", 1000.0), ("10kΩ", 10_000.0)] {
                                            if ui.small_button(lbl).clicked() {
                                                *ohms = o;
                                                changed = true;
                                            }
                                        }
                                    });
                                }
                                FreePartKind::Capacitor { farads, polarized } => {
                                    let title = if *polarized { "Tụ phân cực (ngoài mạch)" } else { "Tụ không phân cực (ngoài mạch)" };
                                    ui.label(egui::RichText::new(title).strong());
                                    ui.label(format!("Điện dung: {}", Self::fmt_farad(*farads)));
                                    let presets: &[(&str, f64)] = if *polarized {
                                        &[("1µF", 1e-6), ("10µF", 10e-6), ("47µF", 47e-6), ("100µF", 100e-6), ("470µF", 470e-6), ("1000µF", 1000e-6)]
                                    } else {
                                        &[("100pF", 100e-12), ("1nF", 1e-9), ("10nF", 10e-9), ("100nF", 100e-9), ("1µF", 1e-6)]
                                    };
                                    ui.horizontal_wrapped(|ui| {
                                        for &(lbl, f) in presets {
                                            if ui.small_button(lbl).clicked() {
                                                *farads = f;
                                                changed = true;
                                            }
                                        }
                                    });
                                }
                                FreePartKind::Led { color } => {
                                    ui.label(egui::RichText::new("Đèn LED (ngoài mạch)").strong());
                                    ui.horizontal(|ui| {
                                        for (c, n) in [(LedColor::Red, "Đỏ"), (LedColor::Green, "Lục"), (LedColor::Yellow, "Vàng"), (LedColor::Blue, "Lam")] {
                                            if ui.selectable_value(color, c, n).clicked() {
                                                changed = true;
                                            }
                                        }
                                    });
                                }
                                FreePartKind::Diode { vf, vz } => {
                                    let title = if vz.is_some() { "Diode Zener (ngoài mạch)" } else { "Diode thường (ngoài mạch)" };
                                    ui.label(egui::RichText::new(title).strong());
                                    if let Some(d) = diode_info {
                                        let txt = match d.mode {
                                            orion_core::circuit::DiodeMode::Forward => format!("Dẫn thuận: {:.2} mA", d.current * 1e3),
                                            orion_core::circuit::DiodeMode::Reverse => format!("Ổn áp Zener: {:.2} mA", (-d.current) * 1e3),
                                            orion_core::circuit::DiodeMode::Off => "Ngắt".into(),
                                        };
                                        ui.label(txt);
                                    }
                                    changed |= ui.add(egui::DragValue::new(vf).range(0.1..=2.0).speed(0.05).prefix("Vf ").suffix(" V")).changed();
                                    if let Some(vz_v) = vz.as_mut() {
                                        changed |= ui.add(egui::DragValue::new(vz_v).range(1.2..=30.0).speed(0.1).prefix("Vz ").suffix(" V")).changed();
                                    }
                                }
                                FreePartKind::Pot { pos, .. } => {
                                    ui.label(egui::RichText::new("Biến trở (ngoài mạch)").strong());
                                    changed |= ui.add(egui::Slider::new(pos, 0.0..=1.0).text("Vị trí")).changed();
                                }
                                FreePartKind::Button { pressed } => {
                                    ui.label(egui::RichText::new("Nút bấm (ngoài mạch)").strong());
                                    changed |= ui.checkbox(pressed, "Đang nhấn").changed();
                                }
                                FreePartKind::Dip { on, .. } => {
                                    ui.label(egui::RichText::new("DIP Switch (ngoài mạch)").strong());
                                    ui.horizontal_wrapped(|ui| {
                                        for (si, v) in on.iter_mut().enumerate() {
                                            changed |= ui.checkbox(v, format!("SW{}", si + 1)).changed();
                                        }
                                    });
                                }
                                FreePartKind::Ic { kind } => {
                                    ui.label(egui::RichText::new(format!("IC {kind} (ngoài mạch)")).strong());
                                }
                                FreePartKind::SevenSeg { color, common_anode } => {
                                    ui.label(egui::RichText::new("LED 7 đoạn (ngoài mạch)").strong());
                                    Self::seven_seg_props_ui(ui, color, common_anode, &mut changed);
                                }
                                FreePartKind::Lcd { size, color } => {
                                    Self::lcd_props_ui(
                                        ui,
                                        *size,
                                        color,
                                        None,
                                        true,
                                        &mut lcd_color_changed,
                                        &mut changed,
                                        &mut false,
                                    );
                                }
                                FreePartKind::LcdI2c { addr, size, color, contrast } => {
                                    let mut contrast_changed = false;
                                    Self::lcd_props_ui(
                                        ui,
                                        *size,
                                        color,
                                        Some((addr, contrast)),
                                        true,
                                        &mut lcd_color_changed,
                                        &mut changed,
                                        &mut contrast_changed,
                                    );
                                    if contrast_changed {
                                        lcd_contrast_update = Some(*contrast);
                                    }
                                }
                                FreePartKind::Bjt { pnp } => {
                                    let title = if *pnp { "BD140 · Transistor PNP (ngoài mạch)" } else { "BD139 · Transistor NPN (ngoài mạch)" };
                                    ui.label(egui::RichText::new(title).strong());
                                    ui.label("Chân (trái → phải): 1=E, 2=C, 3=B");
                                }
                            }
                            ui.add_space(6.0);
                            if crate::ui_kit::table_button(ui, crate::ui_kit::ActionRole::Danger, "Xoá linh kiện", true).clicked() {
                                delete_it = true;
                            }
                        });
                    if let Some(new_c) = lcd_contrast_update {
                        self.sync_lcd_i2c_contrast(cidx, new_c);
                    }
                    let _ = lcd_color_changed;
                    if changed {
                        self.dirty_sol = true;
                        self.dirty_checks = true;
                    }
                    if delete_it {
                        self.delete_free_part(fid);
                    }
                    return;
                } else {
                    self.sel_free = None;
                }
            }
            if let Some(si) = self.sel_servo {
                if si >= self.servos.len() {
                    self.sel_servo = None;
                    return;
                }
                let mut delete_it = false;
                egui::Window::new("Thuộc tính linh kiện")
                    .collapsible(false)
                    .resizable(false)
                    .anchor(egui::Align2::RIGHT_TOP, egui::vec2(rx, ty))
                    .show(ctx, |ui| {
                        ui.label(egui::RichText::new(format!("Servo SG90 #{}", si + 1)).strong());
                        let ang = &mut self.servos[si].1;
                        ui.label(format!("Góc hiện tại: {:.0}°", *ang));
                        ui.add(egui::Slider::new(ang, 0.0..=180.0).suffix("°").text("Góc thử"));
                        ui.add_space(6.0);
                        if crate::ui_kit::table_button(ui, crate::ui_kit::ActionRole::Danger, "Xoá Servo", true).clicked() {
                            delete_it = true;
                        }
                    });
                if delete_it {
                    self.delete_servo(si);
                }
                return;
            }
            if let Some(hi) = self.sel_hcsr04 {
                if hi >= self.hcsr04s.len() {
                    self.sel_hcsr04 = None;
        self.sel_vom = None;
                    return;
                }
                let mut delete_it = false;
                egui::Window::new("Thuộc tính linh kiện")
                    .collapsible(false)
                    .resizable(false)
                    .anchor(egui::Align2::RIGHT_TOP, egui::vec2(rx, ty))
                    .show(ctx, |ui| {
                        ui.label(egui::RichText::new(format!("Cảm biến HC-SR04 #{}", hi + 1)).strong());
                        let dist = &mut self.hcsr04s[hi].1;
                        ui.add(egui::Slider::new(dist, 2.0..=400.0).suffix(" cm").text("Khoảng cách"));
                        ui.label(format!("Xung ECHO: {:.0} µs", *dist * 58.8235));
                        ui.add_space(6.0);
                        if crate::ui_kit::table_button(ui, crate::ui_kit::ActionRole::Danger, "Xoá HC-SR04", true).clicked() {
                            delete_it = true;
                        }
                    });
                if delete_it {
                    self.delete_hcsr04(hi);
                }
                return;
            }
            if let Some(si) = self.sel_scope {
                if si >= self.scopes.len() {
                    self.sel_scope = None;
                    return;
                }
                let mut delete_it = false;
                let mut do_auto = false;
                egui::Window::new("Thuộc tính linh kiện")
                    .collapsible(false)
                    .resizable(false)
                    .anchor(egui::Align2::RIGHT_TOP, egui::vec2(rx, ty))
                    .show(ctx, |ui| {
                        let sc = &mut self.scopes[si];
                        ui.label(egui::RichText::new(format!("Máy hiện sóng #{}", si + 1)).strong());
                        ui.horizontal(|ui| {
                            if crate::ui_kit::table_button(ui, crate::ui_kit::ActionRole::Primary, "AUTO", true).clicked() {
                                do_auto = true;
                            }
                            let rlbl = if sc.run_stop { "RUN (Đang chạy)" } else { "STOP (Đang dừng)" };
                            if crate::ui_kit::table_button(ui, if sc.run_stop { crate::ui_kit::ActionRole::ToggleOn } else { crate::ui_kit::ActionRole::Danger }, rlbl, true).clicked() {
                                sc.run_stop = !sc.run_stop;
                            }
                        });
                        ui.separator();
                        ui.horizontal(|ui| {
                            ui.label("Sec/div:");
                            egui::ComboBox::from_id_salt("insp_sec_div")
                                .selected_text(Self::fmt_sec_div(sc.sec_per_div))
                                .width(82.0)
                                .show_ui(ui, |ui| {
                                    for &s in &SCOPE_SEC_DIVS {
                                        ui.selectable_value(&mut sc.sec_per_div, s, Self::fmt_sec_div(s));
                                    }
                                });
                        });
                        ui.horizontal(|ui| {
                            ui.label("H-Pos:");
                            ui.add(egui::Slider::new(&mut sc.pos_x, -5.0..=5.0).suffix(" ô").fixed_decimals(1));
                            if ui.small_button("0").clicked() { sc.pos_x = 0.0; }
                        });
                        ui.separator();
                        ui.horizontal(|ui| {
                            ui.checkbox(&mut sc.ch1_on, "CH1");
                            egui::ComboBox::from_id_salt("insp_v1")
                                .selected_text(format!("{}/ô", Self::fmt_volt_div(sc.v_div_1)))
                                .width(82.0)
                                .show_ui(ui, |ui| {
                                    for &v in &SCOPE_V_DIVS {
                                        ui.selectable_value(&mut sc.v_div_1, v, format!("{}/ô", Self::fmt_volt_div(v)));
                                    }
                                });
                        });
                        ui.horizontal(|ui| {
                            ui.label("Pos 1:");
                            ui.add(egui::Slider::new(&mut sc.pos_1, -4.0..=4.0).suffix(" ô").fixed_decimals(1));
                            if ui.small_button("0").clicked() { sc.pos_1 = 0.0; }
                        });
                        ui.horizontal(|ui| {
                            ui.checkbox(&mut sc.ch2_on, "CH2");
                            egui::ComboBox::from_id_salt("insp_v2")
                                .selected_text(format!("{}/ô", Self::fmt_volt_div(sc.v_div_2)))
                                .width(82.0)
                                .show_ui(ui, |ui| {
                                    for &v in &SCOPE_V_DIVS {
                                        ui.selectable_value(&mut sc.v_div_2, v, format!("{}/ô", Self::fmt_volt_div(v)));
                                    }
                                });
                        });
                        ui.horizontal(|ui| {
                            ui.label("Pos 2:");
                            ui.add(egui::Slider::new(&mut sc.pos_2, -4.0..=4.0).suffix(" ô").fixed_decimals(1));
                            if ui.small_button("0").clicked() { sc.pos_2 = 0.0; }
                        });
                        ui.separator();
                        ui.horizontal(|ui| {
                            ui.label("Trigger:");
                            for (src, lbl) in [(0u8, "CH1"), (1, "CH2"), (2, "EXT")] {
                                ui.selectable_value(&mut sc.trig_src, src, lbl);
                            }
                            if ui.button(if sc.trig_rising { "↗" } else { "↘" }).clicked() {
                                sc.trig_rising = !sc.trig_rising;
                            }
                        });
                        ui.horizontal(|ui| {
                            ui.label("Mức Trig:");
                            ui.add(egui::DragValue::new(&mut sc.trig_level).range(-15.0..=15.0).speed(0.1).suffix(" V"));
                        });
                        ui.add_space(4.0);
                        if crate::ui_kit::table_button(ui, crate::ui_kit::ActionRole::Danger, "Xoá máy hiện sóng", true).clicked() {
                            delete_it = true;
                        }
                    });
                if do_auto {
                    self.auto_scale_scope(si);
                }
                if delete_it {
                    self.delete_scope(si);
                }
                return;
            }
            if let Some(si) = self.sel_supply_bench {
                if si >= self.supplies_bench.len() {
                    self.sel_supply_bench = None;
                    return;
                }
                let mut delete_it = false;
                let mut changed = false;
                egui::Window::new("Thuộc tính linh kiện")
                    .collapsible(false)
                    .resizable(false)
                    .anchor(egui::Align2::RIGHT_TOP, egui::vec2(rx, ty))
                    .show(ctx, |ui| {
                        let sb = &mut self.supplies_bench[si];
                        ui.label(egui::RichText::new(format!("Nguồn DC #{}", si + 1)).strong());
                        ui.horizontal(|ui| {
                            let lbl = if sb.on { "Đang BẬT (ON)" } else { "Đang TẮT (OFF)" };
                            let role = if sb.on { crate::ui_kit::ActionRole::ToggleOn } else { crate::ui_kit::ActionRole::Danger };
                            if crate::ui_kit::table_button(ui, role, lbl, true).clicked() {
                                sb.on = !sb.on;
                                changed = true;
                            }
                        });
                        ui.horizontal(|ui| {
                            ui.label("Điện áp:");
                            if ui.add(egui::DragValue::new(&mut sb.volts).range(0.0..=30.0).speed(0.1).suffix(" V")).changed() {
                                changed = true;
                            }
                        });
                        ui.horizontal_wrapped(|ui| {
                            for v in [3.3, 5.0, 9.0, 12.0, 24.0] {
                                if ui.small_button(format!("{v}V")).clicked() {
                                    sb.volts = v;
                                    changed = true;
                                }
                            }
                        });
                        ui.add_space(4.0);
                        if crate::ui_kit::table_button(ui, crate::ui_kit::ActionRole::Danger, "Xoá nguồn DC", true).clicked() {
                            delete_it = true;
                        }
                    });
                if changed { self.dirty_sol = true; }
                if delete_it { self.delete_supply_bench(si); }
                return;
            }
            if let Some(gi) = self.sel_gen_bench {
                if gi >= self.gens_bench.len() {
                    self.sel_gen_bench = None;
                    return;
                }
                let mut delete_it = false;
                let mut changed = false;
                egui::Window::new("Thuộc tính linh kiện")
                    .collapsible(false)
                    .resizable(false)
                    .anchor(egui::Align2::RIGHT_TOP, egui::vec2(rx, ty))
                    .show(ctx, |ui| {
                        let gb = &mut self.gens_bench[gi];
                        ui.label(egui::RichText::new(format!("Máy phát xung #{}", gi + 1)).strong());
                        ui.horizontal(|ui| {
                            let lbl = if gb.on { "Đang BẬT (ON)" } else { "Đang TẮT (OFF)" };
                            let role = if gb.on { crate::ui_kit::ActionRole::ToggleOn } else { crate::ui_kit::ActionRole::Danger };
                            if crate::ui_kit::table_button(ui, role, lbl, true).clicked() {
                                gb.on = !gb.on;
                                changed = true;
                            }
                        });
                        ui.horizontal(|ui| {
                            ui.label("Sóng:");
                            for (w, lbl) in [(0u8, "Vuông"), (1, "Sin"), (2, "Tam giác")] {
                                if ui.selectable_value(&mut gb.wave, w, lbl).changed() {
                                    changed = true;
                                }
                            }
                        });
                        ui.horizontal(|ui| {
                            ui.label("Tần số:");
                            if ui.add(egui::DragValue::new(&mut gb.freq).range(1.0..=1_000_000.0).speed(1.0).suffix(" Hz")).changed() {
                                changed = true;
                            }
                        });
                        ui.horizontal_wrapped(|ui| {
                            for (lbl, f) in [("1Hz", 1.0), ("10Hz", 10.0), ("100Hz", 100.0), ("1kHz", 1000.0), ("10kHz", 10_000.0)] {
                                if ui.small_button(lbl).clicked() {
                                    gb.freq = f;
                                    changed = true;
                                }
                            }
                        });
                        ui.horizontal(|ui| {
                            ui.label("Biên độ Vpp:");
                            if ui.add(egui::DragValue::new(&mut gb.vpp).range(0.0..=20.0).speed(0.1).suffix(" V")).changed() {
                                changed = true;
                            }
                        });
                        ui.horizontal(|ui| {
                            ui.label("Offset:");
                            if ui.add(egui::DragValue::new(&mut gb.offset_v).range(-10.0..=10.0).speed(0.1).suffix(" V")).changed() {
                                changed = true;
                            }
                        });
                        ui.add_space(4.0);
                        if crate::ui_kit::table_button(ui, crate::ui_kit::ActionRole::Danger, "Xoá máy phát", true).clicked() {
                            delete_it = true;
                        }
                    });
                if changed { self.dirty_sol = true; }
                if delete_it { self.delete_gen_bench(gi); }
                return;
            }
            return;
        }

        let Some(idx) = self.selected else {
            return;
        };
        if idx >= self.board.parts.len() {
            self.selected = None;
            return;
        }
        let mut delete_it = false;
        let mut changed = false;
        let mut lcd_color_changed = false;
        let mut lcd_contrast_update: Option<f64> = None;
        let cidx = self
            .built
            .as_ref()
            .and_then(|b| b.part_map.get(idx))
            .and_then(|idxs| idxs.first())
            .copied();
        let diode_info = cidx.and_then(|ci| self.sol.diode.get(&ci).copied());
        let cap_info = cidx.and_then(|ci| self.sol.cap.get(&ci).copied());
        egui::Window::new("Thuộc tính linh kiện")
            .collapsible(false)
            .resizable(false)
            .anchor(egui::Align2::RIGHT_TOP, egui::vec2(rx, ty))
            .show(ctx, |ui| {
                match &mut self.board.parts[idx] {
                    Placed::Resistor { ohms, .. } => {
                        ui.label(egui::RichText::new("Điện trở").strong());
                        if self.res_edit_idx != Some(idx) {
                            self.res_edit_idx = Some(idx);
                            let (u_idx, mult) = if *ohms >= 1_000_000.0 {
                                (2usize, 1_000_000.0)
                            } else if *ohms >= 1_000.0 {
                                (1usize, 1_000.0)
                            } else {
                                (0usize, 1.0)
                            };
                            self.res_edit_unit = u_idx;
                            let v = *ohms / mult;
                            self.res_edit_val = if (v.fract()).abs() < 1e-6 {
                                format!("{v:.0}")
                            } else {
                                format!("{v:.2}").trim_end_matches('0').trim_end_matches('.').to_string()
                            };
                        }
                        let units = [("Ω", 1.0), ("kΩ", 1_000.0), ("MΩ", 1_000_000.0)];
                        ui.horizontal(|ui| {
                            let ed = ui.add(
                                egui::TextEdit::singleline(&mut self.res_edit_val)
                                    .desired_width(72.0)
                                    .hint_text("Giá trị"),
                            );
                            let prev_unit = self.res_edit_unit;
                            egui::ComboBox::from_id_salt("res_unit")
                                .selected_text(units[self.res_edit_unit].0)
                                .width(58.0)
                                .show_ui(ui, |ui| {
                                    for (i, (label, _)) in units.iter().enumerate() {
                                        ui.selectable_value(&mut self.res_edit_unit, i, *label);
                                    }
                                });
                            if ed.changed() || self.res_edit_unit != prev_unit {
                                if let Ok(v) = self.res_edit_val.trim().replace(',', ".").parse::<f64>() {
                                    if v > 0.0 {
                                        *ohms = (v * units[self.res_edit_unit].1).clamp(1.0, 100_000_000.0);
                                        changed = true;
                                    }
                                }
                            }
                        });
                        ui.horizontal_wrapped(|ui| {
                            for (lbl, o) in [("220Ω", 220.0), ("330Ω", 330.0), ("1kΩ", 1000.0), ("4.7kΩ", 4700.0), ("10kΩ", 10_000.0)] {
                                if ui.small_button(lbl).clicked() {
                                    *ohms = o;
                                    self.res_edit_idx = None;
                                    changed = true;
                                }
                            }
                        });
                    }
                    Placed::Capacitor { farads, polarized, .. } => {
                        let title = if *polarized { "Tụ phân cực" } else { "Tụ không phân cực" };
                        ui.label(egui::RichText::new(title).strong());
                        if let Some(c) = cap_info {
                            ui.label(format!("Điện áp: {:.2} V · Dòng: {:.2} mA", c.voltage, c.current * 1e3));
                        }
                        let (unit_lbl, scale) = if *farads >= 1e-6 {
                            ("µF", 1e-6)
                        } else if *farads >= 1e-9 {
                            ("nF", 1e-9)
                        } else {
                            ("pF", 1e-12)
                        };
                        let mut val = *farads / scale;
                        ui.horizontal(|ui| {
                            ui.label("Điện dung:");
                            if ui.add(egui::DragValue::new(&mut val).range(0.1..=100_000.0).speed(1.0).suffix(format!(" {unit_lbl}"))).changed() {
                                *farads = (val * scale).clamp(1e-12, 1.0);
                                changed = true;
                            }
                        });
                        let presets: &[(&str, f64)] = if *polarized {
                            &[("1µF", 1e-6), ("10µF", 10e-6), ("47µF", 47e-6), ("100µF", 100e-6), ("470µF", 470e-6), ("1000µF", 1000e-6)]
                        } else {
                            &[("100pF", 100e-12), ("1nF", 1e-9), ("10nF", 10e-9), ("100nF", 100e-9), ("1µF", 1e-6)]
                        };
                        ui.horizontal_wrapped(|ui| {
                            for &(lbl, f) in presets {
                                if ui.small_button(lbl).clicked() {
                                    *farads = f;
                                    changed = true;
                                }
                            }
                        });
                    }
                    Placed::Led { color, .. } => {
                        ui.label(egui::RichText::new("Đèn LED").strong());
                        ui.horizontal(|ui| {
                            ui.label("Màu:");
                            for (c, n) in [
                                (LedColor::Red, "Đỏ"),
                                (LedColor::Green, "Lục"),
                                (LedColor::Yellow, "Vàng"),
                                (LedColor::Blue, "Lam"),
                            ] {
                                let dot_c = Self::led_rgb(c);
                                let selected = *color == c;
                                let resp = ui.selectable_label(selected, n);
                                let p = ui.painter();
                                p.circle_filled(Pos2::new(resp.rect.left() + 4.0, resp.rect.top() + 4.0), 3.0, dot_c);
                                if resp.clicked() {
                                    *color = c;
                                    changed = true;
                                }
                            }
                        });
                    }
                    Placed::Diode { vf, vz, .. } => {
                        let title = if vz.is_some() { "Diode Zener" } else { "Diode thường" };
                        ui.label(egui::RichText::new(title).strong());
                        if let Some(d) = diode_info {
                            let (txt, col) = match d.mode {
                                orion_core::circuit::DiodeMode::Forward => (
                                    format!("Trạng thái: Dẫn thuận ({:.2} mA)", d.current * 1e3),
                                    Color32::from_rgb(34, 150, 72),
                                ),
                                orion_core::circuit::DiodeMode::Reverse => (
                                    format!("Trạng thái: Ổn áp Zener ({:.2} mA)", (-d.current) * 1e3),
                                    Color32::from_rgb(217, 119, 6),
                                ),
                                orion_core::circuit::DiodeMode::Off => (
                                    "Trạng thái: Ngắt (chưa dẫn)".into(),
                                    crate::ui_kit::MUTED,
                                ),
                            };
                            ui.colored_label(col, txt);
                        }
                        ui.horizontal(|ui| {
                            ui.label("Vf:");
                            if ui.add(egui::DragValue::new(vf).range(0.1..=2.0).speed(0.05).suffix(" V")).changed() {
                                changed = true;
                            }
                        });
                        if let Some(vz_v) = vz.as_mut() {
                            ui.horizontal(|ui| {
                                ui.label("Vz:");
                                if ui.add(egui::DragValue::new(vz_v).range(1.2..=30.0).speed(0.1).suffix(" V")).changed() {
                                    changed = true;
                                }
                            });
                            ui.horizontal_wrapped(|ui| {
                                for v in [3.3, 5.1, 9.1, 12.0] {
                                    if ui.small_button(format!("{v:.1}V")).clicked() {
                                        *vz_v = v;
                                        changed = true;
                                    }
                                }
                            });
                        }
                    }
                    Placed::Wire { color, .. } => {
                        ui.label("Màu dây (phím 1-0)");
                        for &(_, key_lbl, c, n) in &Self::WIRE_COLOR_SHORTCUTS {
                            let dot_c = Self::wire_col(c);
                            let selected = *color == c;
                            ui.horizontal(|ui| {
                                let (rect, _) = ui.allocate_exact_size(egui::vec2(10.0, 10.0), egui::Sense::hover());
                                ui.painter().circle_filled(rect.center(), 4.5, dot_c);
                                if ui.selectable_label(selected, format!("[{key_lbl}] {n}")).clicked() {
                                    *color = c;
                                    changed = true;
                                }
                            });
                        }
                    }
                    Placed::Pot { pos, .. } => {
                        if ui.add(egui::Slider::new(pos, 0.0..=1.0).text("Vị trí")).changed() {
                            changed = true;
                        }
                    }
                    Placed::Generator { freq, vpp, offset, on, .. } => {
                        changed |= ui.checkbox(on, "Bật máy phát").changed();
                        changed |= ui.add(egui::DragValue::new(freq).range(1.0..=100_000.0).speed(10.0).suffix(" Hz")).changed();
                        changed |= ui.add(egui::DragValue::new(vpp).range(0.0..=20.0).speed(0.1).prefix("Vpp ").suffix(" V")).changed();
                        changed |= ui.add(egui::DragValue::new(offset).range(-10.0..=10.0).speed(0.1).prefix("Offset ").suffix(" V")).changed();
                    }
                    Placed::SevenSeg { color, common_anode, .. } => {
                        ui.label(egui::RichText::new("LED 7 đoạn").strong());
                        Self::seven_seg_props_ui(ui, color, common_anode, &mut changed);
                    }
                    Placed::Lcd { size, color, .. } => {
                        Self::lcd_props_ui(
                            ui,
                            *size,
                            color,
                            None,
                            false,
                            &mut lcd_color_changed,
                            &mut changed,
                            &mut false,
                        );
                    }
                    Placed::LcdI2c { addr, size, color, contrast, .. } => {
                        let mut contrast_changed = false;
                        Self::lcd_props_ui(
                            ui,
                            *size,
                            color,
                            Some((addr, contrast)),
                            false,
                            &mut lcd_color_changed,
                            &mut changed,
                            &mut contrast_changed,
                        );
                        if contrast_changed {
                            lcd_contrast_update = Some(*contrast);
                        }
                    }
                    other => {
                        ui.label(format!("{other:?}").chars().take(40).collect::<String>());
                    }
                }
                ui.add_space(6.0);
                if crate::ui_kit::table_button(ui, crate::ui_kit::ActionRole::Danger, "Xoá linh kiện", true).clicked() {
                    delete_it = true;
                }
            });
        if let Some(new_c) = lcd_contrast_update {
            self.sync_lcd_i2c_contrast(cidx, new_c);
        }
        let _ = lcd_color_changed;
        if changed {
            self.dirty_sol = true;
            self.dirty_checks = true;
        }
        if delete_it {
            self.delete_part(Some(idx));
        }
    }

    fn sandbox_code_ui(&mut self, ctx: &egui::Context) {
        let total_uno = (self.board.uno as usize) + self.extra_unos.len();
        let total_fpga = (self.board.de2 as usize) + self.extra_fpga.len();
        if total_uno == 0 && total_fpga == 0 { return; }

        if self.uno_code_open && total_uno == 0 {
            self.uno_code_open = false;
        } else if !self.uno_code_open && total_fpga == 0 {
            self.uno_code_open = true;
        }

        let is_uno = self.uno_code_open;
        let uno_idx = if total_uno > 0 { self.active_uno.min(total_uno - 1) } else { 0 };
        let fpga_idx = if total_fpga > 0 { self.active_fpga.min(total_fpga - 1) } else { 0 };
        if total_uno > 0 { self.active_uno = uno_idx; }
        if total_fpga > 0 { self.active_fpga = fpga_idx; }

        let ukind = if total_uno == 0 {
            crate::uno_view::ArduinoKind::Uno
        } else if uno_idx == 0 {
            self.uno_kind
        } else {
            self.extra_unos[uno_idx - 1].kind
        };
        let fkind = if total_fpga == 0 {
            self.fpga_board
        } else if fpga_idx == 0 {
            self.fpga_board
        } else {
            self.extra_fpga[fpga_idx - 1].kind
        };

        egui::SidePanel::right("bb_code_panel")
            .resizable(true)
            .default_width(420.0)
            .width_range(300.0..=640.0)
            .show(ctx, |ui| {
                ui.horizontal(|ui| {
                    if is_uno {
                        ui.strong(format!("{} #{} · C++", ukind.name(), uno_idx + 1));
                    } else {
                        ui.strong(format!("Kit #{} · {}", fpga_idx + 1, fkind.device()));
                    }
                    ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                        if ui.button("✕").clicked() {
                            self.code_open = false;
                        }
                        if is_uno {
                            if crate::ui_kit::action_button(ui, crate::ui_kit::ActionRole::Primary, "Nạp", true).clicked() {
                                if self.sim_running {
                                    self.load_sandbox_uno_idx(uno_idx);
                                } else if uno_idx == 0 {
                                    self.uno_err.clear();
                                    let is_mega = self.uno_kind == crate::uno_view::ArduinoKind::Mega;
                                    match orion_core::uno_sim::UnoSim::new_with_libs(&self.uno_code, is_mega, &self.arduino_libs) {
                                        Ok(_) => {
                                            self.uno_sim = None;
                                            self.status = format!("Đã nạp code cho {} #1. Bấm ▶ Start để cấp nguồn và chạy.", self.uno_kind.name());
                                        }
                                        Err(e) => {
                                            self.uno_sim = None;
                                            self.uno_err = format!("Lỗi code Arduino: {e}");
                                        }
                                    }
                                } else if let Some(ex) = self.extra_unos.get_mut(uno_idx - 1) {
                                    ex.err.clear();
                                    let is_mega = ex.kind == crate::uno_view::ArduinoKind::Mega;
                                    let name = ex.kind.name();
                                    match orion_core::uno_sim::UnoSim::new_with_libs(&ex.code, is_mega, &self.arduino_libs) {
                                        Ok(_) => {
                                            ex.sim = None;
                                            self.status = format!("Đã nạp code cho {name} #{}. Bấm ▶ Start để cấp nguồn và chạy.", uno_idx + 1);
                                        }
                                        Err(e) => {
                                            ex.sim = None;
                                            ex.err = format!("Lỗi code Arduino: {e}");
                                        }
                                    }
                                }
                            }
                        } else if fpga_idx == 0 && self.cosim_loading() {
                            ui.spinner();
                        } else if crate::ui_kit::action_button(ui, crate::ui_kit::ActionRole::Primary, "Nạp", true).clicked() {
                            if self.sim_running {
                                self.load_sandbox_fpga_idx(ctx, fpga_idx);
                            } else if fpga_idx == 0 {
                                self.co_err.clear();
                                match orion_core::sv_sim::SvSim::new(&self.fpga_code) {
                                    Ok(_) => {
                                        self.sv_sim = None;
                                        self.cosim = None;
                                        self.status = format!("Đã nạp code cho Kit #1 ({}). Bấm ▶ Start để cấp nguồn và chạy.", fkind.device());
                                    }
                                    Err(e) => self.co_err = format!("Lỗi cú pháp SystemVerilog: {e}"),
                                }
                            } else if let Some(ex) = self.extra_fpga.get_mut(fpga_idx - 1) {
                                ex.err.clear();
                                match orion_core::sv_sim::SvSim::new(&ex.code) {
                                    Ok(_) => {
                                        ex.sv_sim = None;
                                        self.status = format!("Đã nạp code cho Kit #{} ({}). Bấm ▶ Start để cấp nguồn và chạy.", fpga_idx + 1, fkind.device());
                                    }
                                    Err(e) => ex.err = format!("Lỗi cú pháp SystemVerilog: {e}"),
                                }
                            }
                        }
                    });
                });

                if total_uno + total_fpga > 1 {
                    ui.horizontal_wrapped(|ui| {
                        for k in 0..total_uno {
                            let kd = if k == 0 { self.uno_kind } else { self.extra_unos[k - 1].kind };
                            let selected = is_uno && self.active_uno == k;
                            if ui.selectable_label(selected, format!("{} #{}", kd.short(), k + 1)).clicked() {
                                self.uno_code_open = true;
                                self.active_uno = k;
                            }
                        }
                        for k in 0..total_fpga {
                            let kd = if k == 0 { self.fpga_board } else { self.extra_fpga[k - 1].kind };
                            let selected = !is_uno && self.active_fpga == k;
                            let lbl = format!("Kit #{} ({})", k + 1, if kd == BoardKind::De10 { "DE10" } else { "DE2" });
                            if ui.selectable_label(selected, lbl).clicked() {
                                self.uno_code_open = false;
                                self.active_fpga = k;
                            }
                        }
                    });
                }

                if is_uno {
                    self.sandbox_uno_code_body(ui, uno_idx);
                } else {
                    self.sandbox_fpga_code_body(ctx, ui, fpga_idx, fkind);
                }
            });
    }

    fn sandbox_uno_code_body(&mut self, ui: &mut egui::Ui, idx: usize) {
                ui.separator();
                let mut insert_header: Option<String> = None;
                let mut remove_lib: Option<usize> = None;
                ui.horizontal_wrapped(|ui| {
                    if crate::ui_kit::table_button(ui, crate::ui_kit::ActionRole::Ghost, "➕ Thêm thư viện (.zip)…", true)
                        .on_hover_text("Nạp thư viện Arduino bên ngoài dạng .zip (hỗ trợ #include, #define, hàm, class)")
                        .clicked()
                    {
                        let out = std::process::Command::new("powershell")
                            .args([
                                "-NoProfile",
                                "-Command",
                                "Add-Type -AssemblyName System.Windows.Forms; $d = New-Object System.Windows.Forms.OpenFileDialog; $d.Filter = 'Arduino Library (*.zip)|*.zip'; $d.Title = 'Chọn thư viện Arduino (.zip)'; if ($d.ShowDialog() -eq 'OK') { $d.FileName }",
                            ])
                            .output();
                        if let Ok(o) = out {
                            let path_str = String::from_utf8_lossy(&o.stdout).trim().to_string();
                            if !path_str.is_empty() {
                                match self.import_arduino_lib_zip(std::path::Path::new(&path_str)) {
                                    Ok(lib_name) => {
                                        if let Some(hdr) = self
                                            .arduino_libs
                                            .iter()
                                            .find(|l| l.name == lib_name)
                                            .and_then(|l| l.primary_header())
                                        {
                                            insert_header = Some(hdr.to_string());
                                        }
                                        self.uno_err.clear();
                                        self.status = format!("Đã nạp thư viện Arduino: {lib_name}");
                                    }
                                    Err(e) => {
                                        self.uno_err = e;
                                    }
                                }
                            }
                        }
                    }
                    for (li, lib) in self.arduino_libs.iter().enumerate() {
                        let label = if lib.version.is_empty() {
                            lib.name.clone()
                        } else {
                            format!("{} v{}", lib.name, lib.version)
                        };
                        if let Some(hdr) = lib.primary_header() {
                            if ui.small_button(format!("📦 {label}"))
                                .on_hover_text(format!("Bấm để chèn #include <{hdr}> vào đầu code"))
                                .clicked()
                            {
                                insert_header = Some(hdr.to_string());
                            }
                        } else {
                            ui.label(format!("📦 {label}"));
                        }
                        if ui.small_button("✕").on_hover_text(format!("Gỡ thư viện {}", lib.name)).clicked() {
                            remove_lib = Some(li);
                        }
                    }
                });
                if let Some(li) = remove_lib {
                    if li < self.arduino_libs.len() {
                        let removed = self.arduino_libs.remove(li);
                        self.status = format!("Đã gỡ thư viện {}.", removed.name);
                    }
                }
                ui.separator();
                let (code, err, log) = if idx == 0 {
                    (&mut self.uno_code, &self.uno_err, self.uno_sim.as_ref().map(|u| &u.serial_log))
                } else {
                    let ex = &mut self.extra_unos[idx - 1];
                    (&mut ex.code, &ex.err, ex.sim.as_ref().map(|u| &u.serial_log))
                };
                if let Some(hdr) = insert_header {
                    let inc = format!("#include <{hdr}>");
                    if !code.contains(&inc) && !code.contains(&format!("#include \"{hdr}\"")) {
                        *code = format!("{inc}\n{code}");
                    }
                }
                let total_h = ui.available_height();
                let code_max_h = if self.uno_serial_open { (total_h * 0.56).max(160.0) } else { (total_h - 42.0).max(180.0) };
                egui::ScrollArea::vertical().id_salt("uno_code_scroll").max_height(code_max_h).show(ui, |ui| {
                    ui.add(egui::TextEdit::multiline(code).code_editor().desired_width(f32::INFINITY).desired_rows(18));
                });
                if !err.is_empty() {
                    ui.separator();
                    ui.colored_label(Color32::LIGHT_RED, err);
                }
                ui.separator();
                ui.horizontal(|ui| {
                    let s_lbl = if self.uno_serial_open { "Serial Monitor (Đang bật)" } else { "Serial Monitor" };
                    if ui.selectable_label(self.uno_serial_open, s_lbl).clicked() {
                        self.uno_serial_open = !self.uno_serial_open;
                    }
                });
                if self.uno_serial_open {
                    ui.separator();
                    ui.label("Serial Monitor:");
                    let text: String = log
                        .map(|items| items.iter().map(|(s, _)| s.as_str()).collect::<Vec<_>>().join(""))
                        .unwrap_or_default();
                    egui::ScrollArea::vertical()
                        .id_salt("uno_serial_scroll")
                        .max_height((total_h * 0.30).max(90.0))
                        .stick_to_bottom(true)
                        .show(ui, |ui| {
                            ui.monospace(&text);
                        });
                }
    }

    fn sandbox_fpga_code_body(&mut self, _ctx: &egui::Context, ui: &mut egui::Ui, idx: usize, kind: BoardKind) {
                ui.separator();
                ui.horizontal(|ui| {
                    if ui.selectable_label(self.code_tab == 0, "Verilog / SystemVerilog").clicked() {
                        self.code_tab = 0;
                    }
                    if ui.selectable_label(self.code_tab == 1, "Gán chân (.qsf)").clicked() {
                        self.code_tab = 1;
                    }
                });
                ui.separator();
                let mut qsf_changed = false;
                let mut code_changed = false;
                let pin_presets: Vec<(String, String)> = kind
                    .pin_qsf()
                    .lines()
                    .filter_map(|l| {
                        let rest = l.trim().strip_prefix("set_location_assignment ")?;
                        let (pin, sig) = rest.split_once(" -to ")?;
                        Some((sig.trim().to_string(), pin.trim().to_string()))
                    })
                    .collect();
                let (code, qsf) = if idx == 0 {
                    (&mut self.fpga_code, &mut self.fpga_qsf)
                } else {
                    let ex = &mut self.extra_fpga[idx - 1];
                    (&mut ex.code, &mut ex.qsf)
                };
                if self.code_tab == 0 {
                    egui::ScrollArea::vertical().show(ui, |ui| {
                        let resp = ui.add(
                            egui::TextEdit::multiline(code)
                                .code_editor()
                                .desired_width(f32::INFINITY)
                                .desired_rows(22),
                        );
                        if resp.changed() {
                            code_changed = true;
                        }
                    });
                } else {
                    ui.horizontal(|ui| {
                        ui.label("Tín hiệu:");
                        ui.add(egui::TextEdit::singleline(&mut self.pin_sig_input).desired_width(90.0));
                        ui.label("Chân:");
                        ui.add(
                            egui::TextEdit::singleline(&mut self.pin_loc_input)
                                .desired_width(110.0),
                        );
                        egui::ComboBox::from_id_salt(("qsf_pin_pick", idx))
                            .selected_text("Chọn chân kit")
                            .width(120.0)
                            .show_ui(ui, |ui| {
                                for (sig_name, pin_name) in &pin_presets {
                                    let lbl = format!("{sig_name} ({pin_name})");
                                    if ui.selectable_label(self.pin_loc_input == *pin_name, lbl).clicked() {
                                        self.pin_loc_input = pin_name.clone();
                                        if self.pin_sig_input.trim().is_empty() {
                                            self.pin_sig_input = sig_name.clone();
                                        }
                                    }
                                }
                            });
                        let can_add = !self.pin_sig_input.trim().is_empty() && !self.pin_loc_input.trim().is_empty();
                        if crate::ui_kit::table_button(ui, crate::ui_kit::ActionRole::Primary, "+ Gán", can_add).clicked() {
                            let sig = self.pin_sig_input.trim().to_string();
                            let pin = self.pin_loc_input.trim().to_uppercase();
                            let new_line = format!("set_location_assignment {pin} -to {sig}");
                            let suffix = format!(" -to {sig}");
                            let mut replaced = false;
                            let mut lines: Vec<String> = qsf
                                .lines()
                                .map(|l| {
                                    if l.trim_start().starts_with("set_location_assignment ") && l.trim_end().ends_with(&suffix) {
                                        replaced = true;
                                        new_line.clone()
                                    } else {
                                        l.to_string()
                                    }
                                })
                                .collect();
                            if !replaced {
                                lines.push(new_line);
                            }
                            *qsf = lines.join("\n");
                            if !qsf.ends_with('\n') {
                                qsf.push('\n');
                            }
                            qsf_changed = true;
                            self.status = format!("Đã gán {sig} → {pin}.");
                        }
                    });
                    ui.add_space(4.0);
                    egui::ScrollArea::vertical().show(ui, |ui| {
                        let resp = ui.add(
                            egui::TextEdit::multiline(qsf)
                                .code_editor()
                                .desired_width(f32::INFINITY)
                                .desired_rows(20),
                        );
                        if resp.changed() {
                            qsf_changed = true;
                        }
                    });
                }
                if qsf_changed || code_changed {
                    self.step_fpga_idx(idx, 0);
                }
    }

    fn scope_ui(&mut self, ui: &mut egui::Ui) {
        let Some(sim) = &self.sim else { return };
        ui.horizontal(|ui| {
            ui.strong("Dao động ký");
            ui.label("Thời gian/ô:");
            let before_ms = self.scope_ms;
            for ms in [0.5, 1.0, 2.0, 5.0] {
                ui.selectable_value(&mut self.scope_ms, ms, format!("{ms} ms"));
            }
            if self.scope_ms != before_ms {
                self.dirty_sol = true;
            }
        });
        let (r, _) = ui.allocate_exact_size(Vec2::new(ui.available_width(), ui.available_height().max(110.0)), Sense::hover());
        let p = ui.painter().with_clip_rect(r);
        p.rect_filled(r, 4.0, Color32::from_rgb(15, 22, 28));
        let span = self.scope_ms / 1000.0 * 10.0;
        let t1 = sim.trace.last().map(|(t, _)| *t).unwrap_or(sim.t).max(span);
        let t0 = t1 - span;
        let (mut vlo, mut vhi) = (0.0_f32, 5.0_f32);
        for (t, vs) in sim.trace.iter().filter(|(t, _)| *t >= t0) {
            let _ = t;
            for v in vs {
                vlo = vlo.min(*v as f32);
                vhi = vhi.max(*v as f32);
            }
        }
        let (vlo, vhi) = (vlo - 0.4, vhi + 0.6);
        let ymap = |v: f64| r.bottom() - ((v as f32 - vlo) / (vhi - vlo)).clamp(0.0, 1.0) * r.height();
        p.line_segment([Pos2::new(r.left(), ymap(0.0)), Pos2::new(r.right(), ymap(0.0))], Stroke::new(1.0_f32, Color32::from_rgb(70, 85, 95)));
        p.text(Pos2::new(r.left() + 4.0, ymap(0.0) - 2.0), Align2::LEFT_BOTTOM, "0 V", FontId::proportional(10.0), Color32::from_rgb(140, 155, 165));
        for (pi, &(ch, _)) in sim.probes.iter().enumerate() {
            let col = if ch == 1 { Color32::from_rgb(245, 200, 45) } else { Color32::from_rgb(75, 165, 245) };
            let pts: Vec<Pos2> = sim
                .trace
                .iter()
                .filter(|(t, _)| *t >= t0)
                .filter_map(|(t, vs)| {
                    let v = vs.get(pi).copied()?;
                    let x = r.left() + (((*t - t0) / span) as f32).clamp(0.0, 1.0) * r.width();
                    Some(Pos2::new(x, ymap(v)))
                })
                .collect();
            if pts.len() >= 2 {
                p.add(egui::Shape::line(pts, Stroke::new(1.5_f32, col)));
            }
        }
    }

    fn fmt_sec_div(s: f32) -> String {
        if s >= 1.0 { format!("{s:.0}s") }
        else if s >= 0.001 { format!("{:.0}ms", s * 1000.0) }
        else { format!("{:.0}us", s * 1_000_000.0) }
    }

    fn fmt_volt_div(v: f32) -> String {
        if v >= 1.0 { format!("{v:.1}V") }
        else { format!("{:.0}mV", v * 1000.0) }
    }

    fn format_vom_volts(val: f64) -> (bool, String, &'static str, f32) {
        let neg = val < -1e-4;
        let av = val.abs();
        if av < 0.0005 {
            (false, "0.000".into(), "V", 0.0)
        } else if av < 0.4 {
            let mv = av * 1000.0;
            let digits = if mv < 10.0 {
                format!("{mv:.2}")
            } else {
                format!("{mv:.1}")
            };
            (neg, digits, "mV", (mv / 400.0).clamp(0.0, 1.0) as f32)
        } else if av < 4.0 {
            (neg, format!("{av:.3}"), "V", (av / 4.0).clamp(0.0, 1.0) as f32)
        } else if av < 40.0 {
            (neg, format!("{av:.2}"), "V", (av / 40.0).clamp(0.0, 1.0) as f32)
        } else if av <= 600.0 {
            (neg, format!("{av:.1}"), "V", (av / 600.0).clamp(0.0, 1.0) as f32)
        } else {
            (false, "OL".into(), "V", 1.0)
        }
    }

    fn format_vom_amps(val: f64) -> (bool, String, &'static str, f32) {
        let neg = val < -1e-7;
        let ai = val.abs();
        if ai < 1e-6 {
            (false, "0.00".into(), "mA", 0.0)
        } else if ai < 0.0004 {
            let ua = ai * 1_000_000.0;
            (neg, format!("{ua:.1}"), "µA", (ua / 400.0).clamp(0.0, 1.0) as f32)
        } else if ai < 0.04 {
            let ma = ai * 1000.0;
            (neg, format!("{ma:.2}"), "mA", (ma / 40.0).clamp(0.0, 1.0) as f32)
        } else if ai < 0.4 {
            let ma = ai * 1000.0;
            (neg, format!("{ma:.1}"), "mA", (ma / 400.0).clamp(0.0, 1.0) as f32)
        } else if ai <= 10.0 {
            (neg, format!("{ai:.3}"), "A", (ai / 10.0).clamp(0.0, 1.0) as f32)
        } else if ai <= 100.0 {
            (neg, format!("{ai:.2}"), "A", 1.0)
        } else {
            (false, "OL".into(), "A", 1.0)
        }
    }

    fn format_vom_ohms(ohms: Option<f64>) -> (String, &'static str, f32) {
        let Some(r) = ohms else {
            return ("OL".into(), "Ω", 0.0);
        };
        if r < 400.0 {
            (format!("{r:.1}"), "Ω", (r / 400.0).clamp(0.0, 1.0) as f32)
        } else if r < 4_000.0 {
            let kr = r / 1000.0;
            (format!("{kr:.3}"), "kΩ", (kr / 4.0).clamp(0.0, 1.0) as f32)
        } else if r < 40_000.0 {
            let kr = r / 1000.0;
            (format!("{kr:.2}"), "kΩ", (kr / 40.0).clamp(0.0, 1.0) as f32)
        } else if r < 400_000.0 {
            let kr = r / 1000.0;
            (format!("{kr:.1}"), "kΩ", (kr / 400.0).clamp(0.0, 1.0) as f32)
        } else if r < 4_000_000.0 {
            let mr = r / 1_000_000.0;
            (format!("{mr:.3}"), "MΩ", (mr / 4.0).clamp(0.0, 1.0) as f32)
        } else if r <= 40_000_000.0 {
            let mr = r / 1_000_000.0;
            (format!("{mr:.2}"), "MΩ", (mr / 40.0).clamp(0.0, 1.0) as f32)
        } else {
            ("OL".into(), "MΩ", 1.0)
        }
    }

    fn compute_vom_display(&self, vi: usize, pwr: bool, mode: u8) -> crate::mod_view::VomDisplay {
        use crate::mod_view::{VomActiveMode, VomDisplay};
        let btn_is_ohm = (mode % 2) == 1;
        if !pwr {
            return VomDisplay {
                powered: false,
                active_mode: if btn_is_ohm { VomActiveMode::Ohm } else { VomActiveMode::Volt },
                is_ac: false,
                is_live_warn: false,
                negative: false,
                digits: String::new(),
                unit: String::new(),
                bar_frac: 0.0,
            };
        }

        let built = self.built.as_ref();
        let na = built.and_then(|b| b.net_at(Hole::Vom { board: vi as u8, pin: 0 }));
        let nc = built.and_then(|b| b.net_at(Hole::Vom { board: vi as u8, pin: 1 }));
        let nv = built.and_then(|b| b.net_at(Hole::Vom { board: vi as u8, pin: 2 }));

        let amp_id = (vi as u16) * 2 + 1;
        let volt_id = (vi as u16) * 2;
        let amp_reading = self.sim.as_ref().and_then(|s| s.meter_reading(amp_id));
        let volt_reading = self.sim.as_ref().and_then(|s| s.meter_reading(volt_id));

        let active_mode = if na.is_some() && nv.is_none() {
            VomActiveMode::Amp
        } else if na.is_some() && nv.is_some() {
            if self.sim_running && amp_reading.is_some_and(|r| r.value.abs() > 1e-5) {
                VomActiveMode::Amp
            } else if btn_is_ohm {
                VomActiveMode::Ohm
            } else {
                VomActiveMode::Volt
            }
        } else if btn_is_ohm {
            VomActiveMode::Ohm
        } else {
            VomActiveMode::Volt
        };

        match active_mode {
            VomActiveMode::Volt => {
                if self.sim_running {
                    if let (Some(v_net), Some(c_net)) = (nv, nc) {
                        let non_float = !self.sol.floating.get(v_net).copied().unwrap_or(true)
                            && !self.sol.floating.get(c_net).copied().unwrap_or(true);
                        if non_float {
                            if let Some(r) = volt_reading {
                                let (negative, digits, unit, bar_frac) = Self::format_vom_volts(r.value);
                                return VomDisplay {
                                    powered: true,
                                    active_mode,
                                    is_ac: r.is_ac,
                                    is_live_warn: false,
                                    negative,
                                    digits,
                                    unit: unit.into(),
                                    bar_frac,
                                };
                            }
                            let dv = self.sol.v.get(v_net).copied().unwrap_or(0.0)
                                - self.sol.v.get(c_net).copied().unwrap_or(0.0);
                            let (negative, digits, unit, bar_frac) = Self::format_vom_volts(dv);
                            return VomDisplay {
                                powered: true,
                                active_mode,
                                is_ac: false,
                                is_live_warn: false,
                                negative,
                                digits,
                                unit: unit.into(),
                                bar_frac,
                            };
                        }
                    }
                }
                VomDisplay {
                    powered: true,
                    active_mode,
                    is_ac: false,
                    is_live_warn: false,
                    negative: false,
                    digits: "0.000".into(),
                    unit: "V".into(),
                    bar_frac: 0.0,
                }
            }
            VomActiveMode::Amp => {
                if self.sim_running {
                    if let (Some(a_net), Some(c_net)) = (na, nc) {
                        let non_float = !self.sol.floating.get(a_net).copied().unwrap_or(true)
                            && !self.sol.floating.get(c_net).copied().unwrap_or(true);
                        if non_float {
                            if let Some(r) = amp_reading {
                                let (negative, digits, unit, bar_frac) = Self::format_vom_amps(r.value);
                                return VomDisplay {
                                    powered: true,
                                    active_mode,
                                    is_ac: r.is_ac,
                                    is_live_warn: false,
                                    negative,
                                    digits,
                                    unit: unit.into(),
                                    bar_frac,
                                };
                            }
                        }
                    }
                }
                VomDisplay {
                    powered: true,
                    active_mode,
                    is_ac: false,
                    is_live_warn: false,
                    negative: false,
                    digits: "0.00".into(),
                    unit: "mA".into(),
                    bar_frac: 0.0,
                }
            }
            VomActiveMode::Ohm => {
                if let (Some(b), Some(v_net), Some(c_net)) = (built, nv, nc) {
                    if self.sim_running && v_net != c_net {
                        let non_float = !self.sol.floating.get(v_net).copied().unwrap_or(true)
                            && !self.sol.floating.get(c_net).copied().unwrap_or(true);
                        if non_float {
                            let dv = (self.sol.v.get(v_net).copied().unwrap_or(0.0)
                                - self.sol.v.get(c_net).copied().unwrap_or(0.0))
                            .abs();
                            let live = dv > 0.05 || volt_reading.is_some_and(|r| r.total_rms > 0.05);
                            if live {
                                return VomDisplay {
                                    powered: true,
                                    active_mode,
                                    is_ac: false,
                                    is_live_warn: true,
                                    negative: false,
                                    digits: "OL".into(),
                                    unit: "Ω".into(),
                                    bar_frac: 1.0,
                                };
                            }
                        }
                    }
                    let r_eq = b.circuit.measure_resistance(v_net, c_net, &self.vom_input_parts);
                    let (digits, unit, bar_frac) = Self::format_vom_ohms(r_eq);
                    return VomDisplay {
                        powered: true,
                        active_mode,
                        is_ac: false,
                        is_live_warn: false,
                        negative: false,
                        digits,
                        unit: unit.into(),
                        bar_frac,
                    };
                }
                VomDisplay {
                    powered: true,
                    active_mode,
                    is_ac: false,
                    is_live_warn: false,
                    negative: false,
                    digits: "OL".into(),
                    unit: "Ω".into(),
                    bar_frac: 0.0,
                }
            }
        }
    }

    fn paint_scope_bench(
        &mut self,
        ui: &mut egui::Ui,
        p: &egui::Painter,
        sr: Rect,
        si: usize,
        kit_scale: f32,
        sim_snap: Option<&(Vec<(u8, orion_core::circuit::Net)>, Vec<(f64, Vec<f64>)>, f64)>,
    ) -> bool {
        let mut over_ctrl = false;
        let k = kit_scale;
        let sp = |x: f32, y: f32| sr.min + Vec2::new(x, y) * k;

        // Vỏ máy hiện sóng OWON-style
        p.rect_filled(sr, 6.0 * k, Color32::from_rgb(228, 232, 238));
        p.rect_stroke(sr, 6.0 * k, Stroke::new((1.5 * k).max(1.0), Color32::from_rgb(130, 140, 152)), StrokeKind::Inside);

        // Nhãn trên đầu máy
        if k >= 0.35 {
            p.text(sp(16.0, 11.0), Align2::LEFT_CENTER, format!("ORION SCOPE #{}", si + 1), FontId::proportional((9.0 * k).max(6.0)), Color32::from_rgb(55, 65, 80));
        }

        // Khung màn hình
        let bezel = Rect::from_min_max(sp(12.0, 20.0), sp(268.0, 186.0));
        p.rect_filled(bezel, 4.0 * k, Color32::from_rgb(30, 34, 40));
        let scr = bezel.shrink(4.0 * k);
        p.rect_filled(scr, 2.0 * k, Color32::from_rgb(10, 14, 18));

        // Lưới 10x8 ô
        let grid_col = Color32::from_rgba_unmultiplied(65, 80, 95, 110);
        for gx in 1..10 {
            let x = scr.left() + scr.width() * (gx as f32 / 10.0);
            p.line_segment([Pos2::new(x, scr.top()), Pos2::new(x, scr.bottom())], Stroke::new(0.7_f32, grid_col));
        }
        for gy in 1..8 {
            let y = scr.top() + scr.height() * (gy as f32 / 8.0);
            p.line_segment([Pos2::new(scr.left(), y), Pos2::new(scr.right(), y)], Stroke::new(0.7_f32, grid_col));
        }
        p.line_segment([Pos2::new(scr.left(), scr.center().y), Pos2::new(scr.right(), scr.center().y)], Stroke::new(1.0_f32, Color32::from_rgb(70, 90, 110)));
        p.line_segment([Pos2::new(scr.center().x, scr.top()), Pos2::new(scr.center().x, scr.bottom())], Stroke::new(1.0_f32, Color32::from_rgb(70, 90, 110)));

        // Tìm chỉ số kênh trong sim.probes
        let base_tag = 100u8 + (si as u8) * 4;
        let idx_of = |pin: u8| -> Option<usize> {
            sim_snap.and_then(|(probes, _, _)| probes.iter().position(|&(ch, _)| ch == base_tag + pin))
        };
        let (i1, i2, itrig, ignd) = (idx_of(0), idx_of(1), idx_of(2), idx_of(3));

        let mut sc = self.scopes[si].clone();

        // Tính trigger & vẽ sóng
        let span = (sc.sec_per_div as f64 * 10.0).max(1e-6);
        if let Some((_, trace, t_now)) = sim_snap {
            let get_v = |vs: &[f64], ch_i: Option<usize>| -> f32 {
                let vg = ignd.and_then(|g| vs.get(g).copied()).unwrap_or(0.0);
                let vc = ch_i.and_then(|c| vs.get(c).copied()).unwrap_or(0.0);
                (vc - vg) as f32
            };
            let t_last = trace.last().map(|(t, _)| *t).unwrap_or(*t_now).max(span);
            let trig_idx = match sc.trig_src { 0 => i1, 1 => i2, _ => itrig };
            let mut t_start = t_last - span;
            let mut triggered = false;
            if let Some(ti) = trig_idx {
                let mut prev: Option<(f64, f32)> = None;
                let mut found_t = None;
                for (t, vs) in trace.iter().rev() {
                    if *t < t_last - span * 2.5 { break; }
                    let v = get_v(vs, Some(ti));
                    if let Some((pt, pv)) = prev {
                        let crossed = if sc.trig_rising { v <= sc.trig_level && pv >= sc.trig_level && pv > v } else { v >= sc.trig_level && pv <= sc.trig_level && pv < v };
                        if crossed && *t <= t_last - span * 0.5 && *t >= span * 0.5 {
                            found_t = Some((*t + pt) * 0.5);
                            break;
                        }
                    }
                    prev = Some((*t, v));
                }
                if let Some(tt) = found_t {
                    t_start = tt - span * 0.5;
                    triggered = true;
                }
            }
            t_start -= sc.pos_x as f64 * sc.sec_per_div as f64;
            let t_end = t_start + span;
            let px_per_div_y = scr.height() / 8.0;
            let y_of = |v: f32, v_div: f32, pos: f32| -> f32 {
                let divs = v / v_div.max(0.01) + pos;
                (scr.center().y - divs * px_per_div_y).clamp(scr.top(), scr.bottom())
            };

            // Đường mức Trigger
            let trig_vdiv = if sc.trig_src == 1 { sc.v_div_2 } else { sc.v_div_1 };
            let trig_pos = if sc.trig_src == 1 { sc.pos_2 } else { sc.pos_1 };
            let ty = y_of(sc.trig_level, trig_vdiv, trig_pos);
            p.line_segment([Pos2::new(scr.left(), ty), Pos2::new(scr.right(), ty)], Stroke::new(1.0_f32, Color32::from_rgba_unmultiplied(255, 120, 60, 140)));

            for (ch_on, ch_i, v_div, pos, col) in [
                (sc.ch1_on, i1, sc.v_div_1, sc.pos_1, Color32::from_rgb(245, 200, 45)),
                (sc.ch2_on, i2, sc.v_div_2, sc.pos_2, Color32::from_rgb(75, 165, 245)),
            ] {
                if !ch_on || ch_i.is_none() { continue; }
                let mut pts: Vec<Pos2> = Vec::new();
                for (t, vs) in trace.iter() {
                    if *t < t_start - span * 0.1 || *t > t_end + span * 0.1 { continue; }
                    let v = get_v(vs, ch_i);
                    let x = scr.left() + (((*t - t_start) / span) as f32).clamp(0.0, 1.0) * scr.width();
                    let y = y_of(v, v_div, pos);
                    pts.push(Pos2::new(x, y));
                }
                if pts.len() >= 2 {
                    p.add(egui::Shape::line(pts, Stroke::new((1.5 * k).max(1.0), col)));
                }
            }
            if k >= 0.35 {
                let trig_lbl = if triggered { "Trig'd" } else { "Auto" };
                p.text(Pos2::new(scr.left() + 4.0 * k, scr.top() + 3.0 * k), Align2::LEFT_TOP, trig_lbl, FontId::monospace((8.5 * k).max(6.0)), if triggered { Color32::from_rgb(90, 230, 130) } else { Color32::from_rgb(245, 200, 75) });
            }
        }

        // Thông số dưới màn hình (M, CH1, CH2, Trig)
        if k >= 0.35 {
            let fz = (8.0 * k).max(6.0);
            p.text(Pos2::new(scr.left() + 4.0 * k, scr.bottom() - 3.0 * k), Align2::LEFT_BOTTOM, format!("M:{}  1:{}  2:{}  T:{:.1}V", Self::fmt_sec_div(sc.sec_per_div), Self::fmt_volt_div(sc.v_div_1), Self::fmt_volt_div(sc.v_div_2), sc.trig_level), FontId::monospace(fz), Color32::from_rgb(210, 220, 232));
        }

        // Nút bấm & núm vặn bên phải
        let mut scope_btn = |id_tag: &str, x: f32, y: f32, w: f32, h: f32, label: &str, bg: Color32, fg: Color32| -> bool {
            let r = Rect::from_min_size(sp(x, y), Vec2::new(w, h) * k);
            let resp = ui.interact(r, ui.id().with(("sc_btn", si, id_tag)), Sense::click());
            p.rect_filled(r, 3.0 * k, if resp.hovered() { bg.gamma_multiply(1.15) } else { bg });
            p.rect_stroke(r, 3.0 * k, Stroke::new(1.0_f32, Color32::from_rgb(100, 110, 125)), StrokeKind::Inside);
            if k >= 0.3 {
                p.text(r.center(), Align2::CENTER_CENTER, label, FontId::proportional((8.5 * k).max(6.0)), fg);
            }
            resp.hovered() || resp.is_pointer_button_down_on() || resp.clicked();
            if resp.hovered() || resp.is_pointer_button_down_on() {
                ui.ctx().set_cursor_icon(egui::CursorIcon::PointingHand);
            }
            resp.clicked()
        };

        if scope_btn("auto", 278.0, 22.0, 88.0, 22.0, "AUTO", Color32::from_rgb(45, 183, 163), Color32::WHITE) {
            if let Some((_, trace, t_now)) = sim_snap {
                let get_v = |vs: &[f64], ch_i: Option<usize>| -> f32 {
                    let vg = ignd.and_then(|g| vs.get(g).copied()).unwrap_or(0.0);
                    let vc = ch_i.and_then(|c| vs.get(c).copied()).unwrap_or(0.0);
                    (vc - vg) as f32
                };
                let t_last = trace.last().map(|(t, _)| *t).unwrap_or(*t_now);
                let recent: Vec<&(f64, Vec<f64>)> = trace.iter().rev().take(2000).filter(|(t, _)| *t >= t_last - 2.5).collect();
                for (ch_i, v_div_out, pos_out) in [(i1, &mut sc.v_div_1, &mut sc.pos_1), (i2, &mut sc.v_div_2, &mut sc.pos_2)] {
                    if let Some(ci) = ch_i {
                        let (mut vmin, mut vmax) = (f32::MAX, f32::MIN);
                        for (_, vs) in &recent {
                            let v = get_v(vs, Some(ci));
                            vmin = vmin.min(v);
                            vmax = vmax.max(v);
                        }
                        if vmin < vmax {
                            let vpp = (vmax - vmin).max(0.2);
                            *v_div_out = SCOPE_V_DIVS.iter().copied().find(|&vd| vd * 4.2 >= vpp).unwrap_or(10.0);
                            let mid = (vmin + vmax) * 0.5;
                            *pos_out = (-mid / *v_div_out).clamp(-3.0, 3.0);
                        }
                    }
                }
                if let Some(ti) = i1.or(i2).or(itrig) {
                    let (mut vmin, mut vmax) = (f32::MAX, f32::MIN);
                    for (_, vs) in &recent {
                        let v = get_v(vs, Some(ti));
                        vmin = vmin.min(v);
                        vmax = vmax.max(v);
                    }
                    let mid = if vmin < vmax { (vmin + vmax) * 0.5 } else { 2.5 };
                    sc.trig_level = mid;
                    let mut crossings = Vec::new();
                    let mut prev: Option<f32> = None;
                    for (t, vs) in recent.iter().rev() {
                        let v = get_v(vs, Some(ti));
                        if let Some(pv) = prev {
                            if pv <= mid && v > mid {
                                crossings.push(*t);
                            }
                        }
                        prev = Some(v);
                    }
                    if crossings.len() >= 2 {
                        let period = (crossings.last().unwrap() - crossings.first().unwrap()) / (crossings.len() - 1) as f64;
                        let target_sd = (period * 3.0 / 10.0) as f32;
                        sc.sec_per_div = *SCOPE_SEC_DIVS.iter().min_by(|a, b| ((*a - target_sd).abs()).total_cmp(&((*b - target_sd).abs()))).unwrap_or(&0.001);
                    }
                }
                sc.pos_x = 0.0;
                self.status = "Scope: Đã tự động căn chỉnh (Auto).".into();
            }
        }
        if scope_btn("run", 374.0, 22.0, 88.0, 22.0, if sc.run_stop { "RUN" } else { "STOP" }, if sc.run_stop { Color32::from_rgb(46, 150, 82) } else { Color32::from_rgb(185, 65, 65) }, Color32::WHITE) {
            sc.run_stop = !sc.run_stop;
        }

        // Núm vặn xoay (drag hoặc lăn chuột)
        let mut knob_step = |id_tag: &str, cx: f32, cy: f32, radius: f32, label: &str, ring_col: Color32, norm_val: f32| -> (i32, bool) {
            let c = sp(cx, cy);
            let r = (radius * k).max(6.0);
            let hit = Rect::from_center_size(c, Vec2::splat(r * 2.4));
            let resp = ui.interact(hit, ui.id().with(("sc_knob", si, id_tag)), Sense::click_and_drag());
            p.circle_filled(c, r, Color32::from_rgb(245, 247, 250));
            p.circle_stroke(c, r, Stroke::new((2.0 * k).max(1.0), ring_col));
            let ang = -2.2 + norm_val.clamp(0.0, 1.0) * 4.4;
            p.line_segment([c, c + Vec2::new(ang.sin(), -ang.cos()) * (r * 0.78)], Stroke::new((2.0 * k).max(1.2), Color32::from_rgb(55, 110, 200)));
            if k >= 0.3 {
                p.text(c + Vec2::new(0.0, r + 6.5 * k), Align2::CENTER_CENTER, label, FontId::proportional((7.0 * k).max(5.5)), Color32::from_rgb(50, 60, 75));
            }
            let mut delta_steps = 0i32;
            if resp.dragged() {
                let d = resp.drag_delta().x - resp.drag_delta().y;
                if d.abs() >= 4.0 { delta_steps += if d > 0.0 { 1 } else { -1 }; }
            }
            if resp.hovered() {
                let scroll = ui.input(|i| i.smooth_scroll_delta.y);
                if scroll.abs() > 2.0 { delta_steps += if scroll > 0.0 { 1 } else { -1 }; }
            }
            (delta_steps, resp.double_clicked())
        };
        if let Some(pos) = ui.ctx().pointer_latest_pos() {
            let ctrl_zone = Rect::from_min_max(sp(272.0, 18.0), sp(468.0, 212.0));
            if ctrl_zone.contains(pos) { over_ctrl = true; }
        }

        // Hàng 1: Sec/div, H-Pos, Trig Level
        let s_idx = SCOPE_SEC_DIVS.iter().position(|&x| (x - sc.sec_per_div).abs() < 1e-6).unwrap_or(3);
        let (ds, _) = knob_step("sec", 302.0, 72.0, 14.0, &format!("Sec:{}", Self::fmt_sec_div(sc.sec_per_div)), Color32::from_rgb(100, 115, 135), s_idx as f32 / (SCOPE_SEC_DIVS.len() - 1) as f32);
        if ds != 0 {
            let ni = (s_idx as i32 + ds).clamp(0, SCOPE_SEC_DIVS.len() as i32 - 1) as usize;
            sc.sec_per_div = SCOPE_SEC_DIVS[ni];
        }

        let (dh, dh_rst) = knob_step("hpos", 368.0, 72.0, 14.0, &format!("H:{:+.1}", sc.pos_x), Color32::from_rgb(45, 183, 163), ((sc.pos_x + 5.0) / 10.0).clamp(0.0, 1.0));
        if dh_rst { sc.pos_x = 0.0; }
        else if dh != 0 { sc.pos_x = (sc.pos_x + dh as f32 * 0.2).clamp(-5.0, 5.0); }

        let (dt, _) = knob_step("trig", 434.0, 72.0, 14.0, &format!("Trig:{:.1}V", sc.trig_level), Color32::from_rgb(220, 115, 50), ((sc.trig_level + 10.0) / 20.0).clamp(0.0, 1.0));
        if dt != 0 {
            sc.trig_level = (sc.trig_level + dt as f32 * 0.25).clamp(-15.0, 15.0);
        }

        // Hàng 2: CH1 V/div, Pos1, CH2 V/div, Pos2
        let v1_idx = SCOPE_V_DIVS.iter().position(|&x| (x - sc.v_div_1).abs() < 1e-4).unwrap_or(4);
        let (dv1, _) = knob_step("v1", 296.0, 132.0, 13.0, &format!("1:{}", Self::fmt_volt_div(sc.v_div_1)), Color32::from_rgb(230, 185, 35), v1_idx as f32 / (SCOPE_V_DIVS.len() - 1) as f32);
        if dv1 != 0 {
            let ni = (v1_idx as i32 + dv1).clamp(0, SCOPE_V_DIVS.len() as i32 - 1) as usize;
            sc.v_div_1 = SCOPE_V_DIVS[ni];
        }

        let (dp1, dp1_rst) = knob_step("p1", 344.0, 132.0, 12.0, &format!("P1:{:+.1}", sc.pos_1), Color32::from_rgb(230, 185, 35), ((sc.pos_1 + 4.0) / 8.0).clamp(0.0, 1.0));
        if dp1_rst { sc.pos_1 = 0.0; }
        else if dp1 != 0 { sc.pos_1 = (sc.pos_1 + dp1 as f32 * 0.2).clamp(-4.0, 4.0); }

        let v2_idx = SCOPE_V_DIVS.iter().position(|&x| (x - sc.v_div_2).abs() < 1e-4).unwrap_or(4);
        let (dv2, _) = knob_step("v2", 392.0, 132.0, 13.0, &format!("2:{}", Self::fmt_volt_div(sc.v_div_2)), Color32::from_rgb(75, 165, 245), v2_idx as f32 / (SCOPE_V_DIVS.len() - 1) as f32);
        if dv2 != 0 {
            let ni = (v2_idx as i32 + dv2).clamp(0, SCOPE_V_DIVS.len() as i32 - 1) as usize;
            sc.v_div_2 = SCOPE_V_DIVS[ni];
        }

        let (dp2, dp2_rst) = knob_step("p2", 440.0, 132.0, 12.0, &format!("P2:{:+.1}", sc.pos_2), Color32::from_rgb(75, 165, 245), ((sc.pos_2 + 4.0) / 8.0).clamp(0.0, 1.0));
        if dp2_rst { sc.pos_2 = 0.0; }
        else if dp2 != 0 { sc.pos_2 = (sc.pos_2 + dp2 as f32 * 0.2).clamp(-4.0, 4.0); }

        // Nút bật/tắt CH1, CH2, nguồn Trigger & cạnh Trigger
        if scope_btn("ch1_on", 278.0, 178.0, 42.0, 20.0, "CH1", if sc.ch1_on { Color32::from_rgb(235, 190, 45) } else { Color32::from_rgb(160, 165, 172) }, Color32::BLACK) {
            sc.ch1_on = !sc.ch1_on;
        }
        if scope_btn("ch2_on", 326.0, 178.0, 42.0, 20.0, "CH2", if sc.ch2_on { Color32::from_rgb(75, 165, 245) } else { Color32::from_rgb(160, 165, 172) }, Color32::WHITE) {
            sc.ch2_on = !sc.ch2_on;
        }
        let src_lbl = match sc.trig_src { 0 => "T:CH1", 1 => "T:CH2", _ => "T:EXT" };
        if scope_btn("tsrc", 374.0, 178.0, 52.0, 20.0, src_lbl, Color32::from_rgb(200, 206, 214), Color32::BLACK) {
            sc.trig_src = (sc.trig_src + 1) % 3;
        }
        if scope_btn("tedge", 432.0, 178.0, 30.0, 20.0, if sc.trig_rising { "↗" } else { "↘" }, Color32::from_rgb(200, 206, 214), Color32::BLACK) {
            sc.trig_rising = !sc.trig_rising;
        }

        // 4 đầu cắm BNC ở cạnh dưới: CH1, CH2, TRIG, GND
        for (pin, lbl, col) in [
            (0u8, "CH1", Color32::from_rgb(245, 200, 45)),
            (1u8, "CH2", Color32::from_rgb(75, 165, 245)),
            (2u8, "TRIG", Color32::from_rgb(235, 130, 55)),
            (3u8, "GND", Color32::from_rgb(55, 62, 70)),
        ] {
            if let Some(lp) = scope_pin_pos(pin) {
                let c = sr.min + lp.to_vec2() * k;
                let r_bnc = (9.5 * k).max(3.5);
                p.circle_filled(c, r_bnc, Color32::from_rgb(180, 186, 194));
                p.circle_stroke(c, r_bnc, Stroke::new((1.6 * k).max(1.0), col));
                p.circle_filled(c, r_bnc * 0.45, Color32::from_rgb(28, 32, 38));
                if k >= 0.3 {
                    p.text(c - Vec2::new(0.0, r_bnc + 6.5 * k), Align2::CENTER_CENTER, lbl, FontId::proportional((7.5 * k).max(5.5)), Color32::from_rgb(45, 55, 68));
                }
            }
        }

        self.scopes[si] = sc;
        over_ctrl
    }

    fn paint_supply_bench(
        &mut self,
        ui: &mut egui::Ui,
        p: &egui::Painter,
        sr: Rect,
        si: usize,
        kit_scale: f32,
    ) -> bool {
        let mut over_ctrl = false;
        let k = kit_scale;
        let sp = |x: f32, y: f32| sr.min + Vec2::new(x, y) * k;
        let mut sb = self.supplies_bench[si].clone();
        let mut changed = false;

        // Vỏ máy đồng bộ style Scope
        p.rect_filled(sr, 6.0 * k, Color32::from_rgb(228, 232, 238));
        p.rect_stroke(sr, 6.0 * k, Stroke::new((1.5 * k).max(1.0), Color32::from_rgb(130, 140, 152)), StrokeKind::Inside);
        if k >= 0.35 {
            p.text(sp(14.0, 11.0), Align2::LEFT_CENTER, format!("ORION DC SUPPLY #{}", si + 1), FontId::proportional((9.0 * k).max(6.0)), Color32::from_rgb(55, 65, 80));
        }

        // Màn hình OLED tối
        let bezel = Rect::from_min_max(sp(12.0, 22.0), sp(166.0, 146.0));
        p.rect_filled(bezel, 4.0 * k, Color32::from_rgb(30, 34, 40));
        let scr = bezel.shrink(4.0 * k);
        p.rect_filled(scr, 2.0 * k, Color32::from_rgb(10, 14, 18));

        let current = self.supply_part_map.get(&(si as u8))
            .and_then(|pi| self.sol.supply_i.get(pi).copied())
            .unwrap_or(0.0);
        if k >= 0.3 {
            if sb.on {
                p.text(Pos2::new(scr.left() + 10.0 * k, scr.top() + 26.0 * k), Align2::LEFT_CENTER, format!("{:.2} V", sb.volts), FontId::monospace((20.0 * k).max(8.0)), Color32::from_rgb(45, 212, 191));
                p.text(Pos2::new(scr.left() + 10.0 * k, scr.top() + 62.0 * k), Align2::LEFT_CENTER, format!("{:.2} A", current), FontId::monospace((16.0 * k).max(7.0)), Color32::from_rgb(245, 200, 75));
                p.text(Pos2::new(scr.left() + 10.0 * k, scr.bottom() - 12.0 * k), Align2::LEFT_CENTER, "CV · OUTPUT ON", FontId::monospace((8.0 * k).max(5.5)), Color32::from_rgb(90, 230, 130));
            } else {
                p.text(scr.center(), Align2::CENTER_CENTER, "OUTPUT OFF", FontId::monospace((14.0 * k).max(7.0)), Color32::from_rgb(150, 160, 175));
            }
        }

        // Nút ON/OFF
        let btn_r = Rect::from_min_size(sp(176.0, 24.0), Vec2::new(72.0, 22.0) * k);
        let b_resp = ui.interact(btn_r, ui.id().with(("sup_b_on", si)), Sense::click());
        let bg = if sb.on { Color32::from_rgb(46, 150, 82) } else { Color32::from_rgb(185, 65, 65) };
        p.rect_filled(btn_r, 3.0 * k, if b_resp.hovered() { bg.gamma_multiply(1.15) } else { bg });
        p.rect_stroke(btn_r, 3.0 * k, Stroke::new(1.0_f32, Color32::from_rgb(100, 110, 125)), StrokeKind::Inside);
        if k >= 0.3 {
            p.text(btn_r.center(), Align2::CENTER_CENTER, if sb.on { "ON" } else { "OFF" }, FontId::proportional((8.5 * k).max(6.0)), Color32::WHITE);
        }
        if b_resp.clicked() {
            sb.on = !sb.on;
            changed = true;
        }

        // Núm vặn Volts (0..30V)
        let kc = sp(212.0, 96.0);
        let kr = (22.0 * k).max(7.0);
        let k_resp = ui.interact(Rect::from_center_size(kc, Vec2::splat(kr * 2.4)), ui.id().with(("sup_b_knob", si)), Sense::click_and_drag());
        p.circle_filled(kc, kr, Color32::from_rgb(245, 247, 250));
        p.circle_stroke(kc, kr, Stroke::new((2.0 * k).max(1.0), Color32::from_rgb(45, 183, 163)));
        let ang = -2.2 + (sb.volts as f32 / 30.0).clamp(0.0, 1.0) * 4.4;
        p.line_segment([kc, kc + Vec2::new(ang.sin(), -ang.cos()) * (kr * 0.78)], Stroke::new((2.0 * k).max(1.2), Color32::from_rgb(55, 110, 200)));
        if k >= 0.3 {
            p.text(kc + Vec2::new(0.0, kr + 9.0 * k), Align2::CENTER_CENTER, "VOLTS (0-30V)", FontId::proportional((7.5 * k).max(5.5)), Color32::from_rgb(50, 60, 75));
        }
        if k_resp.dragged() {
            let d = k_resp.drag_delta();
            let dv = (d.x - d.y) as f64 * 0.12;
            sb.volts = ((sb.volts + dv).clamp(0.0, 30.0) * 100.0).round() / 100.0;
            changed = true;
        }
        if k_resp.hovered() {
            let scroll = ui.input(|i| i.smooth_scroll_delta.y);
            if scroll.abs() > 2.0 {
                let step = if scroll > 0.0 { 0.5 } else { -0.5 };
                sb.volts = ((sb.volts + step).clamp(0.0, 30.0) * 100.0).round() / 100.0;
                changed = true;
            }
        }

        if let Some(pos) = ui.ctx().pointer_latest_pos() {
            if Rect::from_min_max(sp(170.0, 20.0), sp(254.0, 146.0)).contains(pos) {
                over_ctrl = true;
            }
        }

        // 2 đầu cắm + / - ở cạnh dưới
        for (pin, lbl, col) in [
            (0u8, "+", Color32::from_rgb(210, 48, 42)),
            (1u8, "−", Color32::from_rgb(55, 62, 70)),
        ] {
            if let Some(lp) = supply_pin_pos(pin) {
                let c = sr.min + lp.to_vec2() * k;
                let r_bnc = (9.5 * k).max(3.5);
                p.circle_filled(c, r_bnc, Color32::from_rgb(180, 186, 194));
                p.circle_stroke(c, r_bnc, Stroke::new((1.6 * k).max(1.0), col));
                p.circle_filled(c, r_bnc * 0.45, Color32::from_rgb(28, 32, 38));
                if k >= 0.3 {
                    p.text(c - Vec2::new(0.0, r_bnc + 6.5 * k), Align2::CENTER_CENTER, lbl, FontId::proportional((8.0 * k).max(5.5)), Color32::from_rgb(45, 55, 68));
                }
            }
        }

        self.supplies_bench[si] = sb;
        if changed {
            self.dirty_sol = true;
        }
        over_ctrl
    }

    fn paint_gen_bench(
        &mut self,
        ui: &mut egui::Ui,
        p: &egui::Painter,
        gr: Rect,
        gi: usize,
        kit_scale: f32,
    ) -> bool {
        let mut over_ctrl = false;
        let k = kit_scale;
        let sp = |x: f32, y: f32| gr.min + Vec2::new(x, y) * k;
        let mut gb = self.gens_bench[gi].clone();
        let mut changed = false;

        // Vỏ máy đồng bộ style Scope
        p.rect_filled(gr, 6.0 * k, Color32::from_rgb(228, 232, 238));
        p.rect_stroke(gr, 6.0 * k, Stroke::new((1.5 * k).max(1.0), Color32::from_rgb(130, 140, 152)), StrokeKind::Inside);
        if k >= 0.35 {
            p.text(sp(14.0, 11.0), Align2::LEFT_CENTER, format!("ORION GENERATOR #{}", gi + 1), FontId::proportional((9.0 * k).max(6.0)), Color32::from_rgb(55, 65, 80));
        }

        // Màn hình OLED tối
        let bezel = Rect::from_min_max(sp(12.0, 22.0), sp(198.0, 160.0));
        p.rect_filled(bezel, 4.0 * k, Color32::from_rgb(30, 34, 40));
        let scr = bezel.shrink(4.0 * k);
        p.rect_filled(scr, 2.0 * k, Color32::from_rgb(10, 14, 18));

        if k >= 0.3 {
            let ftxt = if gb.freq >= 1_000_000.0 { format!("{:.2} MHz", gb.freq / 1e6) }
                else if gb.freq >= 1000.0 { format!("{:.2} kHz", gb.freq / 1000.0) }
                else { format!("{:.1} Hz", gb.freq) };
            let wtxt = match gb.wave { 0 => "SQUARE", 1 => "SINE", _ => "TRIANGLE" };
            let col_main = if gb.on { Color32::from_rgb(245, 200, 75) } else { Color32::from_rgb(130, 140, 152) };
            p.text(Pos2::new(scr.left() + 10.0 * k, scr.top() + 24.0 * k), Align2::LEFT_CENTER, ftxt, FontId::monospace((17.0 * k).max(8.0)), col_main);
            p.text(Pos2::new(scr.left() + 10.0 * k, scr.top() + 54.0 * k), Align2::LEFT_CENTER, format!("Vpp: {:.2} V", gb.vpp), FontId::monospace((13.0 * k).max(7.0)), Color32::from_rgb(75, 165, 245));
            p.text(Pos2::new(scr.left() + 10.0 * k, scr.top() + 80.0 * k), Align2::LEFT_CENTER, format!("Off: {:.2} V", gb.offset_v), FontId::monospace((13.0 * k).max(7.0)), Color32::from_rgb(45, 212, 191));
            p.text(Pos2::new(scr.left() + 10.0 * k, scr.bottom() - 14.0 * k), Align2::LEFT_CENTER, if gb.on { format!("{wtxt} · ON") } else { format!("{wtxt} · OFF") }, FontId::monospace((8.5 * k).max(5.5)), if gb.on { Color32::from_rgb(90, 230, 130) } else { Color32::from_rgb(160, 170, 180) });
        }

        // Nút ON/OFF + 3 nút dạng sóng
        let btn_on = Rect::from_min_size(sp(206.0, 22.0), Vec2::new(122.0, 22.0) * k);
        let r_on = ui.interact(btn_on, ui.id().with(("gen_b_on", gi)), Sense::click());
        let bg_on = if gb.on { Color32::from_rgb(46, 150, 82) } else { Color32::from_rgb(185, 65, 65) };
        p.rect_filled(btn_on, 3.0 * k, if r_on.hovered() { bg_on.gamma_multiply(1.15) } else { bg_on });
        p.rect_stroke(btn_on, 3.0 * k, Stroke::new(1.0_f32, Color32::from_rgb(100, 110, 125)), StrokeKind::Inside);
        if k >= 0.3 {
            p.text(btn_on.center(), Align2::CENTER_CENTER, if gb.on { "OUTPUT ON" } else { "OUTPUT OFF" }, FontId::proportional((8.0 * k).max(6.0)), Color32::WHITE);
        }
        if r_on.clicked() {
            gb.on = !gb.on;
            changed = true;
        }

        for (wi, wlbl) in [(0u8, "SQR"), (1, "SIN"), (2, "TRI")] {
            let wr = Rect::from_min_size(sp(206.0 + (wi as f32) * 42.0, 50.0), Vec2::new(38.0, 20.0) * k);
            let rw = ui.interact(wr, ui.id().with(("gen_b_w", gi, wi)), Sense::click());
            let active = gb.wave == wi;
            let bg = if active { Color32::from_rgb(45, 183, 163) } else { Color32::from_rgb(195, 202, 212) };
            p.rect_filled(wr, 3.0 * k, bg);
            p.rect_stroke(wr, 3.0 * k, Stroke::new(1.0_f32, Color32::from_rgb(100, 110, 125)), StrokeKind::Inside);
            if k >= 0.3 {
                p.text(wr.center(), Align2::CENTER_CENTER, wlbl, FontId::proportional((7.5 * k).max(5.5)), if active { Color32::WHITE } else { Color32::BLACK });
            }
            if rw.clicked() {
                gb.wave = wi;
                changed = true;
            }
        }

        // 3 núm vặn: Freq, Vpp, Offset
        let knobs = [
            ("freq", 226.0, 108.0, Color32::from_rgb(245, 200, 45), "FREQ", (gb.freq.max(1.0).log10() / 6.0).clamp(0.0, 1.0) as f32),
            ("vpp", 272.0, 108.0, Color32::from_rgb(75, 165, 245), "Vpp", (gb.vpp / 10.0).clamp(0.0, 1.0) as f32),
            ("off", 312.0, 108.0, Color32::from_rgb(45, 183, 163), "OFF", ((gb.offset_v + 5.0) / 10.0).clamp(0.0, 1.0) as f32),
        ];
        for (ki, (tag, cx, cy, ring_col, lbl, frac)) in knobs.into_iter().enumerate() {
            let kc = sp(cx, cy);
            let kr = (14.0 * k).max(6.0);
            let rk = ui.interact(Rect::from_center_size(kc, Vec2::splat(kr * 2.4)), ui.id().with(("gen_b_k", gi, tag)), Sense::click_and_drag());
            p.circle_filled(kc, kr, Color32::from_rgb(245, 247, 250));
            p.circle_stroke(kc, kr, Stroke::new((2.0 * k).max(1.0), ring_col));
            let ang = -2.2 + frac * 4.4;
            p.line_segment([kc, kc + Vec2::new(ang.sin(), -ang.cos()) * (kr * 0.78)], Stroke::new((1.8 * k).max(1.1), Color32::from_rgb(55, 110, 200)));
            if k >= 0.3 {
                p.text(kc + Vec2::new(0.0, kr + 8.0 * k), Align2::CENTER_CENTER, lbl, FontId::proportional((7.5 * k).max(5.5)), Color32::from_rgb(50, 60, 75));
            }
            let mut delta = 0.0_f64;
            if rk.dragged() {
                let d = rk.drag_delta();
                delta += (d.x - d.y) as f64 / (6.0 * kr as f64);
            }
            if rk.hovered() {
                let scroll = ui.input(|i| i.smooth_scroll_delta.y);
                if scroll.abs() > 2.0 {
                    delta += if scroll > 0.0 { 0.04 } else { -0.04 };
                }
            }
            if delta.abs() > 1e-6 {
                let nf = (frac as f64 + delta).clamp(0.0, 1.0);
                match ki {
                    0 => gb.freq = (10f64.powf(6.0 * nf) * 100.0).round() / 100.0,
                    1 => gb.vpp = (nf * 10.0 * 100.0).round() / 100.0,
                    _ => gb.offset_v = ((nf * 10.0 - 5.0) * 100.0).round() / 100.0,
                }
                changed = true;
            }
        }

        if let Some(pos) = ui.ctx().pointer_latest_pos() {
            if Rect::from_min_max(sp(202.0, 18.0), sp(334.0, 155.0)).contains(pos) {
                over_ctrl = true;
            }
        }

        // 2 đầu cắm OUT / GND ở cạnh dưới
        for (pin, lbl, col) in [
            (0u8, "OUT", Color32::from_rgb(235, 130, 55)),
            (1u8, "GND", Color32::from_rgb(55, 62, 70)),
        ] {
            if let Some(lp) = gen_pin_pos(pin) {
                let c = gr.min + lp.to_vec2() * k;
                let r_bnc = (9.5 * k).max(3.5);
                p.circle_filled(c, r_bnc, Color32::from_rgb(180, 186, 194));
                p.circle_stroke(c, r_bnc, Stroke::new((1.6 * k).max(1.0), col));
                p.circle_filled(c, r_bnc * 0.45, Color32::from_rgb(28, 32, 38));
                if k >= 0.3 {
                    p.text(c - Vec2::new(0.0, r_bnc + 6.5 * k), Align2::CENTER_CENTER, lbl, FontId::proportional((8.0 * k).max(5.5)), Color32::from_rgb(45, 55, 68));
                }
            }
        }

        self.gens_bench[gi] = gb;
        if changed {
            self.dirty_sol = true;
        }
        over_ctrl
    }

    fn warnings_bar_ui(&mut self, ui: &mut egui::Ui) {
        let warn_count = self.sol.warnings.len();
        ui.horizontal(|ui| {
            if warn_count == 0 {
                ui.label("Mạch ổn định · không có cảnh báo.");
            } else {
                ui.colored_label(Color32::from_rgb(245, 158, 11), format!("⚠ {warn_count} cảnh báo mạch"));
                let btn_text = if self.warn_expanded { "Thu gọn ▾" } else { "Chi tiết ▴" };
                if ui.button(btn_text).clicked() {
                    self.warn_expanded = !self.warn_expanded;
                }
            }
        });
        if self.warn_expanded && warn_count > 0 {
            for w in &self.sol.warnings {
                let kind_tag = match w.kind {
                    WarnKind::NoPower => "[Nguồn]",
                    WarnKind::FloatingInput => "[Thả nổi]",
                    WarnKind::OutputConflict => "[Xung đột]",
                    WarnKind::LedOvercurrent => "[Quá dòng LED]",
                    WarnKind::OutputOverload => "[Quá tải]",
                    WarnKind::SupplyShort => "[Chập nguồn]",
                    WarnKind::Unstable => "[Dao động]",
                    WarnKind::NoCommonGround => "[Thiếu mass]",
                    WarnKind::Overvoltage => "[Quá áp GPIO]",
                    WarnKind::ReversePolarity => "[Ngược cực tụ]",
                };
                ui.small(format!("{kind_tag} {}", w.msg));
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn select_still_toggles_a_dip_switch() {
        let mut bb = Bb::new();
        bb.board = Board::default();
        bb.board.add(Placed::Dip { positions: 4, col: 10, flip: false, on: vec![false; 4] }, &bb.lib).unwrap();
        let pin = dip_pin_hole(8, 10, false, 1);
        bb.select_part(Some(0), Some(pin));
        if let Placed::Dip { on, .. } = &bb.board.parts[0] {
            assert!(on[0]);
        } else {
            panic!("expected dip switch");
        }
    }

    #[test]
    fn selection_deletion_and_undo() {
        let mut bb = Bb::new();
        bb.board = Board::default();
        bb.load_default_supply();
        let a = Hole::Main { col: 4, row: 0 };
        let b = Hole::Main { col: 8, row: 0 };
        bb.board.add(Placed::Wire { a, b, color: WireColor::Blue, bends: vec![] }, &bb.lib).unwrap();
        bb.select_part(bb.board.part_at(a, &bb.lib), Some(a));
        assert_eq!(bb.selected, Some(1));
        bb.delete_selected(None);
        assert_eq!(bb.board.parts.len(), 1);
        bb.undo_last();
        assert_eq!(bb.board.parts.len(), 2);
    }

    #[test]
    fn palette_drag_drop_places_ic_and_resistor_with_undo() {
        let mut bb = Bb::new();
        bb.board = Board::default();
        bb.drop_palette(Tool::Ic, Hole::Main { col: 10, row: 4 });
        assert!(matches!(bb.board.parts.as_slice(), [Placed::Ic { col: 10, .. }]));
        bb.drop_palette(Tool::Resistor, Hole::Main { col: 25, row: 1 });
        assert!(matches!(
            bb.board.parts.as_slice(),
            [Placed::Ic { .. }, Placed::Resistor { a: Hole::Main { col: 25, row: 1 }, b: Hole::Main { col: 25, row: 5 }, .. }]
        ));
        bb.undo_last();
        assert_eq!(bb.board.parts.len(), 1);
    }

    #[test]
    fn palette_drag_drop_resistor_and_diode_on_rail_connects_to_main_board() {
        let mut bb = Bb::new();
        bb.board = Board::default();
        // Top rail (rail 0, idx 5 -> col 8, row 9)
        bb.drop_palette(Tool::Resistor, Hole::Rail { rail: 0, idx: 5 });
        assert!(matches!(
            bb.board.parts.last(),
            Some(Placed::Resistor {
                a: Hole::Rail { rail: 0, idx: 5 },
                b: Hole::Main { col: 8, row: 9 },
                ..
            })
        ));
        // Bottom rail (rail 2, idx 0 -> col 2, row 0)
        bb.drop_palette(Tool::Diode, Hole::Rail { rail: 2, idx: 0 });
        assert!(matches!(
            bb.board.parts.last(),
            Some(Placed::Diode {
                anode: Hole::Rail { rail: 2, idx: 0 },
                cathode: Hole::Main { col: 2, row: 0 },
                vz: None,
                ..
            })
        ));
        // Top minus rail (rail 1, idx 49 -> col 60, row 9) with Zener
        bb.drop_palette(Tool::Zener, Hole::Rail { rail: 1, idx: 49 });
        assert!(matches!(
            bb.board.parts.last(),
            Some(Placed::Diode {
                anode: Hole::Rail { rail: 1, idx: 49 },
                cathode: Hole::Main { col: 60, row: 9 },
                vz: Some(_),
                ..
            })
        ));
    }

    #[test]
    fn select_hole_switches_to_wire_with_pending_start() {
        let mut bb = Bb::new();
        assert_eq!(bb.tool, Tool::Select);
        bb.set_sandbox();
        bb.hidden_boards[0] = false;
        bb.board = Board::default();
        let geo = bb.geo.clone().unwrap();
        let ctx = egui::Context::default();
        let screen = Rect::from_min_size(Pos2::ZERO, Vec2::new(1280.0, 800.0));
        let run = |bb: &mut Bb, events| {
            ctx.run(egui::RawInput { screen_rect: Some(screen), events, ..Default::default() }, |ctx| {
                egui::CentralPanel::default()
                    .frame(egui::Frame::new().fill(crate::ui_kit::rgb(0xf8fafc)))
                    .show(ctx, |ui| bb.draw_board(ui));
            })
        };
        for _ in 0..3 {
            run(&mut bb, vec![]);
        }
        let output = run(&mut bb, vec![]);
        let texture = bb.tex.as_ref().unwrap().id();
        let rect = find_tex_bounds(&output.shapes, texture).unwrap();
        let h = Hole::Main { col: 10, row: 2 };
        let (x, y) = geo.pos(h);
        let p = rect.min + rect.size() * Vec2::new(x / geo.width, (y - bb_geo::TOP) / geo.height);
        for pressed in [true, false] {
            run(
                &mut bb,
                vec![
                    egui::Event::PointerMoved(p),
                    egui::Event::PointerButton {
                        pos: p,
                        button: egui::PointerButton::Primary,
                        pressed,
                        modifiers: egui::Modifiers::NONE,
                    },
                ],
            );
        }
        assert_eq!(bb.tool, Tool::Wire);
        assert_eq!(bb.pending, Some(h));
    }

    #[test]
    fn sandbox_mouse_wheel_zoom_out_unlimited() {
        let mut bb = Bb::new();
        bb.set_sandbox();
        let ctx = egui::Context::default();
        let screen = Rect::from_min_size(Pos2::ZERO, Vec2::new(1280.0, 800.0));
        let center = screen.center();
        for _ in 0..15 {
            let _ = ctx.run(
                egui::RawInput {
                    screen_rect: Some(screen),
                    events: vec![
                        egui::Event::PointerMoved(center),
                        egui::Event::MouseWheel {
                            unit: egui::MouseWheelUnit::Point,
                            delta: Vec2::new(0.0, -300.0),
                            modifiers: egui::Modifiers::NONE,
                        },
                    ],
                    ..Default::default()
                },
                |ctx| {
                    egui::CentralPanel::default()
                        .frame(egui::Frame::new().fill(crate::ui_kit::rgb(0xf8fafc)))
                        .show(ctx, |ui| bb.draw_board(ui));
                },
            );
        }
        assert!(bb.zoom < 0.1, "expected unlimited zoom out below 0.1, got {}", bb.zoom);
    }

    #[test]
    fn sandbox_de2_de10_kit_gpio_pins_on_workbench() {
        for kind in [BoardKind::De2, BoardKind::De10] {
            let mut bb = Bb::new();
            bb.set_sandbox();
            bb.hidden_boards[0] = false;
            bb.board = Board::default();
            bb.board.de2 = true;
            bb.fpga_board = kind;
            let geo = bb.geo.clone().unwrap();
            let ctx = egui::Context::default();
            let screen = Rect::from_min_size(Pos2::ZERO, Vec2::new(1400.0, 900.0));
            let run = |bb: &mut Bb, events| {
                ctx.run(egui::RawInput { screen_rect: Some(screen), events, ..Default::default() }, |ctx| {
                    egui::CentralPanel::default()
                        .frame(egui::Frame::new().fill(crate::ui_kit::rgb(0xf8fafc)))
                        .show(ctx, |ui| bb.draw_board(ui));
                })
            };
            for _ in 0..3 {
                run(&mut bb, vec![]);
            }
            let output = run(&mut bb, vec![]);
            let texture = bb.tex.as_ref().unwrap().id();
            let rect = find_tex_bounds(&output.shapes, texture).unwrap();
            let scale = rect.width() / geo.width;
            let kit_scale = scale * (geo.pitch / 13.0);
            let kit_pos = rect.min + bb.de2_offset * scale;
            let lp = crate::de2_view::gpio_pin_pos(kind, 0, 1).unwrap();
            let pin_screen = kit_pos + lp.to_vec2() * kit_scale;
            for pressed in [true, false] {
                run(
                    &mut bb,
                    vec![
                        egui::Event::PointerMoved(pin_screen),
                        egui::Event::PointerButton {
                            pos: pin_screen,
                            button: egui::PointerButton::Primary,
                            pressed,
                            modifiers: egui::Modifiers::NONE,
                        },
                    ],
                );
            }
            assert_eq!(bb.tool, Tool::Wire);
            assert_eq!(bb.pending, Some(Hole::De2 { bank: 0, pin: 1 }));
        }
    }

    #[test]
    fn multi_breadboard_cross_board_wire_and_parts() {
        let mut bb = Bb::new();
        bb.set_sandbox();
        bb.hidden_boards[0] = false;
        bb.board = Board::default();
        bb.extra_boards.push(Vec2::new(480.0, 0.0));
        // Nối nguồn trên breadboard 1 tới điện trở + LED trên breadboard 2
        let supply_p = Hole::Rail { rail: 0, idx: 0 };
        let supply_m = Hole::Rail { rail: 1, idx: 0 };
        bb.board.add(Placed::Supply { plus: supply_p, minus: supply_m, volts: 5.0, on: true }, &bb.lib).unwrap();
        let ext_a = Hole::ExtMain { board: 1, col: 5, row: 0 };
        let ext_b = Hole::ExtMain { board: 1, col: 9, row: 0 };
        let ext_k = Hole::ExtMain { board: 1, col: 10, row: 0 };
        bb.board.add(Placed::Wire { a: supply_p, b: ext_a, color: WireColor::Red, bends: vec![] }, &bb.lib).unwrap();
        bb.board.add(Placed::Resistor { a: ext_a, b: ext_b, ohms: 330.0 }, &bb.lib).unwrap();
        bb.board.add(Placed::Led { anode: ext_b, cathode: ext_k, color: LedColor::Red }, &bb.lib).unwrap();
        bb.board.add(Placed::Wire { a: ext_k, b: supply_m, color: WireColor::Black, bends: vec![] }, &bb.lib).unwrap();
        bb.touch();
        bb.refresh();
        assert!(bb.err.is_empty(), "unexpected build error: {}", bb.err);
        let built = bb.built.as_ref().unwrap();
        assert!(built.net_at(ext_a).is_some());
        assert_ne!(built.net_at(ext_a), built.net_at(ext_k));
    }

    #[test]
    fn sandbox_start_stop_and_resistor_body_priority() {
        let mut bb = Bb::new();
        bb.set_sandbox();
        bb.hidden_boards[0] = false;
        assert!(!bb.sim_running);
        bb.board = Board::default();
        let a = Hole::Main { col: 10, row: 1 };
        let b = Hole::Main { col: 14, row: 1 };
        bb.board.add(Placed::Supply { plus: Hole::Rail { rail: 0, idx: 0 }, minus: Hole::Rail { rail: 1, idx: 0 }, volts: 5.0, on: true }, &bb.lib).unwrap();
        bb.board.add(Placed::Wire { a: Hole::Rail { rail: 0, idx: 0 }, b: a, color: WireColor::Red, bends: vec![] }, &bb.lib).unwrap();
        bb.board.add(Placed::Resistor { a, b, ohms: 330.0 }, &bb.lib).unwrap();
        let k = Hole::Main { col: 15, row: 1 };
        bb.board.add(Placed::Led { anode: b, cathode: k, color: LedColor::Red }, &bb.lib).unwrap();
        bb.board.add(Placed::Wire { a: k, b: Hole::Rail { rail: 1, idx: 0 }, color: WireColor::Black, bends: vec![] }, &bb.lib).unwrap();
        bb.touch();
        bb.refresh();
        // Chưa bấm Start -> mạch chưa giải điện áp/LED
        assert!(bb.sol.led.is_empty());

        // Bấm Start -> mạch chạy
        bb.sim_running = true;
        bb.sim_running = true;
        bb.dirty_sol = true;
        bb.refresh();
        assert!(!bb.sol.led.is_empty());

        // Click vào thân điện trở (ngay cả khi gần lỗ giữa col 12) -> ưu tiên chọn điện trở, không chuyển sang Wire
        let geo = bb.geo.clone().unwrap();
        let ctx = egui::Context::default();
        let screen = Rect::from_min_size(Pos2::ZERO, Vec2::new(1280.0, 800.0));
        let run = |bb: &mut Bb, events| {
            ctx.run(egui::RawInput { screen_rect: Some(screen), events, ..Default::default() }, |ctx| {
                egui::CentralPanel::default()
                    .frame(egui::Frame::new().fill(crate::ui_kit::rgb(0xf8fafc)))
                    .show(ctx, |ui| bb.draw_board(ui));
            })
        };
        for _ in 0..3 { run(&mut bb, vec![]); }
        let output = run(&mut bb, vec![]);
        let texture = bb.tex.as_ref().unwrap().id();
        let rect = find_tex_bounds(&output.shapes, texture).unwrap();
        let (x, y) = geo.pos(Hole::Main { col: 12, row: 1 });
        let p = rect.min + rect.size() * Vec2::new(x / geo.width, (y - bb_geo::TOP) / geo.height);
        for pressed in [true, false] {
            run(&mut bb, vec![
                egui::Event::PointerMoved(p),
                egui::Event::PointerButton { pos: p, button: egui::PointerButton::Primary, pressed, modifiers: egui::Modifiers::NONE },
            ]);
        }
        assert_eq!(bb.tool, Tool::Select);
        assert_eq!(bb.selected, Some(2));
    }

    #[test]
    fn preview_and_translate_part_by_anchor() {
        let mut bb = Bb::new();
        bb.board = Board::default();
        let a = Hole::Main { col: 10, row: 1 };
        let b = Hole::Main { col: 14, row: 1 };
        bb.board.add(Placed::Resistor { a, b, ohms: 330.0 }, &bb.lib).unwrap();
        let kind = bb.ic_kind.clone();
        bb.board.add(Placed::Ic { kind, col: 25, flip: false }, &bb.lib).unwrap();

        let anchor = Bb::part_anchor_hole(&bb.board.parts[0]).unwrap();
        assert_eq!(anchor, a);

        let target = Hole::Main { col: 12, row: 3 };
        let preview = bb.board.preview_translate_part(0, anchor, target).unwrap();
        assert!(matches!(
            preview,
            Placed::Resistor { a: Hole::Main { col: 12, row: 3 }, b: Hole::Main { col: 16, row: 3 }, .. }
        ));
        assert!(bb.board.can_place_moved(0, &preview, &bb.lib));

        let blocked = bb.board.preview_translate_part(0, anchor, Hole::Main { col: 25, row: 4 }).unwrap();
        assert!(!bb.board.can_place_moved(0, &blocked, &bb.lib));

        bb.board.translate_part(0, anchor, target, &bb.lib).unwrap();
        assert!(matches!(
            bb.board.parts[0],
            Placed::Resistor { a: Hole::Main { col: 12, row: 3 }, b: Hole::Main { col: 16, row: 3 }, .. }
        ));
    }

    #[test]
    fn paste_four_breadboards_with_ics_beyond_four_boards() {
        let mut bb = Bb::new();
        bb.set_sandbox();
        bb.set_board_hidden(0, false);
        bb.board = Board::default();
        bb.extra_boards.push(Vec2::new(480.0, 0.0));
        bb.extra_boards.push(Vec2::new(0.0, 220.0));
        bb.extra_boards.push(Vec2::new(480.0, 220.0));

        let kind = bb.ic_kind.clone();
        bb.board.add(Placed::Ic { kind: kind.clone(), col: 10, flip: false }, &bb.lib).unwrap();
        bb.board.add(Placed::Ic { kind, col: 25, flip: false }, &bb.lib).unwrap();

        bb.multi_selected_boards = vec![0, 1, 2, 3];
        bb.multi_selected = vec![0, 1];
        bb.copy_selection();
        bb.paste_clipboard(None, Some(Vec2::new(240.0, 500.0)));

        assert_eq!(bb.extra_boards.len(), 7, "expected 4 pasted breadboards (8 total), status={}", bb.status);
        assert_eq!(bb.board.parts.len(), 4, "expected 2 pasted ICs on pasted breadboard");
        assert!(matches!(bb.board.parts[2], Placed::Ic { col, .. } if col / 64 == 4));
        assert!(matches!(bb.board.parts[3], Placed::Ic { col, .. } if col / 64 == 4));
        bb.refresh();
        assert!(bb.err.is_empty(), "unexpected build error: {}", bb.err);
    }

    #[test]
    fn ui_copy_paste_preview_and_place_four_breadboards() {
        let mut bb = Bb::new();
        bb.set_sandbox();
        bb.set_board_hidden(0, false);
        bb.board = Board::default();
        bb.extra_boards.push(Vec2::new(480.0, 0.0));
        bb.extra_boards.push(Vec2::new(0.0, 220.0));
        bb.extra_boards.push(Vec2::new(480.0, 220.0));
        let kind = bb.ic_kind.clone();
        bb.board.add(Placed::Ic { kind, col: 10, flip: false }, &bb.lib).unwrap();
        bb.multi_selected_boards = vec![0, 1, 2, 3];
        bb.multi_selected = vec![0];

        let ctx = egui::Context::default();
        let screen = Rect::from_min_size(Pos2::ZERO, Vec2::new(1280.0, 800.0));
        let run = |bb: &mut Bb, events| {
            ctx.run(egui::RawInput { screen_rect: Some(screen), events, ..Default::default() }, |ctx| {
                egui::CentralPanel::default()
                    .frame(egui::Frame::new().fill(crate::ui_kit::rgb(0xf8fafc)))
                    .show(ctx, |ui| bb.draw_board(ui));
            })
        };
        run(&mut bb, vec![]);

        // Ctrl+C
        run(&mut bb, vec![egui::Event::Copy]);
        assert!(bb.clipboard.is_some(), "clipboard should be populated after Ctrl+C");

        // Move pointer below breadboards and press Ctrl+V
        let target_pos = Pos2::new(640.0, 650.0);
        run(&mut bb, vec![
            egui::Event::PointerMoved(target_pos),
            egui::Event::Paste(String::new()),
        ]);
        assert!(bb.paste_preview, "paste_preview should be true after Ctrl+V");

        // Render preview frame
        let preview_out = run(&mut bb, vec![egui::Event::PointerMoved(target_pos)]);
        assert!(bb.paste_preview, "paste_preview should stay true while hovering");
        assert!(!preview_out.shapes.is_empty());

        // Click to place
        run(&mut bb, vec![
            egui::Event::PointerMoved(target_pos),
            egui::Event::PointerButton {
                pos: target_pos,
                button: egui::PointerButton::Primary,
                pressed: true,
                modifiers: egui::Modifiers::NONE,
            },
            egui::Event::PointerButton {
                pos: target_pos,
                button: egui::PointerButton::Primary,
                pressed: false,
                modifiers: egui::Modifiers::NONE,
            },
        ]);
        assert!(!bb.paste_preview, "paste_preview should turn off after click");
        assert_eq!(bb.extra_boards.len(), 7, "expected 4 pasted breadboards, status={}", bb.status);
    }

    fn find_tex_bounds(shapes: &[egui::epaint::ClippedShape], tex: egui::TextureId) -> Option<Rect> {
        fn walk(shape: &egui::Shape, tex: egui::TextureId, out: &mut Option<Rect>) {
            match shape {
                egui::Shape::Mesh(m) if m.texture_id == tex => {
                    for v in &m.vertices {
                        let r = Rect::from_min_max(v.pos, v.pos);
                        *out = Some(out.map_or(r, |acc| acc.union(r)));
                    }
                }
                egui::Shape::Vec(v) => {
                    for s in v {
                        walk(s, tex, out);
                    }
                }
                _ => {}
            }
        }
        let mut out = None;
        for cs in shapes {
            walk(&cs.shape, tex, &mut out);
        }
        out
    }

    #[test]
    fn save_and_open_arbitrary_folder_preserves_full_project() {
        let dir = std::env::temp_dir().join("orion_test_dự_án_123");
        let _ = std::fs::remove_dir_all(&dir);
        let project_file = dir.join("thư mục con").join("mạch_đèn.poly");

        let mut bb = Bb::new();
        bb.set_sandbox();
        bb.hidden_boards = vec![false, false];
        bb.main_board_offset = Vec2::new(12.0, 34.0);
        bb.extra_boards = vec![Vec2::new(300.0, 40.0)];
        bb.board.parts.push(Placed::Resistor {
            a: Hole::Main { col: 10, row: 2 },
            b: Hole::Main { col: 14, row: 2 },
            ohms: 470.0,
        });
        bb.board.uno = true;
        bb.uno_kind = crate::uno_view::ArduinoKind::Mega;
        bb.uno_offset = Vec2::new(-50.0, 220.0);
        bb.uno_code = "void setup() { pinMode(13, OUTPUT); } void loop() {}".into();
        bb.uno_baud = 115200;
        bb.board.de2 = true;
        bb.fpga_board = BoardKind::De2;
        bb.fpga_code = "module top(input a, output b); assign b = a; endmodule".into();
        bb.scopes.push(ScopeBench::new(Vec2::new(500.0, 100.0)));
        bb.supplies_bench.push(SupplyBench { offset: Vec2::new(400.0, 200.0), volts: 9.0, on: true });
        bb.gens_bench.push(GenBench { offset: Vec2::new(420.0, 350.0), freq: 2500.0, vpp: 3.3, offset_v: 1.65, on: true, wave: 1 });
        bb.l298n_boards.push(Vec2::new(100.0, 300.0));
        bb.motors.push((Vec2::new(200.0, 350.0), 0.75));
        bb.zoom = 1.25;

        let msg = bb.save_to_path(&project_file);
        assert!(msg.contains("Đã lưu dự án"), "unexpected save msg: {msg}");
        assert!(project_file.exists());
        assert_eq!(bb.current_project_path.as_deref(), Some(project_file.as_path()));

        let mut bb2 = Bb::new();
        bb2.set_sandbox();
        let load_msg = bb2.load_from_path(&project_file);
        assert!(load_msg.contains("Đã mở dự án"), "unexpected load msg: {load_msg}");
        assert_eq!(bb2.current_project_path.as_deref(), Some(project_file.as_path()));
        assert_eq!(bb2.board.parts.len(), 1);
        assert_eq!(bb2.extra_boards, vec![Vec2::new(300.0, 40.0)]);
        assert_eq!(bb2.hidden_boards, vec![false, false]);
        assert!(bb2.board.uno);
        assert_eq!(bb2.uno_kind, crate::uno_view::ArduinoKind::Mega);
        assert_eq!(bb2.uno_baud, 115200);
        assert!(bb2.uno_code.contains("pinMode(13, OUTPUT)"));
        assert!(bb2.board.de2);
        assert_eq!(bb2.fpga_board, BoardKind::De2);
        assert!(bb2.fpga_code.contains("assign b = a"));
        assert_eq!(bb2.scopes.len(), 1);
        assert_eq!(bb2.supplies_bench.len(), 1);
        assert!((bb2.supplies_bench[0].volts - 9.0).abs() < 1e-6);
        assert_eq!(bb2.gens_bench.len(), 1);
        assert!((bb2.gens_bench[0].freq - 2500.0).abs() < 1e-6);
        assert_eq!(bb2.l298n_boards.len(), 1);
        assert_eq!(bb2.motors.len(), 1);
        assert!((bb2.zoom - 1.25).abs() < 1e-6);

        let _ = std::fs::remove_dir_all(&dir);
    }

    #[test]
    fn open_legacy_board_json_works() {
        let dir = std::env::temp_dir().join("orion_test_legacy");
        let _ = std::fs::remove_dir_all(&dir);
        let _ = std::fs::create_dir_all(&dir);
        let legacy_file = dir.join("old_board.json");

        let mut b = Board::default();
        b.parts.push(Placed::Resistor {
            a: Hole::Main { col: 5, row: 1 },
            b: Hole::Main { col: 9, row: 1 },
            ohms: 220.0,
        });
        std::fs::write(&legacy_file, serde_json::to_string_pretty(&b).unwrap()).unwrap();

        let mut bb = Bb::new();
        bb.set_sandbox();
        let msg = bb.load_from_path(&legacy_file);
        assert!(msg.contains("Đã mở mạch"), "unexpected load msg: {msg}");
        assert_eq!(bb.board.parts.len(), 1);
        assert_eq!(bb.hidden_boards, vec![false]);
        assert_eq!(bb.current_project_path.as_deref(), Some(legacy_file.as_path()));

        let _ = std::fs::remove_dir_all(&dir);
    }

    #[test]
    fn filleted_wire_path_and_bends_roundtrip() {
        // 2 điểm -> đường thẳng 2D
        let straight = Bb::filleted_wire_path(&[Pos2::new(0.0, 0.0), Pos2::new(100.0, 0.0)], 16.0);
        assert_eq!(straight.len(), 2);

        // 3 điểm vuông góc -> tạo góc bo tròn (fillet) ở điểm uốn
        let bent = Bb::filleted_wire_path(
            &[Pos2::new(0.0, 0.0), Pos2::new(100.0, 0.0), Pos2::new(100.0, 100.0)],
            16.0,
        );
        assert!(bent.len() > 3);
        assert_eq!(bent.first().copied(), Some(Pos2::new(0.0, 0.0)));
        assert_eq!(bent.last().copied(), Some(Pos2::new(100.0, 100.0)));
        // Điểm giữa cung bo phải nằm bên trong góc (x < 100, y > 0)
        let mid = bent[bent.len() / 2];
        assert!(mid.x < 100.0 && mid.y > 0.0, "expected rounded corner, got {mid:?}");

        // Bắt điểm ngang/dọc nhẹ
        assert_eq!(Bb::snap_wire_point(Pos2::new(10.0, 20.0), Pos2::new(100.0, 23.0), 6.0), Pos2::new(100.0, 20.0));
        assert_eq!(Bb::snap_wire_point(Pos2::new(10.0, 20.0), Pos2::new(13.0, 120.0), 6.0), Pos2::new(10.0, 120.0));
        assert_eq!(Bb::snap_wire_point(Pos2::new(10.0, 20.0), Pos2::new(80.0, 90.0), 6.0), Pos2::new(80.0, 90.0));

        // Tương thích JSON cũ không có trường `bends`
        let legacy_json = r#"{"Wire":{"a":{"Main":{"col":1,"row":0}},"b":{"Main":{"col":5,"row":0}},"color":"Green"}}"#;
        let parsed: Placed = serde_json::from_str(legacy_json).unwrap();
        assert!(matches!(parsed, Placed::Wire { bends, .. } if bends.is_empty()));
    }

    #[test]
    fn lcd_2004_placement_color_and_i2c_contrast_live_update() {
        let mut bb = Bb::new();
        bb.set_sandbox();
        bb.sim_running = true;

        // Đặt LCD 2004 thường lên breadboard với màu xanh dương
        bb.lcd_color = LcdColor::Blue;
        bb.tool = Tool::Lcd2004;
        bb.click(Hole::Main { col: 0, row: 0 });
        assert_eq!(bb.board.parts.len(), 1);
        assert!(matches!(
            bb.board.parts[0],
            Placed::Lcd { size: LcdSize::C20x4, color: LcdColor::Blue, .. }
        ));

        // Đặt LCD 2004 I2C tự do ngoài mạch
        bb.lcd_color = LcdColor::Green;
        assert!(bb.drop_free_part(Tool::Lcd2004I2c, Vec2::new(200.0, 200.0)));
        assert_eq!(bb.board.free_parts.len(), 1);
        assert!(matches!(
            bb.board.free_parts[0].kind,
            FreePartKind::LcdI2c { size: LcdSize::C20x4, color: LcdColor::Green, .. }
        ));

        // Nối nguồn 5V & GND cho LCD 2004 I2C ngoài mạch và chỉnh độ sáng tối trực tiếp
        let fid = bb.board.free_parts[0].id;
        bb.board.add(
            Placed::Supply {
                plus: Hole::Rail { rail: 0, idx: 1 },
                minus: Hole::Rail { rail: 1, idx: 1 },
                volts: 5.0,
                on: true,
            },
            &bb.lib,
        ).unwrap();
        bb.board.add(
            Placed::Wire {
                a: Hole::Rail { rail: 1, idx: 0 },
                b: Hole::Free { id: fid, pin: 0 },
                color: WireColor::Black,
                bends: vec![],
            },
            &bb.lib,
        ).unwrap();
        bb.board.add(
            Placed::Wire {
                a: Hole::Rail { rail: 0, idx: 0 },
                b: Hole::Free { id: fid, pin: 1 },
                color: WireColor::Red,
                bends: vec![],
            },
            &bb.lib,
        ).unwrap();
        bb.dirty_sol = true;
        bb.refresh();

        let cidx = bb.built.as_ref().unwrap().free_map[&fid][0];
        if let Some(sim) = &mut bb.sim {
            let lci = sim.state.lcd_i2c.entry(cidx).or_default();
            lci.ctl.write(false, 0x38);
            lci.ctl.write(false, 0x0C);
            for &b in b"KeepText" {
                lci.ctl.write(true, b);
            }
            sim.resolve();
            bb.sol = sim.sol.clone();
        }
        assert!(bb.sol.lcd[&cidx].all_lines[0].starts_with("KeepText"));

        // Cập nhật độ sáng tối trực tiếp mà không làm mất chữ đang hiển thị
        bb.sync_lcd_i2c_contrast(Some(cidx), 0.25);
        assert_eq!(bb.sol.lcd[&cidx].contrast, 1);
        assert!(bb.sol.lcd[&cidx].all_lines[0].starts_with("KeepText"));

        bb.sync_lcd_i2c_contrast(Some(cidx), 0.95);
        assert_eq!(bb.sol.lcd[&cidx].contrast, 3);
        assert!(bb.sol.lcd[&cidx].all_lines[0].starts_with("KeepText"));
    }
}