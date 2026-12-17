//! Chấm mạch tuần tự: điều khiển công tắc DIP và máy phát xung trên netlist thật, so với mô hình tham chiếu.
//! Mô hình tham chiếu: 74LS74 theo bảng chức năng datasheet (sn74ls74a.pdf tr.1) / PDF Lab 3 Bảng 3.5;
//! bộ đếm lên 0→7 (PDF Lab 3 câu 3, TN4); máy trạng thái Hình 3.4/3.5 (PDF Lab 3 tr.68, 77).
use crate::breadboard::{Board, Placed};
use crate::circuit::{Circuit, Part};
use crate::ic::IcLib;
use crate::lab::Exercise;
use crate::logic::Logic;
use crate::sim::Sim;

#[derive(Debug, Clone)]
pub struct SeqRow {
    pub label: String,
    pub expected: String,
    pub got: String,
    pub ok: bool,
}

#[derive(Debug, Clone)]
pub struct SeqReport {
    pub ok: bool,
    /// Mạch đúng nếu đảo mức LED (LED nối kiểu sáng khi ngõ ra = 0)
    pub inverted_ok: bool,
    pub msg: String,
    pub rows: Vec<SeqRow>,
}

/// Trạng thái kế tiếp của máy Hình 3.4/3.5 (A=00, B=01, C=10, D=11). Đọc từ hình:
/// A: X=0→A, X=1→B; B: 0→A, 1→D; C: 0→A, 1→B; D: 0→A, 1→C.
pub fn fsm_next(s: u8, x: bool) -> u8 {
    match (s, x) {
        (_, false) => 0,
        (0, true) => 1,
        (1, true) => 3,
        (2, true) => 1,
        (3, true) => 2,
        _ => 0,
    }
}

/// Mô hình tham chiếu D flip-flop 74LS74 (bảng chức năng datasheet): None = chưa biết.
#[derive(Debug, Clone, Copy)]
pub struct DffRef {
    pub q: Option<bool>,
    pub both_low: bool,
    prev_clk: bool,
}

impl DffRef {
    pub fn new() -> DffRef {
        DffRef { q: None, both_low: false, prev_clk: false }
    }
    /// Áp một tổ hợp ngõ vào (mức điện), D đã đặt trước CLK.
    pub fn apply(&mut self, pre: bool, clr: bool, d: bool, clk: bool) {
        self.both_low = false;
        match (pre, clr) {
            (false, true) => self.q = Some(true),
            (true, false) => self.q = Some(false),
            (false, false) => {
                self.q = Some(true);
                self.both_low = true;
            }
            (true, true) => {
                if !self.prev_clk && clk {
                    self.q = Some(d);
                }
            }
        }
        self.prev_clk = clk;
    }
    /// (Q, Q̄) mong đợi
    pub fn outputs(&self) -> Option<(bool, bool)> {
        self.q.map(|q| if self.both_low { (true, true) } else { (q, !q) })
    }
}

/// Điều khiển công tắc: với mỗi công tắc k, cặp (đóng? để được mức 0, đóng? để được mức 1) của "nút tín hiệu".
fn control_map(c: &Circuit, sw: &[usize]) -> Result<Vec<(bool, bool)>, String> {
    let mut rails = std::collections::HashSet::new();
    for p in &c.parts {
        if let Part::Supply { plus, minus, .. } = p {
            rails.insert(*plus);
            rails.insert(*minus);
        }
    }
    let mut out = vec![];
    for (k, &pi) in sw.iter().enumerate() {
        let Part::Switch { a, b, .. } = c.parts[pi] else { unreachable!() };
        let sig = match (rails.contains(&a), rails.contains(&b)) {
            (true, false) => b,
            (false, true) => a,
            (false, false) => a,
            (true, true) => return Err(format!("Công tắc {} nối cả hai đầu vào nguồn.", k + 1)),
        };
        let lv = |closed: bool| {
            let mut cc = c.clone();
            for &p in sw {
                if let Part::Switch { closed: cl, .. } = &mut cc.parts[p] {
                    *cl = false;
                }
            }
            if let Part::Switch { closed: cl, .. } = &mut cc.parts[pi] {
                *cl = closed;
            }
            cc.solve(&mut Default::default()).level[sig]
        };
        out.push(match (lv(false), lv(true)) {
            (Logic::L1, Logic::L0) => (true, false),
            (Logic::L0, Logic::L1) => (false, true),
            (o, c) => return Err(format!("Công tắc {} không điều khiển được ngõ vào (mở = {}, đóng = {}).", k + 1, o.ch(), c.ch())),
        });
    }
    Ok(out)
}

struct Rig {
    sim: Sim,
    sw: Vec<usize>,
    ctl: Vec<(bool, bool)>,
    leds: Vec<usize>,
    has_gen: bool,
}

impl Rig {
    fn new(board: &Board, lib: &IcLib, n_in: usize, n_out: usize) -> Result<Rig, String> {
        let built = board.build(lib)?;
        let c = built.circuit.clone();
        let sw: Vec<usize> = c.parts.iter().enumerate().filter(|(_, p)| matches!(p, Part::Switch { .. })).map(|(i, _)| i).take(n_in).collect();
        if sw.len() < n_in {
            return Err(format!("Cần ít nhất {n_in} công tắc DIP (đang có {}).", sw.len()));
        }
        let leds = crate::lab::ordered_leds(board, &built);
        if leds.len() < n_out {
            return Err(format!("Cần {n_out} LED ngõ ra (đang có {}). LED tính từ trái sang phải trên breadboard.", leds.len()));
        }
        let ctl = control_map(&c, &sw)?;
        let has_gen = c.parts.iter().any(|p| matches!(p, Part::Generator { on: true, .. }));
        Ok(Rig { sim: Sim::new(c, vec![]), sw, ctl, leds: leds.into_iter().take(n_out).collect(), has_gen })
    }
    /// Đặt mức điện mong muốn cho công tắc k (không giải lại).
    fn set(&mut self, k: usize, level: bool) {
        let closed = if level { self.ctl[k].1 } else { self.ctl[k].0 };
        self.sim.set_switch(self.sw[k], closed);
    }
    fn lit(&self) -> Vec<bool> {
        self.leds.iter().map(|l| self.sim.sol.led.get(l).map(|s| s.brightness >= 0.15).unwrap_or(false)).collect()
    }
    /// chạy tới cạnh LÊN kế tiếp của máy phát (nếu đang cao thì qua cạnh xuống trước)
    fn to_rising(&mut self) {
        while self.sim.generator_high() != Some(true) {
            self.sim.step_edges(1);
        }
    }
    fn to_falling(&mut self) {
        while self.sim.generator_high() != Some(false) {
            self.sim.step_edges(1);
        }
    }
}

fn bits(v: &[bool]) -> String {
    v.iter().map(|b| if *b { '1' } else { '0' }).collect()
}
fn val(v: &[bool]) -> u32 {
    v.iter().fold(0, |a, b| a * 2 + *b as u32)
}

pub fn run(board: &Board, lib: &IcLib, ex: &Exercise) -> Result<SeqReport, String> {
    match ex.model.as_deref() {
        Some("dff74") => run_dff(board, lib),
        Some("counter8") => run_counter(board, lib),
        Some("fsm_lab3") => run_fsm(board, lib),
        m => Err(format!("mô hình chấm '{m:?}' chưa hỗ trợ")),
    }
}

fn finish(rows: Vec<SeqRow>, inv: Vec<(Vec<bool>, Vec<bool>)>, what: &str) -> SeqReport {
    let ok = rows.iter().all(|r| r.ok);
    let inverted_ok = !ok && inv.iter().all(|(e, g)| e.iter().zip(g).all(|(a, b)| a != b));
    let bad = rows.iter().filter(|r| !r.ok).count();
    let msg = if ok {
        String::new()
    } else if inverted_ok {
        "Hoạt động đúng nhưng LED sáng khi ngõ ra = 0 (nối kiểu tích cực thấp). Quy ước: LED sáng = 1.".to_string()
    } else {
        let first = rows.iter().find(|r| !r.ok).unwrap();
        format!("{what}: sai {bad}/{} bước; đầu tiên: {} (mong đợi {}, đo được {}).", rows.len(), first.label, first.expected, first.got)
    };
    SeqReport { ok, inverted_ok, msg, rows }
}

/// TN3: khảo sát D-FF bằng công tắc (PRE, CLR, D, CLK = công tắc 1..4; LED: Q, Q̄ từ trái sang phải).
fn run_dff(board: &Board, lib: &IcLib) -> Result<SeqReport, String> {
    let mut rig = Rig::new(board, lib, 4, 2)?;
    // 11 hàng của Bảng 3.5 theo đúng thứ tự trong tài liệu: (PRE, CLR, D, kiểu CLK). D luôn đặt trước khi đổi CLK.
    // Kiểu CLK: 0 = mức thấp, 1 = mức cao, 2 = cạnh xuống (CLK 1 → 0), 3 = cạnh lên (CLK 0 → 1).
    let steps: [(bool, bool, bool, u8); 11] = [
        (false, false, false, 0), // PRE=0 CLR=0 (D, CLK = X)
        (true, false, false, 0),  // PRE=1 CLR=0
        (false, true, false, 0),  // PRE=0 CLR=1
        (true, true, false, 0),
        (true, true, true, 0),
        (true, true, false, 1),
        (true, true, true, 1),
        (true, true, false, 2),
        (true, true, true, 2),
        (true, true, false, 3),
        (true, true, true, 3),
    ];
    let mut model = DffRef::new();
    let (mut rows, mut inv) = (vec![], vec![]);
    for (i, &(p, c, d, kind)) in steps.iter().enumerate() {
        for (j, v) in [p, c, d].iter().enumerate() {
            rig.set(j, *v); // PRE, CLR, D trước
        }
        rig.sim.resolve();
        // cạnh xuống/lên cần đưa CLK về mức đối diện trước
        let seq: &[bool] = match kind {
            0 => &[false],
            1 => &[true],
            2 => &[true, false],
            _ => &[false, true],
        };
        for &k in seq {
            rig.set(3, k); // rồi mới tới CLK
            rig.sim.resolve();
            model.apply(p, c, d, k);
        }
        let got = rig.lit();
        let clk = ["0", "1", "↓", "↑"][kind as usize];
        if let Some((q, qn)) = model.outputs() {
            let e = vec![q, qn];
            rows.push(SeqRow { label: format!("hàng {} Bảng 3.5: PRE={} CLR={} D={} CLK={}", i + 1, p as u8, c as u8, d as u8, clk), expected: format!("Q={} Q̄={}", q as u8, qn as u8), got: format!("Q={} Q̄={}", got[0] as u8, got[1] as u8), ok: e == got });
            inv.push((e, got));
        }
    }
    Ok(finish(rows, inv, "D-FF"))
}

/// TN4: bộ đếm lên 0→7 với máy phát xung. Công tắc 1 = PRE, 2 = CLR; LED Q2, Q1, Q0 (MSB bên trái).
fn run_counter(board: &Board, lib: &IcLib) -> Result<SeqReport, String> {
    let mut rig = Rig::new(board, lib, 2, 3)?;
    if !rig.has_gen {
        return Err("Chưa có máy phát xung (đặt máy phát, nối đầu ra vào CLK và mass chung).".into());
    }
    let (mut rows, mut inv) = (vec![], vec![]);
    // Preset = 1, Clear = 0: về 000
    rig.set(0, true);
    rig.set(1, false);
    rig.sim.resolve();
    rig.sim.step_edges(6);
    let got = rig.lit();
    rows.push(SeqRow { label: "sau reset (PRE=1, CLR=0)".into(), expected: "000".into(), got: bits(&got), ok: !got.iter().any(|b| *b) });
    inv.push((vec![false; 3], got));
    // Preset = Clear = 1: đếm
    rig.set(1, true);
    rig.sim.resolve();
    for k in 1..=18u32 {
        rig.to_rising();
        let got = rig.lit();
        let e = k % 8;
        let eb = vec![e & 4 != 0, e & 2 != 0, e & 1 != 0];
        rows.push(SeqRow { label: format!("xung clock thứ {k}"), expected: bits(&eb), got: bits(&got), ok: val(&got) == e });
        inv.push((eb, got));
        rig.sim.step_edges(1);
    }
    Ok(finish(rows, inv, "Bộ đếm"))
}

/// TN5: máy trạng thái. Công tắc 1 = CLR (reset, tích cực thấp), 2 = X; LED S1, S0 (S1 bên trái).
fn run_fsm(board: &Board, lib: &IcLib) -> Result<SeqReport, String> {
    let mut rig = Rig::new(board, lib, 2, 2)?;
    if !rig.has_gen {
        return Err("Chưa có máy phát xung (đặt máy phát, nối đầu ra vào CLK và mass chung).".into());
    }
    let (mut rows, mut inv) = (vec![], vec![]);
    rig.set(0, false); // reset
    rig.set(1, false);
    rig.sim.resolve();
    rig.sim.step_edges(6);
    let got = rig.lit();
    rows.push(SeqRow { label: "sau reset".into(), expected: "00 (A)".into(), got: bits(&got), ok: !got.iter().any(|b| *b) });
    inv.push((vec![false; 2], got));
    rig.set(0, true);
    rig.sim.resolve();
    // chuỗi trong PDF (tr.78) rồi chuỗi ngẫu nhiên cố định
    let mut xs: Vec<bool> = [0, 1, 1, 0, 0, 0, 1].iter().map(|v| *v == 1).collect();
    let mut seed = 0x2468_ace1u32;
    for _ in 0..40 {
        seed = seed.wrapping_mul(1664525).wrapping_add(1013904223);
        xs.push((seed >> 16) & 1 == 1);
    }
    let mut st = 0u8;
    for (i, &x) in xs.iter().enumerate() {
        rig.to_falling();
        rig.set(1, x);
        rig.sim.resolve();
        rig.sim.step_edges(1); // cạnh lên
        st = fsm_next(st, x);
        let got = rig.lit();
        let eb = vec![st & 2 != 0, st & 1 != 0];
        rows.push(SeqRow { label: format!("xung {}: X={}", i + 1, x as u8), expected: format!("{} ({})", bits(&eb), ['A', 'B', 'C', 'D'][st as usize]), got: bits(&got), ok: val(&got) == st as u32 });
        inv.push((eb, got));
    }
    Ok(finish(rows, inv, "Máy trạng thái"))
}

/// Kiểm tra máy phát xung đã đặt và cấu hình đúng (PDF Lab 3 tr.77: 1 kHz, Vpp 5 V, offset 2,5 V).
pub fn generator_config_ok(board: &Board) -> (bool, String) {
    for p in &board.parts {
        if let Placed::Generator { freq, vpp, offset, on, .. } = p {
            let ok = (*freq - 1000.0).abs() < 1.0 && (*vpp - 5.0).abs() < 0.01 && (*offset - 2.5).abs() < 0.01;
            return (ok && *on, format!("Máy phát: f = {freq} Hz, Vpp = {vpp} V, offset = {offset} V{} (cần 1000 Hz, 5 V, 2,5 V, bật).", if *on { "" } else { ", đang tắt" }));
        }
    }
    (false, "Chưa đặt máy phát xung.".into())
}
