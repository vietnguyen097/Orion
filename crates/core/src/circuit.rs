//! Lõi mạch: netlist (các "net" nối với nhau) + giải điện áp một chiều + logic 4 mức.
//! Không biết gì về breadboard; breadboard chỉ là một cách tạo ra Circuit này.
//!
//! Thuật toán một lần `solve`:
//!   lặp { dựng mạng điện trở (nguồn lý tưởng, điện trở, LED tuyến tính từng đoạn, ngõ ra IC là nguồn Thevenin);
//!         giải điện áp các net; đọc mức logic ngõ vào của IC theo ngưỡng; tính lại ngõ ra IC }
//!   cho tới khi ngõ ra IC không đổi. Sau đó xử lý cạnh xung của flip-flop.
use crate::ic::{Ic, PinKind};
use crate::ic_behav::{self, BehavState, FamilySpec};
use crate::logic::Logic::{self, *};
use crate::lcd::Hd44780;
use std::collections::HashMap;
use std::sync::Arc;

pub type Net = usize;

// ---- Thông số điện (74LS). "Ước lượng" = suy từ datasheet, không phải số datasheet trực tiếp. ----
/// Ngưỡng ngõ vào TTL: VIL max 0,8 V; VIH min 2,0 V (datasheet 74LS00 tr.6 và PDF lab tr.6).
pub const VIL_MAX: f64 = 0.8;
pub const VIH_MIN: f64 = 2.0;
/// Ngõ ra mức cao: nguồn Thevenin 3,6 V / 500 Ω cho VOH = 3,4 V tại IOH = -0,4 mA (VOH typ, datasheet 74LS00 tr.6).
const OUT_HIGH: (f64, f64) = (3.6, 500.0);
/// Ngõ ra mức thấp: 0 V / 44 Ω cho VOL = 0,35 V tại IOL = 8 mA (VOL typ, datasheet 74LS00 tr.6).
const OUT_LOW: (f64, f64) = (0.0, 44.0);
/// Ngõ ra open-collector kéo thấp (74LS47 sink tới 24 mA, datasheet sn74ls47 tr.2): ước lượng 15 Ω.
const OC_LOW: (f64, f64) = (0.0, 15.0);
/// Ngõ ra không xác định: ép giữa dải cấm 1,5 V.
const OUT_X: (f64, f64) = (1.5, 500.0);
const SWITCH_R: f64 = 0.05;
/// Chân GPIO FPGA: nguồn Thevenin 3,3 V / 72 Ω (47 Ω nối tiếp của header + ~25 Ω ngõ ra FPGA, ước lượng).
const GPIO_OUT_R: f64 = 72.0;
pub const GPIO_V: f64 = 3.3;
/// Điện áp nguồn nuôi hợp lệ tối thiểu của IC (74LS: VCC min 4,75 V; dưới 4,5 V coi như không chạy).
const VCC_RUN_MIN: f64 = 4.5;

#[derive(Debug, Clone, Copy, PartialEq, Eq, Default, serde::Serialize, serde::Deserialize)]
pub enum LedColor {
    #[default]
    Red,
    Green,
    Yellow,
    Blue,
}

impl LedColor {
    /// (điện áp ngưỡng, điện trở động). Đỏ khớp 5161BS: Vf typ 1,8 V tại 10 mA (datasheet 5161BS tr.3).
    pub fn model(self) -> (f64, f64) {
        match self {
            LedColor::Red => (1.6, 20.0),
            LedColor::Yellow => (1.7, 20.0),
            LedColor::Green => (1.9, 20.0),
            LedColor::Blue => (2.7, 25.0),
        }
    }
}

#[derive(Debug, Clone)]
pub enum Part {
    Ic { ic: Arc<Ic>, pins: Vec<Net>, label: String },
    Resistor { a: Net, b: Net, ohms: f64 },
    /// Tụ điện: `polarized = true` thì `a` là cực dương (+), `b` là cực âm (-).
    Capacitor { a: Net, b: Net, farads: f64, polarized: bool },
    Led { a: Net, k: Net, color: LedColor },
    /// Diode thường (`vz: None`) hoặc Zener (`vz: Some(vz)`), dẫn thuận khi Va - Vk > vf.
    Diode { a: Net, k: Net, vf: f64, vz: Option<f64> },
    /// Một vị trí công tắc DIP (đóng = nối a-b).
    Switch { a: Net, b: Net, closed: bool },
    /// Nguồn một chiều lý tưởng (plus = volts, minus = 0 V).
    Supply { plus: Net, minus: Net, volts: f64, on: bool },
    /// Ép mức logic lên một net bằng nguồn lý tưởng 5 V / 0 V (dùng cho bài tập có sẵn).
    Drive { net: Net, level: Logic },
    /// Máy phát xung vuông: mức cao v_high, mức thấp v_low (Vpp, offset -> v_low = offset - vpp/2, v_high = offset + vpp/2).
    /// `high` là mức hiện tại (do bộ mô phỏng thời gian đổi theo tần số `freq`).
    Generator { out: Net, gnd: Net, freq: f64, v_high: f64, v_low: f64, high: bool, on: bool, wave: u8 },
    /// Chân GPIO của FPGA DE2 (3,3 V) đang xuất `level`; Z/X = chân vào/không lái. Nối qua điện trở 47 Ω của header (DE2 User Manual tr.35).
    Gpio { net: Net, level: Logic },
    /// Đầu ra công suất có điện áp tùy chỉnh (dùng cho cầu H L298N).
    Driver { net: Net, volts: Option<f64>, r_out: f64 },
    /// Biến trở 3 chân: a-w có điện trở ohms*pos, w-b có ohms*(1-pos).
    Pot { a: Net, w: Net, b: Net, ohms: f64, pos: f64 },
    /// Module LCD 16x2 (HD44780), 16 chân theo PDF Lab 5 Hình 5.1: 1 VSS, 2 VDD, 3 V0, 4 RS, 5 RW, 6 E, 7-14 D0-D7, 15 A, 16 K.
    Lcd { pins: Vec<Net>, label: String },
}

#[derive(Debug, Clone, Default)]
pub struct Circuit {
    pub n_nets: usize,
    pub parts: Vec<Part>,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum WarnKind {
    NoPower,        // IC thiếu Vcc/GND hoặc nguồn chưa bật
    FloatingInput,  // chân ngõ vào thả nổi
    OutputConflict, // hai ngõ ra nối chập ở mức khác nhau, hoặc ngõ ra chập vào nguồn
    LedOvercurrent, // LED không điện trở / dòng quá lớn
    OutputOverload, // ngõ ra IC chịu dòng vượt giới hạn
    SupplyShort,    // hai nguồn khác điện áp nối chung một net
    Unstable,       // không hội tụ (dao động / vòng hồi tiếp)
    NoCommonGround, // máy phát xung chưa nối chung mass
    Overvoltage,    // chân GPIO của FPGA (3,3 V) bị đưa điện áp cao (vd nối 5 V)
    ReversePolarity, // tụ phân cực bị đặt điện áp ngược cực
}

#[derive(Debug, Clone)]
pub struct Warning {
    pub kind: WarnKind,
    pub part: Option<usize>,
    /// chỉ số chân (0-based) nếu cảnh báo gắn với một chân IC
    pub pin: Option<usize>,
    pub msg: String,
}

#[derive(Debug, Clone, Default)]
pub struct IcStatus {
    pub powered: bool,
    /// mức logic của từng chân theo thứ tự chân 1..N (ngõ ra: mức đang lái, Z nếu thả)
    pub pins: Vec<Logic>,
}

#[derive(Debug, Clone, Copy, Default)]
pub struct LedState {
    pub current: f64,    // A
    pub brightness: f64, // 0..1
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum DiodeMode {
    #[default]
    Off,
    Forward,
    Reverse,
}

#[derive(Debug, Clone, Copy, Default)]
pub struct DiodeState {
    /// Dòng (A) theo chiều Anode -> Cathode (âm khi Zener dẫn ngược).
    pub current: f64,
    pub mode: DiodeMode,
}

#[derive(Debug, Clone, Copy, Default)]
pub struct CapState {
    /// Điện áp trên tụ Va - Vb (V).
    pub voltage: f64,
    /// Dòng qua tụ theo chiều a -> b (A).
    pub current: f64,
}

#[derive(Debug, Clone, Default)]
pub struct Solution {
    pub v: Vec<f64>,
    pub level: Vec<Logic>,
    pub floating: Vec<bool>,
    pub ic: HashMap<usize, IcStatus>,
    pub led: HashMap<usize, LedState>,
    pub diode: HashMap<usize, DiodeState>,
    pub cap: HashMap<usize, CapState>,
    pub lcd: HashMap<usize, LcdView>,
    pub warnings: Vec<Warning>,
    pub converged: bool,
    /// Dòng (A) mỗi nguồn DC đang cấp ra, khoá theo chỉ số Part::Supply (ước tính từ R, LED, biến trở).
    pub supply_i: HashMap<usize, f64>,
}

/// Hình ảnh LCD tại một thời điểm.
#[derive(Debug, Clone, Default)]
pub struct LcdView {
    pub lines: [String; 2],
    pub cursor: Option<(usize, usize)>,
    pub blink: bool,
    pub powered: bool,
    /// 0 = trắng/không thấy, 1 = mờ, 2 = rõ, 3 = hiện toàn khối đen (V0 quá thấp). Ngưỡng ước lượng (verified=false).
    pub contrast: u8,
    pub backlight: bool,
    pub notes: Vec<String>,
}

/// Bộ điều khiển LCD kèm mức E trước đó (để bắt cạnh xuống).
#[derive(Debug, Clone, Default)]
pub struct LcdCtl {
    pub ctl: Hd44780,
    pub prev_e: Option<Logic>,
}

#[derive(Debug, Clone, Copy)]
pub struct DffState {
    pub q: Logic,
    pub both_low: bool, // PRE=CLR=L: cả Q và Q̄ = H (datasheet 74LS74, không bền)
    pub prev_clk: Logic,
    pub prev_d: Logic,
}

impl Default for DffState {
    fn default() -> Self {
        DffState { q: X, both_low: false, prev_clk: X, prev_d: X }
    }
}

/// Trạng thái nhớ giữa các lần giải (flip-flop, IC hành vi).
#[derive(Debug, Clone, Default)]
pub struct State {
    pub dff: HashMap<(usize, usize), DffState>,
    pub lcd: HashMap<usize, LcdCtl>,
    pub behav: HashMap<usize, BehavState>,
    /// Điện áp trên tụ (Va - Vb) từ bước thời gian trước.
    pub cap_v: HashMap<usize, f64>,
}

#[derive(Clone)]
enum Elem {
    R { a: Net, b: Net, g: f64 },
    Cap { a: Net, b: Net, g: f64, i_eq: f64 },
    Led { a: Net, k: Net, g: f64, vf0: f64, on: bool },
    Diode { a: Net, k: Net, g_fwd: f64, vf: f64, g_rev: f64, vz: Option<f64>, mode: DiodeMode },
    Thev { n: Net, g: f64, v: f64 },
    Vcvs { out: Net, inp: Net, inn: Net, g_out: f64, gain: f64, v_mid: f64 },
}

impl Circuit {
    pub fn solve(&self, st: &mut State) -> Solution {
        self.solve_dt(st, 0.0)
    }

    pub fn solve_dt(&self, st: &mut State, dt: f64) -> Solution {
        let n = self.n_nets;
        let mut warnings = vec![];
        // 1. nguồn lý tưởng
        let mut fixed: Vec<Option<f64>> = vec![None; n];
        fn set_fixed(fixed: &mut [Option<f64>], net: Net, v: f64, warns: &mut Vec<Warning>, part: usize) {
            match fixed[net] {
                Some(old) if (old - v).abs() > 1e-9 => warns.push(Warning {
                    kind: WarnKind::SupplyShort,
                    part: Some(part),
                    pin: None,
                    msg: format!("Ngắn mạch nguồn: một dây nối cả {old} V và {v} V"),
                }),
                _ => fixed[net] = Some(v),
            }
        }
        for (i, p) in self.parts.iter().enumerate() {
            match p {
                Part::Supply { plus, minus, volts, on: true } => {
                    set_fixed(&mut fixed, *minus, 0.0, &mut warnings, i);
                    set_fixed(&mut fixed, *plus, *volts, &mut warnings, i);
                }
                Part::Drive { net, level } if level.is_known() => {
                    set_fixed(&mut fixed, *net, if *level == L1 { 5.0 } else { 0.0 }, &mut warnings, i);
                }
                _ => {}
            }
        }
        // máy phát xung: nguồn lý tưởng tính từ đầu GND của nó; chỉ có nghĩa khi GND máy phát nối chung mass mạch (0 V)
        for (i, p) in self.parts.iter().enumerate() {
            if let Part::Generator { out, gnd, v_high, v_low, high, on: true, .. } = p {
                if fixed[*gnd].is_none() && !warnings.iter().any(|w| w.part == Some(i)) {
                    // GND máy phát chưa nối mass mạch: vẫn lấy nó làm điểm 0 V để dao động ký đo được, kèm cảnh báo
                    fixed[*gnd] = Some(0.0);
                    warnings.push(Warning { kind: WarnKind::NoCommonGround, part: Some(i), pin: None, msg: "Máy phát xung: đầu GND chưa nối chung mass với nguồn, mô phỏng coi GND máy phát là 0 V.".into() });
                }
                if fixed[*gnd] == Some(0.0) {
                    set_fixed(&mut fixed, *out, if *high { *v_high } else { *v_low }, &mut warnings, i);
                } else {
                    warnings.push(Warning { kind: WarnKind::NoCommonGround, part: Some(i), pin: None, msg: "Máy phát xung: đầu GND chưa nối chung mass với mạch nên không có tín hiệu.".into() });
                }
            }
        }

        // 2. mức ngõ ra IC hiện tại: (part, chỉ số chân 0-based) -> (mức, có lái không)
        let mut outs: HashMap<(usize, usize), (Logic, bool)> = HashMap::new();
        let mut ic_thev: HashMap<(usize, usize), (f64, f64)> = HashMap::new();
        let mut ic_elems: Vec<Elem> = Vec::new();
        let mut sol = Solution::default();
        let mut converged = false;
        let mut led_on: HashMap<usize, bool> = HashMap::new();
        let mut diode_mode: HashMap<usize, DiodeMode> = HashMap::new();

        for _iter in 0..80 {
            let (v, led_i, diode_st) = self.dc(&fixed, &ic_thev, &ic_elems, &mut led_on, &mut diode_mode, dt, &st.cap_v);
            let (level, floating) = self.levels(&v, &fixed, &outs, &ic_thev, dt);
            let mut new_outs: HashMap<(usize, usize), (Logic, bool)> = HashMap::new();
            let mut new_thev: HashMap<(usize, usize), (f64, f64)> = HashMap::new();
            let mut new_elems: Vec<Elem> = Vec::new();
            let mut ic_status: HashMap<usize, IcStatus> = HashMap::new();

            for (pi, p) in self.parts.iter().enumerate() {
                let Part::Ic { ic, pins, .. } = p else { continue };
                let beh = ic.def.behavior.as_deref();
                let spec = FamilySpec::of(&ic.def.family, ic.def.schmitt);
                let (powered, vcc_v, gnd_v) = ic_power_info(ic, pins, &v, &floating, spec.vcc_min);

                let mut pin_lv = vec![Z; pins.len()];
                let beh_st = st.behav.entry(pi).or_default();
                if ic.def.schmitt && beh_st.schmitt_in.len() != pins.len() {
                    beh_st.schmitt_in = vec![X; pins.len()];
                }
                for (i, pd) in ic.def.pins.iter().enumerate() {
                    if matches!(pd.kind, PinKind::In | PinKind::IoOc) {
                        pin_lv[i] = if floating[pins[i]] {
                            if pd.open_ok { L1 } else { X }
                        } else if powered {
                            let prev = if ic.def.schmitt { beh_st.schmitt_in[i] } else { X };
                            let lv = spec.eval_input(v[pins[i]], vcc_v, gnd_v, ic.def.schmitt, prev);
                            if ic.def.schmitt {
                                beh_st.schmitt_in[i] = lv;
                            }
                            lv
                        } else {
                            level[pins[i]]
                        };
                    }
                }

                if powered {
                    // Các IC có mô hình vật lý / tương tự / công suất đặc biệt
                    match beh {
                        Some("reg_7805") => {
                            let (vi, vg, vo) = (v[pins[idx(ic, "IN")]], v[pins[idx(ic, "GND")]], (idx(ic, "OUT")));
                            let v_reg = (vi - vg - 2.0).clamp(0.0, 5.0);
                            new_thev.insert((pi, vo), (vg + v_reg, 0.05));
                            new_outs.insert((pi, vo), (L1, true));
                        }
                        Some("reg_1117" | "reg_1117_33") => {
                            let (vi, vg, vo) = (v[pins[idx(ic, "IN")]], v[pins[idx(ic, "GND")]], (idx(ic, "OUT")));
                            let v_reg = (vi - vg - 1.1).clamp(0.0, 3.3);
                            new_thev.insert((pi, vo), (vg + v_reg, 0.05));
                            new_outs.insert((pi, vo), (L1, true));
                        }
                        Some("reg_1117_50") => {
                            let (vi, vg, vo) = (v[pins[idx(ic, "IN")]], v[pins[idx(ic, "GND")]], (idx(ic, "OUT")));
                            let v_reg = (vi - vg - 1.1).clamp(0.0, 5.0);
                            new_thev.insert((pi, vo), (vg + v_reg, 0.05));
                            new_outs.insert((pi, vo), (L1, true));
                        }
                        Some("opamp_741") => {
                            let (vp_i, vm_i) = (idx(ic, "V+"), idx(ic, "V-"));
                            let (inp_i, inn_i, out_i) = (idx(ic, "IN+"), idx(ic, "IN-"), idx(ic, "OUT"));
                            let (vp, vm) = (v[pins[vp_i]], v[pins[vm_i]]);
                            let v_mid = 0.5 * (vp + vm);
                            let v_sat_hi = (vp - 1.5).max(v_mid);
                            let v_sat_lo = (vm + 1.5).min(v_mid);
                            let was_vcvs = ic_elems.iter().any(|e| matches!(e, Elem::Vcvs { out, .. } if *out == pins[out_i]));
                            if was_vcvs && v[pins[out_i]] > v_sat_hi + 0.01 {
                                new_thev.insert((pi, out_i), (v_sat_hi, 75.0));
                                new_outs.insert((pi, out_i), (L1, true));
                            } else if was_vcvs && v[pins[out_i]] < v_sat_lo - 0.01 {
                                new_thev.insert((pi, out_i), (v_sat_lo, 75.0));
                                new_outs.insert((pi, out_i), (L0, true));
                            } else {
                                new_elems.push(Elem::Vcvs {
                                    out: pins[out_i],
                                    inp: pins[inp_i],
                                    inn: pins[inn_i],
                                    g_out: 1.0 / 75.0,
                                    gain: 100_000.0,
                                    v_mid,
                                });
                                new_outs.insert((pi, out_i), (if v[pins[out_i]] >= v_mid { L1 } else { L0 }, true));
                            }
                        }
                        Some("opto_4n35") => {
                            let (a_i, k_i, c_i, e_i) = (idx(ic, "A"), idx(ic, "K"), idx(ic, "C"), idx(ic, "E"));
                            new_elems.push(Elem::Diode {
                                a: pins[a_i],
                                k: pins[k_i],
                                g_fwd: 1.0 / 15.0,
                                vf: 1.2,
                                g_rev: 1e-9,
                                vz: None,
                                mode: if v[pins[a_i]] - v[pins[k_i]] > 1.2 { DiodeMode::Forward } else { DiodeMode::Off },
                            });
                            let i_led = ((v[pins[a_i]] - v[pins[k_i]] - 1.2) / 15.0).max(0.0);
                            if i_led > 2e-4 {
                                let r_on = (0.002 / i_led * 20.0).clamp(15.0, 2000.0);
                                new_elems.push(Elem::Diode {
                                    a: pins[c_i],
                                    k: pins[e_i],
                                    g_fwd: 1.0 / r_on,
                                    vf: 0.2,
                                    g_rev: 1e-9,
                                    vz: None,
                                    mode: if v[pins[c_i]] - v[pins[e_i]] > 0.2 { DiodeMode::Forward } else { DiodeMode::Off },
                                });
                            }
                        }
                        Some("comp_393") => {
                            for (u, (inp_n, inn_n, out_n)) in [("1IN+", "1IN-", "1OUT"), ("2IN+", "2IN-", "2OUT")].iter().enumerate() {
                                let (vp, vn, oi) = (v[pins[idx(ic, inp_n)]], v[pins[idx(ic, inn_n)]], idx(ic, out_n));
                                let low = if beh_st.comp_low[u] { vp < vn + 0.001 } else { vp < vn - 0.001 };
                                beh_st.comp_low[u] = low;
                                if low {
                                    new_outs.insert((pi, oi), (L0, true));
                                    new_thev.insert((pi, oi), spec.oc_low(gnd_v));
                                } else {
                                    new_outs.insert((pi, oi), (L1, true));
                                }
                            }
                        }
                        Some("comp_339") => {
                            for (u, (inp_n, inn_n, out_n)) in [
                                ("1IN+", "1IN-", "1OUT"),
                                ("2IN+", "2IN-", "2OUT"),
                                ("3IN+", "3IN-", "3OUT"),
                                ("4IN+", "4IN-", "4OUT"),
                            ]
                            .iter()
                            .enumerate()
                            {
                                let (vp, vn, oi) = (v[pins[idx(ic, inp_n)]], v[pins[idx(ic, inn_n)]], idx(ic, out_n));
                                let low = if beh_st.comp_low[u] { vp < vn + 0.001 } else { vp < vn - 0.001 };
                                beh_st.comp_low[u] = low;
                                if low {
                                    new_outs.insert((pi, oi), (L0, true));
                                    new_thev.insert((pi, oi), spec.oc_low(gnd_v));
                                } else {
                                    new_outs.insert((pi, oi), (L1, true));
                                }
                            }
                        }
                        Some("timer_555") | Some("timer_556") => {
                            let units: &[(&str, &str, &str, &str, &str)] = if beh == Some("timer_555") {
                                &[("TRIG", "THRES", "CTRL", "RESET", "OUT")]
                            } else {
                                &[
                                    ("1TRIG", "1THRES", "1CTRL", "1RESET", "1OUT"),
                                    ("2TRIG", "2THRES", "2CTRL", "2RESET", "2OUT"),
                                ]
                            };
                            let disch_names = if beh == Some("timer_555") { ["DISCH", ""] } else { ["1DISCH", "2DISCH"] };
                            let nv = pins[idx(ic, "VCC")];
                            let ng = pins[idx(ic, "GND")];
                            for (u, (tr_n, th_n, ct_n, rs_n, out_n)) in units.iter().enumerate() {
                                let n_ctrl = pins[idx(ic, ct_n)];
                                new_elems.push(Elem::R { a: nv, b: n_ctrl, g: 1.0 / 5000.0 });
                                new_elems.push(Elem::R { a: n_ctrl, b: ng, g: 1.0 / 10000.0 });
                                let v_ctrl = if floating[n_ctrl] { gnd_v + (2.0 / 3.0) * (vcc_v - gnd_v) } else { v[n_ctrl] };
                                let v_trig_ref = gnd_v + 0.5 * (v_ctrl - gnd_v);
                                let rst_low = !floating[pins[idx(ic, rs_n)]] && v[pins[idx(ic, rs_n)]] < gnd_v + 0.7;
                                let trig_low = !floating[pins[idx(ic, tr_n)]] && v[pins[idx(ic, tr_n)]] < v_trig_ref;
                                let thres_hi = !floating[pins[idx(ic, th_n)]] && v[pins[idx(ic, th_n)]] > v_ctrl;
                                let mut q = beh_st.timer[u];
                                if rst_low {
                                    q = false;
                                } else if trig_low {
                                    q = true;
                                } else if thres_hi {
                                    q = false;
                                }
                                beh_st.timer[u] = q;
                                let oi = idx(ic, out_n);
                                let di = idx(ic, disch_names[u]);
                                if q {
                                    new_outs.insert((pi, oi), (L1, true));
                                    new_thev.insert((pi, oi), spec.out_high(vcc_v, gnd_v));
                                    new_outs.insert((pi, di), (L1, true)); // DISCH Hi-Z
                                } else {
                                    new_outs.insert((pi, oi), (L0, true));
                                    new_thev.insert((pi, oi), spec.out_low(gnd_v));
                                    new_outs.insert((pi, di), (L0, true));
                                    new_thev.insert((pi, di), spec.oc_low(gnd_v));
                                }
                            }
                        }
                        Some("hbridge_l293d") => {
                            let vcc2_i = idx(ic, "VCC2");
                            let vcc2_ok = !floating[pins[vcc2_i]];
                            let vcc2_v = v[pins[vcc2_i]];
                            for (en_n, a_n, y_n) in [
                                ("1,2EN", "1A", "1Y"),
                                ("1,2EN", "2A", "2Y"),
                                ("3,4EN", "3A", "3Y"),
                                ("3,4EN", "4A", "4Y"),
                            ] {
                                let yi = idx(ic, y_n);
                                let en = pin_lv[idx(ic, en_n)];
                                let a = pin_lv[idx(ic, a_n)];
                                if en == L1 && vcc2_ok {
                                    if a == L1 {
                                        new_outs.insert((pi, yi), (L1, true));
                                        new_thev.insert((pi, yi), ((vcc2_v - 1.4).max(gnd_v), 2.0));
                                    } else if a == L0 {
                                        new_outs.insert((pi, yi), (L0, true));
                                        new_thev.insert((pi, yi), (gnd_v + 1.2, 2.0));
                                    } else {
                                        new_outs.insert((pi, yi), (X, true));
                                        new_thev.insert((pi, yi), (gnd_v + 1.5, 500.0));
                                    }
                                } else {
                                    new_outs.insert((pi, yi), (Z, false));
                                }
                            }
                        }
                        _ => {
                            // IC số chuẩn (tổ hợp, DFF, và behavioral digital)
                            let get = |name: &str| -> Logic {
                                ic.def.pins.iter().position(|q| q.name == name).map(|i| pin_lv[i]).unwrap_or(X)
                            };
                            for (name, val, drive) in ic.eval_comb(&get) {
                                let i = ic.def.pins.iter().position(|q| q.name == name).unwrap();
                                if !drive {
                                    new_outs.insert((pi, i), (Z, false));
                                } else {
                                    new_outs.insert((pi, i), (val, true));
                                    let oc = matches!(ic.def.pins[i].kind, PinKind::OutOc | PinKind::IoOc);
                                    match (val, oc) {
                                        (L1, true) | (Z, _) => {}
                                        (L1, false) => { new_thev.insert((pi, i), spec.out_high(vcc_v, gnd_v)); }
                                        (L0, true) => { new_thev.insert((pi, i), spec.oc_low(gnd_v)); }
                                        (L0, false) => { new_thev.insert((pi, i), spec.out_low(gnd_v)); }
                                        _ => { new_thev.insert((pi, i), OUT_X); }
                                    }
                                }
                            }
                            if let Some(seq) = &ic.def.seq {
                                for (ui, u) in seq.units.iter().enumerate() {
                                    let s = st.dff.get(&(pi, ui)).copied().unwrap_or_default();
                                    let (iq, iqn) = (idx(ic, &u.q), idx(ic, &u.qn));
                                    let qn = if s.both_low { L1 } else { s.q.not() };
                                    let qq = if s.both_low { L1 } else { s.q };
                                    for (pin_i, val) in [(iq, qq), (iqn, qn)] {
                                        new_outs.insert((pi, pin_i), (val, true));
                                        let th = match val {
                                            L1 => spec.out_high(vcc_v, gnd_v),
                                            L0 => spec.out_low(gnd_v),
                                            _ => OUT_X,
                                        };
                                        new_thev.insert((pi, pin_i), th);
                                    }
                                }
                            }
                            if ic.def.behavior.is_some() {
                                for (pin_i, val, drive) in ic_behav::eval_outputs(ic, beh_st, &pin_lv) {
                                    if !drive {
                                        new_outs.insert((pi, pin_i), (Z, false));
                                    } else {
                                        new_outs.insert((pi, pin_i), (val, true));
                                        let oc = matches!(ic.def.pins[pin_i].kind, PinKind::OutOc | PinKind::IoOc);
                                        let is_pcf_hi = beh == Some("pcf8574") && val == L1 && ic.def.pins[pin_i].name.starts_with('P');
                                        if is_pcf_hi {
                                            // Quasi-bidirectional weak pull-up (~100 uA -> 50k ohm)
                                            new_thev.insert((pi, pin_i), (vcc_v, 50_000.0));
                                        } else {
                                            match (val, oc) {
                                                (L1, true) | (Z, _) => {}
                                                (L1, false) => { new_thev.insert((pi, pin_i), spec.out_high(vcc_v, gnd_v)); }
                                                (L0, true) => { new_thev.insert((pi, pin_i), spec.oc_low(gnd_v)); }
                                                (L0, false) => { new_thev.insert((pi, pin_i), spec.out_low(gnd_v)); }
                                                _ => { new_thev.insert((pi, pin_i), OUT_X); }
                                            }
                                        }
                                    }
                                }
                            }
                        }
                    }
                }
                ic_status.insert(pi, IcStatus { powered, pins: pin_lv });
            }
            // đã ổn định chưa?
            let elems_changed = new_elems.len() != ic_elems.len() || new_thev != ic_thev;
            let stable = new_outs == outs && !elems_changed;
            outs = new_outs;
            ic_thev = new_thev;
            ic_elems = new_elems;
            // cập nhật trạng thái flip-flop theo mức hiện tại (cạnh lên, PRE/CLR)
            let mut ff_changed = false;
            if stable {
                for (pi, p) in self.parts.iter().enumerate() {
                    let Part::Ic { ic, .. } = p else { continue };
                    let status = &ic_status[&pi];
                    if !status.powered {
                        continue;
                    }
                    if let Some(seq) = &ic.def.seq {
                        for (ui, u) in seq.units.iter().enumerate() {
                            let lv = |name: &str| status.pins[idx(ic, name)];
                            let (d, clk, pre, clr) = (lv(&u.d), lv(&u.clk), lv(&u.pre), lv(&u.clr));
                            let old = st.dff.get(&(pi, ui)).copied().unwrap_or_default();
                            let mut s = old;
                            s.both_low = false;
                            match (pre, clr) {
                                (L0, L1) => s.q = L1,
                                (L1, L0) => s.q = L0,
                                (L0, L0) => {
                                    s.q = L1;
                                    s.both_low = true;
                                }
                                (L1, L1) => {
                                    if old.prev_clk == L0 && clk == L1 {
                                        s.q = old.prev_d; // lấy mẫu D ngay trước cạnh lên
                                    } else if clk == X && old.prev_clk != X {
                                        s.q = X;
                                    }
                                }
                                _ => s.q = X,
                            }
                            if (s.q, s.both_low) != (old.q, old.both_low) {
                                ff_changed = true;
                            }
                            s.prev_clk = clk;
                            s.prev_d = d;
                            st.dff.insert((pi, ui), s);
                        }
                    }
                    if ic.def.behavior.is_some() {
                        let beh_st = st.behav.entry(pi).or_default();
                        if ic_behav::step_seq(ic, beh_st, &status.pins) {
                            ff_changed = true;
                        }
                    }
                }
                // LCD HD44780: ghi một byte khi E đi từ cao xuống thấp (R/W = 0), chỉ khi có nguồn
                for (pi, p) in self.parts.iter().enumerate() {
                    let Part::Lcd { pins, .. } = p else { continue };
                    let (vss, vdd) = (pins[0], pins[1]);
                    let powered = !floating[vss] && !floating[vdd] && v[vdd] - v[vss] >= VCC_RUN_MIN;
                    let lc = st.lcd.entry(pi).or_default();
                    if !powered {
                        *lc = LcdCtl::default();
                        continue;
                    }
                    let e = level[pins[5]];
                    if lc.prev_e == Some(L1) && e == L0 {
                        let (rs, rw) = (level[pins[3]], level[pins[4]]);
                        let bus: Vec<Logic> = (6..14).map(|k| level[pins[k]]).collect();
                        if rw == L1 {
                            lc.ctl.notes.retain(|_| true); // đọc: không mô hình hóa dữ liệu đọc (BF luôn 0)
                        } else if rw == L0 && rs.is_known() && bus.iter().all(|b| b.is_known()) {
                            let byte = bus.iter().enumerate().fold(0u8, |a, (i, b)| a | ((*b == L1) as u8) << i);
                            lc.ctl.write(rs == L1, byte);
                        } else if !lc.ctl.notes.iter().any(|n| n.contains("không xác định")) {
                            lc.ctl.notes.push("Khi E xuống thấp, RS/RW hoặc bus dữ liệu D0-D7 ở mức không xác định (thả nổi?).".into());
                        }
                    }
                    lc.prev_e = Some(e);
                }
            }
            sol = Solution { v, level, floating, ic: ic_status, led: HashMap::new(), diode: diode_st, cap: HashMap::new(), lcd: HashMap::new(), warnings: vec![], converged: false, supply_i: HashMap::new() };
            for (&li, &i) in &led_i {
                let b = if i < 1e-4 { 0.0 } else { (i / 0.010).min(1.0).sqrt() };
                sol.led.insert(li, LedState { current: i, brightness: b });
            }
            if stable && !ff_changed {
                converged = true;
                break;
            }
        }
        // cập nhật trạng thái tụ điện sau bước thời gian dt
        for (ci, cp) in self.parts.iter().enumerate() {
            if let Part::Capacitor { a, b, farads, .. } = cp {
                let vc = sol.v[*a] - sol.v[*b];
                let ic = if dt > 0.0 {
                    let g_eq = farads.max(1e-15) / dt;
                    let v_prev = *st.cap_v.get(&ci).unwrap_or(&0.0);
                    st.cap_v.insert(ci, vc);
                    g_eq * (vc - v_prev)
                } else {
                    0.0
                };
                sol.cap.insert(ci, CapState { voltage: vc, current: ic });
            }
        }
        // dòng từng nguồn DC: tổng dòng chảy ra khỏi net + qua R / LED / biến trở / tụ
        for (si, sp) in self.parts.iter().enumerate() {
            let Part::Supply { plus, on: true, .. } = sp else { continue };
            let v = &sol.v;
            let mut cur = 0.0f64;
            for (qi, q) in self.parts.iter().enumerate() {
                match q {
                    Part::Resistor { a, b, ohms } => {
                        let g = 1.0 / ohms.max(1e-3);
                        if a == plus {
                            cur += (v[*a] - v[*b]) * g;
                        } else if b == plus {
                            cur += (v[*b] - v[*a]) * g;
                        }
                    }
                    Part::Led { a, k, .. } => {
                        let i = sol.led.get(&qi).map_or(0.0, |l| l.current);
                        if a == plus {
                            cur += i;
                        } else if k == plus {
                            cur -= i;
                        }
                    }
                    Part::Diode { a, k, .. } => {
                        let i = sol.diode.get(&qi).map_or(0.0, |d| d.current);
                        if a == plus {
                            cur += i;
                        } else if k == plus {
                            cur -= i;
                        }
                    }
                    Part::Pot { a, w, b, ohms, pos } => {
                        let ra = (ohms * pos).max(1e-3);
                        let rb = (ohms * (1.0 - pos)).max(1e-3);
                        if a == plus {
                            cur += (v[*a] - v[*w]) / ra;
                        }
                        if b == plus {
                            cur += (v[*b] - v[*w]) / rb;
                        }
                        if w == plus {
                            cur += (v[*w] - v[*a]) / ra + (v[*w] - v[*b]) / rb;
                        }
                    }
                    Part::Capacitor { a, b, .. } => {
                        let ic = sol.cap.get(&qi).map_or(0.0, |c| c.current);
                        if a == plus {
                            cur += ic;
                        } else if b == plus {
                            cur -= ic;
                        }
                    }
                    _ => {}
                }
            }
            sol.supply_i.insert(si, cur.max(0.0));
        }
        // hình ảnh LCD
        for (pi, p) in self.parts.iter().enumerate() {
            let Part::Lcd { pins, .. } = p else { continue };
            let lc = st.lcd.get(&pi).cloned().unwrap_or_default();
            let (vss, vdd, v0, a, k) = (pins[0], pins[1], pins[2], pins[14], pins[15]);
            let powered = !sol.floating[vss] && !sol.floating[vdd] && sol.v[vdd] - sol.v[vss] >= VCC_RUN_MIN;
            let dv = if sol.floating[v0] { 5.0 } else { sol.v[v0] - sol.v[vss] };
            // ngưỡng ước lượng cho module 16x2 thông dụng chạy 5 V: V0 ~0,3-1,2 V cho chữ rõ
            let contrast = if !powered || dv > 2.2 { 0 } else if dv < 0.1 { 3 } else if (0.3..=1.3).contains(&dv) { 2 } else { 1 };
            let backlight = !sol.floating[a] && !sol.floating[k] && sol.v[a] - sol.v[k] >= 3.0;
            sol.lcd.insert(pi, LcdView { lines: lc.ctl.lines(), cursor: lc.ctl.cursor_pos().filter(|_| lc.ctl.disp_on && (lc.ctl.cursor_on || lc.ctl.blink)), blink: lc.ctl.blink, powered, contrast, backlight, notes: lc.ctl.notes.clone() });
        }
        sol.converged = converged;
        sol.warnings = warnings;
        self.add_warnings(&mut sol, &outs, &ic_thev);
        sol
    }

    /// Dựng mạng điện trở và giải điện áp mọi net. Trả về (điện áp, dòng từng LED, trạng thái diode).
    fn dc(
        &self,
        fixed: &[Option<f64>],
        ic_thev: &HashMap<(usize, usize), (f64, f64)>,
        ic_elems: &[Elem],
        led_on: &mut HashMap<usize, bool>,
        diode_mode: &mut HashMap<usize, DiodeMode>,
        dt: f64,
        cap_v: &HashMap<usize, f64>,
    ) -> (Vec<f64>, HashMap<usize, f64>, HashMap<usize, DiodeState>) {
        let n = self.n_nets;
        let mut elems: Vec<(usize, Elem)> = vec![];
        for (i, p) in self.parts.iter().enumerate() {
            match p {
                Part::Resistor { a, b, ohms } => elems.push((i, Elem::R { a: *a, b: *b, g: 1.0 / ohms.max(1e-3) })),
                Part::Capacitor { a, b, farads, .. } => {
                    if dt > 0.0 {
                        let g_eq = farads.max(1e-15) / dt;
                        let v_prev = *cap_v.get(&i).unwrap_or(&0.0);
                        elems.push((i, Elem::Cap { a: *a, b: *b, g: g_eq, i_eq: g_eq * v_prev }));
                    }
                }
                Part::Switch { a, b, closed: true } => elems.push((i, Elem::R { a: *a, b: *b, g: 1.0 / SWITCH_R })),
                Part::Led { a, k, color } => {
                    let (vf0, rd) = color.model();
                    elems.push((i, Elem::Led { a: *a, k: *k, g: 1.0 / rd, vf0, on: *led_on.get(&i).unwrap_or(&false) }));
                }
                Part::Diode { a, k, vf, vz } => {
                    elems.push((
                        i,
                        Elem::Diode {
                            a: *a,
                            k: *k,
                            g_fwd: 1.0 / 1.0,
                            vf: vf.max(0.05),
                            g_rev: 1.0 / 2.0,
                            vz: vz.map(|v| v.max(0.5)),
                            mode: *diode_mode.get(&i).unwrap_or(&DiodeMode::Off),
                        },
                    ));
                }
                Part::Gpio { net, level } => match level {
                    L1 => elems.push((i, Elem::Thev { n: *net, g: 1.0 / GPIO_OUT_R, v: GPIO_V })),
                    L0 => elems.push((i, Elem::Thev { n: *net, g: 1.0 / GPIO_OUT_R, v: 0.0 })),
                    _ => {}
                },
                Part::Driver { net, volts: Some(v), r_out } => {
                    elems.push((i, Elem::Thev { n: *net, g: 1.0 / r_out.max(0.1), v: *v }));
                }
                Part::Pot { a, w, b, ohms, pos } => {
                    let pos = pos.clamp(0.0, 1.0);
                    elems.push((i, Elem::R { a: *a, b: *w, g: 1.0 / (ohms * pos).max(1.0) }));
                    elems.push((i, Elem::R { a: *w, b: *b, g: 1.0 / (ohms * (1.0 - pos)).max(1.0) }));
                }
                Part::Ic { ic, pins, .. } => {
                    for (pi, _) in ic.def.pins.iter().enumerate() {
                        if let Some(&(v_th, r_th)) = ic_thev.get(&(i, pi)) {
                            elems.push((i, Elem::Thev { n: pins[pi], g: 1.0 / r_th.max(0.01), v: v_th }));
                        }
                    }
                }
                _ => {}
            }
        }
        for e in ic_elems {
            elems.push((usize::MAX, e.clone()));
        }
        // chỉ số ẩn số
        let mut idx_of = vec![usize::MAX; n];
        let mut unk = 0;
        for k in 0..n {
            if fixed[k].is_none() {
                idx_of[k] = unk;
                unk += 1;
            }
        }
        let mut v = vec![0.0; n];
        let mut led_i: HashMap<usize, f64> = HashMap::new();
        let mut diode_st: HashMap<usize, DiodeState> = HashMap::new();
        for _ in 0..40 {
            // lắp ma trận
            let mut g = vec![vec![0.0; unk]; unk];
            let mut rhs = vec![0.0; unk];
            for k in 0..unk {
                g[k][k] += 1e-9; // gmin: tránh ma trận suy biến với net thả nổi
            }
            let val = |net: Net| fixed[net];
            let mut stamp = |a: Net, b: Net, cond: f64, g: &mut Vec<Vec<f64>>, rhs: &mut Vec<f64>| {
                for (x, y) in [(a, b), (b, a)] {
                    if idx_of[x] == usize::MAX {
                        continue;
                    }
                    let i = idx_of[x];
                    g[i][i] += cond;
                    if idx_of[y] != usize::MAX {
                        g[i][idx_of[y]] -= cond;
                    } else {
                        rhs[i] += cond * val(y).unwrap();
                    }
                }
            };
            for (_, e) in &elems {
                match e {
                    Elem::R { a, b, g: c } => stamp(*a, *b, *c, &mut g, &mut rhs),
                    Elem::Cap { a, b, g: c, i_eq } => {
                        stamp(*a, *b, *c, &mut g, &mut rhs);
                        if idx_of[*a] != usize::MAX {
                            rhs[idx_of[*a]] += *i_eq;
                        }
                        if idx_of[*b] != usize::MAX {
                            rhs[idx_of[*b]] -= *i_eq;
                        }
                    }
                    Elem::Led { a, k, g: c, vf0, on } => {
                        if *on {
                            stamp(*a, *k, *c, &mut g, &mut rhs);
                            // I(a->k) = c*(Va - Vk) - c*vf0: nguồn dòng c*vf0 từ k sang a
                            if idx_of[*a] != usize::MAX {
                                rhs[idx_of[*a]] += c * vf0;
                            }
                            if idx_of[*k] != usize::MAX {
                                rhs[idx_of[*k]] -= c * vf0;
                            }
                        }
                    }
                    Elem::Diode { a, k, g_fwd, vf, g_rev, vz, mode } => match mode {
                        DiodeMode::Off => {}
                        DiodeMode::Forward => {
                            stamp(*a, *k, *g_fwd, &mut g, &mut rhs);
                            if idx_of[*a] != usize::MAX {
                                rhs[idx_of[*a]] += g_fwd * vf;
                            }
                            if idx_of[*k] != usize::MAX {
                                rhs[idx_of[*k]] -= g_fwd * vf;
                            }
                        }
                        DiodeMode::Reverse => {
                            if let Some(vz) = vz {
                                stamp(*a, *k, *g_rev, &mut g, &mut rhs);
                                if idx_of[*a] != usize::MAX {
                                    rhs[idx_of[*a]] -= g_rev * vz;
                                }
                                if idx_of[*k] != usize::MAX {
                                    rhs[idx_of[*k]] += g_rev * vz;
                                }
                            }
                        }
                    }
                    Elem::Thev { n: net, g: c, v: vs } => {
                        if idx_of[*net] != usize::MAX {
                            let i = idx_of[*net];
                            g[i][i] += c;
                            rhs[i] += c * vs;
                        }
                    }
                    Elem::Vcvs { out, inp, inn, g_out, gain, v_mid } => {
                        if idx_of[*out] != usize::MAX {
                            let io = idx_of[*out];
                            g[io][io] += *g_out;
                            rhs[io] += g_out * *v_mid;
                            if idx_of[*inp] != usize::MAX {
                                g[io][idx_of[*inp]] -= g_out * *gain;
                            } else if let Some(vp) = fixed[*inp] {
                                rhs[io] += g_out * *gain * vp;
                            }
                            if idx_of[*inn] != usize::MAX {
                                g[io][idx_of[*inn]] += g_out * *gain;
                            } else if let Some(vn) = fixed[*inn] {
                                rhs[io] -= g_out * *gain * vn;
                            }
                        }
                    }
                }
            }
            let x = gauss(g, rhs);
            for k in 0..n {
                v[k] = match fixed[k] {
                    Some(f) => f,
                    None => x[idx_of[k]],
                };
            }
            // cập nhật trạng thái dẫn của LED và Diode
            let mut changed = false;
            led_i.clear();
            diode_st.clear();
            for (pi, e) in elems.iter_mut() {
                match e {
                    Elem::Led { a, k, g: c, vf0, on } => {
                        let vd = v[*a] - v[*k];
                        if *on {
                            let i = *c * (vd - *vf0);
                            if i < 0.0 {
                                *on = false;
                                changed = true;
                            } else {
                                led_i.insert(*pi, i);
                            }
                        } else if vd > *vf0 + 1e-9 {
                            *on = true;
                            changed = true;
                        } else {
                            led_i.insert(*pi, 0.0);
                        }
                        led_on.insert(*pi, *on);
                    }
                    Elem::Diode { a, k, g_fwd, vf, g_rev, vz, mode } => {
                        let vd = v[*a] - v[*k];
                        match *mode {
                            DiodeMode::Forward => {
                                let i = *g_fwd * (vd - *vf);
                                if i < 0.0 {
                                    *mode = DiodeMode::Off;
                                    changed = true;
                                } else {
                                    diode_st.insert(*pi, DiodeState { current: i, mode: DiodeMode::Forward });
                                }
                            }
                            DiodeMode::Reverse => {
                                let i_rev = vz.map_or(-1.0, |vz_v| *g_rev * (-vd - vz_v));
                                if i_rev < 0.0 {
                                    *mode = DiodeMode::Off;
                                    changed = true;
                                } else {
                                    diode_st.insert(*pi, DiodeState { current: -i_rev, mode: DiodeMode::Reverse });
                                }
                            }
                            DiodeMode::Off => {
                                if vd > *vf + 1e-9 {
                                    *mode = DiodeMode::Forward;
                                    changed = true;
                                } else if let Some(vz_v) = *vz {
                                    if -vd > vz_v + 1e-9 {
                                        *mode = DiodeMode::Reverse;
                                        changed = true;
                                    } else {
                                        diode_st.insert(*pi, DiodeState { current: 0.0, mode: DiodeMode::Off });
                                    }
                                } else {
                                    diode_st.insert(*pi, DiodeState { current: 0.0, mode: DiodeMode::Off });
                                }
                            }
                        }
                        diode_mode.insert(*pi, *mode);
                    }
                    _ => {}
                }
            }
            if !changed {
                break;
            }
        }
        (v, led_i, diode_st)
    }

    /// Mức logic của từng net theo ngưỡng TTL; net không nối được tới nguồn/ngõ ra nào là "thả nổi".
    fn levels(&self, v: &[f64], fixed: &[Option<f64>], outs: &HashMap<(usize, usize), (Logic, bool)>, ic_thev: &HashMap<(usize, usize), (f64, f64)>, dt: f64) -> (Vec<Logic>, Vec<bool>) {
        let n = self.n_nets;
        // đồ thị dẫn điện: R, công tắc đóng, LED; nút gốc: nguồn cố định và ngõ ra IC đang lái
        let mut parent: Vec<usize> = (0..n).collect();
        fn find(p: &mut Vec<usize>, x: usize) -> usize {
            let mut r = x;
            while p[r] != r {
                r = p[r];
            }
            let mut c = x;
            while p[c] != r {
                let nx = p[c];
                p[c] = r;
                c = nx;
            }
            r
        }
        let mut anchored = vec![false; n];
        for (k, f) in fixed.iter().enumerate() {
            if f.is_some() {
                anchored[k] = true;
            }
        }
        for (i, p) in self.parts.iter().enumerate() {
            match p {
                Part::Resistor { a, b, .. }
                | Part::Switch { a, b, closed: true }
                | Part::Led { a, k: b, .. }
                | Part::Diode { a, k: b, .. } => {
                    let (ra, rb) = (find(&mut parent, *a), find(&mut parent, *b));
                    parent[ra] = rb;
                }
                Part::Capacitor { a, b, .. } if dt > 0.0 => {
                    let (ra, rb) = (find(&mut parent, *a), find(&mut parent, *b));
                    parent[ra] = rb;
                }
                Part::Pot { a, w, b, .. } => {
                    for (x, y) in [(*a, *w), (*w, *b)] {
                        let (rx, ry) = (find(&mut parent, x), find(&mut parent, y));
                        parent[rx] = ry;
                    }
                }
                Part::Gpio { net, level } => {
                    if level.is_known() {
                        anchored[*net] = true;
                    }
                }
                Part::Driver { net, volts: Some(_), .. } => {
                    anchored[*net] = true;
                }
                Part::Ic { ic, pins, .. } => {
                    for (pi, _) in ic.def.pins.iter().enumerate() {
                        if ic_thev.contains_key(&(i, pi)) {
                            anchored[pins[pi]] = true;
                        } else if let Some((lv, true)) = outs.get(&(i, pi)) {
                            let oc = matches!(ic.def.pins[pi].kind, PinKind::OutOc | PinKind::IoOc);
                            if !(*lv == L1 && oc) && *lv != Z {
                                anchored[pins[pi]] = true;
                            }
                        }
                    }
                }
                _ => {}
            }
        }
        let mut root_anchor = vec![false; n];
        for k in 0..n {
            if anchored[k] {
                let r = find(&mut parent, k);
                root_anchor[r] = true;
            }
        }
        // net bị hai ngõ ra IC lái ở hai mức khác nhau: mức đọc được là không xác định (và sẽ có cảnh báo)
        let mut drv_lo = vec![false; n];
        let mut drv_hi = vec![false; n];
        for (i, p) in self.parts.iter().enumerate() {
            if let Part::Ic { ic, pins, .. } = p {
                for (pi, pd) in ic.def.pins.iter().enumerate() {
                    if let Some((lv, true)) = outs.get(&(i, pi)) {
                        let oc = matches!(pd.kind, PinKind::OutOc | PinKind::IoOc);
                        match (lv, oc) {
                            (L0, _) => drv_lo[pins[pi]] = true,
                            (L1, false) => drv_hi[pins[pi]] = true,
                            _ => {}
                        }
                    }
                }
            }
        }
        let mut level = vec![X; n];
        let mut floating = vec![false; n];
        for k in 0..n {
            let r = find(&mut parent, k);
            if !root_anchor[r] {
                floating[k] = true;
                continue;
            }
            level[k] = if drv_lo[k] && drv_hi[k] {
                X
            } else if v[k] <= VIL_MAX {
                L0
            } else if v[k] >= VIH_MIN {
                L1
            } else {
                X
            };
        }
        (level, floating)
    }

    fn add_warnings(&self, sol: &mut Solution, outs: &HashMap<(usize, usize), (Logic, bool)>, ic_thev: &HashMap<(usize, usize), (f64, f64)>) {
        let mut w: Vec<Warning> = vec![];
        if !sol.converged {
            w.push(Warning { kind: WarnKind::Unstable, part: None, pin: None, msg: "Mạch không ổn định (dao động hoặc vòng hồi tiếp).".into() });
        }
        for (i, p) in self.parts.iter().enumerate() {
            match p {
                Part::Ic { ic, pins, label } => {
                    let st = &sol.ic[&i];
                    let spec = FamilySpec::of(&ic.def.family, ic.def.schmitt);
                    if !st.powered {
                        let why = ic_power_diag(ic, pins, sol, spec.vcc_min);
                        w.push(Warning { kind: WarnKind::NoPower, part: Some(i), pin: None, msg: format!("{label} ({}) không hoạt động: {why}.", ic.def.name) });
                        continue;
                    }
                    for (pi, pd) in ic.def.pins.iter().enumerate() {
                        if pd.kind == PinKind::In && !pd.open_ok && sol.floating[pins[pi]] {
                            w.push(Warning { kind: WarnKind::FloatingInput, part: Some(i), pin: Some(pi), msg: format!("{label} ({}): chân {} ({}) thả nổi, mức không xác định.", ic.def.name, pd.n, pd.name) });
                        }
                        if let (Some((lv, true)), Some(&th)) = (outs.get(&(i, pi)), ic_thev.get(&(i, pi))) {
                            let oc = matches!(pd.kind, PinKind::OutOc | PinKind::IoOc);
                            let cur = (th.0 - sol.v[pins[pi]]) / th.1.max(0.01);
                            let limit = if oc { spec.oc_sink_limit } else { spec.sink_limit };
                            if *lv == L0 && cur.abs() > limit {
                                w.push(Warning { kind: WarnKind::OutputOverload, part: Some(i), pin: None, msg: format!("{label} ({}): ngõ ra {} chịu {:.1} mA, vượt giới hạn {:.0} mA.", ic.def.name, pd.name, cur.abs() * 1e3, limit * 1e3) });
                            } else if *lv == L1 && cur.abs() > spec.source_limit {
                                w.push(Warning { kind: WarnKind::OutputConflict, part: Some(i), pin: None, msg: format!("{label} ({}): ngõ ra {} (mức 1) bị kéo quá mạnh ({:.0} mA), có thể chập.", ic.def.name, pd.name, cur.abs() * 1e3) });
                            }
                        }
                    }
                }
                Part::Gpio { net, .. } => {
                    if sol.v[*net] > 3.6 {
                        w.push(Warning { kind: WarnKind::Overvoltage, part: Some(i), pin: None, msg: format!("Chân GPIO của FPGA bị đưa {:.1} V: FPGA chỉ chịu 3,3 V (nối nhầm 5 V?).", sol.v[*net]) });
                    }
                }
                Part::Led { .. } => {
                    if let Some(l) = sol.led.get(&i) {
                        if l.current > 0.025 {
                            w.push(Warning { kind: WarnKind::LedOvercurrent, part: Some(i), pin: None, msg: format!("LED #{i}: dòng {:.0} mA quá lớn (thiếu điện trở hạn dòng?), LED sẽ cháy.", l.current * 1e3) });
                        }
                    }
                }
                Part::Capacitor { a, b, polarized: true, .. } => {
                    if !sol.floating[*a] && !sol.floating[*b] {
                        let vc = sol.v[*a] - sol.v[*b];
                        if vc < -0.5 {
                            w.push(Warning {
                                kind: WarnKind::ReversePolarity,
                                part: Some(i),
                                pin: None,
                                msg: format!("Tụ phân cực #{i}: bị phân cực ngược ({vc:.2} V), nối nhầm cực +/-."),
                            });
                        }
                    }
                }
                _ => {}
            }
        }
        // hai ngõ ra IC lái mức khác nhau vào cùng một net
        let mut by_net: HashMap<Net, Vec<(usize, Logic)>> = HashMap::new();
        for (i, p) in self.parts.iter().enumerate() {
            if let Part::Ic { ic, pins, .. } = p {
                for (pi, pd) in ic.def.pins.iter().enumerate() {
                    if let Some((lv, true)) = outs.get(&(i, pi)) {
                        let oc = matches!(pd.kind, PinKind::OutOc | PinKind::IoOc);
                        if *lv == Z || (*lv == L1 && oc) {
                            continue;
                        }
                        by_net.entry(pins[pi]).or_default().push((i, *lv));
                    }
                }
            }
        }
        for (_net, v) in by_net {
            if v.len() >= 2 && v.iter().any(|a| a.1 == L0) && v.iter().any(|a| a.1 == L1) {
                w.push(Warning { kind: WarnKind::OutputConflict, part: Some(v[0].0), pin: None, msg: "Hai ngõ ra IC nối chập ở hai mức khác nhau (xung đột), mức ra không xác định.".into() });
            }
        }
        sol.warnings.extend(w);
    }
}

fn idx(ic: &Ic, name: &str) -> usize {
    ic.def.pins.iter().position(|p| p.name == name).unwrap_or_else(|| panic!("{}: không có chân {name}", ic.def.name))
}

fn ic_power_pins(ic: &Ic) -> Option<(usize, usize, f64)> {
    match ic.def.behavior.as_deref() {
        Some("opto_4n35") => None,
        Some("opamp_741") => Some((idx(ic, "V+"), idx(ic, "V-"), 4.0)),
        Some("reg_7805") => Some((idx(ic, "IN"), idx(ic, "GND"), 2.01)),
        Some("reg_1117" | "reg_1117_33" | "reg_1117_50") => Some((idx(ic, "IN"), idx(ic, "GND"), 1.11)),
        Some("hbridge_l293d") => Some((idx(ic, "VCC1"), idx(ic, "GND1"), 4.5)),
        _ => {
            let vcc = ic.def.pins.iter().find(|q| q.kind == PinKind::Vcc)?.n - 1;
            let gnd = ic.def.pins.iter().find(|q| q.kind == PinKind::Gnd)?.n - 1;
            Some((vcc, gnd, 0.0))
        }
    }
}

fn ic_power_info(ic: &Ic, pins: &[Net], v: &[f64], floating: &[bool], default_min: f64) -> (bool, f64, f64) {
    let Some((vcc, gnd, custom_min)) = ic_power_pins(ic) else {
        return (true, 5.0, 0.0);
    };
    let req = if custom_min > 0.0 { custom_min } else { default_min };
    let (nv, ng) = (pins[vcc], pins[gnd]);
    let powered = !floating[nv] && !floating[ng] && v[nv] - v[ng] >= req;
    (powered, v[nv], v[ng])
}

fn ic_power_diag(ic: &Ic, pins: &[Net], sol: &Solution, default_min: f64) -> String {
    let Some((vcc, gnd, custom_min)) = ic_power_pins(ic) else {
        return "lỗi kết nối".into();
    };
    let req = if custom_min > 0.0 { custom_min } else { default_min };
    if sol.floating[pins[vcc]] {
        format!("chân {} ({}) chưa nối nguồn", ic.def.pins[vcc].name, vcc + 1)
    } else if sol.floating[pins[gnd]] {
        format!("chân {} ({}) chưa nối mass", ic.def.pins[gnd].name, gnd + 1)
    } else {
        format!("điện áp nuôi chỉ {:.2} V (cần ≥ {req:.1} V)", sol.v[pins[vcc]] - sol.v[pins[gnd]])
    }
}

/// Giải hệ tuyến tính A x = b bằng khử Gauss có chọn trụ.
fn gauss(mut a: Vec<Vec<f64>>, mut b: Vec<f64>) -> Vec<f64> {
    let n = b.len();
    for c in 0..n {
        let mut p = c;
        for r in c + 1..n {
            if a[r][c].abs() > a[p][c].abs() {
                p = r;
            }
        }
        a.swap(c, p);
        b.swap(c, p);
        let d = a[c][c];
        if d.abs() < 1e-30 {
            continue;
        }
        for r in c + 1..n {
            let f = a[r][c] / d;
            if f == 0.0 {
                continue;
            }
            for k in c..n {
                a[r][k] -= f * a[c][k];
            }
            b[r] -= f * b[c];
        }
    }
    let mut x = vec![0.0; n];
    for r in (0..n).rev() {
        let mut s = b[r];
        for k in r + 1..n {
            s -= a[r][k] * x[k];
        }
        x[r] = if a[r][r].abs() < 1e-30 { 0.0 } else { s / a[r][r] };
    }
    x
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn normal_diode_forward_and_reverse() {
        let mut c = Circuit { n_nets: 3, parts: vec![] };
        // net 0: GND, net 1: +5V, net 2: giữa R 1k và diode
        c.parts.push(Part::Supply { plus: 1, minus: 0, volts: 5.0, on: true });
        c.parts.push(Part::Resistor { a: 1, b: 2, ohms: 1000.0 });
        c.parts.push(Part::Diode { a: 2, k: 0, vf: 0.7, vz: None });
        let sol = c.solve(&mut State::default());
        assert!(sol.converged);
        let d = sol.diode[&2];
        assert_eq!(d.mode, DiodeMode::Forward);
        assert!((d.current - 4.2957e-3).abs() < 1e-5, "got {}", d.current);
        assert!((sol.v[2] - 0.7043).abs() < 1e-3, "got {}", sol.v[2]);

        // Đảo chiều diode -> ngắt
        c.parts[2] = Part::Diode { a: 0, k: 2, vf: 0.7, vz: None };
        let sol_rev = c.solve(&mut State::default());
        assert!(sol_rev.converged);
        let d_rev = sol_rev.diode[&2];
        assert_eq!(d_rev.mode, DiodeMode::Off);
        assert!(d_rev.current.abs() < 1e-9);
        assert!((sol_rev.v[2] - 5.0).abs() < 1e-3, "got {}", sol_rev.v[2]);
    }

    #[test]
    fn zener_diode_regulates_reverse_voltage() {
        let mut c = Circuit { n_nets: 3, parts: vec![] };
        // 10V -> R 1k -> Cathode Zener (5.1V), Anode -> GND
        c.parts.push(Part::Supply { plus: 1, minus: 0, volts: 10.0, on: true });
        c.parts.push(Part::Resistor { a: 1, b: 2, ohms: 1000.0 });
        c.parts.push(Part::Diode { a: 0, k: 2, vf: 0.7, vz: Some(5.1) });
        let sol = c.solve(&mut State::default());
        assert!(sol.converged);
        let d = sol.diode[&2];
        assert_eq!(d.mode, DiodeMode::Reverse);
        // Vk ≈ 5.1 + I_z * 2Ω ≈ 5.11 V
        assert!((sol.v[2] - 5.11).abs() < 0.02, "got {}", sol.v[2]);
        assert!(((-d.current) - 4.89e-3).abs() < 1e-4, "got {}", d.current);
    }

    #[test]
    fn capacitor_rc_charging_and_dc_blocking() {
        let mut c = Circuit { n_nets: 3, parts: vec![] };
        // 5V -> R 1k -> node 2 -> C 100uF -> GND (tau = 0.1 s)
        c.parts.push(Part::Supply { plus: 1, minus: 0, volts: 5.0, on: true });
        c.parts.push(Part::Resistor { a: 1, b: 2, ohms: 1000.0 });
        c.parts.push(Part::Capacitor { a: 2, b: 0, farads: 100e-6, polarized: false });

        // DC steady state: capacitor is open circuit -> node 2 = 5 V
        let dc_sol = c.solve(&mut State::default());
        assert!(dc_sol.converged);
        assert!((dc_sol.v[2] - 5.0).abs() < 1e-4, "DC v[2]={}", dc_sol.v[2]);

        // Transient: starts at 0V, charges toward 5V with tau = 0.1s
        let mut sim = crate::sim::Sim::new(c, vec![(1, 2)]);
        assert!(sim.sol.v[2].abs() < 1e-2, "t=0 v[2]={}", sim.sol.v[2]);
        sim.step_to(0.1);
        let expected_tau = 5.0 * (1.0 - (-1.0_f64).exp()); // ~3.1606 V
        assert!((sim.sol.v[2] - expected_tau).abs() < 0.05, "t=tau v[2]={} vs {}", sim.sol.v[2], expected_tau);
        sim.step_to(0.5);
        assert!(sim.sol.v[2] > 4.9, "t=5tau v[2]={}", sim.sol.v[2]);
    }

    #[test]
    fn polarized_capacitor_reverse_polarity_warning() {
        // Polarized cap connected backwards: a=GND, b=+5V
        let mut c = Circuit { n_nets: 2, parts: vec![] };
        c.parts.push(Part::Supply { plus: 1, minus: 0, volts: 5.0, on: true });
        c.parts.push(Part::Capacitor { a: 0, b: 1, farads: 100e-6, polarized: true });
        let sol_rev = c.solve(&mut State::default());
        assert!(sol_rev.warnings.iter().any(|w| w.kind == WarnKind::ReversePolarity));

        // Non-polarized cap in same orientation: no warning
        c.parts[1] = Part::Capacitor { a: 0, b: 1, farads: 100e-6, polarized: false };
        let sol_np = c.solve(&mut State::default());
        assert!(!sol_np.warnings.iter().any(|w| w.kind == WarnKind::ReversePolarity));

        // Polarized cap connected forward: a=+5V, b=GND -> no warning
        c.parts[1] = Part::Capacitor { a: 1, b: 0, farads: 100e-6, polarized: true };
        let sol_fwd = c.solve(&mut State::default());
        assert!(!sol_fwd.warnings.iter().any(|w| w.kind == WarnKind::ReversePolarity));
    }
}
