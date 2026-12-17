//! Bài thí nghiệm: định nghĩa từ data/labs/*.json, kiểm tra từng bước và chấm bằng cách vét cạn mọi tổ hợp ngõ vào
//! trên netlist dựng từ breadboard (không so khớp sơ đồ, chỉ xem mạch thật chạy ra gì).
use crate::breadboard::{Board, Built, Hole, Placed};
use crate::circuit::{Circuit, Part, Solution, State, WarnKind};
use crate::ic::IcLib;
use crate::logic::{Expr, Logic};
use serde::Deserialize;
use std::collections::HashSet;

#[derive(Debug, Clone, Deserialize)]
pub struct LabDef {
    pub id: String,
    pub title: String,
    pub exercises: Vec<Exercise>,
}

#[derive(Debug, Clone, Deserialize)]
pub struct OutSpec {
    pub name: String,
    /// hàm cho bằng Σm (x là MSB); hoặc biểu thức Boolean theo tên ngõ vào
    #[serde(default)]
    pub minterms: Option<Vec<u32>>,
    #[serde(default)]
    pub expr: Option<String>,
}

#[derive(Debug, Clone, Deserialize)]
pub struct Check {
    pub kind: String,
    #[serde(default)]
    pub ic: Option<String>,
    #[serde(default)]
    pub ohms: Option<f64>,
    #[serde(default)]
    pub min: Option<usize>,
    /// loại linh kiện cho part_present: seven_seg | lcd | pot | button | led | dip
    #[serde(default)]
    pub part: Option<String>,
    /// nội dung mong đợi (lcd_text: hai dòng)
    #[serde(default)]
    pub text: Option<Vec<String>>,
}

#[derive(Debug, Clone, Deserialize)]
pub struct Step {
    pub title: String,
    pub detail: String,
    pub checks: Vec<Check>,
    /// gợi ý theo tầng: [0] nhắc khái niệm, [1] chỉ hướng, [2] gần như đáp án
    pub hints: Vec<String>,
}

#[derive(Debug, Clone, Deserialize)]
pub struct Variant {
    pub id: String,
    pub title: String,
    /// cột của bảng trong PDF mà biến thể này điền (vd "fTest", "fnand")
    pub column: String,
    #[serde(default)]
    pub allowed_ics: Vec<String>,
    pub steps: Vec<Step>,
}

#[derive(Debug, Clone, Deserialize)]
pub struct Exercise {
    pub id: String,
    pub title: String,
    pub source: String,
    pub goal: String,
    pub inputs: Vec<String>,
    pub outputs: Vec<OutSpec>,
    pub variants: Vec<Variant>,
    /// mô hình chấm tuần tự: "dff74" | "counter8" | "fsm_lab3" (xem seq.rs)
    #[serde(default)]
    pub model: Option<String>,
    /// hàm dựng sẵn cho các ngõ ra (vd "addsub4": [Cout,S4..S1] của cộng/trừ 4 bit)
    #[serde(default)]
    pub builtin: Option<String>,
    /// chỉ chấm các tổ hợp này (vd 24 hàng của Bảng 3.4) thay vì cả 2^n
    #[serde(default)]
    pub cases: Option<Vec<u32>>,
    /// cách hiển thị đầu vào trong bảng: "bits" (mặc định) hoặc "addsub" (S, A, B thập phân)
    #[serde(default)]
    pub display: Option<String>,
}

impl LabDef {
    pub fn load(path: &std::path::Path) -> Result<LabDef, String> {
        let t = std::fs::read_to_string(path).map_err(|e| format!("{}: {e}", path.display()))?;
        serde_json::from_str(&t).map_err(|e| format!("{}: {e}", path.display()))
    }
    pub fn load_default(id: &str) -> Result<LabDef, String> {
        Self::load(&crate::wsl::repo_root().join(format!("data/labs/{id}.json")))
    }
}

impl Exercise {
    /// Giá trị đúng của các ngõ ra ứng với tổ hợp `combo` (ngõ vào đầu tiên là bit cao nhất).
    pub fn expected(&self, combo: u32) -> Result<Vec<bool>, String> {
        let n = self.inputs.len();
        if self.builtin.as_deref() == Some("addsub4") {
            // inputs S,A4..A1,B4..B1 (S là bit 8); S=0: A+B, S=1: A-B = A + ~B + 1; ra [Cout,S4,S3,S2,S1]
            let (sub, a, b) = (combo >> 8 & 1, combo >> 4 & 15, combo & 15);
            let r = if sub == 1 { a + (!b & 15) + 1 } else { a + b };
            return Ok(vec![r & 16 != 0, r & 8 != 0, r & 4 != 0, r & 2 != 0, r & 1 != 0]);
        }
        let mut out = vec![];
        for o in &self.outputs {
            if let Some(m) = &o.minterms {
                out.push(m.contains(&combo));
            } else if let Some(e) = &o.expr {
                let ex = Expr::parse(e)?;
                let get = |name: &str| -> Logic {
                    match self.inputs.iter().position(|i| i == name) {
                        Some(i) => Logic::from_bool(combo >> (n - 1 - i) & 1 == 1),
                        None => Logic::X,
                    }
                };
                out.push(ex.eval(&get).to_bool().ok_or("biểu thức không tính được")?);
            } else {
                return Err(format!("ngõ ra {} thiếu minterms/expr", o.name));
            }
        }
        Ok(out)
    }
    pub fn n_rows(&self) -> u32 {
        self.cases.as_ref().map(|c| c.len() as u32).unwrap_or(1 << self.inputs.len())
    }
    /// Tổ hợp ngõ vào của hàng thứ `row` của bảng.
    pub fn combo_of_row(&self, row: u32) -> u32 {
        self.cases.as_ref().map(|c| c[row as usize]).unwrap_or(row)
    }
    /// Nhãn đầu vào của một hàng (bit, hoặc S/A/B thập phân).
    pub fn row_labels(&self, row: u32) -> Vec<String> {
        let combo = self.combo_of_row(row);
        if self.display.as_deref() == Some("addsub") {
            return vec![(combo >> 8 & 1).to_string(), (combo >> 4 & 15).to_string(), (combo & 15).to_string()];
        }
        let n = self.inputs.len();
        (0..n).map(|k| ((combo >> (n - 1 - k)) & 1).to_string()).collect()
    }
    pub fn input_headers(&self) -> Vec<String> {
        if self.display.as_deref() == Some("addsub") { vec!["S".into(), "A".into(), "B".into()] } else { self.inputs.clone() }
    }
}

/// Một hàng kết quả vét cạn.
#[derive(Debug, Clone)]
pub struct Row {
    pub combo: u32,
    /// LED thứ i (theo thứ tự cắm) có sáng không
    pub lit: Vec<bool>,
}

#[derive(Debug, Clone)]
pub struct Exhaustive {
    pub rows: Vec<Row>,
    pub expected: Vec<Vec<bool>>,
    /// mọi hàng khớp (LED sáng = 1)
    pub ok: bool,
    /// khớp nếu đảo (LED sáng = 0): mạch đúng nhưng LED nối kiểu tích cực thấp
    pub inverted_ok: bool,
    pub notes: Vec<String>,
}

/// Các Part::Led của circuit sắp theo vị trí trên breadboard: cột (trái → phải) rồi hàng.
pub fn ordered_leds(board: &Board, built: &Built) -> Vec<usize> {
    use crate::breadboard::Hole;
    let key = |h: &Hole| match h {
        Hole::Main { col, row } => (*col as u32, *row as u32),
        Hole::Rail { idx, rail } => (1000 + *idx as u32, *rail as u32),
        Hole::De2 { bank, pin } => (2000 + *bank as u32 * 100 + *pin as u32, 0),
        Hole::ExtMain { board, col, row } => (3000 + *board as u32 * 100 + *col as u32, *row as u32),
        Hole::ExtRail { board, idx, rail } => (4000 + *board as u32 * 100 + *idx as u32, *rail as u32),
        Hole::Arduino { board, pin } => (5000 + *board as u32 * 100 + *pin as u32, 0),
        Hole::L298n { board, pin } => (6000 + *board as u32 * 100 + *pin as u32, 0),
        Hole::Motor { board, pin } => (7000 + *board as u32 * 100 + *pin as u32, 0),
        Hole::Servo { board, pin } => (12000 + *board as u32 * 100 + *pin as u32, 0),
        Hole::Hcsr04 { board, pin } => (13000 + *board as u32 * 100 + *pin as u32, 0),
        Hole::Scope { board, pin } => (8000 + *board as u32 * 100 + *pin as u32, 0),
        Hole::Supply { board, pin } => (9000 + *board as u32 * 100 + *pin as u32, 0),
        Hole::Gen { board, pin } => (10000 + *board as u32 * 100 + *pin as u32, 0),
        Hole::Vom { board, pin } => (14000 + *board as u32 * 100 + *pin as u32, 0),
        Hole::Free { id, pin } => (11000 + *id as u32 * 100 + *pin as u32, 0),
    };
    let mut v: Vec<((u32, u32), usize)> = vec![];
    for (bi, p) in board.parts.iter().enumerate() {
        if let Placed::Led { anode, .. } = p {
            if let Some(ci) = built.part_map[bi].first() {
                v.push((key(anode), *ci));
            }
        }
    }
    v.sort();
    v.into_iter().map(|x| x.1).collect()
}

fn rail_like_nets(c: &Circuit) -> HashSet<usize> {
    let mut s = HashSet::new();
    for p in &c.parts {
        if let Part::Supply { plus, minus, .. } = p {
            s.insert(*plus);
            s.insert(*minus);
        }
    }
    s
}

/// Vét cạn 2^n tổ hợp ngõ vào. Ngõ vào thứ i = vị trí công tắc DIP thứ i (theo thứ tự cắm); ngõ ra thứ j = LED thứ j.
/// App tự đặt công tắc sao cho mức điện ở "nút tín hiệu" của công tắc bằng giá trị mong muốn (đóng=0 hay đóng=1 tuỳ mạch).
pub fn exhaustive(board: &Board, lib: &IcLib, ex: &Exercise) -> Result<Exhaustive, String> {
    let built = board.build(lib)?;
    let c = &built.circuit;
    let sw: Vec<usize> = c.parts.iter().enumerate().filter(|(_, p)| matches!(p, Part::Switch { .. })).map(|(i, _)| i).collect();
    let leds: Vec<usize> = ordered_leds(board, &built);
    let n_in = ex.inputs.len();
    if sw.len() < n_in {
        return Err(format!("Cần ít nhất {n_in} công tắc DIP (đang có {}).", sw.len()));
    }
    if leds.len() < ex.outputs.len() {
        return Err(format!("Cần {} LED ngõ ra (đang có {}).", ex.outputs.len(), leds.len()));
    }
    let rails = rail_like_nets(c);
    // nút tín hiệu của từng công tắc: đầu không nối trực tiếp vào nguồn
    let mut sig = vec![];
    for (k, &pi) in sw.iter().take(n_in).enumerate() {
        let Part::Switch { a, b, .. } = c.parts[pi] else { unreachable!() };
        let s = match (rails.contains(&a), rails.contains(&b)) {
            (true, false) => b,
            (false, true) => a,
            (false, false) => a,
            (true, true) => return Err(format!("Công tắc {} nối cả hai đầu vào nguồn: không tạo được tín hiệu.", k + 1)),
        };
        sig.push(s);
    }
    let with = |closed: &[bool]| -> Circuit {
        let mut cc = c.clone();
        for (k, &pi) in sw.iter().enumerate() {
            if let Part::Switch { closed: cl, .. } = &mut cc.parts[pi] {
                *cl = closed.get(k).copied().unwrap_or(false);
            }
        }
        cc
    };
    // mức tín hiệu khi công tắc k đóng / mở (các công tắc khác mở)
    let mut closed_state = vec![(false, false); n_in]; // (state_cho_mức_0, state_cho_mức_1) -> chọn "đóng?" để được mức mong muốn
    for k in 0..n_in {
        let lv = |cl: bool| {
            let mut v = vec![false; sw.len()];
            v[k] = cl;
            with(&v).solve(&mut State::default()).level[sig[k]]
        };
        let (l_open, l_closed) = (lv(false), lv(true));
        closed_state[k] = match (l_open, l_closed) {
            (Logic::L1, Logic::L0) => (true, false),  // muốn 0: đóng; muốn 1: mở
            (Logic::L0, Logic::L1) => (false, true),  // muốn 0: mở; muốn 1: đóng
            _ => {
                return Err(format!(
                    "Công tắc {} không điều khiển được ngõ vào (mức khi mở = {}, khi đóng = {}). Kiểm tra điện trở kéo lên/xuống.",
                    k + 1,
                    l_open.ch(),
                    l_closed.ch()
                ))
            }
        };
    }
    let mut rows = vec![];
    let mut expected = vec![];
    let mut notes = HashSet::new();
    for row in 0..ex.n_rows() {
        let combo = ex.combo_of_row(row);
        let mut v = vec![false; sw.len()];
        for k in 0..n_in {
            let want = combo >> (n_in - 1 - k) & 1 == 1;
            v[k] = if want { closed_state[k].1 } else { closed_state[k].0 };
        }
        let sol: Solution = with(&v).solve(&mut State::default());
        for w in &sol.warnings {
            if matches!(w.kind, WarnKind::NoPower | WarnKind::LedOvercurrent | WarnKind::OutputConflict) {
                notes.insert(w.msg.clone());
            }
        }
        let lit: Vec<bool> = leds.iter().take(ex.outputs.len()).map(|li| sol.led.get(li).map(|l| l.brightness >= 0.15).unwrap_or(false)).collect();
        expected.push(ex.expected(combo)?);
        rows.push(Row { combo, lit });
    }
    let ok = rows.iter().zip(&expected).all(|(r, e)| &r.lit == e);
    let inverted_ok = rows.iter().zip(&expected).all(|(r, e)| r.lit.iter().zip(e).all(|(a, b)| a != b));
    let mut notes: Vec<String> = notes.into_iter().collect();
    notes.sort();
    Ok(Exhaustive { rows, expected, ok, inverted_ok, notes })
}

#[derive(Debug, Clone)]
pub struct StepResult {
    pub ok: bool,
    pub msgs: Vec<String>,
}

/// Thông tin từ mô phỏng chung (Lab 5) để các bước kiểm tra dùng.
#[derive(Debug, Clone, Default)]
pub struct CheckCtx {
    pub cosim_running: bool,
    /// chữ đang hiển thị trên LCD đầu tiên (nếu có)
    pub lcd_lines: Option<[String; 2]>,
    pub lcd_contrast: Option<u8>,
}

/// Kiểm điều kiện từng bước của một biến thể bài thí nghiệm.
pub fn run_checks(board: &Board, lib: &IcLib, ex: &Exercise, var: &Variant) -> Vec<StepResult> {
    run_checks_ctx(board, lib, ex, var, &CheckCtx::default())
}

pub fn run_checks_ctx(board: &Board, lib: &IcLib, ex: &Exercise, var: &Variant, ctx: &CheckCtx) -> Vec<StepResult> {
    let built: Result<Built, String> = board.build(lib);
    let Ok(built) = built else {
        return var.steps.iter().map(|_| StepResult { ok: false, msgs: vec!["Lỗi dựng mạch.".into()] }).collect();
    };
    let sol = built.circuit.solve(&mut State::default());
    let mut exh: Option<Result<Exhaustive, String>> = None;
    let mut seq_cache: Option<Result<crate::seq::SeqReport, String>> = None;
    let mut results = vec![];
    for st in &var.steps {
        let mut ok = true;
        let mut msgs = vec![];
        for ch in &st.checks {
            let (o, m) = match ch.kind.as_str() {
                "ic_present" => {
                    let n = ch.ic.clone().unwrap_or_default();
                    let have = board.parts.iter().filter(|p| matches!(p, Placed::Ic { kind, .. } if *kind == n)).count();
                    let need = ch.min.unwrap_or(1);
                    (have >= need, format!("IC {n}: cần {need}, đang có {have}."))
                }
                "dip_present" => {
                    let pos: usize = board.parts.iter().map(|p| if let Placed::Dip { positions, .. } = p { *positions as usize } else { 0 }).sum();
                    let need = ch.min.unwrap_or(ex.inputs.len());
                    (pos >= need, format!("DIP switch: cần ≥ {need} vị trí, đang có {pos}."))
                }
                "resistor_count" => {
                    let o = ch.ohms.unwrap_or(1000.0);
                    let have = board.parts.iter().filter(|p| matches!(p, Placed::Resistor { ohms, .. } if (*ohms - o).abs() < 1.0)).count();
                    let need = ch.min.unwrap_or(1);
                    (have >= need, format!("Điện trở {}: cần ≥ {need}, đang có {have}.", fmt_ohms(o)))
                }
                "led_present" => {
                    let have = board.parts.iter().filter(|p| matches!(p, Placed::Led { .. })).count();
                    let need = ch.min.unwrap_or(ex.outputs.len());
                    (have >= need, format!("LED: cần ≥ {need}, đang có {have}."))
                }
                "supply_on" => {
                    let on = board.parts.iter().any(|p| matches!(p, Placed::Supply { on: true, .. }));
                    (on, "Nguồn 5 V phải được đặt và bật.".to_string())
                }
                "all_powered" => {
                    let bad: Vec<String> = sol.warnings.iter().filter(|w| w.kind == WarnKind::NoPower).map(|w| w.msg.clone()).collect();
                    let any_ic = board.parts.iter().any(|p| matches!(p, Placed::Ic { .. }));
                    (any_ic && bad.is_empty(), if bad.is_empty() { "Chưa có IC nào.".into() } else { bad.join(" ") })
                }
                "no_floating" => {
                    let mut bad: Vec<String> = sol.warnings.iter().filter(|w| w.kind == WarnKind::FloatingInput && floating_matters(&built.circuit, w)).map(|w| w.msg.clone()).collect();
                    if sol.warnings.iter().any(|w| w.kind == WarnKind::NoPower) {
                        bad.push("Có IC chưa được cấp nguồn nên chưa kiểm tra được ngõ vào.".into());
                    }
                    // board chưa có IC nào thì không có gì để nối: không được tính là "đạt"
                    if !board.parts.iter().any(|p| matches!(p, Placed::Ic { .. })) {
                        bad.push("Chưa đặt IC nào.".into());
                    }
                    (bad.is_empty(), bad.join(" "))
                }
                "only_allowed_ics" => {
                    let bad: Vec<String> = board.parts.iter().filter_map(|p| if let Placed::Ic { kind, .. } = p { (!var.allowed_ics.contains(kind)).then(|| kind.clone()) } else { None }).collect();
                    (bad.is_empty(), format!("Chỉ được dùng {:?}; đang có IC không phù hợp: {:?}.", var.allowed_ics, bad))
                }
                "de2_power" => {
                    // chân 11 (VCC5) và chân 12/30 (GND) của một header phải được nối dây ra breadboard
                    let wired = |pin: u8| board.parts.iter().any(|p| matches!(p, Placed::Wire { a, b, .. } if matches!(a, Hole::De2 { pin: q, .. } | Hole::De2 { pin: q, .. } if *q == pin) || matches!(b, Hole::De2 { pin: q, .. } if *q == pin)));
                    let ok = board.de2 && wired(crate::breadboard::DE2_VCC5) && (wired(12) || wired(30));
                    (ok, "Nối chân 11 (VCC5) và chân 12 hoặc 30 (GND) của header GPIO_0 ra ray nguồn breadboard (DE2 User Manual Hình 4.10).".to_string())
                }
                "gpio_used" => {
                    let have = board.parts.iter().filter(|p| matches!(p, Placed::Wire { a, b, .. } if matches!(a, Hole::De2 { pin, .. } if crate::breadboard::gpio_index(*pin).is_some()) || matches!(b, Hole::De2 { pin, .. } if crate::breadboard::gpio_index(*pin).is_some()))).count();
                    let need = ch.min.unwrap_or(1);
                    (have >= need, format!("Cần nối ít nhất {need} chân GPIO ra breadboard (đang có {have})."))
                }
                "part_present" => {
                    let kind = ch.part.clone().unwrap_or_default();
                    let have = board.parts.iter().filter(|p| match (kind.as_str(), p) {
                        ("seven_seg", Placed::SevenSeg { .. }) | ("lcd", Placed::Lcd { .. }) | ("pot", Placed::Pot { .. }) | ("button", Placed::Button { .. }) | ("led", Placed::Led { .. }) | ("dip", Placed::Dip { .. }) => true,
                        _ => false,
                    }).count();
                    let need = ch.min.unwrap_or(1);
                    (have >= need, format!("Linh kiện {kind}: cần {need}, đang có {have}."))
                }
                "no_led_overcurrent" => {
                    let bad: Vec<String> = sol.warnings.iter().filter(|w| w.kind == WarnKind::LedOvercurrent).map(|w| w.msg.clone()).collect();
                    (bad.is_empty(), bad.join(" "))
                }
                "no_overvoltage" => {
                    let bad: Vec<String> = sol.warnings.iter().filter(|w| w.kind == WarnKind::Overvoltage).map(|w| w.msg.clone()).collect();
                    (bad.is_empty(), bad.join(" "))
                }
                "cosim_running" => (ctx.cosim_running, "Chưa nạp SystemVerilog vào DE2 ảo (bấm \"Nạp & chạy\").".to_string()),
                "lcd_text" => {
                    let want = ch.text.clone().unwrap_or_default();
                    match &ctx.lcd_lines {
                        None => (false, "Chưa có LCD hoặc chưa chạy mô phỏng.".to_string()),
                        Some(l) => {
                            let ok = want.iter().enumerate().all(|(i, w)| l.get(i).map(|x| x.trim_end() == w.trim_end()).unwrap_or(false));
                            let contrast_ok = ctx.lcd_contrast.map(|c| c == 2).unwrap_or(false);
                            if !ok {
                                (false, format!("LCD đang hiển thị \"{}\" / \"{}\"; cần {:?}.", l[0].trim_end(), l[1].trim_end(), want))
                            } else if !contrast_ok {
                                (false, "Chữ đã nạp đúng nhưng chưa nhìn rõ: chỉnh biến trở độ tương phản (V0) về khoảng 0,3–1,3 V.".to_string())
                            } else {
                                (true, String::new())
                            }
                        }
                    }
                }
                "generator_present" => {
                    let have = board.parts.iter().any(|p| matches!(p, Placed::Generator { .. }));
                    (have, "Cần đặt máy phát xung: nối đầu ra vào CLK và đầu GND vào mass mạch.".to_string())
                }
                "generator_config" => crate::seq::generator_config_ok(board),
                "sequence_ok" => {
                    let r = seq_cache.get_or_insert_with(|| crate::seq::run(board, lib, ex));
                    match r {
                        Err(e) => (false, e.clone()),
                        Ok(rep) => (rep.ok, rep.msg.clone()),
                    }
                }
                "function_ok" => {
                    let r = exh.get_or_insert_with(|| exhaustive(board, lib, ex));
                    match r {
                        Err(e) => (false, e.clone()),
                        Ok(e) if e.ok => (true, String::new()),
                        Ok(e) if e.inverted_ok => (false, "Hàm đúng nhưng LED đang sáng khi ngõ ra = 0 (nối kiểu tích cực thấp). Quy ước: LED sáng = 1.".into()),
                        Ok(e) => {
                            let bad: Vec<String> = e.rows.iter().zip(&e.expected).filter(|(r, x)| &r.lit != *x).map(|(r, _)| format!("{:0w$b}", r.combo, w = ex.inputs.len())).collect();
                            (false, format!("Sai ở các tổ hợp {} (xyz...).", bad.join(", ")))
                        }
                    }
                }
                k => (false, format!("kiểm tra '{k}' chưa được hỗ trợ")),
            };
            if !o {
                ok = false;
                if !m.is_empty() {
                    msgs.push(m);
                }
            }
        }
        results.push(StepResult { ok, msgs });
    }
    results
}

/// Ngõ vào thả nổi có "đáng kể" không: bỏ qua cổng không dùng (ngõ ra của cổng đó không nối vào đâu cả).
/// Cảnh báo vẫn hiện trong danh sách cảnh báo chung; chỉ bước kiểm "không thả nổi" bỏ qua cổng thừa.
pub fn floating_matters(c: &Circuit, w: &crate::circuit::Warning) -> bool {
    let (Some(pi), Some(pin)) = (w.part, w.pin) else { return true };
    let Part::Ic { ic, pins, .. } = &c.parts[pi] else { return true };
    let mut degree = vec![0usize; c.n_nets];
    for p in &c.parts {
        match p {
            Part::Ic { pins, .. } => pins.iter().for_each(|n| degree[*n] += 1),
            Part::Resistor { a, b, .. } | Part::Capacitor { a, b, .. } | Part::Switch { a, b, .. } => {
                degree[*a] += 1;
                degree[*b] += 1;
            }
            Part::Led { a, k, .. } | Part::Diode { a, k, .. } => {
                degree[*a] += 1;
                degree[*k] += 1;
            }
            Part::Supply { plus, minus, .. } => {
                degree[*plus] += 1;
                degree[*minus] += 1;
            }
            Part::Drive { net, .. } => degree[*net] += 1,
            Part::Generator { out, gnd, .. } => {
                degree[*out] += 1;
                degree[*gnd] += 1;
            }
            Part::Gpio { net, .. } | Part::Driver { net, .. } => degree[*net] += 1,
            Part::Pot { a, w, b, .. } => {
                degree[*a] += 1;
                degree[*w] += 1;
                degree[*b] += 1;
            }
            Part::Lcd { pins, .. } | Part::LcdI2c { pins, .. } => pins.iter().for_each(|n| degree[*n] += 1),
            Part::Bjt { e, c, b, .. } => {
                degree[*e] += 1;
                degree[*c] += 1;
                degree[*b] += 1;
            }
        }
    }
    let name = &ic.def.pins[pin].name;
    if let Some(seq) = &ic.def.seq {
        // flip-flop không dùng (Q và Q̄ không nối đi đâu) thì bỏ qua cảnh báo thả nổi của các chân của nó
        for u in &seq.units {
            if [&u.d, &u.clk, &u.pre, &u.clr].contains(&name) {
                let pos = |n: &str| ic.def.pins.iter().position(|p| p.name == n).unwrap();
                return degree[pins[pos(&u.q)]] > 1 || degree[pins[pos(&u.qn)]] > 1;
            }
        }
        return true;
    }
    let mut dependents = 0;
    for (out, e) in &ic.comb {
        let mut v = vec![];
        e.vars(&mut v);
        if v.contains(name) {
            dependents += 1;
            let oi = ic.def.pins.iter().position(|p| &p.name == out).unwrap();
            if degree[pins[oi]] > 1 {
                return true;
            }
        }
    }
    dependents == 0
}

fn fmt_ohms(o: f64) -> String {
    if o >= 1000.0 { format!("{} kΩ", o / 1000.0) } else { format!("{o} Ω") }
}
