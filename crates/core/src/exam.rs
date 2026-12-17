//! Chế độ thi thử (M6): sinh đề ngẫu nhiên theo seed cho Lab 1–5, chấm điểm tự động bằng chính bộ chấm của các bài
//! thí nghiệm (vét cạn mạch trên breadboard / mô phỏng Verilator), và thống kê lỗi hay gặp.
//! Cùng seed cho cùng một đề (để làm lại / so sánh); đề chỉ mang tính luyện tập, không phải đề thật của bộ môn.
use crate::hdl_lab::{self, GradeReport, HdlEx};
use crate::lab::{Exercise, LabDef, StepResult, Variant};
use serde::{Deserialize, Serialize};
use serde_json::{json, Value};
use std::path::PathBuf;

#[derive(Debug, Clone)]
pub enum ExamKind {
    /// làm trên Breadboard (Lab 1, 3, và phần mạch của Lab 5); `hdl` có giá trị với Lab 5 (cần nạp SystemVerilog)
    Bb { ex: Exercise, var: Variant, hdl: Option<HdlEx> },
    /// làm bằng SystemVerilog (Lab 2, 4), chấm bằng Verilator
    Hdl(HdlEx),
}

#[derive(Debug, Clone)]
pub struct Exam {
    pub seed: u32,
    pub lab: u8,
    pub title: String,
    pub statement: String,
    pub kind: ExamKind,
}

#[derive(Debug, Clone)]
pub struct ScoreItem {
    pub title: String,
    pub ok: bool,
    pub weight: f32,
    pub msgs: Vec<String>,
}

#[derive(Debug, Clone)]
pub struct ExamScore {
    /// thang 10
    pub score: f32,
    pub items: Vec<ScoreItem>,
}

fn lcg(s: &mut u32) -> u32 {
    *s = s.wrapping_mul(1664525).wrapping_add(1013904223);
    *s >> 8
}

fn pick_distinct(s: &mut u32, n: u32, k: usize) -> Vec<u32> {
    let mut v: Vec<u32> = vec![];
    while v.len() < k {
        let x = lcg(s) % n;
        if !v.contains(&x) {
            v.push(x);
        }
    }
    v.sort();
    v
}

fn fmt_min(m: &[u32]) -> String {
    m.iter().map(|x| x.to_string()).collect::<Vec<_>>().join(",")
}

/// Đáp án không được lộ: bỏ phần hướng dẫn, gợi ý và bước chuẩn bị trên giấy (bước không có kiểm tra).
fn strip(var: &mut Variant) {
    var.steps.retain(|s| !s.checks.is_empty());
    for s in &mut var.steps {
        s.detail.clear();
        s.hints.clear();
    }
}

fn step(title: &str, checks: Vec<Value>) -> Value {
    json!({"title": title, "detail": "", "checks": checks, "hints": []})
}

fn lab1_exam(seed: u32) -> Result<Exam, String> {
    let mut s = seed ^ 0x1abc_def1;
    let n_min = 3 + (lcg(&mut s) % 3) as usize; // 3..5 minterm
    let mins = pick_distinct(&mut s, 8, n_min);
    let gates = ["74LS04", "74LS08", "74LS32", "74LS86"];
    let all_gates = ["74LS00", "74LS02", "74LS04", "74LS08", "74LS32", "74LS86"];
    let mode = lcg(&mut s) % 5;
    let (cons, allowed, req): (&str, Vec<&str>, Vec<(&str, u32)>) = match mode {
        0 => ("chỉ dùng các cổng cơ bản 74LS04, 74LS08, 74LS32, 74LS86", gates.to_vec(), vec![]),
        1 => ("chỉ dùng cổng NAND 2 ngõ vào (74LS00)", vec!["74LS00"], vec![("74LS00", 1)]),
        2 => ("chỉ dùng cổng NOR 2 ngõ vào (74LS02)", vec!["74LS02"], vec![("74LS02", 1)]),
        3 => ("dùng IC chọn kênh 74LS151 (và cổng nếu cần)", [&["74LS151"][..], &all_gates[..]].concat(), vec![("74LS151", 1)]),
        _ => ("dùng IC giải mã 74LS138 (và cổng nếu cần)", [&["74LS138"][..], &all_gates[..]].concat(), vec![("74LS138", 1)]),
    };
    let mut steps = vec![
        step("Cấp nguồn 5 V", vec![json!({"kind": "supply_on"})]),
        step("Đặt đúng IC theo yêu cầu", if req.is_empty() { vec![json!({"kind": "all_powered"})] } else { req.iter().map(|(i, m)| json!({"kind": "ic_present", "ic": i, "min": m})).collect() }),
        step("Cấp Vcc/GND cho mọi IC", vec![json!({"kind": "all_powered"})]),
        step("Mạch ngõ vào: 3 công tắc DIP + điện trở 10 kΩ", vec![json!({"kind": "dip_present", "min": 3}), json!({"kind": "resistor_count", "ohms": 10000, "min": 3})]),
        step("Mạch ngõ ra: LED + điện trở 1 kΩ", vec![json!({"kind": "led_present", "min": 1}), json!({"kind": "resistor_count", "ohms": 1000, "min": 1})]),
        step("Không thả nổi ngõ vào, chỉ dùng IC cho phép", vec![json!({"kind": "no_floating"}), json!({"kind": "only_allowed_ics"})]),
        step("Mạch cho đúng f ở mọi tổ hợp x, y, z", vec![json!({"kind": "function_ok"})]),
    ];
    steps.truncate(steps.len());
    let statement = format!("Thiết kế và lắp mạch thực hiện f(x,y,z) = Σ({}), {}. x, y, z là công tắc 1, 2, 3 của DIP (x là bit cao nhất); f hiện trên một LED (LED sáng = 1).", fmt_min(&mins), cons);
    let ex: Exercise = serde_json::from_value(json!({
        "id": "exam", "title": "Đề thi thử Lab 1", "source": "Orion thi thử", "goal": statement,
        "inputs": ["x", "y", "z"], "outputs": [{"name": "f", "minterms": mins}],
        "variants": [{"id": "exam", "title": "Đề thi thử", "column": "", "allowed_ics": allowed, "steps": steps}]
    }))
    .map_err(|e| e.to_string())?;
    let var = ex.variants[0].clone();
    Ok(Exam { seed, lab: 1, title: format!("Lab 1 — f = Σ({})", fmt_min(&mins)), statement, kind: ExamKind::Bb { ex, var, hdl: None } })
}

fn lab3_exam(seed: u32) -> Result<Exam, String> {
    let mut s = seed ^ 0x3a5c_0e17;
    let def = LabDef::load_default("lab3")?;
    let idx = (lcg(&mut s) % def.exercises.len() as u32) as usize;
    let mut ex = def.exercises[idx].clone();
    let mut extra = String::new();
    if ex.builtin.as_deref() == Some("addsub4") {
        // 12 hàng ngẫu nhiên của bảng cộng/trừ (S, A, B)
        let mut cases = vec![];
        while cases.len() < 12 {
            let c = lcg(&mut s) % 512;
            if !cases.contains(&c) {
                cases.push(c);
            }
        }
        cases.sort();
        ex.cases = Some(cases.clone());
        extra = format!(" Chấm {} hàng ngẫu nhiên (S, A, B).", cases.len());
    }
    ex.id = "exam".into();
    let mut var = ex.variants[0].clone();
    strip(&mut var);
    ex.variants = vec![var.clone()];
    let title = format!("Lab 3 — {}", ex.title);
    let statement = format!("{}{}", ex.goal, extra);
    ex.goal = statement.clone();
    Ok(Exam { seed, lab: 3, title, statement, kind: ExamKind::Bb { ex, var, hdl: None } })
}

fn wrapper(ports: &[String], body: &str) -> String {
    format!("module wrapper (\n{}\n);\n\n{}\n\nendmodule : wrapper\n", ports.iter().map(|p| format!("  {p}")).collect::<Vec<_>>().join(",\n"), body.trim_matches('\n'))
}

fn skeleton(m: &str, decl: &[String], hint: &str) -> String {
    format!("// {m}\n// {hint}\nmodule {m} (\n{}\n);\n\n  // TODO: mô tả mạch ở đây\n\nendmodule : {m}\n", decl.iter().map(|d| format!("  {d}")).collect::<Vec<_>>().join(",\n"))
}

fn lab2_exam(seed: u32) -> Result<Exam, String> {
    let mut s = seed ^ 0x2c0d_e5b9;
    let n = 3 + (lcg(&mut s) % 2) as usize;
    let rows = 1u32 << n;
    let k = (rows / 4 + lcg(&mut s) % (rows / 4 + 1)) as usize;
    let mins = pick_distinct(&mut s, rows, k.max(2));
    let sub = match lcg(&mut s) % 3 {
        0 => None,
        1 => Some("151"),
        _ => Some("138"),
    };
    let names: Vec<&str> = ["x", "y", "z", "w"][..n].to_vec();
    let module = "lab2exam";
    let ports = vec![format!("input  logic [{}:0] SW", n - 1), format!("output logic [{}:0] LEDR", n - 1), "output logic [0:0] LEDG".to_string()];
    let conn = names.iter().enumerate().map(|(i, nm)| format!(".{nm}(SW[{}])", n - 1 - i)).collect::<Vec<_>>().join(", ");
    let body = format!("  {module} dut ({conn}, .f(LEDG[0]));\n  assign LEDR = SW;");
    let decl: Vec<String> = names.iter().map(|nm| format!("input  logic {nm}")).chain(std::iter::once("output logic f".to_string())).collect();
    let wrap = wrapper(&ports, &body);
    let skel = skeleton(module, &decl, &format!("x = SW{} ... {} = SW0; f -> LEDG0; LEDR = SW", n - 1, names[n - 1]));
    let mut goal = format!("Gán chân: {} = SW{}..SW0 (x là MSB); LEDR = SW; f = LEDG0. f = Σ({}).", names.join(", "), n - 1, fmt_min(&mins));
    if let Some(sb) = sub {
        goal.push_str(&format!(" Dùng IC 74LS{sb} như một module con."));
    }
    let ex = HdlEx {
        id: "exam".into(),
        title: format!("Lab 2 — f = Σ({})", fmt_min(&mins)),
        source: "Orion thi thử".into(),
        goal: goal.clone(),
        guide: String::new(),
        kind: "comb_fn".into(),
        module: module.into(),
        wrapper: wrap,
        skeleton: skel,
        params: json!({"n_in": n, "minterms": mins, "submodule": sub}),
    };
    Ok(Exam { seed, lab: 2, title: ex.title.clone(), statement: goal, kind: ExamKind::Hdl(ex) })
}

fn lab4_exam(seed: u32) -> Result<Exam, String> {
    let mut s = seed ^ 0x4e77_a301;
    let labs = hdl_lab::load_all()?;
    let l4 = labs.iter().find(|l| l.id == "lab4").ok_or("không có Lab 4")?;
    let mut ex = l4.exercises[(lcg(&mut s) % l4.exercises.len() as u32) as usize].clone();
    ex.guide.clear();
    ex.title = format!("Lab 4 — {}", ex.title);
    Ok(Exam { seed, lab: 4, title: ex.title.clone(), statement: ex.goal.clone(), kind: ExamKind::Hdl(ex) })
}

const LCD_LINES: [&str; 14] = [
    "Xin chao DHBK", "Ky Thuat So", "Thi Nghiem KTS", "Bach Khoa HCM", "Digital Lab", "FPGA DE2", "Vi Mach So", "Logic 74LS", "Dien Tu DHBK", "Lab Nam KTS", "Nhom Mot", "Khoa Dien Dien", "Sinh Vien KTS", "Chao Ban",
];

fn lab5_exam(seed: u32) -> Result<Exam, String> {
    let mut s = seed ^ 0x5d11_c0de;
    let a = (lcg(&mut s) % LCD_LINES.len() as u32) as usize;
    let mut b = (lcg(&mut s) % LCD_LINES.len() as u32) as usize;
    if b == a {
        b = (b + 1) % LCD_LINES.len();
    }
    let (l1, l2) = (LCD_LINES[a], LCD_LINES[b]);
    let statement = format!("LCD 16x2 qua GPIO_1: dòng 1 hiện \"{l1}\", dòng 2 hiện \"{l2}\". Lấy nguồn từ header DE2, dùng biến trở 10 kΩ chỉnh tương phản (V0), nối RS, E, D0–D7 tới GPIO_1, nạp SystemVerilog (khởi tạo 0x38, 0x0C, 0x06, 0x01).");
    let steps = vec![
        step("Cấp nguồn từ header GPIO của DE2", vec![json!({"kind": "de2_power"})]),
        step("Đặt LCD và biến trở", vec![json!({"kind": "part_present", "part": "lcd"}), json!({"kind": "part_present", "part": "pot"})]),
        step("Nối RS, E, D0–D7 tới GPIO_1, không quá áp", vec![json!({"kind": "gpio_used", "min": 10}), json!({"kind": "no_overvoltage"})]),
        step("Nạp SystemVerilog và chạy", vec![json!({"kind": "cosim_running"})]),
        step("LCD hiện đúng hai dòng và nhìn rõ", vec![json!({"kind": "lcd_text", "text": [l1, l2]})]),
    ];
    let ex: Exercise = serde_json::from_value(json!({
        "id": "exam", "title": "Đề thi thử Lab 5", "source": "Orion thi thử", "goal": statement,
        "inputs": [], "outputs": [],
        "variants": [{"id": "exam", "title": "Đề thi thử", "column": "", "allowed_ics": [], "steps": steps}]
    }))
    .map_err(|e| e.to_string())?;
    let var = ex.variants[0].clone();
    let g5: Vec<String> = ["input logic CLOCK_50", "input logic [3:0] KEY", "input logic [17:0] SW", "output logic [35:0] GPIO_0", "output logic [35:0] GPIO_1"].iter().map(|x| x.to_string()).collect();
    let hdl = HdlEx {
        id: "exam".into(),
        title: "Đề thi thử Lab 5".into(),
        source: "Orion thi thử".into(),
        goal: statement.clone(),
        guide: String::new(),
        kind: "cosim".into(),
        module: "lab5exam".into(),
        wrapper: wrapper(&g5, "  lab5exam dut (.clk(CLOCK_50), .gpio(GPIO_1));\n  assign GPIO_0 = '0;"),
        skeleton: skeleton("lab5exam", &["input  logic clk".to_string(), "output logic [35:0] gpio".to_string()], "Đề thi thử Lab 5: gpio -> GPIO_1"),
        params: Value::Null,
    };
    Ok(Exam { seed, lab: 5, title: format!("Lab 5 — LCD \"{l1}\" / \"{l2}\""), statement, kind: ExamKind::Bb { ex, var, hdl: Some(hdl) } })
}

/// Sinh đề của Lab `lab` (1..=5) theo `seed`.
pub fn generate(lab: u8, seed: u32) -> Result<Exam, String> {
    match lab {
        1 => lab1_exam(seed),
        2 => lab2_exam(seed),
        3 => lab3_exam(seed),
        4 => lab4_exam(seed),
        5 => lab5_exam(seed),
        _ => Err("Lab phải từ 1 đến 5.".into()),
    }
}

/// Thư mục làm bài của đề SystemVerilog.
pub fn work_dir(exam: &Exam) -> PathBuf {
    hdl_lab::work_dir("exam", &format!("lab{}_{}", exam.lab, exam.seed))
}

fn weight_of(var: &Variant, i: usize) -> f32 {
    // bước quyết định (đúng chức năng / đúng chuỗi / đúng chữ) nặng gấp 4 lần bước chuẩn bị
    let heavy = var.steps[i].checks.iter().any(|c| matches!(c.kind.as_str(), "function_ok" | "sequence_ok" | "lcd_text"));
    if heavy { 4.0 } else { 1.0 }
}

/// Điểm của đề làm trên breadboard: từ kết quả từng bước (cùng bộ kiểm tra của bài thí nghiệm).
pub fn score_bb(var: &Variant, results: &[StepResult]) -> ExamScore {
    let items: Vec<ScoreItem> = var
        .steps
        .iter()
        .enumerate()
        .map(|(i, st)| {
            let r = results.get(i);
            ScoreItem { title: st.title.clone(), ok: r.map(|x| x.ok).unwrap_or(false), weight: weight_of(var, i), msgs: r.map(|x| x.msgs.clone()).unwrap_or_default() }
        })
        .collect();
    finish(items)
}

/// Điểm của đề SystemVerilog: tỉ lệ bước khớp mô hình tham chiếu (tối đa 10, trừ nhẹ nếu có cảnh báo cấu trúc).
pub fn score_hdl(rep: &GradeReport) -> ExamScore {
    let total = rep.rows.len().max(1) as f32;
    let good = rep.rows.iter().filter(|r| r.ok).count() as f32;
    let mut items = vec![ScoreItem { title: format!("Khớp mô hình tham chiếu ({} / {} bước)", good as u32, rep.rows.len()), ok: rep.ok, weight: 9.0, msgs: rep.rows.iter().filter(|r| !r.ok).take(6).map(|r| format!("{}: cần {}, được {}", r.label, r.expected, r.got)).collect() }];
    let notes_ok = rep.notes.is_empty();
    items.push(ScoreItem { title: "Đúng yêu cầu cấu trúc (module con...)".into(), ok: notes_ok, weight: 1.0, msgs: rep.notes.clone() });
    let mut sc = finish(items);
    // điểm phần chính theo tỉ lệ, không chỉ đạt/không đạt
    let main = 9.0 * good / total + if notes_ok { 1.0 } else { 0.0 };
    sc.score = (main * 10.0).round() / 10.0;
    sc
}

fn finish(items: Vec<ScoreItem>) -> ExamScore {
    let tw: f32 = items.iter().map(|i| i.weight).sum::<f32>().max(1.0);
    let got: f32 = items.iter().filter(|i| i.ok).map(|i| i.weight).sum();
    ExamScore { score: (10.0 * got / tw * 10.0).round() / 10.0, items }
}

// ---------------------------------------------------------------- thống kê lỗi

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct Attempt {
    pub ts: u64,
    pub lab: u8,
    pub seed: u32,
    pub title: String,
    pub score: f32,
    /// tiêu đề các mục chưa đạt
    pub failed: Vec<String>,
}

fn stats_path() -> PathBuf {
    crate::wsl::repo_root().join("saves").join("exam_stats.json")
}

pub fn load_attempts() -> Vec<Attempt> {
    std::fs::read_to_string(stats_path()).ok().and_then(|t| serde_json::from_str(&t).ok()).unwrap_or_default()
}

/// Ghi một lần nộp bài vào saves/exam_stats.json.
pub fn record(exam: &Exam, sc: &ExamScore) -> Result<(), String> {
    let mut v = load_attempts();
    let ts = std::time::SystemTime::now().duration_since(std::time::UNIX_EPOCH).map(|d| d.as_secs()).unwrap_or(0);
    v.push(Attempt { ts, lab: exam.lab, seed: exam.seed, title: exam.title.clone(), score: sc.score, failed: sc.items.iter().filter(|i| !i.ok).map(|i| i.title.clone()).collect() });
    let p = stats_path();
    let _ = std::fs::create_dir_all(p.parent().unwrap());
    std::fs::write(&p, serde_json::to_string_pretty(&v).map_err(|e| e.to_string())?).map_err(|e| e.to_string())
}

#[derive(Debug, Clone)]
pub struct LabStat {
    pub lab: u8,
    pub attempts: usize,
    pub avg: f32,
    pub best: f32,
    /// (mục hay sai nhất, số lần sai), giảm dần
    pub common_errors: Vec<(String, usize)>,
}

/// Tổng hợp theo Lab: số lần làm, điểm trung bình/cao nhất, các mục hay sai.
pub fn aggregate(att: &[Attempt]) -> Vec<LabStat> {
    let mut out = vec![];
    for lab in 1..=5u8 {
        let a: Vec<&Attempt> = att.iter().filter(|x| x.lab == lab).collect();
        if a.is_empty() {
            continue;
        }
        let mut cnt: std::collections::BTreeMap<String, usize> = Default::default();
        for x in &a {
            for f in &x.failed {
                *cnt.entry(f.clone()).or_default() += 1;
            }
        }
        let mut ce: Vec<(String, usize)> = cnt.into_iter().collect();
        ce.sort_by(|x, y| y.1.cmp(&x.1).then(x.0.cmp(&y.0)));
        out.push(LabStat { lab, attempts: a.len(), avg: a.iter().map(|x| x.score).sum::<f32>() / a.len() as f32, best: a.iter().map(|x| x.score).fold(0.0, f32::max), common_errors: ce });
    }
    out
}
