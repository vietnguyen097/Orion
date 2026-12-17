//! Lab 2 và Lab 4 (SystemVerilog trên DE2 ảo): khung bài, chuẩn bị dự án, chấm bằng mô phỏng Verilator.
//! Sinh viên viết module (src/*.sv); wrapper nối chân DE2 do Orion sinh theo đề (quartus/wrapper.sv) để chấm đúng chân.
use crate::de2::BoardKind;
use crate::hdl::{LiveSession, Res};
use crate::wsl::repo_root;
use serde::Deserialize;
use serde_json::Value;
use std::hash::{DefaultHasher, Hash, Hasher};
use std::path::{Path, PathBuf};

#[derive(Debug, Clone, Deserialize)]
pub struct HdlEx {
    pub id: String,
    pub title: String,
    pub source: String,
    pub goal: String,
    /// Hướng dẫn từng bước (nhiều dòng), sinh bởi tools/gen_hdl_labs.py
    #[serde(default)]
    pub guide: String,
    pub kind: String,
    pub module: String,
    pub wrapper: String,
    pub skeleton: String,
    #[serde(default)]
    pub params: Value,
}

#[derive(Debug, Clone, Deserialize)]
pub struct HdlLabDef {
    pub id: String,
    pub title: String,
    pub exercises: Vec<HdlEx>,
}

#[derive(Deserialize)]
struct File {
    labs: Vec<HdlLabDef>,
}

pub fn load_all() -> Res<Vec<HdlLabDef>> {
    let p = repo_root().join("data/labs/hdl_labs.json");
    let t = std::fs::read_to_string(&p).map_err(|e| format!("{}: {e}", p.display()))?;
    serde_json::from_str::<File>(&t).map(|f| f.labs).map_err(|e| format!("{}: {e}", p.display()))
}

/// Thư mục làm bài mặc định: work/<lab>_<bài>.
pub fn work_dir(lab: &str, ex: &str) -> PathBuf {
    repo_root().join("work").join(format!("{lab}_{ex}"))
}

/// Sinh wrapper DE10 từ các mẫu của lab, giữ giao diện module sinh viên.
pub fn on_board(mut ex: HdlEx, board: BoardKind) -> Res<HdlEx> {
    if board == BoardKind::De2 {
        return Ok(ex);
    }
    let unsupported = || format!("{}: chưa có ánh xạ đầy đủ cho DE10-Standard.", ex.module);
    let (_, original) = crate::hdl::parse_ports(&ex.wrapper)?;
    let (_, body) = ex.wrapper.split_once(");").ok_or_else(&unsupported)?;
    let (body, _) = body.split_once("endmodule").ok_or_else(&unsupported)?;
    let mut body = body.trim().to_string();
    let mut ports = Vec::new();
    let mut wires = Vec::new();
    let mut assigns = Vec::new();
    let mut unused = Vec::new();

    let result_bit = match ex.kind.as_str() {
        "comb_fn" => Some(ex.params["n_in"].as_u64().filter(|n| (1..10).contains(n)).ok_or_else(&unsupported)? as u32),
        "clkdiv" => Some(0),
        _ => None,
    };
    let alu = ex.kind == "alu4" && body.contains(".Sel(SW[10:9])");
    if alu {
        body = body.replace(".Sel(SW[10:9])", ".Sel({KEY[1], SW[9]})");
        ports.push(format!("  input logic [{}:0] KEY", board.key() - 1));
        unused.push("KEY");
        let sel = "Sel = {KEY1, SW9}";
        ex.goal = ex.goal.replace("Sel=SW10..9 (đề không nêu chân Sel — Orion giả định)", sel);
        ex.guide = ex.guide.replace("Sel = SW10..9 (Orion giả định vì đề không nêu)", sel);
        ex.skeleton = ex.skeleton.replace("Sel=SW9..10 (Orion giả định, đề không nêu)", sel);
        ex.goal.push_str(" Giữ KEY1 để Sel1 = 0, nhả để Sel1 = 1.");
    }
    if let Some(bit) = result_bit {
        body = body.replace("LEDG[0]", &format!("LEDR[{bit}]"));
        if bit > 0 {
            body = body.replace("assign LEDR = SW;", &format!("assign LEDR[{}:0] = SW[{}:0];", bit - 1, bit - 1));
        }
        let led = format!("LEDR{bit}");
        ex.goal = ex.goal.replace("LEDG0", &led).replace("LEDR = SW", &format!("LEDR[{}:0] = SW[{}:0]", bit.saturating_sub(1), bit.saturating_sub(1)));
        ex.guide = ex.guide.replace("LEDG0", &led);
        ex.skeleton = ex.skeleton.replace("LEDG0", &led).replace("LEDR = SW", &format!("LEDR[{}:0] = SW[{}:0]", bit.saturating_sub(1), bit.saturating_sub(1)));
    }
    if ex.kind == "cosim" {
        ports.push(format!("  output logic [{}:0] {}", board.gpio_width() - 1, board.gpio_ports()[0]));
        if ex.id == "tn3" && body.contains(".gpio0(GPIO_0), .gpio1(GPIO_1)") {
            wires.push("  logic [35:0] traffic, lcd;".into());
            body = body.replace(".gpio0(GPIO_0), .gpio1(GPIO_1)", ".gpio0(traffic), .gpio1(lcd)");
            assigns.push("  assign GPIO = {traffic[35:30], lcd[9:0], traffic[19:0]};".into());
            unused.extend(["traffic[29:20]", "lcd[35:10]"]);
            ex.goal = ex.goal.replace("GPIO_0", "GPIO[0..19]").replace("qua GPIO_1", "rời qua GPIO[20..29]");
            ex.skeleton = ex.skeleton.replace("GPIO_0", "GPIO[0..19]").replace("GPIO_1", "GPIO[20..29]");
        } else if matches!(ex.id.as_str(), "tn1" | "tn2") && body.contains(".gpio(GPIO_0)") {
            body = body.replace("GPIO_0", "GPIO").replace("\n  assign GPIO_1 = '0;", "");
            ex.goal = ex.goal.replace("GPIO_0", "GPIO");
            ex.skeleton = ex.skeleton.replace("GPIO_0", "GPIO");
        } else {
            return Err(unsupported());
        }
    }
    for port in original {
        let width = match port.name.as_str() {
            "SW" if port.width <= board.sw() || alu && port.width == 11 || ex.kind == "cosim" && port.width == 18 => board.sw(),
            "KEY" if port.width <= board.key() => board.key(),
            "LEDR" if port.width <= board.ledr() => board.ledr(),
            "LEDG" if result_bit.is_some() && port.width == 1 => continue,
            "GPIO_0" | "GPIO_1" if ex.kind == "cosim" => continue,
            "CLOCK_50" if port.width == 1 => 1,
            name if (0..board.hex()).any(|i| name == format!("HEX{i}")) && port.width == 7 => 7,
            name if matches!(name, "HEX6" | "HEX7") && !port.is_input && port.width == 7 => {
                let wire = format!("unused_{name}");
                body = body.replace(name, &wire);
                wires.push(format!("  logic [6:0] {wire};"));
                ex.goal.push_str(&format!(" {name} không có trên DE10 và để ngắt."));
                continue;
            }
            _ => return Err(unsupported()),
        };
        let direction = if port.is_input { "input" } else { "output" };
        let range = if width == 1 { String::new() } else { format!(" [{}:0]", width - 1) };
        ports.push(format!("  {direction} logic{range} {}", port.name));
        if matches!(port.name.as_str(), "SW" | "KEY") {
            unused.push(if port.name == "SW" { "SW" } else { "KEY" });
        }
        if port.name == "LEDR" {
            let used = result_bit.map_or(port.width, |bit| bit + 1);
            if used < width {
                assigns.push(format!("  assign LEDR[{}:{used}] = '0;", width - 1));
            }
        }
    }
    if result_bit == Some(0) {
        ports.push(format!("  output logic [{}:0] LEDR", board.ledr() - 1));
        assigns.push(format!("  assign LEDR[{}:1] = '0;", board.ledr() - 1));
    }
    if !unused.is_empty() {
        wires.push(format!("  wire unused_board = &{{{}}};", unused.join(", ")));
    }
    ex.guide = ex.guide.replace("DE2 ảo", "bo ảo");
    ex.wrapper = format!("module wrapper (\n{}\n);\n{}\n  {}\n{}\nendmodule : wrapper\n",
        ports.join(",\n"), wires.join("\n"), body, assigns.join("\n"));
    Ok(ex)
}

#[cfg(test)]
mod board_tests {
    use super::*;

    #[test]
    fn de10_wrappers_use_board_pins() {
        let board = BoardKind::De10;
        let Ok(pins) = board.load_pins() else {
            return;
        };
        for ex in load_all().unwrap().into_iter().flat_map(|lab| lab.exercises) {
            let ex = on_board(ex, board).unwrap();
            let (_, ports) = crate::hdl::parse_ports(&ex.wrapper).unwrap();
            assert!(crate::de2::check_wrapper_ports(&ports, &pins).is_empty(), "{}", ex.module);
            assert!(ports.iter().all(|p| !matches!(p.name.as_str(), "LEDG" | "GPIO_0" | "GPIO_1")));
            if ex.kind == "alu4" {
                assert!(ex.wrapper.contains(".Sel({KEY[1], SW[9]})"));
            }
            if ex.module == "lab5tn3" {
                assert!(ex.wrapper.contains("{traffic[35:30], lcd[9:0], traffic[19:0]}"));
            }
        }
    }
}

/// Tạo khung bài (module trống + wrapper nối chân). Không ghi đè file module đã có của sinh viên.
pub fn create_skeleton(dir: &Path, ex: &HdlEx) -> Res<()> {
    std::fs::create_dir_all(dir.join("src")).map_err(|e| e.to_string())?;
    std::fs::create_dir_all(dir.join("quartus")).map_err(|e| e.to_string())?;
    let m = dir.join("src").join(format!("{}.sv", ex.module));
    if !m.exists() {
        std::fs::write(&m, &ex.skeleton).map_err(|e| e.to_string())?;
    }
    std::fs::write(dir.join("quartus/wrapper.sv"), &ex.wrapper).map_err(|e| e.to_string())?;
    Ok(())
}

// ---------------------------------------------------------------- chuẩn bị dự án để mô phỏng

fn copy_tree(from: &Path, to: &Path) -> std::io::Result<()> {
    std::fs::create_dir_all(to)?;
    for e in std::fs::read_dir(from)? {
        let e = e?;
        let (p, q) = (e.path(), to.join(e.file_name()));
        if p.is_dir() { copy_tree(&p, &q)? } else { std::fs::copy(&p, &q)?; }
    }
    Ok(())
}

fn sv_files(dir: &Path, out: &mut Vec<PathBuf>) {
    if let Ok(rd) = std::fs::read_dir(dir) {
        for e in rd.flatten() {
            let p = e.path();
            if p.is_dir() {
                sv_files(&p, out);
            } else if p.extension().map(|x| x == "sv" || x == "v").unwrap_or(false) {
                out.push(p);
            }
        }
    }
    out.sort();
}

/// Rút ngắn hằng chia tần: mọi số nguyên >= 1 triệu (cả dạng 26'd25_000_000, 24_999_999) chia cho `factor`.
/// Trả về (văn bản mới, số hằng đã đổi). Đây là kỹ thuật "tăng tốc" mô phỏng 50 MHz → 1 Hz; kết quả chấm vẫn tính theo
/// 1 "giây" = 50_000_000/factor chu kỳ.
pub fn accelerate(src: &str, factor: u64) -> (String, usize) {
    if factor <= 1 {
        return (src.to_string(), 0);
    }
    let mut out = String::new();
    let mut changed = 0;
    let cs: Vec<char> = src.chars().collect();
    let mut i = 0;
    while i < cs.len() {
        if cs[i].is_ascii_digit() && (i == 0 || !(cs[i - 1].is_alphanumeric() || cs[i - 1] == '_') || (i >= 2 && cs[i - 1] == 'd' && cs[i - 2] == '\'')) {
            let st = i;
            while i < cs.len() && (cs[i].is_ascii_digit() || cs[i] == '_') {
                i += 1;
            }
            let tok: String = cs[st..i].iter().collect();
            let digits: String = tok.chars().filter(|c| *c != '_').collect();
            let prev_ok = st < 2 || !(cs[st - 1] == 'd' && cs[st - 2] == '\'') || true;
            match digits.parse::<u64>() {
                Ok(n) if n >= 1_000_000 => {
                    let nn = if n % 1_000_000 == 999_999 { (n + 1) / factor - 1 } else { n / factor };
                    out.push_str(&nn.max(1).to_string());
                    changed += 1;
                }
                _ => out.push_str(&tok),
            }
        } else {
            out.push(cs[i]);
            i += 1;
        }
    }
    (out, changed)
}

/// Sao chép dự án sang target/tmp/hdl_<tag>, ghi wrapper chuẩn, tạo filelist, (tuỳ chọn) tăng tốc hằng chia tần.
/// Trả về (thư mục, hệ số tăng tốc thực sự áp dụng: 1 nếu không tìm thấy hằng nào).
pub fn prepare(project: &Path, ex: &HdlEx, tag: &str, factor: u64) -> Res<(PathBuf, u64)> {
    let dst = repo_root().join("target/tmp").join(format!("hdl_{tag}"));
    let _ = std::fs::remove_dir_all(&dst);
    std::fs::create_dir_all(dst.join("quartus")).map_err(|e| e.to_string())?;
    if !project.join("src").is_dir() {
        return Err(format!("{} chưa có thư mục src/ (bấm \"Tạo khung bài\")", project.display()));
    }
    copy_tree(&project.join("src"), &dst.join("src")).map_err(|e| e.to_string())?;
    std::fs::write(dst.join("quartus/wrapper.sv"), &ex.wrapper).map_err(|e| e.to_string())?;
    let mut files = vec![];
    sv_files(&dst.join("src"), &mut files);
    if files.is_empty() {
        return Err("src/ chưa có file .sv".into());
    }
    let mut total = 0;
    let mut list = String::new();
    for f in &files {
        if factor > 1 {
            let t = std::fs::read_to_string(f).map_err(|e| e.to_string())?;
            let (nt, n) = accelerate(&t, factor);
            total += n;
            std::fs::write(f, nt).map_err(|e| e.to_string())?;
        }
        let rel = f.strip_prefix(&dst).unwrap().to_string_lossy().replace('\\', "/");
        list.push_str(&format!("{rel}\n"));
    }
    std::fs::write(dst.join("filelist"), list).map_err(|e| e.to_string())?;
    Ok((dst, if total > 0 { factor } else { 1 }))
}

/// Số module khai báo trong src/ (để nhắc "gọi IC như module con").
pub fn count_modules(project: &Path) -> usize {
    let mut files = vec![];
    sv_files(&project.join("src"), &mut files);
    files.iter().filter_map(|f| std::fs::read_to_string(f).ok()).map(|t| t.lines().filter(|l| l.trim_start().starts_with("module ")).count()).sum()
}

// ---------------------------------------------------------------- chấm

#[derive(Debug, Clone)]
pub struct Row {
    pub label: String,
    pub expected: String,
    pub got: String,
    pub ok: bool,
}

#[derive(Debug, Clone, Default)]
pub struct GradeReport {
    pub ok: bool,
    pub rows: Vec<Row>,
    pub notes: Vec<String>,
    /// hệ số tăng tốc đã dùng (1 = tốc độ thật)
    pub accel: u64,
}

/// Mã LED 7 đoạn anode chung (tích cực thấp, bit0 = a) của hexled.sv trong PDF Phụ lục 2 (số 0..F).
pub const SEG: [u64; 16] = [0x40, 0x79, 0x24, 0x30, 0x19, 0x12, 0x02, 0x58, 0x00, 0x18, 0x08, 0x03, 0x46, 0x21, 0x06, 0x0E];

pub fn seg_digit(v: u64) -> Option<u32> {
    SEG.iter().position(|s| *s == v).map(|i| i as u32)
}

struct G {
    s: LiveSession,
    rows: Vec<Row>,
    notes: Vec<String>,
}

impl G {
    fn put(&mut self, label: impl Into<String>, expected: impl Into<String>, got: impl Into<String>, ok: bool) {
        self.rows.push(Row { label: label.into(), expected: expected.into(), got: got.into(), ok });
    }
    fn has(&self, port: &str) -> bool {
        self.s.ports.iter().any(|p| p.name == port)
    }
    /// đặt SW, tính lại, đọc mọi ngõ ra
    fn apply(&mut self, sw: u64) -> Res<std::collections::HashMap<String, u64>> {
        self.s.set("SW", sw)?;
        self.s.eval()?;
        self.s.get()
    }
}

fn lcg(seed: &mut u32) -> u32 {
    *seed = seed.wrapping_mul(1664525).wrapping_add(1013904223);
    *seed >> 16
}

pub fn grade(project: &Path, ex: &HdlEx, factor: u64) -> Res<GradeReport> {
    if ex.kind == "cosim" {
        return Err("Bài Lab 5 được chấm trong tab Breadboard (Lab 5) vì cần mạch trên breadboard.".into());
    }
    let mut hasher = DefaultHasher::new();
    project.hash(&mut hasher);
    let tag = format!("{}_grade_{:x}", ex.module, hasher.finish());
    let (dir, accel) = prepare(project, ex, &tag, factor)?;
    let s = LiveSession::start(&dir)?;
    let mut g = G { s, rows: vec![], notes: vec![] };
    let sec = 50_000_000 / accel;
    match ex.kind.as_str() {
        "comb_fn" => comb_fn(&mut g, ex, project)?,
        "fa" => comb_table(&mut g, "FA", 8, |c| {
            let sum = (c & 1) + (c >> 1 & 1) + (c >> 2 & 1);
            (c, format!("S={} Co={}", sum & 1, sum >> 1))
        }, |o| format!("S={} Co={}", o["LEDR"] & 1, o["LEDR"] >> 1 & 1))?,
        "bcd7" => {
            for d in 0..10u64 {
                let o = g.apply(d)?;
                let h = o["HEX0"];
                let ok = h == SEG[d as usize];
                g.put(format!("I = {d}"), format!("{:07b}", SEG[d as usize]), format!("{h:07b}"), ok);
            }
        }
        "abs4" => {
            for a in 0..16u64 {
                let o = g.apply(a)?;
                let exp = if a >= 8 { (16 - a) & 15 } else { a };
                g.put(format!("A = {a:04b}"), format!("S = {exp}"), format!("S = {}", o["LEDR"] & 15), o["LEDR"] & 15 == exp);
            }
        }
        "alu4" => alu4(&mut g)?,
        "clkdiv" => clkdiv(&mut g, sec)?,
        "down3" => counter(&mut g, sec, false)?,
        "up5_14" => counter(&mut g, sec, true)?,
        "fsm_div3" => fsm_windows(&mut g, sec, false)?,
        "pet" => fsm_windows(&mut g, sec, true)?,
        "cosim" => return Err("Bài Lab 5 được chấm trong tab Breadboard (Lab 5) vì cần mạch trên breadboard.".into()),
        k => return Err(format!("kiểu chấm '{k}' chưa hỗ trợ")),
    }
    let ok = !g.rows.is_empty() && g.rows.iter().all(|r| r.ok);
    if accel > 1 {
        g.notes.push(format!("Đã tăng tốc x{accel}: hằng chia tần trong mã được chia {accel} lần khi chấm (1 \"giây\" = {sec} xung)."));
    }
    Ok(GradeReport { ok, rows: g.rows, notes: g.notes, accel })
}

fn comb_table(g: &mut G, name: &str, n: u64, expect: impl Fn(u64) -> (u64, String), got: impl Fn(&std::collections::HashMap<String, u64>) -> String) -> Res<()> {
    for c in 0..n {
        let (sw, exp) = expect(c);
        let o = g.apply(sw)?;
        let gt = got(&o);
        g.put(format!("{name} SW={sw:#b}"), exp.clone(), gt.clone(), exp == gt);
    }
    Ok(())
}

fn comb_fn(g: &mut G, ex: &HdlEx, project: &Path) -> Res<()> {
    let n = ex.params["n_in"].as_u64().unwrap_or(3);
    let mins: Vec<u64> = ex.params["minterms"].as_array().map(|a| a.iter().filter_map(|v| v.as_u64()).collect()).unwrap_or_default();
    for c in 0..(1u64 << n) {
        let o = g.apply(c)?;
        let f = o.get("LEDG").copied().unwrap_or(o["LEDR"] >> n) & 1;
        let ledr = o["LEDR"] & ((1 << n) - 1);
        let e = mins.contains(&c) as u64;
        let label = format!("{:0w$b}", c, w = n as usize);
        g.put(format!("{label} → f"), e.to_string(), if ledr == c { f.to_string() } else { format!("{f} (LEDR={ledr:0w$b} ≠ SW)", w = n as usize) }, f == e && ledr == c);
    }
    if !ex.params["submodule"].is_null() && count_modules(project) < 2 {
        g.notes.push(format!("Đề yêu cầu gọi IC 74LS{} như một module con: chưa thấy module nào ngoài module chính.", ex.params["submodule"].as_str().unwrap_or("")));
    }
    Ok(())
}

fn alu4(g: &mut G) -> Res<()> {
    let mut seed = 77u32;
    let mut pairs: Vec<(u64, u64)> = vec![(0, 0), (15, 15), (8, 8), (0, 15), (15, 0), (1, 1), (7, 9)];
    for _ in 0..40 {
        pairs.push(((lcg(&mut seed) & 15) as u64, (lcg(&mut seed) & 15) as u64));
    }
    let de10 = g.has("KEY");
    for sel in 0..4u64 {
        if de10 {
            g.s.set("KEY", 0b1101 | ((sel >> 1) << 1))?;
        }
        for &(a, b) in &pairs {
            let sw_sel = if de10 { sel & 1 } else { sel };
            let o = g.apply(a | b << 4 | sw_sel << 9)?;
            let (s, co) = (o["LEDR"] & 15, o["LEDR"] >> 4 & 1);
            let (es, eco) = match sel {
                0 => ((a + b) & 15, Some((a + b) >> 4)),
                1 => ((a.wrapping_sub(b)) & 15, None),
                2 => (a & b, None),
                _ => (a | b, None),
            };
            let ok = s == es && eco.map(|e| e == co).unwrap_or(true);
            g.put(format!("Sel={sel:02b} A={a} B={b}"), format!("S={es}{}", eco.map(|e| format!(" Co={e}")).unwrap_or_default()), format!("S={s} Co={co}"), ok);
        }
    }
    g.notes.push(format!("ALU chấm với Ci = 0; Co chỉ chấm khi Sel = 00. Sel = {}.", if de10 { "KEY1, SW9" } else { "SW10, SW9" }));
    Ok(())
}

/// Đo chu kỳ của LEDG0: phải nhấp nháy với nửa chu kỳ = 25_000_000 / accel xung.
fn clkdiv(g: &mut G, sec: u64) -> Res<()> {
    let half = sec / 2;
    let step = (half / 50).max(1);
    let port = if g.has("LEDG") { "LEDG" } else { "LEDR" };
    let mut last = g.s.get()?[port] & 1;
    let mut toggles: Vec<u64> = vec![];
    let mut t = 0u64;
    while t < half * 4 + half / 2 {
        g.s.tick("CLOCK_50", step, u64::MAX / 2)?;
        t += step;
        let v = g.s.get()?[port] & 1;
        if v != last {
            toggles.push(t);
            last = v;
        }
    }
    if toggles.len() < 3 {
        g.put("số lần đảo mức trong 2,5 giây", "≥ 3", toggles.len().to_string(), false);
        return Ok(());
    }
    for w in toggles.windows(2) {
        let d = w[1] - w[0];
        let ok = (d as i64 - half as i64).abs() as u64 <= step * 2 + half / 100;
        g.put("nửa chu kỳ giữa hai lần đảo", format!("≈ {half} xung (0,5 s)"), format!("{d} xung"), ok);
    }
    Ok(())
}

/// Reset bằng SW0 (tích cực cao), rồi theo dõi chuỗi giá trị hiển thị.
fn counter(g: &mut G, sec: u64, up: bool) -> Res<()> {
    g.s.set("SW", 1)?;
    g.s.eval()?;
    g.s.tick("CLOCK_50", 50, u64::MAX / 2)?;
    let o = g.s.get()?;
    let read = |o: &std::collections::HashMap<String, u64>| -> Option<u32> {
        if up { Some(seg_digit(o["HEX1"])? * 10 + seg_digit(o["HEX0"])?) } else { seg_digit(o["HEX0"]) }
    };
    let after_reset = read(&o);
    g.put("sau reset (SW0 = 1)", if up { "00" } else { "0" }, after_reset.map(|v| v.to_string()).unwrap_or("mã 7 đoạn không phải chữ số".into()), after_reset == Some(0));
    g.s.set("SW", 0)?;
    g.s.eval()?;
    let (total, step) = (if up { sec * 12 } else { sec * 6 + sec / 2 }, (sec / 16).max(1));
    let mut seq: Vec<(u64, Option<u32>)> = vec![(0, after_reset)];
    let mut t = 0;
    while t < total {
        g.s.tick("CLOCK_50", step, u64::MAX / 2)?;
        t += step;
        let v = read(&g.s.get()?);
        if v != seq.last().unwrap().1 {
            seq.push((t, v));
        }
    }
    let vals: Vec<Option<u32>> = seq.iter().map(|x| x.1).collect();
    if up {
        // Kiểm tra ngay từ giá trị reset, kể cả tick đầu 0 → 5.
        let run = &vals[..];
        for (i, w) in run.windows(2).enumerate() {
            let exp = w[0].map(|v| if v == 0 || v == 14 { 5 } else { v + 1 });
            g.put(format!("bước {}", i + 1), format!("{} → {}", w[0].map(|x| x.to_string()).unwrap_or("?".into()), exp.map(|x| x.to_string()).unwrap_or("?".into())), format!("{} → {}", w[0].map(|x| x.to_string()).unwrap_or("?".into()), w[1].map(|x| x.to_string()).unwrap_or("?".into())), w[1] == exp && matches!(w[0], Some(0 | 5..=14)));
        }
        let wrapped = run.windows(2).any(|w| w == [Some(14), Some(5)]);
        g.put("quay vòng", "14 → 5 ít nhất một lần", if wrapped { "14 → 5" } else { "chưa quan sát được" }, wrapped);
    } else {
        let exp = [0u32, 7, 6, 5, 4, 3];
        for (i, e) in exp.iter().enumerate() {
            let got = vals.get(i).copied().flatten();
            g.put(format!("giá trị thứ {}", i + 1), e.to_string(), got.map(|x| x.to_string()).unwrap_or("(chưa đổi)".into()), got == Some(*e));
        }
    }
    // khoảng cách giữa các lần đổi phải xấp xỉ 1 "giây"
    let times: Vec<u64> = seq.iter().map(|x| x.0).collect();
    for w in times.windows(2).skip(1).take(5) {
        let d = w[1] - w[0];
        g.put("khoảng cách giữa hai lần đổi", format!("≈ {sec} xung (1 s)"), format!("{d} xung"), (d as f64 - sec as f64).abs() <= sec as f64 * 0.15 + step as f64 * 2.0);
    }
    Ok(())
}

// ---- máy trạng thái: mỗi bit/nút giữ đúng 1 "giây" để chắc chắn được lấy mẫu đúng một lần

fn div3_expect(bits: &[bool]) -> Vec<(bool, bool)> {
    let (mut ones, mut zeros) = (0u32, 0u32);
    bits.iter()
        .map(|b| {
            if *b { ones += 1 } else { zeros += 1 }
            ((ones % 3 == 0 && zeros % 2 == 0 && zeros > 0), false)
        })
        .collect()
}

/// Mô hình máy cấp thức ăn/nước. `break_counts`: nút sai thứ tự được tính là nút đầu của chuỗi mới;
/// `active_counts`: nút nhấn khi đang kích hoạt (để reset) được tính là nút đầu của chuỗi mới.
fn pet_expect(presses: &[bool], break_counts: bool, active_counts: bool) -> Vec<(bool, bool)> {
    // true = RED, false = BLUE
    let (mut run_btn, mut run, mut active): (Option<bool>, u32, Option<bool>) = (None, 0, None);
    presses
        .iter()
        .map(|&b| {
            if active.is_some() {
                active = None;
                if active_counts { run_btn = Some(b); run = 1 } else { run_btn = None; run = 0 }
            } else if run_btn.is_none() {
                run_btn = Some(b);
                run = 1;
            } else if run_btn == Some(b) {
                run += 1;
            } else if break_counts {
                run_btn = Some(b);
                run = 1;
            } else {
                run_btn = None;
                run = 0;
            }
            if run_btn == Some(true) && run == 3 {
                active = Some(true);
            }
            if run_btn == Some(false) && run == 2 {
                active = Some(false);
            }
            (active == Some(true), active == Some(false))
        })
        .collect()
}

fn fsm_windows(g: &mut G, sec: u64, pet: bool) -> Res<()> {
    let mut seed = if pet { 4242u32 } else { 9999u32 };
    let seq: Vec<bool> = if pet {
        let mut v: Vec<bool> = [1, 1, 1, 1, 0, 0, 0, 1, 0, 1, 1, 1, 0, 0, 1, 1, 1, 0, 0, 0, 0, 1, 1, 0, 1, 1, 1].iter().map(|x| *x == 1).collect();
        for _ in 0..24 {
            v.push(lcg(&mut seed) & 1 == 1);
        }
        v
    } else {
        // Chuỗi liên tục: thử 00 khi chưa có bit 1, rồi các cụm 3 và 6 bit 1
        // xen với số bit 0 chẵn hoặc lẻ. lcg đã trả về 16 bit cao của trạng thái.
        [0, 0, 1, 1, 1, 0, 0, 1, 1, 1, 1, 1, 1, 0, 0, 0, 1, 1, 1, 0]
            .into_iter()
            .map(|bit| bit == 1)
            .chain((0..36).map(|_| lcg(&mut seed) & 1 == 1))
            .collect()
    };
    let w = sec;
    // dời mốc cửa sổ 1/4 chu kỳ để mép xung 1 Hz không trùng mép cửa sổ
    g.s.set("SW", 0)?;
    g.s.eval()?;
    g.s.tick("CLOCK_50", w / 4, u64::MAX / 2)?;
    let (mut s0, mut s1): (Vec<(bool, bool)>, Vec<(bool, bool)>) = (vec![], vec![]);
    for &b in &seq {
        let sw = if pet { if b { 1 } else { 2 } } else { b as u64 };
        g.s.set("SW", sw)?;
        g.s.eval()?;
        let o = g.s.get()?;
        s0.push(((o["LEDR"] & 1) == 1, pet && (o["LEDR"] >> 1 & 1) == 1));
        g.s.tick("CLOCK_50", w * 9 / 10, u64::MAX / 2)?;
        let o = g.s.get()?;
        s1.push(((o["LEDR"] & 1) == 1, pet && (o["LEDR"] >> 1 & 1) == 1));
        g.s.tick("CLOCK_50", w - w * 9 / 10, u64::MAX / 2)?;
    }
    let models: Vec<(String, Vec<(bool, bool)>)> = if pet {
        let mut v = vec![];
        for bc in [false, true] {
            for ac in [false, true] {
                v.push((format!("nút sai {} / nút khi đang kích hoạt {}", if bc { "tính" } else { "bỏ" }, if ac { "tính" } else { "bỏ" }), pet_expect(&seq, bc, ac)));
            }
        }
        v
    } else {
        vec![("".into(), div3_expect(&seq))]
    };
    // chọn giả thuyết (Moore dùng mẫu cuối cửa sổ, Mealy dùng mẫu đầu cửa sổ) khớp nhiều nhất
    let mut best: Option<(usize, String, &str)> = None;
    for (name, exp) in &models {
        for (kind, samples) in [("Moore", &s1), ("Mealy", &s0)] {
            let bad = exp.iter().zip(samples.iter()).filter(|(e, s)| e != s).count();
            if best.as_ref().map(|b| bad < b.0).unwrap_or(true) {
                best = Some((bad, format!("{kind}{}{}", if name.is_empty() { "" } else { ", " }, name), kind));
            }
        }
    }
    let (bad, name, kind) = best.unwrap();
    let samples = if kind == "Moore" { &s1 } else { &s0 };
    let exp = models.iter().map(|(n, e)| (n, e)).find(|(n, _)| name.ends_with(n.as_str()) || n.is_empty()).unwrap().1;
    for (i, (b, (e, s))) in seq.iter().zip(exp.iter().zip(samples.iter())).enumerate() {
        let lab = if pet { format!("lần {} nhấn {}", i + 1, if *b { "RED" } else { "BLUE" }) } else { format!("bit {} = {}", i + 1, *b as u8) };
        let show = |x: &(bool, bool)| if pet { format!("FOOD={} WATER={}", x.0 as u8, x.1 as u8) } else { format!("Z={}", x.0 as u8) };
        g.put(lab, show(e), show(s), e == s);
    }
    g.notes.push(if bad == 0 { format!("Khớp mô hình tham chiếu kiểu {name}.") } else { format!("Không khớp; mô hình gần nhất: {name} ({bad} sai).") });
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn accelerate_literals() {
        let (t, n) = accelerate("if (cnt == 25'd24_999_999) cnt <= 0; localparam N = 50000000; x = 12;", 50);
        assert_eq!(n, 2);
        assert!(t.contains("25'd499999"), "{t}");
        assert!(t.contains("1000000"), "{t}");
        assert!(t.contains("x = 12"));
        assert_eq!(accelerate("a = 25_000_000;", 1).1, 0);
    }

    #[test]
    fn expectation_models() {
        // 1,1,1,0,0: sau 3 bit 1 và 0 số 0 -> zeros=0 => Z=0; sau 2 số 0 -> ones=3, zeros=2 -> Z=1
        let e = div3_expect(&[true, true, true, false, false]);
        assert_eq!(e.iter().map(|x| x.0).collect::<Vec<_>>(), vec![false, false, false, false, true]);
        // RED x3 -> FOOD; nhấn thêm -> reset
        let p = pet_expect(&[true, true, true, true], false, false);
        assert_eq!(p.iter().map(|x| x.0).collect::<Vec<_>>(), vec![false, false, true, false]);
        // BLUE x2 -> WATER
        let p = pet_expect(&[false, false], false, false);
        assert_eq!(p[1], (false, true));
        // RED, RED, BLUE: về reset; BLUE kế tiếp: bỏ => chưa đủ 2; tính => WATER
        let a = pet_expect(&[true, true, false, false], false, false);
        let b = pet_expect(&[true, true, false, false], true, false);
        assert_eq!(a[3], (false, false));
        assert_eq!(b[3], (false, true));
        assert_eq!(seg_digit(0x40), Some(0));
        assert_eq!(seg_digit(0x18), Some(9));
    }
}
