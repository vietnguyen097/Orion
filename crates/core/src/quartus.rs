//! Nạp dự án Quartus THẬT của sinh viên vào DE2 ảo: đọc .qsf (top-level, danh sách file), gom mã nguồn, chuẩn bị thư mục
//! cho Verilator. Không đụng tới thư mục dự án của người dùng (chỉ đọc). Không giả lập JTAG/USB-Blaster: thay cho bước
//! "Programmer → Start", app theo dõi mã nguồn (và file .sof) rồi biên dịch lại và nạp lên bo ảo.
use crate::de2::BoardKind;
use std::hash::{DefaultHasher, Hash, Hasher};
use std::path::{Path, PathBuf};
use std::time::SystemTime;

type Res<T> = Result<T, String>;

pub struct QuartusProject {
    pub dir: PathBuf,
    pub qsf: Option<PathBuf>,
    pub device: Option<String>,
    pub top: Option<String>,
    pub sources: Vec<PathBuf>,
}

impl QuartusProject {
    /// Dự án thiếu DEVICE dùng bo đang chọn.
    pub fn board(&self, selected: BoardKind) -> Res<BoardKind> {
        match self.device.as_deref() {
            None => Ok(selected),
            Some(device) => BoardKind::from_device(device)
                .ok_or_else(|| format!("Thiết bị Quartus {device} chưa được hỗ trợ. Kiểm tra DEVICE trong .qsf.")),
        }
    }
}

const SKIP_DIRS: [&str; 5] = ["db", "incremental_db", "output_files", "simulation", "greybox_tmp"];

fn walk(dir: &Path, out: &mut Vec<PathBuf>, depth: usize) {
    let Ok(rd) = std::fs::read_dir(dir) else { return };
    for e in rd.flatten() {
        let p = e.path();
        if p.is_dir() {
            let n = p.file_name().and_then(|x| x.to_str()).unwrap_or("");
            if depth < 4 && !SKIP_DIRS.contains(&n) && !n.starts_with('.') {
                walk(&p, out, depth + 1);
            }
        } else if matches!(p.extension().and_then(|x| x.to_str()), Some("sv" | "v")) {
            out.push(p);
        }
    }
}

/// Đọc dự án Quartus trong `dir`. Nếu có .qsf thì lấy TOP_LEVEL_ENTITY và các file Verilog/SystemVerilog khai báo;
/// không thì gom mọi .sv/.v trong thư mục.
pub fn read_project(dir: &Path) -> Res<QuartusProject> {
    if !dir.is_dir() {
        return Err(format!("{} không phải thư mục", dir.display()));
    }
    let qsf = std::fs::read_dir(dir)
        .map_err(|e| e.to_string())?
        .flatten()
        .map(|e| e.path())
        .find(|p| p.extension().and_then(|x| x.to_str()) == Some("qsf"));
    let (mut top, mut device, mut listed) = (None, None, vec![]);
    if let Some(q) = &qsf {
        let text = std::fs::read_to_string(q).map_err(|e| format!("đọc .qsf: {e}"))?;
        for line in text.lines() {
            let l = line.trim();
            if !l.starts_with("set_global_assignment") {
                continue;
            }
            let toks: Vec<&str> = l.split_whitespace().collect();
            let Some(i) = toks.iter().position(|t| *t == "-name") else { continue };
            let Some(name) = toks.get(i + 2 - 1) else { continue };
            // giá trị = các token sau tên cho tới tuỳ chọn kế tiếp (-section_id ...), ghép lại để chịu được đường dẫn có khoảng trắng
            let rest: Vec<&str> = toks[i + 2..].iter().copied().take_while(|t| !t.starts_with('-')).collect();
            if rest.is_empty() {
                continue;
            }
            let joined = rest.join(" ");
            let val = joined.trim_matches('"');
            match *name {
                "DEVICE" => device = Some(val.trim_matches(['{', '}']).to_string()),
                "TOP_LEVEL_ENTITY" => top = Some(val.to_string()),
                "VERILOG_FILE" | "SYSTEMVERILOG_FILE" => listed.push(dir.join(val)),
                _ => {}
            }
        }
    }
    listed.retain(|p| p.is_file());
    let mut sources = listed;
    if sources.is_empty() {
        walk(dir, &mut sources, 0);
    }
    sources.sort();
    if sources.is_empty() {
        return Err("Không thấy file .sv/.v nào trong dự án (chỉ hỗ trợ Verilog/SystemVerilog).".into());
    }
    Ok(QuartusProject { dir: dir.to_path_buf(), qsf, device, top, sources })
}

/// Tìm file chứa `module <top>`; nếu chưa biết top thì chọn file có module dùng cổng kiểu DE2 (CLOCK_50/SW/KEY/LEDR…).
fn top_file(p: &QuartusProject) -> Res<(PathBuf, String)> {
    let texts: Vec<(PathBuf, String)> = p.sources.iter().filter_map(|f| Some((f.clone(), blank_comments(&std::fs::read_to_string(f).ok()?)))).collect();
    if let Some(t) = &p.top {
        for (f, s) in &texts {
            if s.split(|c: char| !(c.is_alphanumeric() || c == '_')).collect::<Vec<_>>().windows(2).any(|w| w[0] == "module" && w[1] == t) {
                return Ok((f.clone(), t.clone()));
            }
        }
        return Err(format!("Không thấy `module {t}` (TOP_LEVEL_ENTITY trong .qsf) trong các file nguồn."));
    }
    for (f, s) in &texts {
        if ["CLOCK_50", "SW", "KEY", "LEDR", "LEDG"].iter().any(|k| s.contains(k)) {
            let name = s
                .lines()
                .find_map(|l| l.trim_start().strip_prefix("module "))
                .map(|r| r.split(|c: char| !(c.is_alphanumeric() || c == '_')).next().unwrap_or("").to_string())
                .unwrap_or_default();
            if !name.is_empty() {
                return Ok((f.clone(), name));
            }
        }
    }
    Err("Không xác định được module top-level (không có .qsf và không có file nào dùng cổng DE2).".into())
}

/// Chuẩn bị thư mục chạy Verilator: `quartus/wrapper.sv` = file chứa top, `filelist` = các file còn lại. Trả (thư mục, tên top).
pub fn stage(p: &QuartusProject, tag: &str) -> Res<(PathBuf, String)> {
    let (topf, top) = top_file(p)?;
    let dst = crate::wsl::repo_root().join("target/tmp").join(format!("q_{tag}"));
    let _ = std::fs::remove_dir_all(&dst);
    std::fs::create_dir_all(dst.join("quartus")).map_err(|e| e.to_string())?;
    std::fs::create_dir_all(dst.join("src")).map_err(|e| e.to_string())?;
    // wrapper.sv chỉ chứa module top; các module phụ cùng file (nếu có) tách ra file riêng để không bị khai báo hai lần
    let text = std::fs::read_to_string(&topf).map_err(|e| e.to_string())?;
    let (top_text, rest_text) = split_module(&text, &top)?;
    std::fs::write(dst.join("quartus/wrapper.sv"), top_text).map_err(|e| e.to_string())?;
    let mut list = String::new();
    for (k, f) in p.sources.iter().enumerate() {
        if *f == topf {
            continue;
        }
        let name = format!("src/{k}_{}", f.file_name().and_then(|x| x.to_str()).unwrap_or("f.sv"));
        std::fs::copy(f, dst.join(&name)).map_err(|e| e.to_string())?;
        list.push_str(&format!("{name}\n"));
    }
    if !rest_text.trim().is_empty() {
        std::fs::write(dst.join("src/_same_file.sv"), rest_text).map_err(|e| e.to_string())?;
        list.push_str("src/_same_file.sv
");
    }
    std::fs::write(dst.join("filelist"), list).map_err(|e| e.to_string())?;
    Ok((dst, top))
}

/// Thời điểm thay đổi mới nhất của mã nguồn, .qsf và file .sof (biên dịch xong trong Quartus).
pub fn stamp(p: &QuartusProject) -> Option<SystemTime> {
    project_files(p).iter().filter_map(|f| std::fs::metadata(f).ok()?.modified().ok()).max()
}

fn sof_files(dir: &Path) -> impl Iterator<Item = PathBuf> {
    std::fs::read_dir(dir)
        .into_iter()
        .flatten()
        .flatten()
        .map(|e| e.path())
        .filter(|f| f.extension().and_then(|x| x.to_str()) == Some("sof"))
}

fn project_files(p: &QuartusProject) -> Vec<PathBuf> {
    let mut files: Vec<PathBuf> = p.sources.clone();
    files.extend(p.qsf.clone());
    files.extend(sof_files(&p.dir.join("output_files")));
    files
}

/// Băm đường dẫn và metadata của mã nguồn, .qsf và .sof ở thư mục gốc hoặc output_files.
pub fn fingerprint(p: &QuartusProject) -> u64 {
    let mut files = project_files(p);
    files.extend(sof_files(&p.dir));
    files.sort_unstable();
    files.dedup();
    let mut hasher = DefaultHasher::new();
    for path in files {
        path.hash(&mut hasher);
        std::fs::metadata(&path)
            .ok()
            .map(|m| (m.modified().ok(), m.len()))
            .hash(&mut hasher);
    }
    hasher.finish()
}

/// Tách `module <top> ... endmodule` khỏi phần còn lại của file: (đoạn top, phần còn lại).
pub fn split_module(orig: &str, top: &str) -> Res<(String, String)> {
    let blanked = blank_comments(orig);
    let text = blanked.as_str();
    let b = text.as_bytes();
    let is_id = |c: u8| c.is_ascii_alphanumeric() || c == b'_';
    let mut from = 0;
    while let Some(i) = text[from..].find("module") {
        let s = from + i;
        let after = s + 6;
        let ok_before = s == 0 || !is_id(b[s - 1]);
        let ok_after = after < b.len() && !is_id(b[after]);
        if ok_before && ok_after {
            let name: String = text[after..].trim_start().chars().take_while(|c| c.is_alphanumeric() || *c == '_').collect();
            if name == top {
                let mut e = text[s..].find("endmodule").ok_or("module top thiếu endmodule")? + s + 9;
                if let Some(tail) = text[e..].trim_start().strip_prefix(':') {
                    let label = tail.trim_start();
                    if label.starts_with(|c: char| c.is_ascii_alphabetic() || c == '_') {
                        let len = label.bytes().take_while(|&c| is_id(c) || c == b'$').count();
                        e = text.len() - label.len() + len;
                    }
                }
                return Ok((orig[s..e].to_string(), format!("{}{}", &orig[..s], &orig[e..])));
            }
        }
        from = after;
    }
    Err(format!("không thấy module {top}"))
}

/// Một dòng của Pin Planner: (tên tín hiệu, chân FPGA nếu DE2 có).
pub fn pin_table(ports: &[crate::hdl::Port], pins: &std::collections::HashMap<String, String>) -> Vec<(String, Option<String>, bool)> {
    let mut v = vec![];
    for p in ports {
        let names: Vec<String> = if p.width == 1 && pins.contains_key(&p.name) { vec![p.name.clone()] } else { (0..p.width).map(|i| format!("{}[{}]", p.name, i)).collect() };
        for n in names {
            let pin = pins.get(&n).cloned();
            v.push((n, pin, p.is_input));
        }
    }
    v
}

/// Xuất project Quartus để mở bằng Quartus thật: `<name>.qpf`, `<name>.qsf` (thiết bị DE2, top-level, danh sách file, gán chân
/// từ DE2_pin_assignments.csv), cùng các file nguồn. `top` là module top-level (thường là wrapper).
pub fn export_project(out: &Path, name: &str, top: &str, files: &[(String, String)], ports: &[crate::hdl::Port], pins: &std::collections::HashMap<String, String>) -> Res<PathBuf> {
    export_project_for(out, name, top, files, ports, pins, BoardKind::De2)
}

pub fn export_project_for(out: &Path, name: &str, top: &str, files: &[(String, String)], ports: &[crate::hdl::Port], pins: &std::collections::HashMap<String, String>, board: BoardKind) -> Res<PathBuf> {
    let assignments = pin_table(ports, pins);
    if board == BoardKind::De10 {
        let missing: Vec<_> = assignments.iter().filter(|(_, pin, _)| pin.is_none()).map(|(sig, _, _)| sig.as_str()).collect();
        if !missing.is_empty() {
            return Err(format!("Thiếu gán chân DE10: {}", missing.join(", ")));
        }
    }
    std::fs::create_dir_all(out).map_err(|e| e.to_string())?;
    std::fs::write(out.join(format!("{name}.qpf")), format!("PROJECT_REVISION = \"{name}\"\n")).map_err(|e| e.to_string())?;
    let mut q = format!("set_global_assignment -name FAMILY \"{}\"\nset_global_assignment -name DEVICE {}\n", board.family(), board.device());
    if board == BoardKind::De10 {
        q.insert_str(0, &format!("# {}\n", crate::de2::DE10_PIN_WARNING));
    }
    q.push_str(&format!("set_global_assignment -name TOP_LEVEL_ENTITY {top}\n"));
    for (f, text) in files {
        std::fs::write(out.join(f), text).map_err(|e| e.to_string())?;
        let kind = if f.ends_with(".sv") { "SYSTEMVERILOG_FILE" } else { "VERILOG_FILE" };
        q.push_str(&format!("set_global_assignment -name {kind} {f}\n"));
    }
    for (sig, pin, _) in assignments {
        if let Some(pin) = pin {
            q.push_str(&format!("set_location_assignment {pin} -to {sig}\n"));
        }
    }
    std::fs::write(out.join(format!("{name}.qsf")), q).map_err(|e| e.to_string())?;
    Ok(out.to_path_buf())
}

/// Thay nội dung chú thích (`//…` và `/*…*/`) bằng khoảng trắng, giữ nguyên độ dài byte để vị trí khớp với văn bản gốc.
pub fn blank_comments(t: &str) -> String {
    let b = t.as_bytes();
    let mut out = String::with_capacity(t.len());
    let nl = char::from(10u8);
    let (mut i, mut line, mut block) = (0usize, false, false);
    let chars: Vec<(usize, char)> = t.char_indices().collect();
    let mut k = 0;
    while k < chars.len() {
        let (pos, c) = chars[k];
        let next = b.get(pos + c.len_utf8()).copied();
        if line {
            if c == nl {
                line = false;
                out.push(c);
            } else {
                out.extend(std::iter::repeat(' ').take(c.len_utf8()));
            }
        } else if block {
            if c == '*' && next == Some(b'/') {
                block = false;
                out.push_str("  ");
                k += 1;
            } else if c == nl {
                out.push(c);
            } else {
                out.extend(std::iter::repeat(' ').take(c.len_utf8()));
            }
        } else if c == '/' && next == Some(b'/') {
            line = true;
            out.push_str("  ");
            k += 1;
        } else if c == '/' && next == Some(b'*') {
            block = true;
            out.push_str("  ");
            k += 1;
        } else {
            out.push(c);
        }
        k += 1;
        i = pos;
    }
    let _ = i;
    out
}
