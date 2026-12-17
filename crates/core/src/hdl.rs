//! Backend HDL: Verilator chạy trong WSL (lint, mô phỏng theo lô, phiên tương tác).
use crate::wsl::{bash_script, to_wsl_path};
use std::collections::HashMap;
use std::io::{BufRead, BufReader, Read, Write};
use std::path::{Path, PathBuf};
use std::process::{Child, ChildStdin, ChildStdout, Stdio};
use std::sync::{mpsc, Arc, Mutex};
use std::thread;
use std::time::Duration;

pub type Res<T> = Result<T, String>;

#[derive(Debug, Clone, PartialEq)]
pub struct Diag {
    pub severity: String, // "Error" | "Warning-WIDTH" ...
    pub file: String,
    pub line: u32,
    pub msg: String,
}

#[derive(Debug, Clone)]
pub struct LintResult {
    pub ok: bool,
    pub output: String,
    pub diags: Vec<Diag>,
}

#[derive(Debug, Clone)]
pub struct SimResult {
    pub ok: bool,
    pub output: String,
    /// Assertion đầu tiên bị vi phạm: (file, dòng, chu kỳ mô phỏng)
    pub assertion: Option<(String, u32, u64)>,
    pub vcd: Option<PathBuf>,
}

/// Tách dòng "%Warning-WIDTH: src/x.sv:17:18: nội dung" của Verilator.
pub fn parse_diags(out: &str) -> Vec<Diag> {
    let mut v = vec![];
    for l in out.lines() {
        let Some(rest) = l.strip_prefix('%') else { continue };
        let Some((sev, rest)) = rest.split_once(": ") else { continue };
        let parts: Vec<&str> = rest.splitn(4, ':').collect();
        if parts.len() >= 3 {
            if let Ok(line) = parts[1].parse::<u32>() {
                let msg = parts.get(3).map(|s| s.trim()).unwrap_or("").to_string();
                v.push(Diag { severity: sev.to_string(), file: parts[0].to_string(), line, msg });
            }
        }
    }
    v
}

fn run(args: Vec<String>) -> Res<(bool, String)> {
    let o = bash_script(&args).output().map_err(|e| format!("không chạy được wsl.exe: {e}"))?;
    let mut s = String::from_utf8_lossy(&o.stdout).into_owned();
    s.push_str(&String::from_utf8_lossy(&o.stderr));
    Ok((o.status.success(), s.replace('\r', "")))
}

/// `make lint` tương đương: verilator --lint-only -Wall -f filelist
pub fn lint(project: &Path) -> Res<LintResult> {
    lint_with_mode(project, "lint")
}

pub fn lint_wrapper(project: &Path) -> Res<LintResult> {
    lint_with_mode(project, "lint-wrapper")
}

fn lint_with_mode(project: &Path, mode: &str) -> Res<LintResult> {
    let (ok, output) = run(vec![mode.into(), to_wsl_path(project)])?;
    let diags = parse_diags(&output);
    Ok(LintResult { ok, output, diags })
}

/// `make sim` tương đương: build + chạy driver.cpp ngẫu nhiên, ghi waveform.vcd vào thư mục dự án.
pub fn sim(project: &Path) -> Res<SimResult> {
    let (ok, output) = run(vec!["sim".into(), to_wsl_path(project)])?;
    let assertion = output.lines().find_map(|l| {
        // "[15] %Error: top.sv:26: Assertion failed in ..."
        let (cyc, rest) = l.strip_prefix('[')?.split_once("] ")?;
        let rest = rest.strip_prefix("%Error: ")?;
        if !rest.contains("Assertion failed") {
            return None;
        }
        let mut it = rest.split(':');
        let file = it.next()?.to_string();
        let line = it.next()?.trim().parse().ok()?;
        Some((file, line, cyc.parse().ok()?))
    });
    let vcd = project.join("waveform.vcd");
    Ok(SimResult { ok, output, assertion, vcd: vcd.exists().then_some(vcd) })
}

/// Sao chép dự án sang target/tmp/<tên>_fixed và chép đè `fixed/*.sv` lên `src/` (bản đã sửa bug cố ý).
pub fn stage_fixed(project: &Path) -> Res<PathBuf> {
    fn copy_dir(from: &Path, to: &Path) -> std::io::Result<()> {
        std::fs::create_dir_all(to)?;
        for e in std::fs::read_dir(from)? {
            let e = e?;
            let (p, q) = (e.path(), to.join(e.file_name()));
            if p.is_dir() { copy_dir(&p, &q)? } else { std::fs::copy(&p, &q)?; }
        }
        Ok(())
    }
    let name = project.file_name().ok_or("đường dẫn dự án sai")?.to_string_lossy().into_owned();
    let dst = crate::wsl::repo_root().join("target/tmp").join(format!("{name}_fixed"));
    let _ = std::fs::remove_dir_all(&dst);
    copy_dir(project, &dst).map_err(|e| e.to_string())?;
    let fixed = project.join("fixed");
    if !fixed.is_dir() {
        return Err(format!("{} không có thư mục fixed/", project.display()));
    }
    for e in std::fs::read_dir(&fixed).map_err(|e| e.to_string())? {
        let e = e.map_err(|e| e.to_string())?;
        std::fs::copy(e.path(), dst.join("src").join(e.file_name())).map_err(|e| e.to_string())?;
    }
    Ok(dst)
}

// ---------------------------------------------------------------- cổng của module wrapper

#[derive(Debug, Clone, PartialEq)]
pub struct Port {
    pub name: String,
    pub width: u32,
    pub is_input: bool,
}

/// Đọc tên module và danh sách cổng từ phần khai báo `module X ( input logic [7:0] SW, ... );`.
/// Chỉ hỗ trợ độ rộng bằng số, như các wrapper trong tài liệu lab.
pub fn parse_ports(src: &str) -> Res<(String, Vec<Port>)> {
    let mut clean = String::new();
    for l in src.lines() {
        clean.push_str(l.split("//").next().unwrap_or(""));
        clean.push('\n');
    }
    let m = clean.find("module").ok_or("không thấy 'module'")?;
    let open = clean[m..].find('(').ok_or("thiếu '('")? + m;
    let close = clean[open..].find(");").ok_or("thiếu ');'")? + open;
    let name = clean[m + 6..open].trim().to_string();
    let mut ports = vec![];
    for decl in clean[open + 1..close].split(',') {
        let mut toks: Vec<&str> = decl.split_whitespace().collect();
        if toks.is_empty() {
            continue;
        }
        let is_input = match toks.remove(0) {
            "input" => true,
            "output" | "inout" => false,
            d => return Err(format!("hướng cổng không hỗ trợ: {d}")),
        };
        while toks.first().is_some_and(|t| matches!(*t, "logic" | "wire" | "reg")) {
            toks.remove(0);
        }
        let rest = toks.join(" ");
        let rest = rest.trim();
        let (width, pname) = if let Some(r) = rest.strip_prefix('[') {
            let (rng, n) = r.split_once(']').ok_or("thiếu ']'")?;
            let (hi, lo) = rng.split_once(':').ok_or("range sai")?;
            let hi: i32 = hi.trim().parse().map_err(|_| format!("range không phải số: {rng}"))?;
            let lo: i32 = lo.trim().parse().map_err(|_| format!("range không phải số: {rng}"))?;
            ((hi - lo + 1) as u32, n.trim())
        } else {
            (1, rest)
        };
        if width > 64 {
            return Err(format!("cổng {pname} rộng {width} bit > 64"));
        }
        ports.push(Port { name: pname.to_string(), width, is_input });
    }
    Ok((name, ports))
}

/// Sinh live_ports.h cho harness live.cpp.
pub fn gen_live_ports_h(top: &str, ports: &[Port]) -> String {
    let mut s = format!("#include \"V{top}.h\"\ntypedef V{top} Top;\n");
    s.push_str("static bool set_in(Top *d, const std::string &n, unsigned long long v) {\n");
    for p in ports.iter().filter(|p| p.is_input) {
        s.push_str(&format!("  if (n == \"{0}\") {{ d->{0} = v; return true; }}\n", p.name));
    }
    s.push_str("  return false;\n}\nstatic unsigned long long get_out(Top *d, const std::string &n) {\n");
    for p in ports.iter().filter(|p| !p.is_input) {
        s.push_str(&format!("  if (n == \"{0}\") return d->{0};\n", p.name));
    }
    s.push_str("  return 0;\n}\nstatic const char *kOuts[] = {");
    for p in ports.iter().filter(|p| !p.is_input) {
        s.push_str(&format!("\"{}\", ", p.name));
    }
    s.push_str("};\n");
    s
}

// ---------------------------------------------------------------- phiên tương tác

const LIVE_READY_TIMEOUT: Duration = Duration::from_secs(180);
const LIVE_STDERR_LIMIT: usize = 64 * 1024;

fn drain_live_stderr(mut pipe: impl Read, log: &Mutex<String>) {
    let mut bytes = [0; 4096];
    while let Ok(n @ 1..) = pipe.read(&mut bytes) {
        let chunk = String::from_utf8_lossy(&bytes[..n]);
        let mut log = log.lock().unwrap();
        // Giữ phần cuối để còn thông báo lỗi khi log biên dịch dài.
        let mut trim = (log.len() + chunk.len()).saturating_sub(LIVE_STDERR_LIMIT);
        while !log.is_char_boundary(trim) {
            trim += 1;
        }
        log.drain(..trim);
        log.push_str(&chunk);
    }
}

/// Mạch (wrapper) đang chạy trong Verilator; thay cho FPGA.
pub struct LiveSession {
    child: Child,
    stdin: ChildStdin,
    stdout: BufReader<ChildStdout>,
    pub top: String,
    pub ports: Vec<Port>,
}

impl LiveSession {
    /// Biên dịch `<project>/quartus/wrapper.sv` + filelist rồi khởi động harness. Chờ tới khi nhận "READY".
    pub fn start(project: &Path) -> Res<LiveSession> {
        let wrapper = std::fs::read_to_string(project.join("quartus/wrapper.sv")).map_err(|e| format!("đọc wrapper.sv: {e}"))?;
        let (top, ports) = parse_ports(&wrapper)?;
        let gen_dir = crate::wsl::repo_root().join("target/gen").join(project.file_name().unwrap_or_default());
        std::fs::create_dir_all(&gen_dir).map_err(|e| e.to_string())?;
        let h = gen_dir.join("live_ports.h");
        std::fs::write(&h, gen_live_ports_h(&top, &ports)).map_err(|e| e.to_string())?;
        let args = vec!["live".to_string(), to_wsl_path(project), to_wsl_path(&h), top.clone()];
        let mut child = bash_script(&args)
            .stdin(Stdio::piped())
            .stdout(Stdio::piped())
            .stderr(Stdio::piped())
            .spawn()
            .map_err(|e| format!("không chạy được wsl.exe: {e}"))?;
        let stdin = child.stdin.take().unwrap();
        let mut stdout = BufReader::new(child.stdout.take().unwrap());
        let stderr = child.stderr.take().unwrap();
        let log = Arc::new(Mutex::new(String::new()));
        let (stderr_done, drained) = mpsc::channel();
        let started = (|| -> Res<BufReader<ChildStdout>> {
            let log = Arc::clone(&log);
            thread::Builder::new().spawn(move || {
                drain_live_stderr(stderr, &log);
                let _ = stderr_done.send(());
            }).map_err(|e| format!("không tạo được luồng đọc stderr: {e}"))?;

            let (ready, waiting) = mpsc::channel();
            thread::Builder::new().spawn(move || {
                let mut line = String::new();
                let result = loop {
                    line.clear();
                    match stdout.read_line(&mut line) {
                        Ok(0) => break Err("stdout đóng trước READY".into()),
                        // Trả lại BufReader để giữ cả dữ liệu đã đọc đệm sau READY.
                        Ok(_) if line.trim() == "READY" => break Ok(stdout),
                        Ok(_) => {}
                        Err(e) => break Err(format!("đọc stdout trước READY: {e}")),
                    }
                };
                let _ = ready.send(result);
            }).map_err(|e| format!("không tạo được luồng đọc stdout: {e}"))?;

            match waiting.recv_timeout(LIVE_READY_TIMEOUT) {
                Ok(result) => result,
                Err(mpsc::RecvTimeoutError::Timeout) => {
                    Err(format!("quá {} giây chờ READY", LIVE_READY_TIMEOUT.as_secs()))
                }
                Err(mpsc::RecvTimeoutError::Disconnected) => {
                    Err("luồng đọc stdout kết thúc trước READY".into())
                }
            }
        })();
        match started {
            Ok(stdout) => Ok(LiveSession { child, stdin, stdout, top, ports }),
            Err(e) => {
                let _ = child.kill();
                let _ = child.wait();
                // Cho luồng đọc thu nốt log mà vẫn giới hạn chờ nếu WSL còn giữ pipe.
                let _ = drained.recv_timeout(Duration::from_millis(250));
                let log = log.lock().unwrap();
                Err(format!("biên dịch/khởi động thất bại ({e}):\n{log}"))
            }
        }
    }

    fn cmd(&mut self, c: &str) -> Res<()> {
        writeln!(self.stdin, "{c}").and_then(|_| self.stdin.flush()).map_err(|e| e.to_string())?;
        let mut l = String::new();
        self.stdout.read_line(&mut l).map_err(|e| e.to_string())?;
        if l.trim() == "ok" { Ok(()) } else { Err(format!("harness: {}", l.trim())) }
    }

    pub fn set(&mut self, port: &str, val: u64) -> Res<()> {
        self.cmd(&format!("set {port} {val:x}"))
    }
    pub fn eval(&mut self) -> Res<()> {
        self.cmd("eval")
    }
    /// n chu kỳ đầy đủ trên ngõ vào clock; ghi VCD mỗi `every` chu kỳ.
    pub fn tick(&mut self, clk: &str, n: u64, every: u64) -> Res<()> {
        self.cmd(&format!("tick {clk} {n} {every}"))
    }
    pub fn flush(&mut self) -> Res<()> {
        self.cmd("flush")
    }
    /// Bật/tắt ghi lại mọi thay đổi của ngõ ra (dùng cho mô phỏng chung với mạch ngoài).
    pub fn watch(&mut self, on: bool) -> Res<()> {
        self.cmd(if on { "watch on" } else { "watch off" })
    }
    /// Lấy các thay đổi ngõ ra từ lần gọi trước: (nửa chu kỳ clock, tên cổng, giá trị). Cờ thứ hai: tràn bộ đệm.
    pub fn events(&mut self) -> Res<(Vec<(u64, String, u64)>, bool)> {
        writeln!(self.stdin, "events").and_then(|_| self.stdin.flush()).map_err(|e| e.to_string())?;
        let (mut v, mut over) = (vec![], false);
        loop {
            let mut l = String::new();
            if self.stdout.read_line(&mut l).map_err(|e| e.to_string())? == 0 {
                return Err("harness đóng đột ngột".into());
            }
            let l = l.trim();
            if l == "END" {
                return Ok((v, over));
            }
            if l == "OVERFLOW" {
                over = true;
            } else if let Some(r) = l.strip_prefix("EV ") {
                let mut it = r.split_whitespace();
                if let (Some(h), Some(n), Some(x)) = (it.next(), it.next(), it.next()) {
                    v.push((h.parse().unwrap_or(0), n.to_string(), u64::from_str_radix(x, 16).unwrap_or(0)));
                }
            }
        }
    }
    /// Đọc mọi ngõ ra.
    pub fn get(&mut self) -> Res<HashMap<String, u64>> {
        writeln!(self.stdin, "get").and_then(|_| self.stdin.flush()).map_err(|e| e.to_string())?;
        let mut m = HashMap::new();
        loop {
            let mut l = String::new();
            if self.stdout.read_line(&mut l).map_err(|e| e.to_string())? == 0 {
                return Err("harness đóng đột ngột".into());
            }
            let l = l.trim();
            if l == "END" {
                return Ok(m);
            }
            if let Some((k, v)) = l.split_once('=') {
                m.insert(k.to_string(), u64::from_str_radix(v, 16).unwrap_or(0));
            }
        }
    }
}

impl Drop for LiveSession {
    fn drop(&mut self) {
        let _ = writeln!(self.stdin, "quit");
        let _ = self.stdin.flush();
        let _ = self.child.wait();
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn live_stderr_keeps_only_the_bounded_tail() {
        let mut input = vec![b'x'; LIVE_STDERR_LIMIT * 2];
        input.extend_from_slice(b"loi cuoi");
        let log = Mutex::new(String::new());
        drain_live_stderr(input.as_slice(), &log);
        let log = log.into_inner().unwrap();
        assert_eq!(log.len(), LIVE_STDERR_LIMIT);
        assert!(log.ends_with("loi cuoi"));
    }

    #[test]
    fn diag_parse() {
        let o = "%Warning-WIDTH: src/design_1.sv:17:18: Operator ASSIGNW expects 2 bits on the Assign RHS\n%Error: Exiting due to 4 warning(s)\n";
        let d = parse_diags(o);
        assert_eq!(d.len(), 1);
        assert_eq!((d[0].severity.as_str(), d[0].line, d[0].file.as_str()), ("Warning-WIDTH", 17, "src/design_1.sv"));
    }

    #[test]
    fn ports_ex01_ex02() {
        let root = crate::wsl::repo_root();
        let w1 = std::fs::read_to_string(root.join("hdl/ex01/quartus/wrapper.sv")).unwrap_or_else(|_| {
            "module wrapper(input logic [7:0] SW, output logic [2:0] LEDR); endmodule".into()
        });
        let (top, p) = parse_ports(&w1).unwrap();
        assert_eq!(top, "wrapper");
        assert_eq!(p, vec![Port { name: "SW".into(), width: 8, is_input: true }, Port { name: "LEDR".into(), width: 3, is_input: false }]);
        let w2 = std::fs::read_to_string(root.join("hdl/ex02/quartus/wrapper.sv")).unwrap_or_else(|_| {
            "module wrapper(input logic CLOCK_50, input logic [2:0] KEY, output logic [6:0] HEX0); endmodule".into()
        });
        let (_, p) = parse_ports(&w2).unwrap();
        assert_eq!(p.iter().map(|p| (p.name.as_str(), p.width)).collect::<Vec<_>>(), vec![("CLOCK_50", 1), ("KEY", 3), ("HEX0", 7)]);
    }
}
