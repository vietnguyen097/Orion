//! Trình thông dịch Arduino C/C++ gọn nhẹ thuần Rust cho bo Arduino Uno.
use crate::logic::Logic;
use serde::{Deserialize, Serialize};
use std::collections::{HashMap, HashSet, VecDeque};
use std::path::Path;

#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub struct ArduinoLibFile {
    pub path: String,
    pub content: String,
}

#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub struct ArduinoLib {
    pub name: String,
    pub version: String,
    pub headers: Vec<String>,
    pub files: Vec<ArduinoLibFile>,
}

impl ArduinoLib {
    /// Nạp thư viện Arduino từ thư mục đã giải nén (đọc `library.properties` và các file `.h`/`.hpp`/`.c`/`.cpp`).
    pub fn from_dir(fallback_name: &str, root: &Path) -> Result<Self, String> {
        let mut name = fallback_name.trim().to_string();
        let mut version = String::new();
        let mut files = Vec::new();
        let mut headers = Vec::new();
        let mut total_bytes = 0usize;
        const MAX_TOTAL_BYTES: usize = 2 * 1024 * 1024;

        fn walk(
            base: &Path,
            dir: &Path,
            name: &mut String,
            version: &mut String,
            files: &mut Vec<ArduinoLibFile>,
            headers: &mut Vec<String>,
            total_bytes: &mut usize,
            max_bytes: usize,
        ) -> Result<(), String> {
            let entries = std::fs::read_dir(dir).map_err(|e| format!("Không đọc được thư mục thư viện: {e}"))?;
            for entry in entries.flatten() {
                let path = entry.path();
                let fname = entry.file_name().to_string_lossy().to_string();
                if path.is_dir() {
                    let lower = fname.to_ascii_lowercase();
                    if matches!(lower.as_str(), "examples" | "example" | "extras" | "test" | "tests" | "docs" | ".git" | "__macosx") {
                        continue;
                    }
                    walk(base, &path, name, version, files, headers, total_bytes, max_bytes)?;
                    continue;
                }
                if fname.eq_ignore_ascii_case("library.properties") {
                    if let Ok(txt) = std::fs::read_to_string(&path) {
                        for line in txt.lines() {
                            if let Some(v) = line.strip_prefix("name=") {
                                let v = v.trim();
                                if !v.is_empty() {
                                    *name = v.to_string();
                                }
                            } else if let Some(v) = line.strip_prefix("version=") {
                                *version = v.trim().to_string();
                            }
                        }
                    }
                    continue;
                }
                let ext = path.extension().and_then(|e| e.to_str()).unwrap_or("").to_ascii_lowercase();
                if !matches!(ext.as_str(), "h" | "hpp" | "c" | "cpp") {
                    continue;
                }
                let bytes = std::fs::read(&path).map_err(|e| format!("Lỗi đọc {fname}: {e}"))?;
                if *total_bytes + bytes.len() > max_bytes {
                    continue;
                }
                *total_bytes += bytes.len();
                let content = String::from_utf8_lossy(&bytes).into_owned();
                let rel = path
                    .strip_prefix(base)
                    .unwrap_or(&path)
                    .to_string_lossy()
                    .replace('\\', "/");
                if matches!(ext.as_str(), "h" | "hpp") && !headers.iter().any(|h| h.eq_ignore_ascii_case(&fname)) {
                    headers.push(fname);
                }
                files.push(ArduinoLibFile { path: rel, content });
            }
            Ok(())
        }

        walk(root, root, &mut name, &mut version, &mut files, &mut headers, &mut total_bytes, MAX_TOTAL_BYTES)?;
        if files.is_empty() {
            return Err("Không tìm thấy file mã nguồn (.h/.hpp/.c/.cpp) trong file .zip.".into());
        }
        headers.sort();
        files.sort_by(|a, b| a.path.cmp(&b.path));
        if name.is_empty() {
            name = headers
                .first()
                .and_then(|h| h.split('.').next())
                .unwrap_or("ArduinoLib")
                .to_string();
        }
        Ok(Self { name, version, headers, files })
    }

    pub fn primary_header(&self) -> Option<&str> {
        let target = format!("{}.h", self.name.replace(' ', "_"));
        self.headers
            .iter()
            .find(|h| h.eq_ignore_ascii_case(&target) || h.eq_ignore_ascii_case(&format!("{}.h", self.name)))
            .or_else(|| self.headers.first())
            .map(String::as_str)
    }

    fn has_header(&self, header: &str) -> bool {
        let base = header.rsplit('/').next().unwrap_or(header);
        self.headers.iter().any(|h| h.eq_ignore_ascii_case(base))
            || self.files.iter().any(|f| f.path.eq_ignore_ascii_case(header))
    }
}

#[derive(Debug, Clone, PartialEq)]
enum Tok {
    Id(String),
    Num(f64),
    Str(String),
    Sym(&'static str),
}

fn strip_comments(src: &str) -> String {
    let mut out = String::with_capacity(src.len());
    let b = src.as_bytes();
    let mut i = 0;
    while i < b.len() {
        if i + 1 < b.len() && b[i] == b'/' && b[i + 1] == b'/' {
            while i < b.len() && b[i] != b'\n' { i += 1; }
        } else if i + 1 < b.len() && b[i] == b'/' && b[i + 1] == b'*' {
            i += 2;
            while i + 1 < b.len() && !(b[i] == b'*' && b[i + 1] == b'/') { i += 1; }
            i = (i + 2).min(b.len());
        } else {
            out.push(b[i] as char);
            i += 1;
        }
    }
    out
}

fn tokenize(s: &str) -> Vec<Tok> {
    let mut out = vec![];
    let b = s.as_bytes();
    let mut i = 0;
    while i < b.len() {
        if b[i].is_ascii_whitespace() { i += 1; continue; }
        if b[i] == b'"' {
            i += 1;
            let st = i;
            while i < b.len() && b[i] != b'"' {
                if b[i] == b'\\' && i + 1 < b.len() { i += 2; } else { i += 1; }
            }
            out.push(Tok::Str(s[st..i].to_string()));
            if i < b.len() { i += 1; }
            continue;
        }
        if b[i] == b'\'' {
            if i + 3 < b.len() && b[i + 1] == b'\\' && b[i + 3] == b'\'' {
                let ch = match b[i + 2] {
                    b'n' => b'\n',
                    b'r' => b'\r',
                    b't' => b'\t',
                    b'0' => 0,
                    b'\\' => b'\\',
                    b'\'' => b'\'',
                    c => c,
                };
                out.push(Tok::Num(ch as f64));
                i += 4;
                continue;
            }
            if i + 2 < b.len() && b[i + 2] == b'\'' {
                out.push(Tok::Num(b[i + 1] as f64));
                i += 3;
                continue;
            }
        }
        if b[i].is_ascii_digit() {
            let st = i;
            if i + 1 < b.len() && b[i] == b'0' && (b[i + 1] == b'x' || b[i + 1] == b'X') {
                i += 2;
                while i < b.len() && b[i].is_ascii_hexdigit() { i += 1; }
                let v = u64::from_str_radix(&s[st + 2..i], 16).unwrap_or(0) as f64;
                out.push(Tok::Num(v));
            } else if i + 1 < b.len() && b[i] == b'0' && (b[i + 1] == b'b' || b[i + 1] == b'B') {
                i += 2;
                while i < b.len() && (b[i] == b'0' || b[i] == b'1') { i += 1; }
                let v = u64::from_str_radix(&s[st + 2..i], 2).unwrap_or(0) as f64;
                out.push(Tok::Num(v));
            } else {
                while i < b.len() && (b[i].is_ascii_digit() || b[i] == b'.') { i += 1; }
                let v: f64 = s[st..i].parse().unwrap_or(0.0);
                while i < b.len() && b[i].is_ascii_alphabetic() { i += 1; } // UL, L, f
                out.push(Tok::Num(v));
            }
            continue;
        }
        if b[i].is_ascii_alphabetic() || b[i] == b'_' || b[i] == b'#' {
            let st = i;
            i += 1;
            while i < b.len() && (b[i].is_ascii_alphanumeric() || b[i] == b'_') { i += 1; }
            out.push(Tok::Id(s[st..i].to_string()));
            continue;
        }
        let two = if i + 1 < b.len() { &s[i..i + 2] } else { "" };
        let sym = match two {
            "==" => Some("=="), "!=" => Some("!="), "<=" => Some("<="), ">=" => Some(">="),
            "&&" => Some("&&"), "||" => Some("||"), "<<" => Some("<<"), ">>" => Some(">>"),
            "++" => Some("++"), "--" => Some("--"), "+=" => Some("+="), "-=" => Some("-="),
            "*=" => Some("*="), "/=" => Some("/="), "::" => Some("::"),
            _ => None,
        };
        if let Some(op) = sym { out.push(Tok::Sym(op)); i += 2; continue; }
        let ch = match b[i] {
            b'(' => "(", b')' => ")", b'{' => "{", b'}' => "}", b'[' => "[", b']' => "]",
            b',' => ",", b';' => ";", b':' => ":", b'?' => "?", b'=' => "=", b'+' => "+",
            b'-' => "-", b'*' => "*", b'/' => "/", b'%' => "%", b'~' => "~", b'!' => "!",
            b'&' => "&", b'|' => "|", b'^' => "^", b'<' => "<", b'>' => ">", b'.' => ".",
            _ => { i += 1; continue; }
        };
        out.push(Tok::Sym(ch));
        i += 1;
    }
    out
}

#[derive(Debug, Clone)]
enum Expr {
    Num(f64),
    Str(String),
    Var(String),
    Unary(&'static str, Box<Expr>),
    Binary(&'static str, Box<Expr>, Box<Expr>),
    Ternary(Box<Expr>, Box<Expr>, Box<Expr>),
    Call(String, Vec<Expr>),
}

#[derive(Debug, Clone)]
enum Op {
    Assign(String, Expr),
    Call(String, Vec<Expr>),
    Jump(usize),
    JumpIfFalse(Expr, usize),
    Delay(Expr, bool), // true = us, false = ms
    Return(Option<Expr>),
}

#[derive(Debug, Clone)]
struct UserFunc {
    params: Vec<String>,
    ops: Vec<Op>,
}

struct P { t: Vec<Tok>, i: usize }

impl P {
    fn peek(&self) -> Option<&Tok> { self.t.get(self.i) }
    fn next(&mut self) -> Option<Tok> { let r = self.t.get(self.i).cloned(); self.i += 1; r }
    fn eat_sym(&mut self, s: &str) -> bool {
        if matches!(self.peek(), Some(Tok::Sym(x)) if *x == s) { self.i += 1; true } else { false }
    }
    fn eat_id(&mut self, s: &str) -> bool {
        if matches!(self.peek(), Some(Tok::Id(x)) if x == s) { self.i += 1; true } else { false }
    }
    fn is_type(&self) -> bool {
        matches!(self.peek(), Some(Tok::Id(x)) if matches!(x.as_str(),
            "void"|"int"|"long"|"short"|"byte"|"word"|"char"|"bool"|"boolean"|"float"|"double"
            |"unsigned"|"signed"|"const"|"static"|"volatile"|"inline"|"virtual"|"extern"
            |"uint8_t"|"int8_t"|"uint16_t"|"int16_t"|"uint32_t"|"int32_t"|"size_t"|"String"
        ))
    }
    fn skip_type(&mut self) -> Option<String> {
        let mut last = None;
        while self.is_type() {
            if let Some(Tok::Id(t)) = self.next() {
                last = Some(t);
            }
        }
        last
    }
    fn expr(&mut self) -> Result<Expr, String> { self.ternary() }
    fn ternary(&mut self) -> Result<Expr, String> {
        let c = self.bin(0)?;
        if self.eat_sym("?") {
            let t = self.expr()?;
            if !self.eat_sym(":") { return Err("thiếu ':' trong ? :".into()); }
            let f = self.ternary()?;
            Ok(Expr::Ternary(Box::new(c), Box::new(t), Box::new(f)))
        } else { Ok(c) }
    }
    fn bin(&mut self, p: usize) -> Result<Expr, String> {
        const L: &[&[&str]] = &[
            &["||"], &["&&"], &["|"], &["^"], &["&"], &["==", "!="],
            &["<", "<=", ">", ">="], &["<<", ">>"], &["+", "-"], &["*", "/", "%"],
        ];
        if p >= L.len() { return self.unary(); }
        let mut lhs = self.bin(p + 1)?;
        while let Some(Tok::Sym(op)) = self.peek().cloned() {
            if L[p].contains(&op) {
                self.i += 1;
                let rhs = self.bin(p + 1)?;
                lhs = Expr::Binary(op, Box::new(lhs), Box::new(rhs));
            } else { break; }
        }
        Ok(lhs)
    }
    fn unary(&mut self) -> Result<Expr, String> {
        if let Some(Tok::Sym(op)) = self.peek().cloned() {
            if matches!(op, "!" | "~" | "-" | "+") {
                self.i += 1;
                return Ok(Expr::Unary(op, Box::new(self.unary()?)));
            }
        }
        self.primary()
    }
    fn primary(&mut self) -> Result<Expr, String> {
        if self.eat_sym("(") {
            if self.is_type() {
                let _ty = self.skip_type();
                if !self.eat_sym(")") { return Err("thiếu ')' sau ép kiểu".into()); }
                return self.unary();
            }
            let e = self.expr()?;
            if !self.eat_sym(")") { return Err("thiếu ')'".into()); }
            return Ok(e);
        }
        match self.next() {
            Some(Tok::Num(v)) => Ok(Expr::Num(v)),
            Some(Tok::Str(s)) => Ok(Expr::Str(s)),
            Some(Tok::Id(mut name)) => {
                while self.eat_sym(".") {
                    if let Some(Tok::Id(sub)) = self.next() {
                        name.push('.');
                        name.push_str(&sub);
                    }
                }
                if self.eat_sym("(") {
                    let mut args = vec![];
                    if !self.eat_sym(")") {
                        loop {
                            args.push(self.expr()?);
                            if !self.eat_sym(",") { break; }
                        }
                        if !self.eat_sym(")") { return Err(format!("thiếu ')' sau {name}(...)")); }
                    }
                    Ok(Expr::Call(name, args))
                } else {
                    Ok(Expr::Var(name))
                }
            }
            other => Err(format!("cú pháp biểu thức không hợp lệ gần {other:?}")),
        }
    }

    fn compile_stmt(&mut self, ops: &mut Vec<Op>) -> Result<(), String> {
        if self.eat_sym("{") {
            while !self.eat_sym("}") {
                if self.peek().is_none() { return Err("thiếu '}'".into()); }
                self.compile_stmt(ops)?;
            }
            return Ok(());
        }
        if self.eat_sym(";") { return Ok(()); }
        if self.eat_id("if") {
            if !self.eat_sym("(") { return Err("thiếu '(' sau if".into()); }
            let cond = self.expr()?;
            if !self.eat_sym(")") { return Err("thiếu ')' sau if".into()); }
            let jf = ops.len();
            ops.push(Op::JumpIfFalse(cond, 0));
            self.compile_stmt(ops)?;
            if self.eat_id("else") {
                let je = ops.len();
                ops.push(Op::Jump(0));
                let else_pc = ops.len();
                if let Op::JumpIfFalse(_, t) = &mut ops[jf] { *t = else_pc; }
                self.compile_stmt(ops)?;
                let end_pc = ops.len();
                if let Op::Jump(t) = &mut ops[je] { *t = end_pc; }
            } else {
                let end_pc = ops.len();
                if let Op::JumpIfFalse(_, t) = &mut ops[jf] { *t = end_pc; }
            }
            return Ok(());
        }
        if self.eat_id("while") {
            if !self.eat_sym("(") { return Err("thiếu '(' sau while".into()); }
            let start = ops.len();
            let cond = self.expr()?;
            if !self.eat_sym(")") { return Err("thiếu ')' sau while".into()); }
            let jf = ops.len();
            ops.push(Op::JumpIfFalse(cond, 0));
            self.compile_stmt(ops)?;
            ops.push(Op::Jump(start));
            let end_pc = ops.len();
            if let Op::JumpIfFalse(_, t) = &mut ops[jf] { *t = end_pc; }
            return Ok(());
        }
        if self.eat_id("for") {
            if !self.eat_sym("(") { return Err("thiếu '(' sau for".into()); }
            if !self.eat_sym(";") {
                self.compile_simple(ops)?;
                let _ = self.eat_sym(";");
            }
            let cond_pc = ops.len();
            let cond = if self.eat_sym(";") { Expr::Num(1.0) } else { let e = self.expr()?; let _ = self.eat_sym(";"); e };
            let jf = ops.len();
            ops.push(Op::JumpIfFalse(cond, 0));
            let mut step_ops = vec![];
            if !self.eat_sym(")") {
                self.compile_simple(&mut step_ops)?;
                if !self.eat_sym(")") { return Err("thiếu ')' sau for".into()); }
            }
            self.compile_stmt(ops)?;
            ops.extend(step_ops);
            ops.push(Op::Jump(cond_pc));
            let end_pc = ops.len();
            if let Op::JumpIfFalse(_, t) = &mut ops[jf] { *t = end_pc; }
            return Ok(());
        }
        if self.eat_id("return") {
            if self.eat_sym(";") {
                ops.push(Op::Return(None));
            } else {
                let e = self.expr()?;
                let _ = self.eat_sym(";");
                ops.push(Op::Return(Some(e)));
            }
            return Ok(());
        }
        self.compile_simple(ops)?;
        let _ = self.eat_sym(";");
        Ok(())
    }

    fn compile_simple(&mut self, ops: &mut Vec<Op>) -> Result<(), String> {
        let ty = self.skip_type();
        let Some(Tok::Id(mut name)) = self.next() else { return Err("thiếu lệnh hợp lệ".into()); };
        if ty.as_deref() == Some("char") {
            ops.push(Op::Call("__mark_char".into(), vec![Expr::Str(name.clone())]));
        } else if ty.as_deref() == Some("String") {
            ops.push(Op::Call("__mark_str".into(), vec![Expr::Str(name.clone())]));
        }
        while self.eat_sym(".") {
            if let Some(Tok::Id(sub)) = self.next() {
                name.push('.');
                name.push_str(&sub);
            }
        }
        if self.eat_sym("(") {
            let mut args = vec![];
            if !self.eat_sym(")") {
                loop {
                    args.push(self.expr()?);
                    if !self.eat_sym(",") { break; }
                }
                if !self.eat_sym(")") { return Err(format!("thiếu ')' sau {name}(...)")); }
            }
            if name == "delay" {
                ops.push(Op::Delay(args.into_iter().next().unwrap_or(Expr::Num(0.0)), false));
            } else if name == "delayMicroseconds" {
                ops.push(Op::Delay(args.into_iter().next().unwrap_or(Expr::Num(0.0)), true));
            } else {
                ops.push(Op::Call(name, args));
            }
            return Ok(());
        }
        if self.eat_sym("++") {
            ops.push(Op::Assign(name.clone(), Expr::Binary("+", Box::new(Expr::Var(name)), Box::new(Expr::Num(1.0)))));
            return Ok(());
        }
        if self.eat_sym("--") {
            ops.push(Op::Assign(name.clone(), Expr::Binary("-", Box::new(Expr::Var(name)), Box::new(Expr::Num(1.0)))));
            return Ok(());
        }
        for (sym, op) in [("+=", "+"), ("-=", "-"), ("*=", "*"), ("/=", "/")] {
            if self.eat_sym(sym) {
                let rhs = self.expr()?;
                ops.push(Op::Assign(name.clone(), Expr::Binary(op, Box::new(Expr::Var(name)), Box::new(rhs))));
                return Ok(());
            }
        }
        if self.eat_sym("=") {
            let rhs = self.expr()?;
            ops.push(Op::Assign(name, rhs));
        }
        Ok(())
    }
}

#[derive(Debug, Clone, Default)]
pub struct UartPort {
    pub baud: u32,
    pub tx_queue: VecDeque<(u8, u32)>,
    pub rx_buf: VecDeque<u8>,
}

#[derive(Debug, Clone)]
pub struct SoftUartPort {
    pub name: String,
    pub rx_pin: usize,
    pub tx_pin: usize,
    pub port: UartPort,
}

pub fn baud_match(tx_baud: u32, rx_baud: u32) -> bool {
    tx_baud > 0
        && rx_baud > 0
        && ((tx_baud as f64 - rx_baud as f64).abs() / (rx_baud as f64)) <= 0.035
}

pub fn corrupt_uart_byte(b: u8, tx_baud: u32, rx_baud: u32) -> u8 {
    let ratio = ((tx_baud as f64 / rx_baud.max(1) as f64) * 100.0) as u32;
    let shift = ((ratio % 5) + 1) as u32;
    b.rotate_left(shift) ^ ((ratio & 0xFF) as u8) ^ 0xA5
}

pub fn garble_uart_text(s: &str, tx_baud: u32, rx_baud: u32) -> String {
    s.bytes()
        .map(|b| {
            let c = corrupt_uart_byte(b, tx_baud, rx_baud);
            if (0x20..=0x7E).contains(&c) {
                c as char
            } else {
                '⸮'
            }
        })
        .collect()
}

fn preprocess_lines(src: &str, vars: &mut HashMap<String, f64>) -> (Vec<String>, String) {
    let clean = strip_comments(src);
    let mut includes = Vec::new();
    let mut out = String::with_capacity(clean.len());
    for raw_line in clean.lines() {
        let trimmed = raw_line.trim();
        if let Some(rest) = trimmed.strip_prefix("#include") {
            let rest = rest.trim();
            let hdr = if let Some(inner) = rest.strip_prefix('<').and_then(|s| s.split('>').next()) {
                Some(inner.trim())
            } else if let Some(inner) = rest.strip_prefix('"').and_then(|s| s.split('"').next()) {
                Some(inner.trim())
            } else {
                None
            };
            if let Some(h) = hdr {
                if !h.is_empty() {
                    includes.push(h.to_string());
                }
            }
            out.push('\n');
            continue;
        }
        if let Some(rest) = trimmed.strip_prefix("#define") {
            let mut parts = rest.trim().splitn(2, char::is_whitespace);
            if let Some(name) = parts.next().map(str::trim).filter(|s| !s.is_empty()) {
                if !name.contains('(') {
                    if let Some(val_str) = parts.next().map(str::trim).filter(|s| !s.is_empty()) {
                        let toks = tokenize(val_str);
                        let mut p = P { t: toks, i: 0 };
                        if let Ok(Expr::Num(v)) = p.expr() {
                            vars.insert(name.to_string(), v);
                        }
                    }
                }
            }
            out.push('\n');
            continue;
        }
        if trimmed.starts_with('#') {
            out.push('\n');
            continue;
        }
        out.push_str(raw_line);
        out.push('\n');
    }
    (includes, out)
}

fn parse_param_names(p: &mut P) -> Vec<String> {
    let mut params = Vec::new();
    let mut last_id: Option<String> = None;
    let mut depth = 0usize;
    while let Some(tok) = p.next() {
        match tok {
            Tok::Sym("(") => depth += 1,
            Tok::Sym(")") => {
                if depth == 0 {
                    if let Some(id) = last_id.take() {
                        params.push(id);
                    }
                    break;
                }
                depth -= 1;
            }
            Tok::Sym(",") if depth == 0 => {
                if let Some(id) = last_id.take() {
                    params.push(id);
                }
            }
            Tok::Sym("=") if depth == 0 => {
                // Default parameter value: skip until ',' or ')'
                if let Some(id) = last_id.take() {
                    params.push(id);
                }
                while let Some(t) = p.peek() {
                    if matches!(t, Tok::Sym(",") | Tok::Sym(")")) {
                        break;
                    }
                    p.next();
                }
            }
            Tok::Id(id) if depth == 0 => {
                last_id = Some(id);
            }
            _ => {}
        }
    }
    params
}

#[allow(clippy::too_many_arguments)]
fn compile_unit(
    src: &str,
    libs: &[ArduinoLib],
    included_libs: &mut HashSet<String>,
    vars: &mut HashMap<String, f64>,
    str_vars: &mut HashMap<String, String>,
    char_vars: &mut HashSet<String>,
    class_vars: &mut HashMap<String, String>,
    known_classes: &mut HashSet<String>,
    soft_uarts: &mut Vec<SoftUartPort>,
    servos: &mut Vec<ServoState>,
    funcs: &mut HashMap<String, UserFunc>,
    setup_ops: &mut Vec<Op>,
    loop_ops: &mut Vec<Op>,
) -> Result<(), String> {
    let (includes, body) = preprocess_lines(src, vars);
    for hdr in includes {
        if let Some(lib) = libs.iter().find(|l| l.has_header(&hdr)) {
            let key = lib.name.to_ascii_lowercase();
            if included_libs.insert(key) {
                for f in lib.files.iter().filter(|f| {
                    let lower = f.path.to_ascii_lowercase();
                    lower.ends_with(".h") || lower.ends_with(".hpp")
                }) {
                    compile_unit(&f.content, libs, included_libs, vars, str_vars, char_vars, class_vars, known_classes, soft_uarts, servos, funcs, setup_ops, loop_ops)?;
                }
                for f in lib.files.iter().filter(|f| {
                    let lower = f.path.to_ascii_lowercase();
                    lower.ends_with(".c") || lower.ends_with(".cpp")
                }) {
                    compile_unit(&f.content, libs, included_libs, vars, str_vars, char_vars, class_vars, known_classes, soft_uarts, servos, funcs, setup_ops, loop_ops)?;
                }
            }
        }
    }

    let toks = tokenize(&body);
    let mut p = P { t: toks, i: 0 };
    while p.peek().is_some() {
        if p.eat_id("using") || p.eat_id("typedef") {
            while p.peek().is_some() && !p.eat_sym(";") {
                p.next();
            }
            continue;
        }
        if p.eat_id("class") || p.eat_id("struct") {
            if let Some(Tok::Id(cname)) = p.next() {
                known_classes.insert(cname.clone());
                if p.eat_sym("{") {
                    while p.peek().is_some() && !p.eat_sym("}") {
                        if p.eat_id("public") || p.eat_id("private") || p.eat_id("protected") {
                            let _ = p.eat_sym(":");
                            continue;
                        }
                        let _ = p.skip_type();
                        let Some(Tok::Id(mname)) = p.next() else { p.next(); continue; };
                        if p.eat_sym("(") {
                            let params = parse_param_names(&mut p);
                            if p.eat_sym(";") {
                                continue;
                            }
                            if p.eat_sym(":") {
                                while p.peek().is_some() && !matches!(p.peek(), Some(Tok::Sym("{")) | Some(Tok::Sym(";"))) {
                                    p.next();
                                }
                            }
                            if matches!(p.peek(), Some(Tok::Sym("{"))) {
                                let mut ops = vec![];
                                p.compile_stmt(&mut ops)?;
                                funcs.insert(format!("{cname}.{mname}"), UserFunc { params, ops });
                            }
                        } else {
                            while p.peek().is_some() && !p.eat_sym(";") {
                                p.next();
                            }
                        }
                    }
                }
                let _ = p.eat_sym(";");
            }
            continue;
        }
        if p.eat_id("extern") {
            if matches!(p.peek(), Some(Tok::Str(_))) {
                p.next();
                if p.eat_sym("{") {
                    continue;
                }
            }
        }
        if p.eat_sym("}") {
            continue;
        }

        let global_ty = p.skip_type();
        let Some(Tok::Id(mut name)) = p.next() else { p.next(); continue; };
        if p.eat_sym("::") {
            if let Some(Tok::Id(mname)) = p.next() {
                known_classes.insert(name.clone());
                name = format!("{name}.{mname}");
            }
        }
        if p.eat_sym("(") {
            let params = parse_param_names(&mut p);
            if p.eat_sym(";") {
                continue;
            }
            if !matches!(p.peek(), Some(Tok::Sym("{"))) {
                while p.peek().is_some() && !p.eat_sym(";") && !matches!(p.peek(), Some(Tok::Sym("{"))) {
                    p.next();
                }
                if p.eat_sym(";") || !matches!(p.peek(), Some(Tok::Sym("{"))) {
                    continue;
                }
            }
            if name == "setup" {
                p.compile_stmt(setup_ops)?;
            } else if name == "loop" {
                p.compile_stmt(loop_ops)?;
            } else {
                let mut fops = vec![];
                p.compile_stmt(&mut fops)?;
                funcs.insert(name, UserFunc { params, ops: fops });
            }
        } else if known_classes.contains(&name) {
            if let Some(Tok::Id(var_name)) = p.next() {
                if name == "SoftwareSerial" && p.eat_sym("(") {
                    let mut pin_args = Vec::new();
                    if !p.eat_sym(")") {
                        loop {
                            if let Ok(e) = p.expr() {
                                let v = match e {
                                    Expr::Num(n) => n as usize,
                                    Expr::Var(ref id) => vars.get(id).copied().unwrap_or(0.0) as usize,
                                    _ => 0,
                                };
                                pin_args.push(v);
                            }
                            if !p.eat_sym(",") { break; }
                        }
                        let _ = p.eat_sym(")");
                    }
                    if pin_args.len() >= 2 && pin_args[0] < 70 && pin_args[1] < 70 {
                        soft_uarts.push(SoftUartPort {
                            name: var_name.clone(),
                            rx_pin: pin_args[0],
                            tx_pin: pin_args[1],
                            port: UartPort::default(),
                        });
                    }
                } else if name == "Servo" {
                    servos.push(ServoState {
                        name: var_name.clone(),
                        pin: None,
                        min_us: 544.0,
                        max_us: 2400.0,
                        us: 1500.0,
                    });
                }
                class_vars.insert(var_name, name);
            }
            while p.peek().is_some() && !p.eat_sym(";") {
                p.next();
            }
        } else {
            if global_ty.as_deref() == Some("String") {
                let mut init_s = String::new();
                if p.eat_sym("=") {
                    if let Ok(Expr::Str(s)) = p.expr() {
                        init_s = s;
                    }
                }
                str_vars.insert(name, init_s);
            } else {
                if global_ty.as_deref() == Some("char") {
                    char_vars.insert(name.clone());
                }
                if p.eat_sym("=") {
                    if let Ok(Expr::Num(v)) = p.expr() {
                        vars.insert(name, v);
                    }
                }
            }
            while p.peek().is_some() && !p.eat_sym(";") {
                p.next();
            }
        }
    }
    Ok(())
}

#[derive(Debug, Clone)]
pub struct ServoState {
    pub name: String,
    pub pin: Option<usize>,
    pub min_us: f64,
    pub max_us: f64,
    pub us: f64,
}

#[derive(Debug, Clone)]
pub struct UnoSim {
    vars: HashMap<String, f64>,
    str_vars: HashMap<String, String>,
    char_vars: HashSet<String>,
    class_vars: HashMap<String, String>,
    funcs: HashMap<String, UserFunc>,
    call_depth: usize,
    setup_ops: Vec<Op>,
    loop_ops: Vec<Op>,
    pc: usize,
    wait_ms: f64,
    time_ms: f64,
    /// Chân D0..D53 và Analog: 0 = INPUT, 1 = OUTPUT, 2 = INPUT_PULLUP.
    pub modes: [u8; 70],
    /// Trạng thái logic xuất ra cho từng chân (INPUT -> Logic::Z).
    pub pin_levels: [Logic; 70],
    /// Độ rộng xung PWM (0..=255) từ `analogWrite` trên chân PWM; `None` nếu xuất mức số thường.
    pub pin_pwm: [Option<u8>; 70],
    /// Mức đọc vào từ mạch breadboard (true = HIGH).
    pub pin_inputs: [bool; 70],
    pub analog_in: [f64; 16],
    pub uart: [UartPort; 4],
    pub soft_uarts: Vec<SoftUartPort>,
    pub servos: Vec<ServoState>,
    /// Độ rộng xung servo (µs, 544..=2400) trên từng chân nếu đang attach Servo.
    pub pin_servo_us: [Option<f64>; 70],
    /// Độ rộng xung phản hồi (µs) cho `pulseIn(pin, HIGH)` (ví dụ từ HC-SR04).
    pub pin_pulse_in_us: [Option<f64>; 70],
    /// Cờ ghi nhận chân vừa được `digitalWrite(pin, HIGH)` trong chu kỳ chạy.
    pub pin_trig_seen: [bool; 70],
    pub is_mega: bool,
    pub serial_log: Vec<(String, u32)>,
    serial_line_open: bool,
    pub tx_flash: f32,
    pub rx_flash: f32,
}

impl UnoSim {
    pub fn new(src: &str) -> Result<Self, String> {
        Self::new_for(src, false)
    }

    pub fn new_for(src: &str, is_mega: bool) -> Result<Self, String> {
        Self::new_with_libs(src, is_mega, &[])
    }

    pub fn new_with_libs(src: &str, is_mega: bool, libs: &[ArduinoLib]) -> Result<Self, String> {
        let mut vars = HashMap::new();
        for (k, v) in [
            ("HIGH", 1.0), ("LOW", 0.0), ("INPUT", 0.0), ("OUTPUT", 1.0), ("INPUT_PULLUP", 2.0),
            ("LED_BUILTIN", 13.0), ("true", 1.0), ("false", 0.0),
        ] {
            vars.insert(k.to_string(), v);
        }
        let a_base = if is_mega { 54 } else { 14 };
        for i in 0..16usize {
            vars.insert(format!("A{i}"), (a_base + i) as f64);
        }

        let mut included_libs = HashSet::new();
        let mut str_vars = HashMap::new();
        let mut char_vars = HashSet::new();
        let mut class_vars = HashMap::new();
        let mut known_classes: HashSet<String> = libs
            .iter()
            .map(|l| l.name.clone())
            .collect();
        known_classes.insert("SoftwareSerial".to_string());
        known_classes.insert("Servo".to_string());
        let mut soft_uarts = Vec::new();
        let mut servos = Vec::new();
        let mut funcs = HashMap::new();
        let mut setup_ops = vec![];
        let mut loop_ops = vec![];
        compile_unit(
            src,
            libs,
            &mut included_libs,
            &mut vars,
            &mut str_vars,
            &mut char_vars,
            &mut class_vars,
            &mut known_classes,
            &mut soft_uarts,
            &mut servos,
            &mut funcs,
            &mut setup_ops,
            &mut loop_ops,
        )?;
        vars.insert("Serial".to_string(), 1.0);
        let mut sim = UnoSim {
            vars,
            str_vars,
            char_vars,
            class_vars,
            funcs,
            call_depth: 0,
            setup_ops,
            loop_ops,
            pc: 0,
            wait_ms: 0.0,
            time_ms: 0.0,
            modes: [0; 70],
            pin_levels: [Logic::Z; 70],
            pin_pwm: [None; 70],
            pin_inputs: [false; 70],
            analog_in: [0.0; 16],
            uart: std::array::from_fn(|_| UartPort::default()),
            soft_uarts,
            servos,
            pin_servo_us: [None; 70],
            pin_pulse_in_us: [None; 70],
            pin_trig_seen: [false; 70],
            is_mega,
            serial_log: vec![],
            serial_line_open: false,
            tx_flash: 0.0,
            rx_flash: 0.0,
        };
        sim.run_setup();
        Ok(sim)
    }

    pub fn is_pwm_pin(is_mega: bool, pin: usize) -> bool {
        if is_mega {
            matches!(pin, 2..=13 | 44..=46)
        } else {
            matches!(pin, 3 | 5 | 6 | 9 | 10 | 11)
        }
    }

    /// Tần số PWM phần cứng thực tế (Hz) của từng chân trên Uno/Nano/Mega.
    pub fn pwm_freq(is_mega: bool, pin: usize) -> f64 {
        if is_mega {
            if matches!(pin, 4 | 13) { 16_000_000.0 / (64.0 * 256.0) } else { 16_000_000.0 / (64.0 * 510.0) }
        } else if matches!(pin, 5 | 6) {
            16_000_000.0 / (64.0 * 256.0)
        } else {
            16_000_000.0 / (64.0 * 510.0)
        }
    }

    pub fn led_l(&self) -> bool { self.pin_levels[13] == Logic::L1 }

    fn exec_ops(&mut self, ops: &[Op]) -> f64 {
        let mut pc = 0;
        let mut budget = 20_000usize;
        while pc < ops.len() && budget > 0 {
            budget -= 1;
            match &ops[pc] {
                Op::Assign(n, e) => { self.assign_var(n, e); pc += 1; }
                Op::Call(n, a) => { self.call(n, a); pc += 1; }
                Op::Jump(t) => pc = *t,
                Op::JumpIfFalse(e, t) => pc = if self.eval(e) == 0.0 { *t } else { pc + 1 },
                Op::Delay(e, us) => {
                    let d = self.eval(e).max(0.0);
                    self.wait_ms += if *us { d * 0.001 } else { d };
                    pc += 1;
                }
                Op::Return(Some(e)) => return self.eval(e),
                Op::Return(None) => return 0.0,
            }
        }
        0.0
    }

    fn run_setup(&mut self) {
        let ops = self.setup_ops.clone();
        self.exec_ops(&ops);
    }

    pub fn step(&mut self, dt_ms: f64) {
        self.time_ms += dt_ms;
        self.tx_flash = (self.tx_flash - dt_ms as f32 / 150.0).max(0.0);
        self.rx_flash = (self.rx_flash - dt_ms as f32 / 150.0).max(0.0);
        if self.wait_ms > 0.0 {
            self.wait_ms -= dt_ms;
            if self.wait_ms > 0.0 { return; }
        }
        if self.loop_ops.is_empty() { return; }
        let ops = self.loop_ops.clone();
        let mut budget = 2000usize;
        while budget > 0 {
            budget -= 1;
            if self.pc >= ops.len() { self.pc = 0; }
            match &ops[self.pc] {
                Op::Assign(n, e) => { self.assign_var(n, e); self.pc += 1; }
                Op::Call(n, a) => { self.call(n, a); self.pc += 1; }
                Op::Jump(t) => self.pc = *t,
                Op::JumpIfFalse(e, t) => self.pc = if self.eval(e) == 0.0 { *t } else { self.pc + 1 },
                Op::Delay(e, us) => {
                    let d = self.eval(e).max(0.0);
                    self.wait_ms += if *us { d * 0.001 } else { d };
                    self.pc += 1;
                    if self.pc >= ops.len() { self.pc = 0; }
                    if self.wait_ms > 0.0 { break; }
                }
                Op::Return(_) => { self.pc = 0; break; }
            }
            if self.wait_ms > 0.0 { break; }
        }
    }

    fn eval(&mut self, e: &Expr) -> f64 {
        match e {
            Expr::Num(v) => *v,
            Expr::Str(_) => 0.0,
            Expr::Var(n) => self.vars.get(n).copied().unwrap_or(0.0),
            Expr::Unary(op, x) => {
                let v = self.eval(x);
                match *op { "!" => (v == 0.0) as i32 as f64, "~" => (!(v as i64)) as f64, "-" => -v, _ => v }
            }
            Expr::Binary(op, a, b) => {
                let x = self.eval(a);
                let y = self.eval(b);
                match *op {
                    "+" => x + y, "-" => x - y, "*" => x * y,
                    "/" => if y == 0.0 { 0.0 } else { x / y },
                    "%" => if y as i64 == 0 { 0.0 } else { ((x as i64) % (y as i64)) as f64 },
                    "<<" => ((x as i64) << (y as u32 & 31)) as f64,
                    ">>" => ((x as i64) >> (y as u32 & 31)) as f64,
                    "&" => ((x as i64) & (y as i64)) as f64,
                    "|" => ((x as i64) | (y as i64)) as f64,
                    "^" => ((x as i64) ^ (y as i64)) as f64,
                    "==" => {
                        if let (Some(sa), Some(sb)) = (self.eval_str(a), self.eval_str(b)) {
                            (sa == sb) as i32 as f64
                        } else {
                            ((x - y).abs() < 1e-9) as i32 as f64
                        }
                    }
                    "!=" => {
                        if let (Some(sa), Some(sb)) = (self.eval_str(a), self.eval_str(b)) {
                            (sa != sb) as i32 as f64
                        } else {
                            ((x - y).abs() >= 1e-9) as i32 as f64
                        }
                    }
                    "<" => (x < y) as i32 as f64, "<=" => (x <= y) as i32 as f64,
                    ">" => (x > y) as i32 as f64, ">=" => (x >= y) as i32 as f64,
                    "&&" => (x != 0.0 && y != 0.0) as i32 as f64,
                    "||" => (x != 0.0 || y != 0.0) as i32 as f64,
                    _ => 0.0,
                }
            }
            Expr::Ternary(c, t, f) => if self.eval(c) != 0.0 { self.eval(t) } else { self.eval(f) },
            Expr::Call(n, a) => self.call(n, a),
        }
    }

    fn call(&mut self, name: &str, args: &[Expr]) -> f64 {
        match name {
            "__mark_char" => {
                if let Some(Expr::Str(v)) = args.first() {
                    self.char_vars.insert(v.clone());
                }
                0.0
            }
            "__mark_str" => {
                if let Some(Expr::Str(v)) = args.first() {
                    self.str_vars.entry(v.clone()).or_default();
                }
                0.0
            }
            "pinMode" => {
                let p = args.first().map(|e| self.eval(e) as usize).unwrap_or(99);
                let m = args.get(1).map(|e| self.eval(e) as u8).unwrap_or(0);
                if p < 70 {
                    self.modes[p] = m;
                    if m != 1 {
                        self.pin_levels[p] = Logic::Z;
                        self.pin_pwm[p] = None;
                    }
                }
                0.0
            }
            "digitalWrite" => {
                let p = args.first().map(|e| self.eval(e) as usize).unwrap_or(99);
                let v = args.get(1).map(|e| self.eval(e) != 0.0).unwrap_or(false);
                if p < 70 {
                    self.pin_pwm[p] = None;
                    self.pin_levels[p] = Logic::from_bool(v);
                    if v {
                        self.pin_trig_seen[p] = true;
                    }
                }
                0.0
            }
            "pulseIn" | "pulseInLong" => {
                let p = args.first().map(|e| self.eval(e) as usize).unwrap_or(99);
                let state = args.get(1).map(|e| self.eval(e) != 0.0).unwrap_or(true);
                if p < 70 && state {
                    self.pin_pulse_in_us[p].unwrap_or(0.0)
                } else {
                    0.0
                }
            }
            "analogWrite" => {
                let p = args.first().map(|e| self.eval(e) as usize).unwrap_or(99);
                let raw = args.get(1).map(|e| self.eval(e)).unwrap_or(0.0);
                let duty = raw.round().clamp(0.0, 255.0) as u8;
                if p < 70 {
                    self.modes[p] = 1;
                    if Self::is_pwm_pin(self.is_mega, p) {
                        if duty == 0 {
                            self.pin_pwm[p] = None;
                            self.pin_levels[p] = Logic::L0;
                        } else if duty == 255 {
                            self.pin_pwm[p] = None;
                            self.pin_levels[p] = Logic::L1;
                        } else {
                            self.pin_pwm[p] = Some(duty);
                            self.pin_levels[p] = Logic::L1;
                        }
                    } else {
                        self.pin_pwm[p] = None;
                        self.pin_levels[p] = Logic::from_bool(duty >= 128);
                    }
                }
                0.0
            }
            "digitalRead" => {
                let p = args.first().map(|e| self.eval(e) as usize).unwrap_or(99);
                if p < 70 {
                    if self.modes[p] == 1 { (self.pin_levels[p] == Logic::L1) as i32 as f64 }
                    else { self.pin_inputs[p] as i32 as f64 }
                } else { 0.0 }
            }
            "analogRead" => {
                let p = args.first().map(|e| self.eval(e) as usize).unwrap_or(0);
                let idx = if p >= 54 { p - 54 } else if p >= 14 { p - 14 } else { p };
                self.analog_in.get(idx).copied().unwrap_or(0.0)
            }
            "millis" => self.time_ms,
            "micros" => self.time_ms * 1000.0,
            _ if name.starts_with("Serial") => {
                let (port, method) = if let Some(m) = name.strip_prefix("Serial.") {
                    (0usize, m)
                } else if let Some(m) = name.strip_prefix("Serial1.") {
                    (1usize, m)
                } else if let Some(m) = name.strip_prefix("Serial2.") {
                    (2usize, m)
                } else if let Some(m) = name.strip_prefix("Serial3.") {
                    (3usize, m)
                } else {
                    return 0.0;
                };
                if port > 0 && !self.is_mega {
                    return 0.0;
                }
                let (tx_pin, rx_pin) = Self::uart_pins(port);
                self.uart_call(tx_pin, rx_pin, None, Some(port), method, args)
            }
            _ => {
                if let Some((obj, method)) = name.split_once('.') {
                    if let Some(si) = self.soft_uarts.iter().position(|s| s.name == obj) {
                        let (tx_pin, rx_pin) = (self.soft_uarts[si].tx_pin, self.soft_uarts[si].rx_pin);
                        return self.uart_call(tx_pin, rx_pin, Some(si), None, method, args);
                    }
                    if let Some(sv_i) = self.servos.iter().position(|s| s.name == obj) {
                        return self.servo_call(sv_i, method, args);
                    }
                    if let Some(s) = self.str_vars.get(obj).cloned() {
                        match method {
                            "trim" => {
                                self.str_vars.insert(obj.to_string(), s.trim().to_string());
                                return 0.0;
                            }
                            "toUpperCase" => {
                                self.str_vars.insert(obj.to_string(), s.to_uppercase());
                                return 0.0;
                            }
                            "toLowerCase" => {
                                self.str_vars.insert(obj.to_string(), s.to_lowercase());
                                return 0.0;
                            }
                            "length" => return s.len() as f64,
                            "startsWith" => {
                                let pat = args.first().and_then(|e| self.eval_str(e)).unwrap_or_default();
                                return s.starts_with(&pat) as i32 as f64;
                            }
                            "endsWith" => {
                                let pat = args.first().and_then(|e| self.eval_str(e)).unwrap_or_default();
                                return s.ends_with(&pat) as i32 as f64;
                            }
                            "equals" => {
                                let pat = args.first().and_then(|e| self.eval_str(e)).unwrap_or_default();
                                return (s == pat) as i32 as f64;
                            }
                            "indexOf" => {
                                let pat = args.first().and_then(|e| self.eval_str(e)).unwrap_or_default();
                                return s.find(&pat).map(|i| i as f64).unwrap_or(-1.0);
                            }
                            "toInt" => return s.trim().parse::<i64>().unwrap_or(0) as f64,
                            "toFloat" => return s.trim().parse::<f64>().unwrap_or(0.0),
                            "charAt" => {
                                let idx = args.first().map(|e| self.eval(e) as usize).unwrap_or(0);
                                return s.as_bytes().get(idx).copied().unwrap_or(0) as f64;
                            }
                            _ => {}
                        }
                    }
                }
                let resolved = if self.funcs.contains_key(name) {
                    Some(name.to_string())
                } else if let Some((obj, method)) = name.split_once('.') {
                    self.class_vars
                        .get(obj)
                        .map(|cname| format!("{cname}.{method}"))
                        .filter(|k| self.funcs.contains_key(k))
                } else {
                    None
                };
                if let Some(key) = resolved {
                    if self.call_depth >= 32 {
                        return 0.0;
                    }
                    let func = self.funcs[&key].clone();
                    let arg_vals: Vec<f64> = args.iter().map(|e| self.eval(e)).collect();
                    let saved: Vec<(String, Option<f64>)> = func
                        .params
                        .iter()
                        .map(|p| (p.clone(), self.vars.get(p).copied()))
                        .collect();
                    for (i, p) in func.params.iter().enumerate() {
                        self.vars.insert(p.clone(), arg_vals.get(i).copied().unwrap_or(0.0));
                    }
                    self.call_depth += 1;
                    let ret = self.exec_ops(&func.ops);
                    self.call_depth -= 1;
                    for (p, old) in saved {
                        if let Some(v) = old {
                            self.vars.insert(p, v);
                        } else {
                            self.vars.remove(&p);
                        }
                    }
                    ret
                } else {
                    0.0
                }
            }
        }
    }

    fn assign_var(&mut self, name: &str, e: &Expr) {
        if let Some(s) = self.eval_str(e) {
            self.str_vars.insert(name.to_string(), s);
        } else if self.str_vars.contains_key(name) {
            let v = self.eval(e);
            self.str_vars.insert(name.to_string(), format!("{v}"));
        } else {
            let v = self.eval(e);
            self.vars.insert(name.to_string(), v);
        }
    }

    fn servo_call(&mut self, idx: usize, method: &str, args: &[Expr]) -> f64 {
        let a0 = args.first().map(|e| self.eval(e));
        let a1 = args.get(1).map(|e| self.eval(e));
        let a2 = args.get(2).map(|e| self.eval(e));
        let Some(sv) = self.servos.get_mut(idx) else {
            return 0.0;
        };
        match method {
            "attach" => {
                let pin = a0.unwrap_or(99.0) as usize;
                if let Some(old_pin) = sv.pin {
                    if old_pin < 70 {
                        self.pin_servo_us[old_pin] = None;
                    }
                }
                if let (Some(mn), Some(mx)) = (a1, a2) {
                    sv.min_us = mn.clamp(200.0, 2000.0);
                    sv.max_us = mx.clamp(sv.min_us + 1.0, 3000.0);
                }
                if pin < 70 {
                    sv.pin = Some(pin);
                    self.modes[pin] = 1;
                    self.pin_pwm[pin] = None;
                    self.pin_levels[pin] = Logic::L1;
                    self.pin_servo_us[pin] = Some(sv.us);
                    pin as f64
                } else {
                    sv.pin = None;
                    0.0
                }
            }
            "detach" => {
                if let Some(pin) = sv.pin.take() {
                    if pin < 70 {
                        self.pin_servo_us[pin] = None;
                    }
                }
                0.0
            }
            "write" => {
                let val = a0.unwrap_or(90.0);
                let us = if val >= 200.0 {
                    val.clamp(sv.min_us, sv.max_us)
                } else {
                    let deg = val.clamp(0.0, 180.0);
                    sv.min_us + (deg / 180.0) * (sv.max_us - sv.min_us)
                };
                sv.us = us;
                if let Some(pin) = sv.pin {
                    if pin < 70 {
                        self.modes[pin] = 1;
                        self.pin_servo_us[pin] = Some(us);
                    }
                }
                0.0
            }
            "writeMicroseconds" => {
                let us = a0.unwrap_or(1500.0).clamp(sv.min_us, sv.max_us);
                sv.us = us;
                if let Some(pin) = sv.pin {
                    if pin < 70 {
                        self.modes[pin] = 1;
                        self.pin_servo_us[pin] = Some(us);
                    }
                }
                0.0
            }
            "read" => {
                let span = (sv.max_us - sv.min_us).max(1.0);
                (((sv.us - sv.min_us) / span) * 180.0).clamp(0.0, 180.0).round()
            }
            "readMicroseconds" => sv.us,
            "attached" => if sv.pin.is_some() { 1.0 } else { 0.0 },
            _ => 0.0,
        }
    }

    fn resolve_uart_target<'a>(&self, name: &'a str) -> Option<(Option<usize>, Option<usize>, &'a str)> {
        if let Some(m) = name.strip_prefix("Serial.") {
            return Some((None, Some(0), m));
        } else if let Some(m) = name.strip_prefix("Serial1.") {
            return if self.is_mega { Some((None, Some(1), m)) } else { None };
        } else if let Some(m) = name.strip_prefix("Serial2.") {
            return if self.is_mega { Some((None, Some(2), m)) } else { None };
        } else if let Some(m) = name.strip_prefix("Serial3.") {
            return if self.is_mega { Some((None, Some(3), m)) } else { None };
        } else if let Some((obj, m)) = name.split_once('.') {
            if let Some(si) = self.soft_uarts.iter().position(|s| s.name == obj) {
                return Some((Some(si), None, m));
            }
        }
        None
    }

    fn eval_str(&mut self, e: &Expr) -> Option<String> {
        match e {
            Expr::Str(s) => Some(s.clone()),
            Expr::Var(n) => self.str_vars.get(n).cloned(),
            Expr::Call(n, args) => {
                let (soft_idx, hw_port, method) = self.resolve_uart_target(n)?;
                match method {
                    "readString" => {
                        let p = self.uart_port_mut(soft_idx, hw_port);
                        if p.baud == 0 {
                            return Some(String::new());
                        }
                        let bytes: Vec<u8> = p.rx_buf.drain(..).collect();
                        Some(String::from_utf8_lossy(&bytes).to_string())
                    }
                    "readStringUntil" => {
                        let delim = args.first().map(|a| self.eval(a) as u8).unwrap_or(b'\n');
                        let p = self.uart_port_mut(soft_idx, hw_port);
                        if p.baud == 0 {
                            return Some(String::new());
                        }
                        let mut bytes = Vec::new();
                        while let Some(b) = p.rx_buf.pop_front() {
                            if b == delim {
                                break;
                            }
                            bytes.push(b);
                        }
                        Some(String::from_utf8_lossy(&bytes).to_string())
                    }
                    _ => None,
                }
            }
            Expr::Binary("+", a, b) => {
                let sa = self.eval_str(a);
                let sb = self.eval_str(b);
                if sa.is_some() || sb.is_some() {
                    let fmt_rhs = |this: &mut Self, expr: &Expr| -> String {
                        if matches!(expr, Expr::Var(v) if this.char_vars.contains(v)) {
                            let c = (this.eval(expr) as i64 & 0xFF) as u8;
                            if c == 0 { String::new() } else { (c as char).to_string() }
                        } else {
                            let v = this.eval(expr);
                            if (v - v.round()).abs() < 1e-9 { format!("{}", v as i64) } else { format!("{v}") }
                        }
                    };
                    let left = sa.unwrap_or_else(|| fmt_rhs(self, a));
                    let right = sb.unwrap_or_else(|| fmt_rhs(self, b));
                    Some(format!("{left}{right}"))
                } else {
                    None
                }
            }
            _ => None,
        }
    }

    fn uart_port_mut(&mut self, soft_idx: Option<usize>, hw_port: Option<usize>) -> &mut UartPort {
        if let Some(si) = soft_idx {
            &mut self.soft_uarts[si].port
        } else {
            &mut self.uart[hw_port.unwrap_or(0)]
        }
    }

    fn uart_call(
        &mut self,
        tx_pin: usize,
        rx_pin: usize,
        soft_idx: Option<usize>,
        hw_port: Option<usize>,
        method: &str,
        args: &[Expr],
    ) -> f64 {
        let log_serial0 = hw_port == Some(0);
        match method {
            "begin" => {
                let baud = args.first().map(|e| self.eval(e) as u32).unwrap_or(9600);
                self.uart_port_mut(soft_idx, hw_port).baud = baud;
                if baud > 0 {
                    self.modes[tx_pin] = 1;
                    self.pin_levels[tx_pin] = Logic::L1; // UART idle mark
                    self.modes[rx_pin] = 0;
                }
                0.0
            }
            "end" => {
                self.uart_port_mut(soft_idx, hw_port).baud = 0;
                self.modes[tx_pin] = 0;
                self.pin_levels[tx_pin] = Logic::Z;
                0.0
            }
            "available" => {
                let p = self.uart_port_mut(soft_idx, hw_port);
                if p.baud == 0 { 0.0 } else { p.rx_buf.len() as f64 }
            }
            "read" => {
                let p = self.uart_port_mut(soft_idx, hw_port);
                if p.baud == 0 { -1.0 } else { p.rx_buf.pop_front().map(|b| b as f64).unwrap_or(-1.0) }
            }
            "peek" => {
                let p = self.uart_port_mut(soft_idx, hw_port);
                if p.baud == 0 { -1.0 } else { p.rx_buf.front().map(|&b| b as f64).unwrap_or(-1.0) }
            }
            "flush" => {
                self.uart_port_mut(soft_idx, hw_port).tx_queue.clear();
                0.0
            }
            "setTimeout" => 0.0,
            "readString" => {
                let p = self.uart_port_mut(soft_idx, hw_port);
                if p.baud != 0 {
                    p.rx_buf.clear();
                }
                0.0
            }
            "readStringUntil" => {
                let delim = args.first().map(|e| self.eval(e) as u8).unwrap_or(b'\n');
                let p = self.uart_port_mut(soft_idx, hw_port);
                if p.baud != 0 {
                    while let Some(b) = p.rx_buf.pop_front() {
                        if b == delim { break; }
                    }
                }
                0.0
            }
            "parseInt" | "parseFloat" => {
                let allow_dot = method == "parseFloat";
                let p = self.uart_port_mut(soft_idx, hw_port);
                if p.baud == 0 { return 0.0; }
                while let Some(&b) = p.rx_buf.front() {
                    if b.is_ascii_digit() || b == b'-' || (allow_dot && b == b'.') {
                        break;
                    }
                    p.rx_buf.pop_front();
                }
                let mut s = String::new();
                if p.rx_buf.front() == Some(&b'-') {
                    s.push('-');
                    p.rx_buf.pop_front();
                }
                while let Some(&b) = p.rx_buf.front() {
                    if b.is_ascii_digit() || (allow_dot && b == b'.') {
                        s.push(b as char);
                        p.rx_buf.pop_front();
                    } else {
                        break;
                    }
                }
                s.parse::<f64>().unwrap_or(0.0)
            }
            "write" => {
                let baud = self.uart_port_mut(soft_idx, hw_port).baud;
                if baud == 0 { return 0.0; }
                let b = args.first().map(|e| (self.eval(e) as i64 & 0xFF) as u8).unwrap_or(0);
                let p = self.uart_port_mut(soft_idx, hw_port);
                if p.tx_queue.len() < 256 {
                    p.tx_queue.push_back((b, baud));
                }
                if log_serial0 {
                    let s = String::from_utf8_lossy(&[b]).to_string();
                    self.push_serial_log(s, baud, false);
                    self.tx_flash = 1.0;
                }
                1.0
            }
            "print" | "println" => {
                let baud = self.uart_port_mut(soft_idx, hw_port).baud;
                if baud == 0 { return 0.0; }
                let msg = match args.first() {
                    Some(e) => {
                        if let Some(s) = self.eval_str(e) {
                            s
                        } else if matches!(e, Expr::Var(v) if self.char_vars.contains(v)) {
                            let b = (self.eval(e) as i64 & 0xFF) as u8;
                            (b as char).to_string()
                        } else {
                            let v = self.eval(e);
                            if (v - v.round()).abs() < 1e-9 { format!("{}", v as i64) } else { format!("{v:.2}") }
                        }
                    }
                    None => String::new(),
                };
                {
                    let p = self.uart_port_mut(soft_idx, hw_port);
                    for &b in msg.as_bytes() {
                        if p.tx_queue.len() < 256 {
                            p.tx_queue.push_back((b, baud));
                        }
                    }
                    if method == "println" {
                        for &b in b"\r\n" {
                            if p.tx_queue.len() < 256 {
                                p.tx_queue.push_back((b, baud));
                            }
                        }
                    }
                }
                if log_serial0 {
                    self.push_serial_log(msg, baud, method == "println");
                    self.tx_flash = 1.0;
                }
                1.0
            }
            _ => 0.0,
        }
    }

    pub fn uart_pins(port: usize) -> (usize, usize) {
        match port {
            1 => (18, 19),
            2 => (16, 17),
            3 => (14, 15),
            _ => (1, 0),
        }
    }

    fn deliver_uart_byte(port: &mut UartPort, b: u8, tx_baud: u32) {
        let rx_baud = port.baud;
        if rx_baud == 0 || tx_baud == 0 {
            return;
        }
        let rx_b = if baud_match(tx_baud, rx_baud) {
            b
        } else {
            corrupt_uart_byte(b, tx_baud, rx_baud)
        };
        if port.rx_buf.len() < 64 {
            port.rx_buf.push_back(rx_b);
        }
    }

    pub fn uart_receive_byte(&mut self, port: usize, b: u8, tx_baud: u32) {
        if port >= 4 || (port > 0 && !self.is_mega) {
            return;
        }
        let before = self.uart[port].rx_buf.len();
        Self::deliver_uart_byte(&mut self.uart[port], b, tx_baud);
        if port == 0 && self.uart[port].rx_buf.len() > before {
            self.rx_flash = 1.0;
        }
    }

    pub fn soft_uart_receive_byte(&mut self, idx: usize, b: u8, tx_baud: u32) {
        if let Some(su) = self.soft_uarts.get_mut(idx) {
            let before = su.port.rx_buf.len();
            Self::deliver_uart_byte(&mut su.port, b, tx_baud);
            if su.port.rx_buf.len() > before {
                self.rx_flash = 1.0;
            }
        }
    }

    fn push_serial_log(&mut self, msg: String, baud: u32, newline: bool) {
        if self.serial_line_open {
            if let Some((last, last_baud)) = self.serial_log.last_mut() {
                last.push_str(&msg);
                *last_baud = baud;
            } else {
                self.serial_log.push((msg, baud));
            }
        } else {
            self.serial_log.push((msg, baud));
        }
        self.serial_line_open = !newline;
        if self.serial_log.len() > 80 {
            self.serial_log.remove(0);
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn blink_toggles_pin_13_with_delay() {
        let code = "void setup() { pinMode(13, OUTPUT); }\nvoid loop() { digitalWrite(13, HIGH); delay(500); digitalWrite(13, LOW); delay(500); }\n";
        let mut u = UnoSim::new(code).unwrap();
        u.step(10.0);
        assert!(u.led_l());
        u.step(510.0);
        assert!(!u.led_l());
    }

    #[test]
    fn uart_baud_mismatch_garbles_and_match_succeeds() {
        let tx_code = "void setup() { Serial.begin(9600); }\nvoid loop() { Serial.write(65); delay(100); }\n";
        let rx_ok = "void setup() { Serial.begin(9600); }\nvoid loop() { delay(10); }\n";
        let rx_bad = "void setup() { Serial.begin(115200); }\nvoid loop() { delay(10); }\n";
        let mut tx = UnoSim::new(tx_code).unwrap();
        let mut r1 = UnoSim::new(rx_ok).unwrap();
        let mut r2 = UnoSim::new(rx_bad).unwrap();
        tx.step(5.0);
        let (b, baud) = tx.uart[0].tx_queue.pop_front().unwrap();
        assert_eq!(b, 65);
        assert_eq!(baud, 9600);
        r1.uart_receive_byte(0, b, baud);
        r2.uart_receive_byte(0, b, baud);
        assert_eq!(r1.uart[0].rx_buf.front(), Some(&65));
        assert_ne!(r2.uart[0].rx_buf.front(), Some(&65));
        assert_ne!(garble_uart_text("Hello", 9600, 115200), "Hello");
    }

    #[test]
    fn external_library_include_and_class_methods_work() {
        let lib = ArduinoLib {
            name: "BlinkHelper".into(),
            version: "1.0.0".into(),
            headers: vec!["BlinkHelper.h".into()],
            files: vec![
                ArduinoLibFile {
                    path: "src/BlinkHelper.h".into(),
                    content: r#"
                        #ifndef BLINK_HELPER_H
                        #define BLINK_HELPER_H
                        #define HELPER_PIN 13
                        class BlinkHelper {
                        public:
                            void init(int p);
                            void pulse(int p, int ms) {
                                digitalWrite(p, HIGH);
                                delay(ms);
                                digitalWrite(p, LOW);
                            }
                        };
                        int doubleVal(int x);
                        #endif
                    "#.into(),
                },
                ArduinoLibFile {
                    path: "src/BlinkHelper.cpp".into(),
                    content: r#"
                        #include "BlinkHelper.h"
                        void BlinkHelper::init(int p) {
                            pinMode(p, OUTPUT);
                        }
                        int doubleVal(int x) {
                            return x * 2;
                        }
                    "#.into(),
                },
            ],
        };
        let sketch = r#"
            #include <BlinkHelper.h>
            BlinkHelper bh;
            void setup() {
                bh.init(HELPER_PIN);
            }
            void loop() {
                bh.pulse(HELPER_PIN, doubleVal(50));
                delay(100);
            }
        "#;
        let mut sim = UnoSim::new_with_libs(sketch, false, &[lib]).unwrap();
        assert_eq!(sim.modes[13], 1);
        sim.step(10.0);
        // pulse sets HIGH then calls delay(100) then sets LOW
        assert!(!sim.led_l());
        assert!((sim.wait_ms - 100.0).abs() < 1e-6);
    }

    #[test]
    fn software_serial_and_escaped_char_literals_work() {
        let code = r#"
            #include <SoftwareSerial.h>
            SoftwareSerial link(2, 3);
            void setup() {
                link.begin(9600);
                link.write('\n');
            }
            void loop() {
                if (link.available() > 0) {
                    int c = link.read();
                    if (c == '\n') {
                        digitalWrite(13, HIGH);
                    }
                }
            }
        "#;
        let mut sim = UnoSim::new(code).unwrap();
        assert_eq!(sim.soft_uarts.len(), 1);
        assert_eq!(sim.soft_uarts[0].rx_pin, 2);
        assert_eq!(sim.soft_uarts[0].tx_pin, 3);
        assert_eq!(sim.soft_uarts[0].port.tx_queue.pop_front(), Some((b'\n', 9600)));
        sim.soft_uart_receive_byte(0, b'\n', 9600);
        sim.step(1.0);
        assert!(sim.led_l());
    }

    #[test]
    fn serial_read_string_parse_int_and_char_print_work() {
        let code = r#"
            void setup() {
                Serial.begin(9600);
                pinMode(13, OUTPUT);
            }
            void loop() {
                if (Serial.available() > 0) {
                    String msg = Serial.readStringUntil('\n');
                    if (msg == "ON") {
                        digitalWrite(13, HIGH);
                        Serial.println(msg);
                    }
                }
            }
        "#;
        let mut sim = UnoSim::new(code).unwrap();
        for &b in b"ON\n" {
            sim.uart_receive_byte(0, b, 9600);
        }
        sim.step(1.0);
        assert!(sim.led_l());
        assert_eq!(sim.serial_log.last().map(|(s, _)| s.as_str()), Some("ON"));

        let code_int = r#"
            void setup() { Serial.begin(9600); pinMode(13, OUTPUT); }
            void loop() {
                if (Serial.available() > 0) {
                    int v = Serial.parseInt();
                    if (v == 42) { digitalWrite(13, HIGH); }
                }
            }
        "#;
        let mut sim2 = UnoSim::new(code_int).unwrap();
        for &b in b"42\n" {
            sim2.uart_receive_byte(0, b, 9600);
        }
        sim2.step(1.0);
        assert!(sim2.led_l());
    }

    #[test]
    fn receiver_with_c_cast_global_string_trim_and_starts_with_works() {
        let code = r#"
            String incomingLine = "";

            void setup() {
              pinMode(LED_BUILTIN, OUTPUT);
              Serial.begin(115200);
            }

            void loop() {
              while (Serial.available() > 0) {
                char c = (char)Serial.read();
                if (c == '\n') {
                  incomingLine.trim();
                  if (incomingLine.startsWith("CMD:")) {
                    digitalWrite(LED_BUILTIN, HIGH);
                    delay(100);
                    digitalWrite(LED_BUILTIN, LOW);
                    Serial.print("ACK:");
                    Serial.println(incomingLine);
                  }
                  incomingLine = "";
                } else {
                  incomingLine += c;
                }
              }
            }
        "#;
        let mut sim = UnoSim::new(code).unwrap();
        for &b in b"CMD:TEST\r\n" {
            sim.uart_receive_byte(0, b, 115200);
        }
        sim.step(1.0);
        assert!(sim.led_l(), "LED_BUILTIN should turn HIGH during delay(100)");
        sim.step(120.0);
        assert!(!sim.led_l(), "LED_BUILTIN should turn LOW after delay(100)");
        assert_eq!(sim.serial_log.last().map(|(s, _)| s.as_str()), Some("ACK:CMD:TEST"));
    }

    #[test]
    fn servo_and_pulse_in_work() {
        let code = r#"
            #include <Servo.h>
            Servo s;
            long dur = 0;
            void setup() {
                s.attach(9);
                s.write(180);
                pinMode(7, OUTPUT);
                pinMode(6, INPUT);
            }
            void loop() {
                digitalWrite(7, HIGH);
                dur = pulseIn(6, HIGH);
            }
        "#;
        let mut sim = UnoSim::new(code).unwrap();
        assert_eq!(sim.servos.len(), 1);
        assert_eq!(sim.pin_servo_us[9], Some(2400.0));
        sim.pin_pulse_in_us[6] = Some(1470.0);
        sim.step(1.0);
        assert!(sim.pin_trig_seen[7]);
        assert_eq!(sim.vars.get("dur").copied(), Some(1470.0));
    }
}
