//! Bộ mô phỏng SystemVerilog thuần Rust (dùng khi máy không có WSL/Verilator).
use crate::hdl::{parse_ports, Port, Res};
use std::collections::HashMap;

#[derive(Debug, Clone)]
enum Expr {
    Lit(u64, u32),
    Var(String),
    Index(Box<Expr>, Box<Expr>),
    Slice(Box<Expr>, Box<Expr>, Box<Expr>),
    Concat(Vec<Expr>),
    Repeat(Box<Expr>, Box<Expr>),
    Unary(&'static str, Box<Expr>),
    Binary(&'static str, Box<Expr>, Box<Expr>),
    Ternary(Box<Expr>, Box<Expr>, Box<Expr>),
}

#[derive(Debug, Clone)]
struct Lhs {
    name: String,
    hi: Option<Expr>,
    lo: Option<Expr>,
}

#[derive(Debug, Clone)]
enum Stmt {
    Block(Vec<Stmt>),
    Assign(Lhs, Expr, bool),
    If(Expr, Box<Stmt>, Option<Box<Stmt>>),
    Case(Expr, Vec<(Vec<Expr>, Stmt)>, Option<Box<Stmt>>),
}

#[derive(Debug, Clone)]
struct Always {
    clocked: Option<String>,
    body: Stmt,
}

#[derive(Debug, Clone)]
pub struct SvSim {
    pub ports: Vec<Port>,
    widths: HashMap<String, u32>,
    vals: HashMap<String, u64>,
    consts: HashMap<String, u64>,
    conts: Vec<(Lhs, Expr)>,
    always: Vec<Always>,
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

#[derive(Debug, Clone, PartialEq)]
enum Tok {
    Id(String),
    Num(u64, u32),
    Sym(&'static str),
}

fn tokenize(s: &str) -> Vec<Tok> {
    let mut out = vec![];
    let b = s.as_bytes();
    let mut i = 0;
    while i < b.len() {
        if b[i].is_ascii_whitespace() { i += 1; continue; }
        if b[i] == b'\'' && i + 1 < b.len() && (b[i + 1] == b'0' || b[i + 1] == b'1') {
            out.push(Tok::Num(if b[i + 1] == b'1' { u64::MAX } else { 0 }, 64));
            i += 2;
            continue;
        }
        if b[i].is_ascii_digit() {
            let st = i;
            while i < b.len() && (b[i].is_ascii_digit() || b[i] == b'_') { i += 1; }
            let num: String = s[st..i].chars().filter(|&c| c != '_').collect();
            if i < b.len() && b[i] == b'\'' {
                i += 1;
                let w: u32 = num.parse().unwrap_or(32).min(64);
                let base = b.get(i).copied().unwrap_or(b'd').to_ascii_lowercase();
                if i < b.len() { i += 1; }
                let vst = i;
                while i < b.len() && (b[i].is_ascii_hexdigit() || b[i] == b'_' || b[i] == b'x' || b[i] == b'z') { i += 1; }
                let digits: String = s[vst..i].chars().filter(|&c| c != '_').map(|c| if c == 'x' || c == 'z' { '0' } else { c }).collect();
                let r = match base { b'b' => 2, b'o' => 8, b'h' => 16, _ => 10 };
                let v = u64::from_str_radix(if digits.is_empty() { "0" } else { &digits }, r).unwrap_or(0);
                out.push(Tok::Num(v, w));
            } else {
                out.push(Tok::Num(num.parse().unwrap_or(0), 32));
            }
            continue;
        }
        if b[i].is_ascii_alphabetic() || b[i] == b'_' {
            let st = i;
            while i < b.len() && (b[i].is_ascii_alphanumeric() || b[i] == b'_' || b[i] == b'$') { i += 1; }
            out.push(Tok::Id(s[st..i].to_string()));
            continue;
        }
        let two = if i + 1 < b.len() { &s[i..i + 2] } else { "" };
        let sym = match two {
            "<=" => Some("<="), ">=" => Some(">="), "==" => Some("=="), "!=" => Some("!="),
            "&&" => Some("&&"), "||" => Some("||"), "<<" => Some("<<"), ">>" => Some(">>"),
            _ => None,
        };
        if let Some(op) = sym { out.push(Tok::Sym(op)); i += 2; continue; }
        let ch = match b[i] {
            b'(' => "(", b')' => ")", b'[' => "[", b']' => "]", b'{' => "{", b'}' => "}",
            b',' => ",", b';' => ";", b':' => ":", b'?' => "?", b'=' => "=", b'+' => "+",
            b'-' => "-", b'*' => "*", b'/' => "/", b'%' => "%", b'~' => "~", b'!' => "!",
            b'&' => "&", b'|' => "|", b'^' => "^", b'<' => "<", b'>' => ">", b'@' => "@",
            _ => { i += 1; continue; }
        };
        out.push(Tok::Sym(ch));
        i += 1;
    }
    out
}

struct P {
    t: Vec<Tok>,
    i: usize,
}

impl P {
    fn peek(&self) -> Option<&Tok> { self.t.get(self.i) }
    fn next(&mut self) -> Option<Tok> { let r = self.t.get(self.i).cloned(); self.i += 1; r }
    fn eat_sym(&mut self, s: &str) -> bool {
        if matches!(self.peek(), Some(Tok::Sym(x)) if *x == s) { self.i += 1; true } else { false }
    }
    fn eat_id(&mut self, s: &str) -> bool {
        if matches!(self.peek(), Some(Tok::Id(x)) if x == s) { self.i += 1; true } else { false }
    }
    fn expr(&mut self) -> Res<Expr> { self.ternary() }
    fn ternary(&mut self) -> Res<Expr> {
        let c = self.bin(0)?;
        if self.eat_sym("?") {
            let t = self.expr()?;
            if !self.eat_sym(":") { return Err("thiếu ':' trong ? :".into()); }
            let f = self.ternary()?;
            Ok(Expr::Ternary(Box::new(c), Box::new(t), Box::new(f)))
        } else { Ok(c) }
    }
    fn bin(&mut self, p: usize) -> Res<Expr> {
        const LEVELS: &[&[&str]] = &[
            &["||"], &["&&"], &["|"], &["^"], &["&"], &["==", "!="],
            &["<", "<=", ">", ">="], &["<<", ">>"], &["+", "-"], &["*", "/", "%"],
        ];
        if p >= LEVELS.len() { return self.unary(); }
        let mut lhs = self.bin(p + 1)?;
        while let Some(Tok::Sym(op)) = self.peek().cloned() {
            if LEVELS[p].contains(&op) {
                self.i += 1;
                let rhs = self.bin(p + 1)?;
                lhs = Expr::Binary(op, Box::new(lhs), Box::new(rhs));
            } else { break; }
        }
        Ok(lhs)
    }
    fn unary(&mut self) -> Res<Expr> {
        if let Some(Tok::Sym(op)) = self.peek().cloned() {
            if matches!(op, "~" | "!" | "-" | "+" | "&" | "|" | "^") {
                self.i += 1;
                return Ok(Expr::Unary(op, Box::new(self.unary()?)));
            }
        }
        self.postfix()
    }
    fn postfix(&mut self) -> Res<Expr> {
        let mut e = self.primary()?;
        while self.eat_sym("[") {
            let a = self.expr()?;
            if self.eat_sym(":") {
                let b = self.expr()?;
                if !self.eat_sym("]") { return Err("thiếu ']'".into()); }
                e = Expr::Slice(Box::new(e), Box::new(a), Box::new(b));
            } else {
                if !self.eat_sym("]") { return Err("thiếu ']'".into()); }
                e = Expr::Index(Box::new(e), Box::new(a));
            }
        }
        Ok(e)
    }
    fn primary(&mut self) -> Res<Expr> {
        if self.eat_sym("(") {
            let e = self.expr()?;
            if !self.eat_sym(")") { return Err("thiếu ')'".into()); }
            return Ok(e);
        }
        if self.eat_sym("{") {
            let first = self.expr()?;
            if self.eat_sym("{") {
                let inner = self.expr()?;
                if !self.eat_sym("}") || !self.eat_sym("}") { return Err("thiếu '}'".into()); }
                return Ok(Expr::Repeat(Box::new(first), Box::new(inner)));
            }
            let mut items = vec![first];
            while self.eat_sym(",") { items.push(self.expr()?); }
            if !self.eat_sym("}") { return Err("thiếu '}'".into()); }
            return Ok(Expr::Concat(items));
        }
        match self.next() {
            Some(Tok::Num(v, w)) => Ok(Expr::Lit(v, w)),
            Some(Tok::Id(name)) => Ok(Expr::Var(name)),
            other => Err(format!("biểu thức không hợp lệ gần {other:?}")),
        }
    }
    fn lhs(&mut self) -> Res<Lhs> {
        let Some(Tok::Id(name)) = self.next() else { return Err("thiếu tên tín hiệu vế trái".into()); };
        let (mut hi, mut lo) = (None, None);
        if self.eat_sym("[") {
            let a = self.expr()?;
            if self.eat_sym(":") {
                lo = Some(self.expr()?);
            }
            hi = Some(a);
            if !self.eat_sym("]") { return Err("thiếu ']' ở vế trái".into()); }
        }
        Ok(Lhs { name, hi, lo })
    }
    fn stmt(&mut self) -> Res<Stmt> {
        if self.eat_id("begin") {
            let mut v = vec![];
            while !self.eat_id("end") {
                if self.peek().is_none() { return Err("thiếu 'end'".into()); }
                v.push(self.stmt()?);
            }
            return Ok(Stmt::Block(v));
        }
        if self.eat_id("if") {
            if !self.eat_sym("(") { return Err("thiếu '(' sau if".into()); }
            let c = self.expr()?;
            if !self.eat_sym(")") { return Err("thiếu ')' sau if".into()); }
            let t = Box::new(self.stmt()?);
            let e = if self.eat_id("else") { Some(Box::new(self.stmt()?)) } else { None };
            return Ok(Stmt::If(c, t, e));
        }
        if self.eat_id("case") {
            if !self.eat_sym("(") { return Err("thiếu '(' sau case".into()); }
            let sel = self.expr()?;
            if !self.eat_sym(")") { return Err("thiếu ')' sau case".into()); }
            let mut arms = vec![];
            let mut def = None;
            while !self.eat_id("endcase") {
                if self.peek().is_none() { return Err("thiếu 'endcase'".into()); }
                if self.eat_id("default") {
                    let _ = self.eat_sym(":");
                    def = Some(Box::new(self.stmt()?));
                } else {
                    let mut keys = vec![self.expr()?];
                    while self.eat_sym(",") { keys.push(self.expr()?); }
                    if !self.eat_sym(":") { return Err("thiếu ':' trong case".into()); }
                    arms.push((keys, self.stmt()?));
                }
            }
            return Ok(Stmt::Case(sel, arms, def));
        }
        let l = self.lhs()?;
        let nb = if self.eat_sym("<=") { true } else if self.eat_sym("=") { false } else { return Err("thiếu '=' hoặc '<='".into()); };
        let r = self.expr()?;
        let _ = self.eat_sym(";");
        Ok(Stmt::Assign(l, r, nb))
    }
}

fn mask(w: u32) -> u64 { if w >= 64 { u64::MAX } else if w == 0 { 0 } else { (1u64 << w) - 1 } }

impl SvSim {
    pub fn new(src: &str) -> Res<Self> {
        let clean = strip_comments(src);
        let (_, ports) = parse_ports(&clean)?;
        let mut widths = HashMap::new();
        let mut vals = HashMap::new();
        for p in &ports {
            widths.insert(p.name.clone(), p.width);
            vals.insert(p.name.clone(), 0);
        }
        let body_start = clean.find(");").ok_or("thiếu ');'")? + 2;
        let body_end = clean.rfind("endmodule").ok_or("thiếu 'endmodule'")?;
        let mut p = P { t: tokenize(&clean[body_start..body_end]), i: 0 };
        let mut sim = SvSim { ports, widths, vals, consts: HashMap::new(), conts: vec![], always: vec![] };

        while p.peek().is_some() {
            if p.eat_id("assign") {
                let l = p.lhs()?;
                if !p.eat_sym("=") { return Err("thiếu '=' trong assign".into()); }
                let e = p.expr()?;
                let _ = p.eat_sym(";");
                sim.conts.push((l, e));
            } else if p.eat_id("localparam") || p.eat_id("parameter") {
                let _ = p.eat_id("logic") || p.eat_id("int") || p.eat_id("integer");
                if p.eat_sym("[") { while p.peek().is_some() && !p.eat_sym("]") { p.next(); } }
                if let Some(Tok::Id(name)) = p.next() {
                    if p.eat_sym("=") {
                        let (v, _) = sim.eval_expr(&p.expr()?, &sim.vals);
                        sim.consts.insert(name, v);
                    }
                }
                while p.peek().is_some() && !p.eat_sym(";") { p.next(); }
            } else if p.eat_id("logic") || p.eat_id("reg") || p.eat_id("wire") || p.eat_id("int") || p.eat_id("integer") {
                let mut w = 1u32;
                if p.eat_sym("[") {
                    let (hi, _) = sim.eval_expr(&p.expr()?, &sim.vals);
                    if p.eat_sym(":") {
                        let (lo, _) = sim.eval_expr(&p.expr()?, &sim.vals);
                        w = (hi.saturating_sub(lo) + 1) as u32;
                    }
                    let _ = p.eat_sym("]");
                }
                loop {
                    if let Some(Tok::Id(name)) = p.next() {
                        sim.widths.insert(name.clone(), w.min(64));
                        sim.vals.insert(name.clone(), 0);
                        if p.eat_sym("=") {
                            let (v, _) = sim.eval_expr(&p.expr()?, &sim.vals);
                            sim.vals.insert(name, v & mask(w));
                        }
                    }
                    if !p.eat_sym(",") { break; }
                }
                let _ = p.eat_sym(";");
            } else if p.eat_id("always_comb") {
                let body = p.stmt()?;
                sim.always.push(Always { clocked: None, body });
            } else if p.eat_id("always_ff") || p.eat_id("always") {
                let mut clocked = None;
                if p.eat_sym("@") && p.eat_sym("(") {
                    let mut depth = 1usize;
                    let mut toks = vec![];
                    while depth > 0 {
                        match p.next() {
                            Some(Tok::Sym("(")) => depth += 1,
                            Some(Tok::Sym(")")) => depth -= 1,
                            Some(t) => toks.push(t),
                            None => break,
                        }
                    }
                    for w in toks.windows(2) {
                        if let [Tok::Id(k), Tok::Id(clk)] = w {
                            if k == "posedge" || k == "negedge" {
                                clocked = Some(clk.clone());
                                break;
                            }
                        }
                    }
                }
                let body = p.stmt()?;
                sim.always.push(Always { clocked, body });
            } else {
                p.next();
            }
        }
        sim.eval_comb();
        Ok(sim)
    }

    pub fn set(&mut self, name: &str, v: u64) {
        let w = self.widths.get(name).copied().unwrap_or(64);
        self.vals.insert(name.to_string(), v & mask(w));
    }

    pub fn eval_comb(&mut self) {
        for _ in 0..4 {
            let mut next = self.vals.clone();
            for (l, e) in &self.conts {
                let (v, _) = self.eval_expr(e, &next);
                self.write_lhs(l, v, &mut next);
            }
            for al in &self.always {
                if al.clocked.is_none() {
                    let mut nb = next.clone();
                    self.exec(&al.body, &mut next, &mut nb);
                    next = nb;
                }
            }
            if next == self.vals { break; }
            self.vals = next;
        }
    }

    pub fn tick(&mut self, clk: &str, cycles: u64) {
        for _ in 0..cycles {
            let cur = self.vals.clone();
            let mut nb = cur.clone();
            let mut blk = cur.clone();
            for al in &self.always {
                if al.clocked.as_deref() == Some(clk) {
                    self.exec(&al.body, &mut blk, &mut nb);
                }
            }
            self.vals = nb;
            self.eval_comb();
        }
    }

    pub fn outputs(&self) -> HashMap<String, u64> {
        self.ports.iter().filter(|p| !p.is_input)
            .map(|p| (p.name.clone(), self.vals.get(&p.name).copied().unwrap_or(0) & mask(p.width)))
            .collect()
    }

    fn width_of(&self, e: &Expr) -> u32 {
        match e {
            Expr::Lit(_, w) => *w,
            Expr::Var(n) => self.widths.get(n).copied().unwrap_or(32),
            Expr::Index(_, _) => 1,
            Expr::Slice(_, hi, lo) => {
                let (h, _) = self.eval_expr(hi, &self.vals);
                let (l, _) = self.eval_expr(lo, &self.vals);
                (h.saturating_sub(l) + 1).min(64) as u32
            }
            Expr::Concat(v) => v.iter().map(|x| self.width_of(x)).sum::<u32>().min(64),
            Expr::Repeat(n, x) => {
                let (c, _) = self.eval_expr(n, &self.vals);
                ((c as u32) * self.width_of(x)).min(64)
            }
            Expr::Unary(op, _) if matches!(*op, "!" | "&" | "|" | "^") => 1,
            Expr::Unary(_, x) => self.width_of(x),
            Expr::Binary(op, _, _) if matches!(*op, "==" | "!=" | "<" | "<=" | ">" | ">=" | "&&" | "||") => 1,
            Expr::Binary(_, a, b) => self.width_of(a).max(self.width_of(b)),
            Expr::Ternary(_, a, b) => self.width_of(a).max(self.width_of(b)),
        }
    }

    fn eval_expr(&self, e: &Expr, env: &HashMap<String, u64>) -> (u64, u32) {
        match e {
            Expr::Lit(v, w) => (*v & mask(*w), *w),
            Expr::Var(n) => {
                if let Some(&v) = env.get(n) { (v, self.widths.get(n).copied().unwrap_or(32)) }
                else if let Some(&v) = self.consts.get(n) { (v, 32) }
                else { (0, 32) }
            }
            Expr::Index(x, idx) => {
                let (v, _) = self.eval_expr(x, env);
                let (i, _) = self.eval_expr(idx, env);
                ((v >> i.min(63)) & 1, 1)
            }
            Expr::Slice(x, hi, lo) => {
                let (v, _) = self.eval_expr(x, env);
                let (h, _) = self.eval_expr(hi, env);
                let (l, _) = self.eval_expr(lo, env);
                let w = (h.saturating_sub(l) + 1).min(64) as u32;
                ((v >> l.min(63)) & mask(w), w)
            }
            Expr::Concat(items) => {
                let mut acc = 0u64;
                let mut tot = 0u32;
                for it in items {
                    let (v, w) = self.eval_expr(it, env);
                    acc = acc.checked_shl(w).unwrap_or(0) | (v & mask(w));
                    tot = (tot + w).min(64);
                }
                (acc & mask(tot), tot)
            }
            Expr::Repeat(cnt, x) => {
                let (n, _) = self.eval_expr(cnt, env);
                let (v, w) = self.eval_expr(x, env);
                let mut acc = 0u64;
                for _ in 0..n.min(64) {
                    acc = acc.checked_shl(w).unwrap_or(0) | (v & mask(w));
                }
                let tot = ((n as u32) * w).min(64);
                (acc & mask(tot), tot)
            }
            Expr::Unary(op, x) => {
                let (v, w) = self.eval_expr(x, env);
                let r = match *op {
                    "~" => (!v) & mask(w),
                    "!" => (v == 0) as u64,
                    "-" => v.wrapping_neg() & mask(w),
                    "+" => v,
                    "&" => ((v & mask(w)) == mask(w)) as u64,
                    "|" => ((v & mask(w)) != 0) as u64,
                    "^" => ((v & mask(w)).count_ones() % 2) as u64,
                    _ => v,
                };
                (r, self.width_of(e))
            }
            Expr::Binary(op, a, b) => {
                let (x, wx) = self.eval_expr(a, env);
                let (y, wy) = self.eval_expr(b, env);
                let w = wx.max(wy);
                let r = match *op {
                    "+" => x.wrapping_add(y) & mask(w),
                    "-" => x.wrapping_sub(y) & mask(w),
                    "*" => x.wrapping_mul(y) & mask(w),
                    "/" => if y == 0 { 0 } else { x / y },
                    "%" => if y == 0 { 0 } else { x % y },
                    "<<" => x.checked_shl(y as u32).unwrap_or(0) & mask(w),
                    ">>" => x.checked_shr(y as u32).unwrap_or(0),
                    "&" => (x & y) & mask(w),
                    "|" => (x | y) & mask(w),
                    "^" => (x ^ y) & mask(w),
                    "==" => (x == y) as u64,
                    "!=" => (x != y) as u64,
                    "<" => (x < y) as u64,
                    "<=" => (x <= y) as u64,
                    ">" => (x > y) as u64,
                    ">=" => (x >= y) as u64,
                    "&&" => (x != 0 && y != 0) as u64,
                    "||" => (x != 0 || y != 0) as u64,
                    _ => 0,
                };
                (r, self.width_of(e))
            }
            Expr::Ternary(c, t, f) => {
                let (cv, _) = self.eval_expr(c, env);
                if cv != 0 { self.eval_expr(t, env) } else { self.eval_expr(f, env) }
            }
        }
    }

    fn write_lhs(&self, l: &Lhs, val: u64, env: &mut HashMap<String, u64>) {
        let w = self.widths.get(&l.name).copied().unwrap_or(64);
        let cur = env.get(&l.name).copied().unwrap_or(0);
        let next = match (&l.hi, &l.lo) {
            (None, _) => val & mask(w),
            (Some(hi), None) => {
                let (i, _) = self.eval_expr(hi, env);
                let i = i.min(63);
                (cur & !(1u64 << i)) | ((val & 1) << i)
            }
            (Some(hi), Some(lo)) => {
                let (h, _) = self.eval_expr(hi, env);
                let (lo, _) = self.eval_expr(lo, env);
                let sw = (h.saturating_sub(lo) + 1).min(64) as u32;
                let m = mask(sw) << lo.min(63);
                (cur & !m) | ((val & mask(sw)) << lo.min(63))
            }
        };
        env.insert(l.name.clone(), next & mask(w));
    }

    fn exec(&self, s: &Stmt, blk: &mut HashMap<String, u64>, nb: &mut HashMap<String, u64>) {
        match s {
            Stmt::Block(v) => for st in v { self.exec(st, blk, nb); },
            Stmt::Assign(l, e, is_nb) => {
                let (v, _) = self.eval_expr(e, blk);
                if *is_nb { self.write_lhs(l, v, nb); } else { self.write_lhs(l, v, blk); self.write_lhs(l, v, nb); }
            }
            Stmt::If(c, t, e) => {
                let (v, _) = self.eval_expr(c, blk);
                if v != 0 { self.exec(t, blk, nb); } else if let Some(el) = e { self.exec(el, blk, nb); }
            }
            Stmt::Case(sel, arms, def) => {
                let (v, _) = self.eval_expr(sel, blk);
                for (keys, st) in arms {
                    if keys.iter().any(|k| self.eval_expr(k, blk).0 == v) {
                        self.exec(st, blk, nb);
                        return;
                    }
                }
                if let Some(d) = def { self.exec(d, blk, nb); }
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn runs_de10_template() {
        let code = "module top(input logic CLOCK_50, input logic [9:0] SW, input logic [3:0] KEY, output logic [9:0] LEDR, inout logic [35:0] GPIO); assign LEDR = SW; assign GPIO[0] = SW[0]; endmodule";
        let mut s = SvSim::new(code).unwrap();
        s.set("SW", 0b10101);
        s.eval_comb();
        let o = s.outputs();
        assert_eq!(o["LEDR"], 0b10101);
        assert_eq!(o["GPIO"] & 1, 1);
    }

    #[test]
    fn runs_counter() {
        let code = "module top(input logic CLOCK_50, output logic [3:0] LEDR); always_ff @(posedge CLOCK_50) LEDR <= LEDR + 4'd1; endmodule";
        let mut s = SvSim::new(code).unwrap();
        s.tick("CLOCK_50", 5);
        assert_eq!(s.outputs()["LEDR"], 5);
    }
}
