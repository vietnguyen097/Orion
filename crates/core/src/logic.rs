//! Logic 4 mức (0/1/X/Z) và bộ đọc/tính biểu thức Boolean dùng trong dữ liệu IC.
use std::collections::HashMap;

#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum Logic {
    L0,
    L1,
    X, // không xác định (thả nổi, xung đột, chưa khởi tạo)
    Z, // trở kháng cao (không lái)
}
use Logic::*;

impl Logic {
    pub fn from_bool(b: bool) -> Logic {
        if b { L1 } else { L0 }
    }
    pub fn to_bool(self) -> Option<bool> {
        match self {
            L0 => Some(false),
            L1 => Some(true),
            _ => None,
        }
    }
    pub fn is_known(self) -> bool {
        matches!(self, L0 | L1)
    }
    pub fn not(self) -> Logic {
        match self {
            L0 => L1,
            L1 => L0,
            _ => X,
        }
    }
    /// 0 là phần tử "nuốt": 0 & X = 0.
    pub fn and(self, o: Logic) -> Logic {
        match (self, o) {
            (L0, _) | (_, L0) => L0,
            (L1, L1) => L1,
            _ => X,
        }
    }
    /// 1 là phần tử "nuốt": 1 | X = 1.
    pub fn or(self, o: Logic) -> Logic {
        match (self, o) {
            (L1, _) | (_, L1) => L1,
            (L0, L0) => L0,
            _ => X,
        }
    }
    pub fn xor(self, o: Logic) -> Logic {
        match (self, o) {
            (L0, L0) | (L1, L1) => L0,
            (L0, L1) | (L1, L0) => L1,
            _ => X,
        }
    }
    pub fn ch(self) -> char {
        match self {
            L0 => '0',
            L1 => '1',
            X => 'x',
            Z => 'z',
        }
    }
}

/// Cây biểu thức. Cú pháp: `!` > `&` > `^` > `|`, ngoặc `()`, hằng `0`/`1`, tên chân (chữ, số, `_`).
#[derive(Debug, Clone, PartialEq)]
pub enum Expr {
    Const(Logic),
    Var(String),
    Not(Box<Expr>),
    And(Box<Expr>, Box<Expr>),
    Or(Box<Expr>, Box<Expr>),
    Xor(Box<Expr>, Box<Expr>),
}

impl Expr {
    pub fn parse(src: &str) -> Result<Expr, String> {
        let toks = lex(src)?;
        let mut p = Parser { t: &toks, i: 0 };
        let e = p.or()?;
        if p.i != toks.len() {
            return Err(format!("thừa ký tự sau biểu thức: '{src}'"));
        }
        Ok(e)
    }

    pub fn eval(&self, get: &dyn Fn(&str) -> Logic) -> Logic {
        match self {
            Expr::Const(c) => *c,
            Expr::Var(v) => get(v),
            Expr::Not(a) => a.eval(get).not(),
            Expr::And(a, b) => a.eval(get).and(b.eval(get)),
            Expr::Or(a, b) => a.eval(get).or(b.eval(get)),
            Expr::Xor(a, b) => a.eval(get).xor(b.eval(get)),
        }
    }

    pub fn vars(&self, out: &mut Vec<String>) {
        match self {
            Expr::Var(v) => {
                if !out.contains(v) {
                    out.push(v.clone())
                }
            }
            Expr::Const(_) => {}
            Expr::Not(a) => a.vars(out),
            Expr::And(a, b) | Expr::Or(a, b) | Expr::Xor(a, b) => {
                a.vars(out);
                b.vars(out)
            }
        }
    }

    /// Tính nhanh với giá trị bool cho các biến cho trước.
    pub fn eval_bool(&self, vals: &HashMap<String, bool>) -> Option<bool> {
        self.eval(&|n| vals.get(n).map(|b| Logic::from_bool(*b)).unwrap_or(X)).to_bool()
    }
}

#[derive(Debug, Clone, PartialEq)]
enum Tok {
    Not,
    And,
    Or,
    Xor,
    LP,
    RP,
    Id(String),
}

fn lex(s: &str) -> Result<Vec<Tok>, String> {
    let mut v = vec![];
    let cs: Vec<char> = s.chars().collect();
    let mut i = 0;
    while i < cs.len() {
        let c = cs[i];
        match c {
            ' ' | '\t' | '\n' => {}
            '!' | '~' => v.push(Tok::Not),
            '&' => v.push(Tok::And),
            '|' | '+' => v.push(Tok::Or),
            '^' => v.push(Tok::Xor),
            '(' => v.push(Tok::LP),
            ')' => v.push(Tok::RP),
            c if c.is_alphanumeric() || c == '_' => {
                let st = i;
                while i + 1 < cs.len() && (cs[i + 1].is_alphanumeric() || cs[i + 1] == '_') {
                    i += 1;
                }
                v.push(Tok::Id(cs[st..=i].iter().collect()));
            }
            _ => return Err(format!("ký tự lạ '{c}' trong biểu thức '{s}'")),
        }
        i += 1;
    }
    Ok(v)
}

struct Parser<'a> {
    t: &'a [Tok],
    i: usize,
}

impl Parser<'_> {
    fn peek(&self) -> Option<&Tok> {
        self.t.get(self.i)
    }
    fn or(&mut self) -> Result<Expr, String> {
        let mut l = self.xor()?;
        while self.peek() == Some(&Tok::Or) {
            self.i += 1;
            l = Expr::Or(Box::new(l), Box::new(self.xor()?));
        }
        Ok(l)
    }
    fn xor(&mut self) -> Result<Expr, String> {
        let mut l = self.and()?;
        while self.peek() == Some(&Tok::Xor) {
            self.i += 1;
            l = Expr::Xor(Box::new(l), Box::new(self.and()?));
        }
        Ok(l)
    }
    fn and(&mut self) -> Result<Expr, String> {
        let mut l = self.not()?;
        while self.peek() == Some(&Tok::And) {
            self.i += 1;
            l = Expr::And(Box::new(l), Box::new(self.not()?));
        }
        Ok(l)
    }
    fn not(&mut self) -> Result<Expr, String> {
        if self.peek() == Some(&Tok::Not) {
            self.i += 1;
            return Ok(Expr::Not(Box::new(self.not()?)));
        }
        self.atom()
    }
    fn atom(&mut self) -> Result<Expr, String> {
        match self.t.get(self.i).cloned() {
            Some(Tok::LP) => {
                self.i += 1;
                let e = self.or()?;
                if self.peek() != Some(&Tok::RP) {
                    return Err("thiếu ')'".into());
                }
                self.i += 1;
                Ok(e)
            }
            Some(Tok::Id(s)) => {
                self.i += 1;
                Ok(match s.as_str() {
                    "0" => Expr::Const(L0),
                    "1" => Expr::Const(L1),
                    _ => Expr::Var(s),
                })
            }
            t => Err(format!("biểu thức sai gần {t:?}")),
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn ev(s: &str, vars: &[(&str, Logic)]) -> Logic {
        let m: HashMap<_, _> = vars.iter().cloned().collect();
        Expr::parse(s).unwrap().eval(&|n| *m.get(n).unwrap_or(&X))
    }

    #[test]
    fn precedence_and_names() {
        // ! > & > ^ > |
        assert_eq!(ev("1 | 0 & 0", &[]), L1);
        assert_eq!(ev("!1A & 1B", &[("1A", L0), ("1B", L1)]), L1);
        assert_eq!(ev("1 ^ 1 | 1", &[]), L1);
        assert_eq!(ev("!(a & b)", &[("a", L1), ("b", L1)]), L0);
    }

    #[test]
    fn four_valued_dominance() {
        assert_eq!(L0.and(X), L0); // 0 nuốt X
        assert_eq!(L1.or(X), L1);
        assert_eq!(L1.and(X), X);
        assert_eq!(L0.xor(X), X);
        assert_eq!(Z.not(), X);
    }

    #[test]
    fn syntax_errors() {
        assert!(Expr::parse("a &").is_err());
        assert!(Expr::parse("(a").is_err());
        assert!(Expr::parse("a $ b").is_err());
    }
}
