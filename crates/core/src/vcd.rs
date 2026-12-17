//! Đọc file VCD (do Verilator ghi) để vẽ dạng sóng.
use std::collections::HashMap;

#[derive(Debug, Clone, Copy, PartialEq)]
pub enum Val {
    Known(u64),
    Unknown, // chứa x hoặc z
}

#[derive(Debug, Clone)]
pub struct Signal {
    pub name: String, // đường dẫn phân cấp, vd "TOP.top.dut.counter"
    pub width: u32,
    pub changes: Vec<(u64, Val)>, // (thời gian, giá trị), tăng dần theo thời gian
}

#[derive(Debug, Default, Clone)]
pub struct Vcd {
    pub signals: Vec<Signal>,
    pub end_time: u64,
}

impl Vcd {
    pub fn parse(text: &str) -> Result<Vcd, String> {
        let mut scope: Vec<String> = vec![];
        let mut ids: HashMap<String, Vec<usize>> = HashMap::new(); // id VCD -> chỉ số tín hiệu (có thể trùng id)
        let mut v = Vcd::default();
        let mut t = 0u64;
        let mut in_defs = true;
        let mut toks = text.split_whitespace();
        while let Some(tok) = toks.next() {
            if in_defs {
                match tok {
                    "$scope" => {
                        toks.next(); // kiểu (module...)
                        scope.push(toks.next().unwrap_or("?").to_string());
                    }
                    "$upscope" => {
                        scope.pop();
                    }
                    "$var" => {
                        toks.next(); // wire/reg
                        let width: u32 = toks.next().and_then(|w| w.parse().ok()).ok_or("VCD: thiếu độ rộng")?;
                        let id = toks.next().ok_or("VCD: thiếu id")?.to_string();
                        let name = toks.next().ok_or("VCD: thiếu tên")?;
                        let full = format!("{}.{}", scope.join("."), name);
                        ids.entry(id).or_default().push(v.signals.len());
                        v.signals.push(Signal { name: full, width, changes: vec![] });
                    }
                    "$enddefinitions" => in_defs = false,
                    _ => {}
                }
                continue;
            }
            if let Some(ts) = tok.strip_prefix('#') {
                t = ts.parse().map_err(|_| format!("VCD: thời gian sai '{tok}'"))?;
                v.end_time = v.end_time.max(t);
            } else if tok.starts_with('$') {
                // $dumpvars... $end: bỏ qua
            } else if let Some(bits) = tok.strip_prefix('b') {
                let id = toks.next().ok_or("VCD: vector thiếu id")?;
                let val = parse_bits(bits);
                for &i in ids.get(id).into_iter().flatten() {
                    v.signals[i].changes.push((t, val));
                }
            } else if let Some(c) = tok.chars().next() {
                if matches!(c, '0' | '1' | 'x' | 'X' | 'z' | 'Z') {
                    let val = parse_bits(&tok[..1]);
                    for &i in ids.get(&tok[1..]).into_iter().flatten() {
                        v.signals[i].changes.push((t, val));
                    }
                }
            }
        }
        Ok(v)
    }

    /// Tìm tín hiệu theo hậu tố tên (vd "dut.counter" hoặc "counter").
    pub fn find(&self, suffix: &str) -> Option<&Signal> {
        self.signals.iter().find(|s| s.name == suffix || s.name.ends_with(&format!(".{suffix}")))
    }
}

fn parse_bits(b: &str) -> Val {
    if b.chars().any(|c| matches!(c, 'x' | 'X' | 'z' | 'Z')) {
        return Val::Unknown;
    }
    Val::Known(u64::from_str_radix(b, 2).unwrap_or(0))
}

impl Signal {
    /// Giá trị tại thời điểm t (giá trị của lần đổi gần nhất <= t).
    pub fn at(&self, t: u64) -> Option<Val> {
        match self.changes.binary_search_by(|(ct, _)| ct.cmp(&t)) {
            Ok(i) => Some(self.changes[i].1),
            Err(0) => None,
            Err(i) => Some(self.changes[i - 1].1),
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn parse_small() {
        let s = "$scope module TOP $end $var wire 1 ! clk $end $var wire 4 \" cnt [3:0] $end $upscope $end $enddefinitions $end\n#0\n0!\nb0000 \"\n#5\n1!\n#10\nb0101 \"\nbx \"\n";
        let v = Vcd::parse(s).unwrap();
        let cnt = v.find("cnt").unwrap();
        assert_eq!(cnt.width, 4);
        assert_eq!(cnt.at(0), Some(Val::Known(0)));
        assert_eq!(cnt.at(9), Some(Val::Known(0)));
        assert_eq!(cnt.at(10), Some(Val::Unknown));
        assert_eq!(v.find("clk").unwrap().at(5), Some(Val::Known(1)));
        assert_eq!(v.end_time, 10);
    }
}
