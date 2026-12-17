//! Hướng dẫn lắp mạch từng bước: so mạch của sinh viên với mạch mẫu đã kiểm (data/labs/builds/*.json), chỉ ra linh kiện/dây
//! tiếp theo cần lắp (mô tả bằng lời + vòng sáng trên breadboard) và có thể đặt giúp.
use std::collections::HashMap;
use orion_core::breadboard::*;
use orion_core::ic::IcLib;

/// Nút điện của một lỗ: các lỗ cùng nút thì nối sẵn với nhau (cùng một dải 5 lỗ, cùng ray).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum Node {
    Strip(u8, bool),
    Rail(u8),
    De2(u8, u8),
}

pub fn node(h: Hole) -> Node {
    match h.as_local() {
        Hole::Main { col, row } => Node::Strip(col, row < 5),
        Hole::Rail { rail, .. } => Node::Rail(rail),
        Hole::De2 { bank, pin } => Node::De2(bank, pin),
        Hole::Arduino { board, pin } => Node::De2(2 + board, pin),
        Hole::L298n { board, pin } => Node::De2(10 + board, pin),
        Hole::Motor { board, pin } => Node::De2(18 + board, pin),
        Hole::Servo { board, pin } => Node::De2(50 + board, pin),
        Hole::Hcsr04 { board, pin } => Node::De2(58 + board, pin),
        Hole::Scope { board, pin } => Node::De2(26 + board, pin),
        Hole::Supply { board, pin } => Node::De2(34 + board, pin),
        Hole::Gen { board, pin } => Node::De2(42 + board, pin),
        Hole::Vom { board, pin } => Node::De2(66 + board, pin),
        Hole::ExtMain { .. } | Hole::ExtRail { .. } | Hole::Free { .. } => unreachable!(),
    }
}

fn pair(a: Hole, b: Hole) -> (Node, Node) {
    let (x, y) = (node(a), node(b));
    let k = |n: Node| format!("{n:?}");
    if k(x) <= k(y) {
        (x, y)
    } else {
        (y, x)
    }
}

/// Hai linh kiện "giống nhau" nếu cùng loại và cùng nối vào các nút như nhau (không phân biệt lỗ cụ thể trong cùng dải, màu dây).
pub fn same(a: &Placed, b: &Placed) -> bool {
    use Placed::*;
    match (a, b) {
        (Wire { a: a1, b: b1, .. }, Wire { a: a2, b: b2, .. }) => pair(*a1, *b1) == pair(*a2, *b2),
        (Resistor { a: a1, b: b1, ohms: o1 }, Resistor { a: a2, b: b2, ohms: o2 }) => pair(*a1, *b1) == pair(*a2, *b2) && o1 == o2,
        (Capacitor { a: a1, b: b1, farads: f1, polarized: p1 }, Capacitor { a: a2, b: b2, farads: f2, polarized: p2 }) => {
            p1 == p2 && (f1 - f2).abs() <= f1.abs().max(f2.abs()) * 1e-6 && if *p1 {
                node(*a1) == node(*a2) && node(*b1) == node(*b2)
            } else {
                pair(*a1, *b1) == pair(*a2, *b2)
            }
        }
        (Led { anode: a1, cathode: c1, .. }, Led { anode: a2, cathode: c2, .. }) => node(*a1) == node(*a2) && node(*c1) == node(*c2),
        (Ic { kind: k1, col: c1, flip: f1 }, Ic { kind: k2, col: c2, flip: f2 }) => k1 == k2 && c1 == c2 && f1 == f2,
        (Dip { positions: p1, col: c1, flip: f1, .. }, Dip { positions: p2, col: c2, flip: f2, .. }) => p1 == p2 && c1 == c2 && f1 == f2,
        (Supply { plus: p1, minus: m1, volts: v1, .. }, Supply { plus: p2, minus: m2, volts: v2, .. }) => node(*p1) == node(*p2) && node(*m1) == node(*m2) && (v1 - v2).abs() < 1e-6,
        (
            Generator { out: o1, gnd: g1, freq: f1, vpp: v1, offset: d1, on: on1, .. },
            Generator { out: o2, gnd: g2, freq: f2, vpp: v2, offset: d2, on: on2, .. },
        ) => node(*o1) == node(*o2) && node(*g1) == node(*g2)
            && (f1 - f2).abs() < 1e-6 && (v1 - v2).abs() < 1e-6
            && (d1 - d2).abs() < 1e-6 && on1 == on2,
        (SevenSeg { col: c1, .. }, SevenSeg { col: c2, .. }) => c1 == c2,
        (Pot { col: c1, row: r1, .. }, Pot { col: c2, row: r2, .. }) => c1 == c2 && r1 == r2,
        (Lcd { col: c1, row: r1, size: s1, .. }, Lcd { col: c2, row: r2, size: s2, .. }) => c1 == c2 && r1 == r2 && s1 == s2,
        (Button { col: c1, .. }, Button { col: c2, .. }) => c1 == c2,
        _ => false,
    }
}

/// Chỉ số các linh kiện của mạch mẫu mà sinh viên chưa lắp (giữ thứ tự lắp của mạch mẫu).
pub fn missing(reference: &Board, student: &Board) -> Vec<usize> {
    let mut used = vec![false; student.parts.len()];
    let mut out = vec![];
    for (i, rp) in reference.parts.iter().enumerate() {
        let hit = student.parts.iter().enumerate().position(|(j, sp)| !used[j] && same(rp, sp));
        match hit {
            Some(j) => used[j] = true,
            None => out.push(i),
        }
    }
    out
}

/// Số linh kiện của sinh viên không có trong mạch mẫu (có thể là lắp thừa hoặc sai).
pub fn extras(reference: &Board, student: &Board) -> usize {
    let mut used = vec![false; reference.parts.len()];
    let mut n = 0;
    for sp in &student.parts {
        if matches!(sp, Placed::Probe { .. }) {
            continue;
        }
        match reference.parts.iter().enumerate().position(|(j, rp)| !used[j] && same(rp, sp)) {
            Some(j) => used[j] = true,
            None => n += 1,
        }
    }
    n
}

/// Tên dễ hiểu của một lỗ trong ngữ cảnh mạch mẫu: chân IC (U1 chân 3), ray nguồn, hoặc tên lỗ.
pub struct Namer {
    pins: HashMap<Node, String>,
}

impl Namer {
    pub fn new(reference: &Board, lib: &IcLib) -> Namer {
        let mut pins = HashMap::new();
        let mut k = 0;
        for p in &reference.parts {
            if let Placed::Ic { kind, col, flip } = p {
                k += 1;
                if let Some(def) = lib.get(kind) {
                    let n = def.n_pins();
                    for pin in 1..=n {
                        pins.insert(node(dip_pin_hole(n, *col, *flip, pin)), format!("chân {pin} của U{k} ({kind})"));
                    }
                }
            }
        }
        Namer { pins }
    }

    pub fn hole(&self, h: Hole) -> String {
        if let Some(s) = self.pins.get(&node(h)) {
            return format!("{s} [{}]", h.name());
        }
        match h {
            Hole::Rail { rail, .. } => format!("ray {} {}", if rail % 2 == 0 { "+ (5 V)" } else { "− (GND)" }, if rail < 2 { "trên" } else { "dưới" }),
            _ => h.name(),
        }
    }
}

/// Câu hướng dẫn cho một linh kiện của mạch mẫu.
pub fn describe(p: &Placed, nm: &Namer) -> String {
    match p {
        Placed::Wire { a, b, .. } => format!("Nối dây từ {} tới {}.", nm.hole(*a), nm.hole(*b)),
        Placed::Resistor { a, b, ohms } => format!("Cắm điện trở {} từ {} tới {}.", fmt_ohm(*ohms), nm.hole(*a), nm.hole(*b)),
        Placed::Capacitor { a, b, farads, polarized } => {
            let u_val = *farads * 1e6;
            let val = if *farads >= 1e-6 { format!("{u_val:.2} µF") } else { format!("{:.0} nF", *farads * 1e9) };
            if *polarized {
                format!("Cắm tụ phân cực {val}: cực (+) ở {}, cực (−) ở {}.", nm.hole(*a), nm.hole(*b))
            } else {
                format!("Cắm tụ không phân cực {val} từ {} tới {}.", nm.hole(*a), nm.hole(*b))
            }
        }
        Placed::Led { anode, cathode, color } => format!("Cắm LED {color:?}: chân dài (anode) ở {}, chân ngắn (cathode) ở {}.", nm.hole(*anode), nm.hole(*cathode)),
        Placed::Diode { anode, cathode, vz, .. } => {
            let kind = match vz {
                Some(v) => format!("Diode Zener {v:.1} V"),
                None => "Diode thường".into(),
            };
            format!("Cắm {kind}: anode ở {}, cathode (vạch) ở {}.", nm.hole(*anode), nm.hole(*cathode))
        }
        Placed::Ic { kind, col, .. } => format!("Cắm IC {kind} vắt qua rãnh giữa, chân 1 ở cột {} (khía quay sang trái).", col + 1),
        Placed::Dip { positions, col, .. } => format!("Cắm DIP switch {positions} vị trí, bắt đầu ở cột {}.", col + 1),
        Placed::Supply { plus, minus, volts, .. } => format!("Đặt nguồn {volts} V: cực + vào {}, cực − vào {}, rồi bật nguồn.", nm.hole(*plus), nm.hole(*minus)),
        Placed::Generator { out, gnd, freq, vpp, .. } => format!("Máy phát xung {freq} Hz, {vpp} Vpp: đầu ra vào {}, mass vào {}.", nm.hole(*out), nm.hole(*gnd)),
        Placed::SevenSeg { col, common_anode, .. } => {
            let kind = if *common_anode { "anode chung" } else { "cathode chung" };
            format!("Cắm LED 7 đoạn 5161BS ({kind}) bắt đầu ở cột {}.", col + 1)
        }
        Placed::Pot { col, .. } => format!("Cắm biến trở 3 chân ở cột {}.", col + 1),
        Placed::Lcd { col, size, .. } => format!("Cắm module {} (16 chân liền nhau) bắt đầu ở cột {}.", size.label(), col + 1),
        Placed::LcdI2c { col, addr, size, .. } => format!("Cắm module {} I2C (địa chỉ 0x{addr:02X}) bắt đầu ở cột {}.", size.label(), col + 1),
        Placed::Bjt { col, pnp, .. } => {
            let name = if *pnp { "BD140 (PNP)" } else { "BD139 (NPN)" };
            format!("Cắm transistor {name} (chân E-C-B) bắt đầu ở cột {}.", col + 1)
        }
        Placed::Button { col, .. } => format!("Cắm nút bấm vắt qua rãnh giữa ở cột {}.", col + 1),
        Placed::Probe { .. } => "Gắn đầu đo.".into(),
    }
}

fn fmt_ohm(o: f64) -> String {
    if o >= 1000.0 {
        format!("{} kΩ", o / 1000.0)
    } else {
        format!("{o} Ω")
    }
}

/// Các lỗ cùng nút điện với `h` (để thử lỗ khác khi lỗ mẫu đã bị chiếm).
fn alts(h: Hole) -> Vec<Hole> {
    match h {
        Hole::Main { col, row } => (if row < 5 { 0..5u8 } else { 5..10u8 }).map(|r| Hole::Main { col, row: r }).collect(),
        Hole::Rail { rail, .. } => (0..50u8).map(|idx| Hole::Rail { rail, idx }).collect(),
        Hole::De2 { .. } | Hole::Arduino { .. } | Hole::L298n { .. } | Hole::Motor { .. } | Hole::Servo { .. } | Hole::Hcsr04 { .. } | Hole::Scope { .. } | Hole::Supply { .. } | Hole::Gen { .. } | Hole::Vom { .. } | Hole::Free { .. } => vec![h],
        Hole::ExtMain { board, col, row } => (if row < 5 { 0..5u8 } else { 5..10u8 }).map(|r| Hole::ExtMain { board, col, row: r }).collect(),
        Hole::ExtRail { board, rail, .. } => (0..50u8).map(|idx| Hole::ExtRail { board, rail, idx }).collect(),
    }
}

/// Đặt giúp một linh kiện của mạch mẫu; nếu lỗ mẫu đã bận thì dùng lỗ khác cùng nút.
pub fn place(board: &mut Board, p: &Placed, lib: &IcLib) -> Result<(), String> {
    if board.add(p.clone(), lib).is_ok() {
        return Ok(());
    }
    let mut last = String::new();
    let tries: Vec<Placed> = match p {
        Placed::Wire { a, b, color, bends } => alts(*a).into_iter().flat_map(|x| alts(*b).into_iter().map(move |y| Placed::Wire { a: x, b: y, color: *color, bends: bends.clone() })).collect(),
        Placed::Resistor { a, b, ohms } => alts(*a).into_iter().flat_map(|x| alts(*b).into_iter().map(move |y| Placed::Resistor { a: x, b: y, ohms: *ohms })).collect(),
        Placed::Capacitor { a, b, farads, polarized } => alts(*a).into_iter().flat_map(|x| alts(*b).into_iter().map(move |y| Placed::Capacitor { a: x, b: y, farads: *farads, polarized: *polarized })).collect(),
        Placed::Led { anode, cathode, color } => alts(*anode).into_iter().flat_map(|x| alts(*cathode).into_iter().map(move |y| Placed::Led { anode: x, cathode: y, color: *color })).collect(),
        Placed::Diode { anode, cathode, vf, vz } => alts(*anode).into_iter().flat_map(|x| alts(*cathode).into_iter().map(move |y| Placed::Diode { anode: x, cathode: y, vf: *vf, vz: *vz })).collect(),
        _ => vec![],
    };
    for t in tries {
        match board.add(t, lib) {
            Ok(_) => return Ok(()),
            Err(e) => last = e,
        }
    }
    if last.is_empty() {
        board.add(p.clone(), lib).map(|_| ())
    } else {
        Err(last)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn ref_board() -> Option<Board> {
        let p = orion_core::wsl::repo_root().join("data/labs/builds/lab1_tn1_basic.json");
        serde_json::from_str(&std::fs::read_to_string(p).ok()?).ok()
    }

    #[test]
    fn empty_board_misses_everything_and_placing_all_completes() {
        let Some(r) = ref_board() else { return };
        let lib = IcLib::load_default().unwrap();
        let mut s = Board::default();
        assert_eq!(missing(&r, &s).len(), r.parts.len());
        for i in 0..r.parts.len() {
            place(&mut s, &r.parts[i], &lib).unwrap();
        }
        assert!(missing(&r, &s).is_empty());
        assert_eq!(extras(&r, &s), 0);
        // gỡ một dây thì phải báo thiếu đúng một linh kiện
        let w = s.parts.iter().position(|p| matches!(p, Placed::Wire { .. })).unwrap();
        s.remove(w);
        assert_eq!(missing(&r, &s).len(), 1);
    }

    #[test]
    fn describes_wires_with_ic_pin_names() {
        let Some(r) = ref_board() else { return };
        let lib = IcLib::load_default().unwrap();
        let nm = Namer::new(&r, &lib);
        let text: Vec<String> = r.parts.iter().map(|p| describe(p, &nm)).collect();
        assert!(text.iter().any(|t| t.contains("chân 1 của U1 (74LS04)")), "{text:?}");
    }
}

#[cfg(test)]
mod generator_tests {
    use super::*;

    #[test]
    fn generator_matches_terminals_and_all_settings() {
        let generator = |freq, vpp, offset, on| Placed::Generator {
            out: Hole::Rail { rail: 0, idx: 0 },
            gnd: Hole::Rail { rail: 1, idx: 0 },
            freq, vpp, offset, on, wave: 0,
        };
        let reference = generator(1000.0, 5.0, 2.5, true);
        assert!(same(&reference, &reference));
        for other in [
            generator(200.0, 5.0, 2.5, true),
            generator(1000.0, 4.0, 2.5, true),
            generator(1000.0, 5.0, 0.0, true),
            generator(1000.0, 5.0, 2.5, false),
        ] {
            assert!(!same(&reference, &other));
        }
    }
}
