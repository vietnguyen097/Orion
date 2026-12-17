//! DE2 ảo: trạng thái SW/KEY, giải mã LED 7 đoạn, đối chiếu tên chân với DE2_pin_assignments.csv.
use std::collections::HashMap;
use std::path::Path;

/// Kiểu bo dùng cho mô phỏng, Pin Planner và Quartus.
#[derive(Debug, Default, Clone, Copy, PartialEq, Eq)]
pub enum BoardKind {
    De2,
    #[default]
    De10,
}

pub const DE10_PIN_WARNING: &str =
    "Bảng chân DE10 lấy từ web tham khảo (verified=false). Đối chiếu tài liệu Terasic trước khi nạp bo thật.";
pub const DE10_JTAG: [(&str, &str); 2] = [("SOCVHPS", "4BA00477"), ("FPGA", "02D020DD")];

impl BoardKind {
    pub const fn label(self) -> &'static str {
        match self { Self::De2 => "Altera DE2", Self::De10 => "Terasic DE10-Standard (bo ở trường)" }
    }
    pub const fn device(self) -> &'static str {
        match self { Self::De2 => "EP2C35F672C6", Self::De10 => "5CSXFC6D6F31C6N" }
    }
    pub const fn family(self) -> &'static str {
        match self { Self::De2 => "Cyclone II", Self::De10 => "Cyclone V" }
    }
    pub const fn hardware(self) -> &'static str {
        match self { Self::De2 => "USB-Blaster [USB-0]", Self::De10 => "DE-SoC [USB-1]" }
    }
    pub const fn sw(self) -> u32 { match self { Self::De2 => N_SW, Self::De10 => 10 } }
    pub const fn ledr(self) -> u32 { match self { Self::De2 => N_LEDR, Self::De10 => 10 } }
    pub const fn ledg(self) -> u32 { match self { Self::De2 => 8, Self::De10 => 0 } }
    pub const fn hex(self) -> u32 { match self { Self::De2 => N_HEX, Self::De10 => 6 } }
    pub const fn key(self) -> u32 { N_KEY }
    pub const fn gpio_width(self) -> u32 { 36 }
    pub const fn gpio_ports(self) -> &'static [&'static str] {
        match self { Self::De2 => &["GPIO_0", "GPIO_1"], Self::De10 => &["GPIO"] }
    }
    pub const fn pin_csv(self) -> &'static str {
        match self {
            Self::De2 => "docs/de2/DE2_pin_assignments.csv",
            Self::De10 => "docs/de10/DE10_pin_assignments.csv",
        }
    }
    pub const fn pins_verified(self) -> bool { false }
    pub fn load_pins(self) -> Result<HashMap<String, String>, String> {
        load_pins(&crate::wsl::repo_root().join(self.pin_csv()))
    }
    pub fn from_device(device: &str) -> Option<Self> {
        [Self::De2, Self::De10].into_iter().find(|board| board.device().eq_ignore_ascii_case(device))
    }
    /// Sinh nội dung file gán chân Quartus (.qsf) chuẩn cho kit đang chọn.
    pub fn pin_qsf(self) -> String {
        let mut s = format!("# File gán chân Quartus (.qsf) cho {} ({})\n", self.label(), self.device());
        s.push_str(&format!("set_global_assignment -name FAMILY \"{}\"\nset_global_assignment -name DEVICE {}\n\n", self.family(), self.device()));
        let pairs: &[(&str, &str)] = match self {
            Self::De2 => &[
                ("CLOCK_50", "PIN_N2"),
                ("SW[0]", "PIN_N25"), ("SW[1]", "PIN_N26"), ("SW[2]", "PIN_P25"), ("SW[3]", "PIN_AE14"),
                ("SW[4]", "PIN_AF14"), ("SW[5]", "PIN_AD13"), ("SW[6]", "PIN_AC13"), ("SW[7]", "PIN_C13"),
                ("SW[8]", "PIN_B13"), ("SW[9]", "PIN_A13"), ("SW[10]", "PIN_N1"), ("SW[11]", "PIN_P1"),
                ("SW[12]", "PIN_P2"), ("SW[13]", "PIN_T7"), ("SW[14]", "PIN_U3"), ("SW[15]", "PIN_U4"),
                ("SW[16]", "PIN_V1"), ("SW[17]", "PIN_V2"),
                ("KEY[0]", "PIN_G26"), ("KEY[1]", "PIN_N23"), ("KEY[2]", "PIN_P23"), ("KEY[3]", "PIN_W26"),
                ("LEDR[0]", "PIN_AE23"), ("LEDR[1]", "PIN_AF23"), ("LEDR[2]", "PIN_AB21"), ("LEDR[3]", "PIN_AC22"),
                ("LEDR[4]", "PIN_AD22"), ("LEDR[5]", "PIN_AD23"), ("LEDR[6]", "PIN_AD21"), ("LEDR[7]", "PIN_AC21"),
                ("LEDR[8]", "PIN_AA14"), ("LEDR[9]", "PIN_Y13"), ("LEDR[10]", "PIN_AA13"), ("LEDR[11]", "PIN_AC14"),
                ("LEDR[12]", "PIN_AD15"), ("LEDR[13]", "PIN_AE15"), ("LEDR[14]", "PIN_AF13"), ("LEDR[15]", "PIN_AE13"),
                ("LEDR[16]", "PIN_AE12"), ("LEDR[17]", "PIN_AD12"),
                ("LEDG[0]", "PIN_AE22"), ("LEDG[1]", "PIN_AF22"), ("LEDG[2]", "PIN_W19"), ("LEDG[3]", "PIN_V18"),
                ("LEDG[4]", "PIN_U18"), ("LEDG[5]", "PIN_U17"), ("LEDG[6]", "PIN_AA20"), ("LEDG[7]", "PIN_Y18"),
                ("LEDG[8]", "PIN_Y12"),
                ("GPIO_0[0]", "PIN_D25"), ("GPIO_0[1]", "PIN_J22"), ("GPIO_0[2]", "PIN_E26"), ("GPIO_0[3]", "PIN_E25"),
                ("GPIO_0[4]", "PIN_F24"), ("GPIO_0[5]", "PIN_F23"), ("GPIO_0[6]", "PIN_J21"), ("GPIO_0[7]", "PIN_J20"),
                ("GPIO_1[0]", "PIN_K25"), ("GPIO_1[1]", "PIN_K26"), ("GPIO_1[2]", "PIN_M22"), ("GPIO_1[3]", "PIN_M23"),
            ],
            Self::De10 => &[
                ("CLOCK_50", "PIN_AF14"),
                ("SW[0]", "PIN_AB30"), ("SW[1]", "PIN_Y27"), ("SW[2]", "PIN_AB28"), ("SW[3]", "PIN_AC30"),
                ("SW[4]", "PIN_W25"), ("SW[5]", "PIN_V25"), ("SW[6]", "PIN_AC28"), ("SW[7]", "PIN_AD30"),
                ("SW[8]", "PIN_AC29"), ("SW[9]", "PIN_AA30"),
                ("KEY[0]", "PIN_AJ4"), ("KEY[1]", "PIN_AK4"), ("KEY[2]", "PIN_AA14"), ("KEY[3]", "PIN_AA15"),
                ("LEDR[0]", "PIN_AA24"), ("LEDR[1]", "PIN_AB23"), ("LEDR[2]", "PIN_AC23"), ("LEDR[3]", "PIN_AD24"),
                ("LEDR[4]", "PIN_AG25"), ("LEDR[5]", "PIN_AF25"), ("LEDR[6]", "PIN_AE24"), ("LEDR[7]", "PIN_AF24"),
                ("LEDR[8]", "PIN_AB22"), ("LEDR[9]", "PIN_AC22"),
                ("GPIO[0]", "PIN_W15"), ("GPIO[1]", "PIN_AK2"), ("GPIO[2]", "PIN_Y16"), ("GPIO[3]", "PIN_AK3"),
                ("GPIO[4]", "PIN_AJ1"), ("GPIO[5]", "PIN_AJ2"), ("GPIO[6]", "PIN_AH2"), ("GPIO[7]", "PIN_AH3"),
                ("GPIO[8]", "PIN_AH4"), ("GPIO[9]", "PIN_AH5"), ("GPIO[10]", "PIN_AG1"), ("GPIO[11]", "PIN_AG2"),
            ],
        };
        for (sig, pin) in pairs {
            s.push_str(&format!("set_location_assignment {pin} -to {sig}\n"));
        }
        s
    }
}

/// Số đèn/công tắc theo DE2 (tên tín hiệu có trong DE2_pin_assignments.csv).
pub const N_SW: u32 = 18;
pub const N_KEY: u32 = 4;
pub const N_LEDR: u32 = 18;
pub const N_LEDG: u32 = 9;
pub const N_HEX: u32 = 8;

/// Trạng thái ngõ vào của bo. KEY nhả = 1 (tích cực thấp), nên mặc định 0xF.
#[derive(Debug, Clone)]
pub struct Board {
    pub sw: u32,
    pub key: u32,
}

impl Default for Board {
    fn default() -> Self {
        Board { sw: 0, key: (1 << N_KEY) - 1 }
    }
}

impl Board {
    pub fn toggle_sw(&mut self, i: u32) {
        self.sw ^= 1 << i;
    }
    /// Nhấn KEY: bit về 0; nhả: về 1.
    pub fn set_key_pressed(&mut self, i: u32, pressed: bool) {
        if pressed { self.key &= !(1 << i) } else { self.key |= 1 << i }
    }
}

/// Đoạn sáng của LED 7 đoạn anode chung: HEXn[6:0] = {g,f,e,d,c,b,a}, bit 0 = a, TÍCH CỰC THẤP
/// (hexled.sv của lab: số 0 = 7'b100_0000 -> a..f sáng, g tắt). Trả về [a,b,c,d,e,f,g], true = sáng.
/// verified=false: thứ tự bit a..g theo hexled.sv của lab, chưa đối chiếu DE2 User Manual.
pub fn seg_lit(hex: u64) -> [bool; 7] {
    let mut s = [false; 7];
    for (i, lit) in s.iter_mut().enumerate() {
        *lit = (hex >> i) & 1 == 0;
    }
    s
}

/// Đọc DE2_pin_assignments.csv -> tên tín hiệu ("SW[0]") => chân FPGA ("PIN_N25").
pub fn load_pins(path: &Path) -> Result<HashMap<String, String>, String> {
    let text = std::fs::read_to_string(path).map_err(|e| format!("{}: {e}", path.display()))?;
    let mut m = HashMap::new();
    for l in text.lines() {
        if l.starts_with('#') || l.starts_with("To,") {
            continue;
        }
        if let Some((n, p)) = l.split_once(',') {
            if p.trim().starts_with("PIN_") {
                m.insert(n.trim().to_string(), p.trim().to_string());
            }
        }
    }
    Ok(m)
}

/// Kiểm tra cổng của wrapper có tồn tại trên DE2 không. Trả về danh sách lỗi (rỗng = ổn).
/// Cổng vector `SW[7:0]` cần SW[0..7] có trong CSV; cổng 1 bit (CLOCK_50) cần đúng tên đó.
pub fn check_wrapper_ports(ports: &[crate::hdl::Port], pins: &HashMap<String, String>) -> Vec<String> {
    let mut errs = vec![];
    for p in ports {
        let names: Vec<String> = if p.width == 1 && pins.contains_key(&p.name) {
            vec![p.name.clone()]
        } else {
            (0..p.width).map(|i| format!("{}[{}]", p.name, i)).collect()
        };
        for n in names {
            if !pins.contains_key(&n) {
                errs.push(format!("cổng {n} không có trong bảng chân của bo đang chọn"));
            }
        }
    }
    errs
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::hdl::{parse_ports, Port};

    #[test]
    fn seven_seg_zero_and_eight() {
        assert_eq!(seg_lit(0b100_0000), [true, true, true, true, true, true, false]);
        assert_eq!(seg_lit(0b000_0000), [true; 7]); // số 8
        assert_eq!(seg_lit(0b111_1111), [false; 7]); // tắt hết
    }

    #[test]
    fn key_released_is_one() {
        let mut b = Board::default();
        assert_eq!(b.key, 0xF);
        b.set_key_pressed(2, true);
        assert_eq!(b.key, 0b1011);
        b.set_key_pressed(2, false);
        assert_eq!(b.key, 0xF);
    }

    #[test]
    fn de10_pin_table() {
        let Ok(pins) = BoardKind::De10.load_pins() else {
            return;
        };
        assert_eq!(pins.len(), 103);
        assert_eq!(pins["SW[0]"], "PIN_AB30");
        assert_eq!(pins["KEY[0]"], "PIN_AJ4");
        assert_eq!(pins["CLOCK_50"], "PIN_AF14");
    }

    #[test]
    fn wrappers_match_de2_pins() {
        let root = crate::wsl::repo_root();
        let Ok(pins) = load_pins(&root.join("docs/de2/DE2_pin_assignments.csv")) else {
            return;
        };
        assert_eq!(pins["CLOCK_50"], "PIN_N2");
        assert_eq!(pins["HEX0[6]"], "PIN_V13");
        for ex in ["ex01", "ex02"] {
            let w = std::fs::read_to_string(root.join(format!("hdl/{ex}/quartus/wrapper.sv"))).unwrap();
            let (_, ports) = parse_ports(&w).unwrap();
            assert!(check_wrapper_ports(&ports, &pins).is_empty(), "{ex}");
        }
        let bad = [Port { name: "SW".into(), width: 20, is_input: true }];
        assert!(!check_wrapper_ports(&bad, &pins).is_empty()); // DE2 chỉ có SW0..SW17
    }
}
