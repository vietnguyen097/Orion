//! Breadboard ảo: lưới lỗ, dải kim loại, ray nguồn; linh kiện cắm vào lỗ; dựng ra `Circuit`.
//!
//! Bố cục (giống breadboard 830 lỗ phổ biến): 63 cột x hàng a..e (trên) và f..j (dưới), rãnh giữa cho IC DIP.
//! Mỗi cột có hai dải: a-e nối với nhau, f-j nối với nhau. 4 ray nguồn chạy suốt chiều dài.
use crate::circuit::{Circuit, LcdColor, LcdSize, LedColor, Net, Part};
use crate::de2::BoardKind;
use crate::ic::IcLib;
use crate::logic::Logic;
use serde::{Deserialize, Serialize};
use std::collections::{HashMap, HashSet};

pub const COLS: u8 = 63;
pub const ROWS: u8 = 10; // a..j
pub const RAIL_LEN: u8 = 50;
pub const ROW_NAMES: [char; 10] = ['a', 'b', 'c', 'd', 'e', 'f', 'g', 'h', 'i', 'j'];

/// Chân nguồn trên header 2x20 của kit DE2 (theo Terasic DE2 User Manual).
pub const DE2_VCC5: u8 = 11;
pub const DE2_VCC33: u8 = 29;

/// Đổi số chân header (1..=40) sang chỉ số GPIO[0..35] (bỏ 4 chân nguồn/mass 11, 12, 29, 30).
pub fn gpio_index(pin: u8) -> Option<u8> {
    match pin {
        1..=10 => Some(pin - 1),
        13..=28 => Some(pin - 3),
        31..=40 => Some(pin - 5),
        _ => None,
    }
}

/// Đổi chỉ số GPIO[0..35] về số chân trên header 2x20 (1..=40).
pub fn pin_of_gpio(k: u8) -> u8 {
    match k {
        0..=9 => k + 1,
        10..=25 => k + 3,
        _ => k + 5,
    }
}

/// Nhãn hiển thị cho chân trên header GPIO của DE2/DE10.
pub fn de2_pin_label(bank: u8, pin: u8) -> String {
    match pin {
        DE2_VCC5 => "5V".to_string(),
        DE2_VCC33 => "3.3V".to_string(),
        12 | 30 => "GND".to_string(),
        _ => match gpio_index(pin) {
            Some(k) => format!("GPIO_{bank}[{k}]"),
            None => format!("JP{} pin {pin}", bank + 1),
        },
    }
}

/// Một lỗ cắm trên breadboard hoặc chân header GPIO của kit FPGA.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, PartialOrd, Ord, Serialize, Deserialize)]
pub enum Hole {
    /// Lưới chính trên breadboard chính: `col` 0..62, `row` 0..9 (a..j).
    Main { col: u8, row: u8 },
    /// 4 ray nguồn trên breadboard chính: 0 = trên +, 1 = trên -, 2 = dưới +, 3 = dưới -, `idx` 0..49.
    Rail { rail: u8, idx: u8 },
    /// Header 2x20 trên kit FPGA: `bank` 0..1 (GPIO_0 / GPIO_1), `pin` 1..=40.
    De2 { bank: u8, pin: u8 },
    /// Lưới chính trên breadboard phụ (`board >= 1`).
    ExtMain { board: u8, col: u8, row: u8 },
    /// Ray nguồn trên breadboard phụ (`board >= 1`).
    ExtRail { board: u8, rail: u8, idx: u8 },
    /// Chân cắm trên bo Arduino (Uno/Nano/Mega): `board` 0..7, `pin`: 0..=53 (D0..D53), 54..=69 (A0..A15), 70=5V, 71=3.3V, 72..=75=GND, 76=Vin, 77..=78=RESET, 79=IOREF, 80=AREF.
    Arduino { board: u8, pin: u8 },
    /// Module cầu H L298N: `board` 0..7, `pin`: 0..=3 (OUT1..OUT4), 4=+12V, 5=GND, 6=+5V, 7=ENA, 8..=11=IN1..IN4, 12=ENB.
    L298n { board: u8, pin: u8 },
    /// Động cơ DC: `board` 0..7, `pin`: 0=+, 1=-.
    Motor { board: u8, pin: u8 },
    /// Động cơ Servo SG90: `board` 0..7, `pin`: 0=GND (nâu), 1=VCC (đỏ), 2=SIG (cam).
    Servo { board: u8, pin: u8 },
    /// Cảm biến siêu âm HC-SR04: `board` 0..7, `pin`: 0=VCC, 1=TRIG, 2=ECHO, 3=GND.
    Hcsr04 { board: u8, pin: u8 },
    /// Máy hiện sóng (Oscilloscope): `board` 0..7, `pin`: 0=CH1, 1=CH2, 2=TRIG, 3=GND.
    Scope { board: u8, pin: u8 },
    /// Nguồn DC trên bàn: `board` 0..7, `pin`: 0=+, 1=−.
    Supply { board: u8, pin: u8 },
    /// Máy phát xung trên bàn: `board` 0..7, `pin`: 0=OUT, 1=GND.
    Gen { board: u8, pin: u8 },
    /// Đồng hồ vạn năng VOM: `board` 0..7, `pin`: 0=A/mA, 1=COM, 2=V/Ω.
    Vom { board: u8, pin: u8 },
    /// Chân của linh kiện đặt tự do ngoài breadboard: `id` trong `Board::free_parts`, `pin` (0-based).
    Free { id: u16, pin: u8 },
}

impl Hole {
    pub fn board_idx(self) -> Option<u8> {
        match self {
            Hole::Main { .. } | Hole::Rail { .. } => Some(0),
            Hole::ExtMain { board, .. } | Hole::ExtRail { board, .. } => Some(board),
            Hole::De2 { .. }
            | Hole::Arduino { .. }
            | Hole::L298n { .. }
            | Hole::Motor { .. }
            | Hole::Servo { .. }
            | Hole::Hcsr04 { .. }
            | Hole::Scope { .. }
            | Hole::Supply { .. }
            | Hole::Gen { .. }
            | Hole::Vom { .. }
            | Hole::Free { .. } => None,
        }
    }

    pub fn main_at(board: u8, col: u8, row: u8) -> Self {
        if board == 0 {
            Hole::Main { col, row }
        } else {
            Hole::ExtMain { board, col, row }
        }
    }

    pub fn rail_at(board: u8, rail: u8, idx: u8) -> Self {
        if board == 0 {
            Hole::Rail { rail, idx }
        } else {
            Hole::ExtRail { board, rail, idx }
        }
    }

    pub fn as_local(self) -> Self {
        match self {
            Hole::ExtMain { col, row, .. } => Hole::Main { col, row },
            Hole::ExtRail { rail, idx, .. } => Hole::Rail { rail, idx },
            other => other,
        }
    }

    pub fn name(self) -> String {
        match self {
            Hole::Main { col, row } => {
                let r = ROW_NAMES.get(row as usize).copied().unwrap_or('?');
                format!("{}{}", col + 1, r)
            }
            Hole::ExtMain { board, col, row } => {
                let r = ROW_NAMES.get(row as usize).copied().unwrap_or('?');
                format!("BB{} {}{}", board + 1, col + 1, r)
            }
            Hole::Rail { rail, idx } => {
                let tag = match rail {
                    0 => "Trên +",
                    1 => "Trên −",
                    2 => "Dưới +",
                    _ => "Dưới −",
                };
                format!("{tag} [{}]", idx + 1)
            }
            Hole::ExtRail { board, rail, idx } => {
                let tag = match rail {
                    0 => "Trên +",
                    1 => "Trên −",
                    2 => "Dưới +",
                    _ => "Dưới −",
                };
                format!("BB{} {tag} [{}]", board + 1, idx + 1)
            }
            Hole::De2 { bank, pin } => {
                let lbl = de2_pin_label(bank % 2, pin);
                if bank >= 2 { format!("Kit{}·{lbl}", bank / 2 + 1) } else { lbl }
            }
            Hole::Arduino { board, pin } => {
                let pfx = if board == 0 { "ARD".to_string() } else { format!("ARD{}", board + 1) };
                match pin {
                    0 => format!("{pfx}:RX0"),
                    1 => format!("{pfx}:TX1"),
                    2..=53 => format!("{pfx}:D{pin}"),
                    54..=69 => format!("{pfx}:A{}", pin - 54),
                    70 => format!("{pfx}:5V"),
                    71 => format!("{pfx}:3.3V"),
                    72..=75 => format!("{pfx}:GND"),
                    76 => format!("{pfx}:Vin"),
                    77..=78 => format!("{pfx}:RST"),
                    79 => format!("{pfx}:IOREF"),
                    _ => format!("{pfx}:AREF"),
                }
            }
            Hole::L298n { board, pin } => {
                let pfx = if board == 0 { "L298N".to_string() } else { format!("L298N{}", board + 1) };
                let lbl = ["OUT1","OUT2","OUT3","OUT4","+12V","GND","+5V","ENA","IN1","IN2","IN3","IN4","ENB"].get(pin as usize).copied().unwrap_or("?");
                format!("{pfx}:{lbl}")
            }
            Hole::Motor { board, pin } => {
                let pfx = if board == 0 { "MOTOR".to_string() } else { format!("MOTOR{}", board + 1) };
                format!("{pfx}:{}", if pin == 0 { "+" } else { "−" })
            }
            Hole::Servo { board, pin } => {
                let pfx = if board == 0 { "SERVO".to_string() } else { format!("SERVO{}", board + 1) };
                let pname = match pin { 0 => "GND", 1 => "VCC", 2 => "SIG", _ => "?" };
                format!("{pfx}:{pname}")
            }
            Hole::Hcsr04 { board, pin } => {
                let pfx = if board == 0 { "HCSR04".to_string() } else { format!("HCSR04{}", board + 1) };
                let pname = match pin { 0 => "VCC", 1 => "TRIG", 2 => "ECHO", 3 => "GND", _ => "?" };
                format!("{pfx}:{pname}")
            }
            Hole::Scope { board, pin } => {
                let pfx = if board == 0 { "SCOPE".to_string() } else { format!("SCOPE{}", board + 1) };
                let pname = match pin { 0 => "CH1", 1 => "CH2", 2 => "TRIG", 3 => "GND", _ => "?" };
                format!("{pfx}:{pname}")
            }
            Hole::Vom { board, pin } => {
                let pfx = if board == 0 { "VOM".to_string() } else { format!("VOM{}", board + 1) };
                let pname = match pin { 0 => "A", 1 => "COM", 2 => "V/Ω", _ => "?" };
                format!("{pfx}:{pname}")
            }
            Hole::Supply { board, pin } => {
                let pfx = if board == 0 { "DC".to_string() } else { format!("DC{}", board + 1) };
                format!("{pfx}:{}", if pin == 0 { "+" } else { "−" })
            }
            Hole::Gen { board, pin } => {
                let pfx = if board == 0 { "GEN".to_string() } else { format!("GEN{}", board + 1) };
                format!("{pfx}:{}", if pin == 0 { "OUT" } else { "GND" })
            }
            Hole::Free { id, pin } => format!("F{}:{}", id + 1, pin + 1),
        }
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Serialize, Deserialize)]
pub enum WireColor {
    Red,
    Black,
    Blue,
    Green,
    Yellow,
    Orange,
    White,
    Purple,
    Brown,
    Gray,
}

fn default_true() -> bool {
    true
}

fn default_i2c_addr() -> u8 {
    0x27
}

fn default_lcd_i2c_color() -> LcdColor {
    LcdColor::Blue
}

pub fn default_lcd_i2c_contrast() -> f64 {
    0.70
}

fn deserialize_free_kind<'de, D>(de: D) -> Result<FreePartKind, D::Error>
where
    D: serde::Deserializer<'de>,
{
    let v = serde_json::Value::deserialize(de)?;
    if v.as_str() == Some("Lcd") {
        return Ok(FreePartKind::Lcd {
            size: LcdSize::C16x2,
            color: LcdColor::Green,
        });
    }
    serde_json::from_value(v).map_err(serde::de::Error::custom)
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub enum Placed {
    Wire {
        a: Hole,
        b: Hole,
        color: WireColor,
        #[serde(default, skip_serializing_if = "Vec::is_empty")]
        bends: Vec<[f32; 2]>,
    },
    Resistor { a: Hole, b: Hole, ohms: f64 },
    /// Tụ điện: `polarized = true` thì `a` là cực dương (+), `b` là cực âm (-).
    Capacitor { a: Hole, b: Hole, farads: f64, polarized: bool },
    Led { anode: Hole, cathode: Hole, color: LedColor },
    /// Diode thường (`vz: None`) hoặc Zener (`vz: Some(vz)`).
    Diode { anode: Hole, cathode: Hole, vf: f64, vz: Option<f64> },
    Ic { kind: String, col: u16, flip: bool },
    Dip { positions: u8, col: u16, flip: bool, on: Vec<bool> },
    Supply { plus: Hole, minus: Hole, volts: f64, on: bool },
    /// `wave`: 0 = vuông, 1 = sin, 2 = tam giác.
    Generator { out: Hole, gnd: Hole, freq: f64, vpp: f64, offset: f64, on: bool, #[serde(default)] wave: u8 },
    Probe { hole: Hole, ch: u8 },
    SevenSeg {
        col: u16,
        #[serde(default)]
        color: LedColor,
        #[serde(default = "default_true")]
        common_anode: bool,
    },
    Pot { col: u16, row: u8, ohms: f64, pos: f64 },
    Lcd {
        col: u16,
        row: u8,
        #[serde(default)]
        size: LcdSize,
        #[serde(default)]
        color: LcdColor,
    },
    LcdI2c {
        col: u16,
        row: u8,
        #[serde(default = "default_i2c_addr")]
        addr: u8,
        #[serde(default)]
        size: LcdSize,
        #[serde(default = "default_lcd_i2c_color")]
        color: LcdColor,
        #[serde(default = "default_lcd_i2c_contrast")]
        contrast: f64,
    },
    Bjt { col: u16, row: u8, pnp: bool },
    Button { col: u16, pressed: bool },
}

/// Tọa độ lỗ của chân `pin` (1..=n) trên IC DIP hoặc DIP switch vắt qua rãnh giữa.
pub fn dip_pin_hole(n: usize, col: u16, flip: bool, pin: usize) -> Hole {
    let board = (col / 64) as u8;
    let c0 = (col % 64) as u8;
    if n == 3 {
        let local_col = if !flip {
            c0.saturating_add(pin.saturating_sub(1) as u8)
        } else {
            c0.saturating_add(3usize.saturating_sub(pin) as u8)
        };
        let row = if !flip { 4 } else { 5 };
        return Hole::main_at(board, local_col, row);
    }
    let half = (n / 2).max(1);
    let local_col = if !flip {
        if pin <= half {
            c0.saturating_add(pin.saturating_sub(1) as u8)
        } else {
            c0.saturating_add(n.saturating_sub(pin) as u8)
        }
    } else if pin <= half {
        c0.saturating_add(half.saturating_sub(pin) as u8)
    } else {
        c0.saturating_add(pin.saturating_sub(half + 1) as u8)
    };
    let row = if (!flip && pin <= half) || (flip && pin > half) { 4 } else { 5 };
    Hole::main_at(board, local_col, row)
}

/// 10 chân của LED 7 đoạn 5161BS (anode chung): 5 chân dưới (row 7) và 5 chân trên (row 2).
/// Thứ tự: [g, f, com_bot, a, b, e, d, com_top, c, dp].
pub fn seven_seg_pins(col: u16) -> [Hole; 10] {
    let b = (col / 64) as u8;
    let c = (col % 64) as u8;
    [
        Hole::main_at(b, c, 7),     // g
        Hole::main_at(b, c + 1, 7), // f
        Hole::main_at(b, c + 2, 7), // com bottom
        Hole::main_at(b, c + 3, 7), // a
        Hole::main_at(b, c + 4, 7), // b
        Hole::main_at(b, c, 2),     // e
        Hole::main_at(b, c + 1, 2), // d
        Hole::main_at(b, c + 2, 2), // com top
        Hole::main_at(b, c + 3, 2), // c
        Hole::main_at(b, c + 4, 2), // dp
    ]
}

/// 3 chân của biến trở: trái, giữa (wiper), phải.
pub fn pot_pins(col: u16, row: u8) -> [Hole; 3] {
    let b = (col / 64) as u8;
    let c = (col % 64) as u8;
    [
        Hole::main_at(b, c, row),
        Hole::main_at(b, c + 1, row),
        Hole::main_at(b, c + 2, row),
    ]
}

/// 16 chân liền nhau của module LCD 16x2.
pub fn lcd_pins(col: u16, row: u8) -> Vec<Hole> {
    let b = (col / 64) as u8;
    let c = (col % 64) as u8;
    (0..16u8).map(|i| Hole::main_at(b, c + i, row)).collect()
}

/// 4 chân liền nhau của module LCD 16x2 I2C: [GND, VCC, SDA, SCL].
pub fn lcd_i2c_pins(col: u16, row: u8) -> [Hole; 4] {
    let b = (col / 64) as u8;
    let c = (col % 64) as u8;
    [
        Hole::main_at(b, c, row),
        Hole::main_at(b, c + 1, row),
        Hole::main_at(b, c + 2, row),
        Hole::main_at(b, c + 3, row),
    ]
}

/// 3 chân của transistor TO-126 (BD139/BD140): 1=Emitter, 2=Collector, 3=Base.
pub fn bjt_pins(col: u16, row: u8) -> [Hole; 3] {
    let b = (col / 64) as u8;
    let c = (col % 64) as u8;
    [
        Hole::main_at(b, c, row),
        Hole::main_at(b, c + 1, row),
        Hole::main_at(b, c + 2, row),
    ]
}

/// 4 chân của nút bấm vắt qua rãnh giữa.
pub fn button_pins(col: u16) -> [Hole; 4] {
    let b = (col / 64) as u8;
    let c = (col % 64) as u8;
    [
        Hole::main_at(b, c, 4),
        Hole::main_at(b, c + 2, 4),
        Hole::main_at(b, c, 5),
        Hole::main_at(b, c + 2, 5),
    ]
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub enum FreePartKind {
    Resistor { ohms: f64 },
    Capacitor { farads: f64, polarized: bool },
    Led { color: LedColor },
    Diode { vf: f64, vz: Option<f64> },
    Button { pressed: bool },
    Pot { ohms: f64, pos: f64 },
    Dip { positions: u8, on: Vec<bool> },
    Ic { kind: String },
    SevenSeg {
        #[serde(default)]
        color: LedColor,
        #[serde(default = "default_true")]
        common_anode: bool,
    },
    Lcd {
        #[serde(default)]
        size: LcdSize,
        #[serde(default)]
        color: LcdColor,
    },
    LcdI2c {
        #[serde(default = "default_i2c_addr")]
        addr: u8,
        #[serde(default)]
        size: LcdSize,
        #[serde(default = "default_lcd_i2c_color")]
        color: LcdColor,
        #[serde(default = "default_lcd_i2c_contrast")]
        contrast: f64,
    },
    Bjt { pnp: bool },
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct FreePart {
    pub id: u16,
    #[serde(deserialize_with = "deserialize_free_kind")]
    pub kind: FreePartKind,
    pub x: f32,
    pub y: f32,
    /// Góc xoay theo bước 90°: 0 = 0°, 1 = 90°, 2 = 180°, 3 = 270°.
    pub rot: u8,
}

/// Danh sách chân theo đúng thứ tự (chỉ số chân 0-based) của một linh kiện trên breadboard.
/// Thứ tự này trùng với thứ tự chân của `FreePart` khi build mạch.
pub fn ordered_pins(p: &Placed, lib: &IcLib) -> Option<Vec<Hole>> {
    match p {
        Placed::Resistor { a, b, .. } => Some(vec![*a, *b]),
        Placed::Capacitor { a, b, .. } => Some(vec![*a, *b]),
        Placed::Led { anode, cathode, .. } | Placed::Diode { anode, cathode, .. } => Some(vec![*anode, *cathode]),
        Placed::Button { col, .. } => Some(button_pins(*col).to_vec()),
        Placed::Pot { col, row, .. } => Some(pot_pins(*col, *row).to_vec()),
        Placed::Dip { positions, col, flip, .. } => {
            let n = (*positions as usize) * 2;
            Some((1..=n).map(|q| dip_pin_hole(n, *col, *flip, q)).collect())
        }
        Placed::Ic { kind, col, flip } => {
            let n = lib.get(kind)?.n_pins();
            Some((1..=n).map(|q| dip_pin_hole(n, *col, *flip, q)).collect())
        }
        Placed::SevenSeg { col, .. } => Some(seven_seg_pins(*col).to_vec()),
        Placed::Lcd { col, row, .. } => Some(lcd_pins(*col, *row)),
        Placed::LcdI2c { col, row, .. } => Some(lcd_i2c_pins(*col, *row).to_vec()),
        Placed::Bjt { col, row, .. } => Some(bjt_pins(*col, *row).to_vec()),
        _ => None,
    }
}

impl FreePart {
    /// Hình dạng chuẩn (giống hệt khi cắm trên breadboard) cùng danh sách chân theo thứ tự.
    pub fn template(&self, lib: &IcLib) -> Option<(Placed, Vec<Hole>)> {
        let c = 10u8;
        let cu = c as u16;
        let placed = match &self.kind {
            FreePartKind::Resistor { ohms } => Placed::Resistor { a: Hole::Main { col: c, row: 3 }, b: Hole::Main { col: c, row: 5 }, ohms: *ohms },
            FreePartKind::Capacitor { farads, polarized } => Placed::Capacitor { a: Hole::Main { col: c, row: 2 }, b: Hole::Main { col: c + 1, row: 2 }, farads: *farads, polarized: *polarized },
            FreePartKind::Led { color } => Placed::Led { anode: Hole::Main { col: c, row: 2 }, cathode: Hole::Main { col: c + 1, row: 2 }, color: *color },
            FreePartKind::Diode { vf, vz } => Placed::Diode { anode: Hole::Main { col: c, row: 3 }, cathode: Hole::Main { col: c, row: 5 }, vf: *vf, vz: *vz },
            FreePartKind::Button { pressed } => Placed::Button { col: cu, pressed: *pressed },
            FreePartKind::Pot { ohms, pos } => Placed::Pot { col: cu, row: 3, ohms: *ohms, pos: *pos },
            FreePartKind::Dip { positions, on } => Placed::Dip { positions: *positions, col: cu, flip: false, on: on.clone() },
            FreePartKind::Ic { kind } => Placed::Ic { kind: kind.clone(), col: cu, flip: false },
            FreePartKind::SevenSeg { color, common_anode } => Placed::SevenSeg {
                col: cu,
                color: *color,
                common_anode: *common_anode,
            },
            FreePartKind::Lcd { size, color } => Placed::Lcd { col: cu, row: 3, size: *size, color: *color },
            FreePartKind::LcdI2c { addr, size, color, contrast } => Placed::LcdI2c {
                col: cu,
                row: 3,
                addr: *addr,
                size: *size,
                color: *color,
                contrast: *contrast,
            },
            FreePartKind::Bjt { pnp } => Placed::Bjt { col: cu, row: 3, pnp: *pnp },
        };
        let pins = ordered_pins(&placed, lib)?;
        Some((placed, pins))
    }
}

impl FreePart {
    pub fn pin_count(&self, lib: &IcLib) -> u8 {
        match &self.kind {
            FreePartKind::Resistor { .. } | FreePartKind::Capacitor { .. } | FreePartKind::Led { .. } | FreePartKind::Diode { .. } => 2,
            FreePartKind::Pot { .. } => 3,
            FreePartKind::Button { .. } => 4,
            FreePartKind::Dip { positions, .. } => positions.saturating_mul(2),
            FreePartKind::Ic { kind } => lib.get(kind).map(|ic| ic.n_pins() as u8).unwrap_or(14),
            FreePartKind::SevenSeg { .. } => 10,
            FreePartKind::Lcd { .. } => 16,
            FreePartKind::LcdI2c { .. } => 4,
            FreePartKind::Bjt { .. } => 3,
        }
    }
}

#[derive(Debug, Clone, Default, Serialize, Deserialize)]
pub struct Board {
    pub parts: Vec<Placed>,
    #[serde(default)]
    pub free_parts: Vec<FreePart>,
    #[serde(default)]
    pub de2: bool,
    #[serde(default)]
    pub uno: bool,
}

#[derive(Debug, Clone)]
pub struct Built {
    pub circuit: Circuit,
    /// Với mỗi phần tử trong `Board::parts`, danh sách chỉ số `Part` tương ứng trong `circuit.parts`.
    pub part_map: Vec<Vec<usize>>,
    /// Với mỗi `FreePart::id`, danh sách chỉ số `Part` tương ứng trong `circuit.parts`.
    pub free_map: HashMap<u16, Vec<usize>>,
    /// Đầu đo dao động ký: `(kênh 1|2, net)`.
    pub probes: Vec<(u8, Net)>,
    /// Các chân GPIO đã dùng: `(bank, gpio_bit, part_idx)`.
    pub gpio: Vec<(u8, u8, usize)>,
    /// Các chân I/O Arduino đã dùng: `(board, pin 0..=69, part_idx)`.
    pub arduino: Vec<(u8, u8, usize)>,
    /// Các net GND của từng bo Arduino: `(board, [pin72, pin73, pin74, pin75])`.
    pub arduino_gnd: Vec<(u8, [Net; 4])>,
    /// Module L298N: `(board, nets[0..=12], [out1..out4, reg5v part_idx])`.
    pub l298n: Vec<(u8, Vec<Net>, [usize; 5])>,
    /// Động cơ DC: `(board, net_plus, net_minus)`.
    pub motor: Vec<(u8, Net, Net)>,
    /// Động cơ Servo SG90: `(board, net_gnd, net_vcc, net_sig)`.
    pub servo: Vec<(u8, Net, Net, Net)>,
    /// Cảm biến siêu âm HC-SR04: `(board, net_vcc, net_trig, net_echo, net_gnd, echo_driver_pi)`.
    pub hcsr04: Vec<(u8, Net, Net, Net, Net, usize)>,
    /// Máy hiện sóng: `(board, [CH1, CH2, TRIG, GND])`.
    pub scope: Vec<(u8, Vec<Net>)>,
    /// Nguồn DC trên bàn: `(board, net_plus, net_minus)`.
    pub supply_bench: Vec<(u8, Net, Net)>,
    /// Máy phát xung trên bàn: `(board, net_out, net_gnd)`.
    pub gen_bench: Vec<(u8, Net, Net)>,
    hole_nets: HashMap<NodeKey, Net>,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
enum NodeKey {
    Strip(u8, u8, bool),
    Rail(u8, u8),
    De2(u8, u8),
    Arduino(u8, u8),
    L298n(u8, u8),
    Motor(u8, u8),
    Servo(u8, u8),
    Hcsr04(u8, u8),
    Scope(u8, u8),
    Supply(u8, u8),
    Gen(u8, u8),
    Vom(u8, u8),
    Free(u16, u8),
}

fn node_key(h: Hole) -> NodeKey {
    match h {
        Hole::Main { col, row } => NodeKey::Strip(0, col, row < 5),
        Hole::Rail { rail, .. } => NodeKey::Rail(0, rail),
        Hole::ExtMain { board, col, row } => NodeKey::Strip(board, col, row < 5),
        Hole::ExtRail { board, rail, .. } => NodeKey::Rail(board, rail),
        Hole::De2 { bank, pin } => NodeKey::De2(bank, pin),
        Hole::Arduino { board, pin } => NodeKey::Arduino(board, pin),
        Hole::L298n { board, pin } => NodeKey::L298n(board, pin),
        Hole::Motor { board, pin } => NodeKey::Motor(board, pin),
        Hole::Servo { board, pin } => NodeKey::Servo(board, pin),
        Hole::Hcsr04 { board, pin } => NodeKey::Hcsr04(board, pin),
        Hole::Scope { board, pin } => NodeKey::Scope(board, pin),
        Hole::Supply { board, pin } => NodeKey::Supply(board, pin),
        Hole::Gen { board, pin } => NodeKey::Gen(board, pin),
        Hole::Vom { board, pin } => NodeKey::Vom(board, pin),
        Hole::Free { id, pin } => NodeKey::Free(id, pin),
    }
}

impl Built {
    pub fn net_at(&self, h: Hole) -> Option<Net> {
        self.hole_nets.get(&node_key(h)).copied()
    }
}

struct UnionFind {
    parent: Vec<usize>,
}

impl UnionFind {
    fn new(n: usize) -> Self {
        Self { parent: (0..n).collect() }
    }

    fn find(&mut self, mut x: usize) -> usize {
        while self.parent[x] != x {
            self.parent[x] = self.parent[self.parent[x]];
            x = self.parent[x];
        }
        x
    }

    fn union(&mut self, a: usize, b: usize) {
        let ra = self.find(a);
        let rb = self.find(b);
        if ra != rb {
            self.parent[rb] = ra;
        }
    }
}

fn check_hole(h: Hole) -> Result<(), String> {
    match h {
        Hole::Main { col, row } | Hole::ExtMain { col, row, .. } => {
            if col >= COLS || row >= ROWS {
                return Err(format!("Lỗ {} nằm ngoài breadboard.", h.name()));
            }
        }
        Hole::Rail { rail, idx } | Hole::ExtRail { rail, idx, .. } => {
            if rail >= 4 || idx >= RAIL_LEN {
                return Err(format!("Lỗ ray nguồn {} không hợp lệ.", h.name()));
            }
        }
        Hole::De2 { bank, pin } => {
            if bank >= 16 || !(1..=40).contains(&pin) {
                return Err(format!("Chân GPIO DE2 {} không hợp lệ.", h.name()));
            }
        }
        Hole::Arduino { board, pin } => {
            if board >= 8 || pin > 80 {
                return Err(format!("Chân Arduino {} không hợp lệ.", h.name()));
            }
        }
        Hole::L298n { board, pin } => {
            if board >= 8 || pin > 12 {
                return Err(format!("Chân L298N {} không hợp lệ.", h.name()));
            }
        }
        Hole::Motor { board, pin } => {
            if board >= 8 || pin > 1 {
                return Err(format!("Chân Motor {} không hợp lệ.", h.name()));
            }
        }
        Hole::Servo { board, pin } => {
            if board >= 8 || pin > 2 {
                return Err(format!("Chân Servo {} không hợp lệ.", h.name()));
            }
        }
        Hole::Hcsr04 { board, pin } => {
            if board >= 8 || pin > 3 {
                return Err(format!("Chân HC-SR04 {} không hợp lệ.", h.name()));
            }
        }
        Hole::Scope { board, pin } => {
            if board >= 8 || pin > 3 {
                return Err(format!("Chân Scope {} không hợp lệ.", h.name()));
            }
        }
        Hole::Vom { board, pin } => {
            if board >= 8 || pin > 2 {
                return Err(format!("Chân VOM {} không hợp lệ.", h.name()));
            }
        }
        Hole::Supply { board, pin } => {
            if board >= 8 || pin > 1 {
                return Err(format!("Chân Nguồn DC {} không hợp lệ.", h.name()));
            }
        }
        Hole::Gen { board, pin } => {
            if board >= 8 || pin > 1 {
                return Err(format!("Chân Máy phát {} không hợp lệ.", h.name()));
            }
        }
        Hole::Free { .. } => {}
    }
    Ok(())
}

impl Board {
    /// Các lỗ mà một linh kiện chiếm dụng trên breadboard.
    pub fn holes_of(&self, p: &Placed, lib: &IcLib) -> Result<Vec<Hole>, String> {
        let holes = match p {
            Placed::Wire { a, b, .. } => vec![*a, *b],
            Placed::Resistor { a, b, .. } => vec![*a, *b],
            Placed::Capacitor { a, b, .. } => vec![*a, *b],
            Placed::Led { anode, cathode, .. } => vec![*anode, *cathode],
            Placed::Diode { anode, cathode, .. } => vec![*anode, *cathode],
            Placed::Supply { plus, minus, .. } => vec![*plus, *minus],
            Placed::Generator { out, gnd, .. } => vec![*out, *gnd],
            Placed::Probe { hole, .. } => vec![*hole],
            Placed::Ic { kind, col, flip } => {
                let ic = lib.get(kind).ok_or_else(|| format!("Không tìm thấy IC '{kind}'."))?;
                let n = ic.n_pins();
                let span = if n == 3 { 3 } else { (n / 2) as u16 };
                if (*col % 64) + span > COLS as u16 {
                    return Err(format!("IC {kind} vượt quá mép phải breadboard."));
                }
                (1..=n).map(|q| dip_pin_hole(n, *col, *flip, q)).collect()
            }
            Placed::Dip { positions, col, flip, .. } => {
                let n = (*positions as usize) * 2;
                if (*col % 64) + (*positions as u16) > COLS as u16 {
                    return Err("DIP switch vượt quá mép phải breadboard.".into());
                }
                (1..=n).map(|q| dip_pin_hole(n, *col, *flip, q)).collect()
            }
            Placed::SevenSeg { col, .. } => {
                if (*col % 64) + 5 > COLS as u16 {
                    return Err("LED 7 đoạn vượt quá mép phải breadboard.".into());
                }
                seven_seg_pins(*col).to_vec()
            }
            Placed::Pot { col, row, .. } => {
                if (*col % 64) + 3 > COLS as u16 || *row >= ROWS {
                    return Err("Biến trở vượt quá phạm vi breadboard.".into());
                }
                pot_pins(*col, *row).to_vec()
            }
            Placed::Lcd { col, row, size, .. } => {
                if (*col % 64) + 16 > COLS as u16 || *row >= ROWS {
                    return Err(format!("{} (16 chân) vượt quá mép phải breadboard.", size.label()));
                }
                lcd_pins(*col, *row)
            }
            Placed::LcdI2c { col, row, .. } => {
                if (*col % 64) + 4 > COLS as u16 || *row >= ROWS {
                    return Err("LCD I2C (4 chân) vượt quá mép phải breadboard.".into());
                }
                lcd_i2c_pins(*col, *row).to_vec()
            }
            Placed::Bjt { col, row, .. } => {
                if (*col % 64) + 3 > COLS as u16 || *row >= ROWS {
                    return Err("Transistor vượt quá phạm vi breadboard.".into());
                }
                bjt_pins(*col, *row).to_vec()
            }
            Placed::Button { col, .. } => {
                if (*col % 64) + 3 > COLS as u16 {
                    return Err("Nút bấm vượt quá mép phải breadboard.".into());
                }
                button_pins(*col).to_vec()
            }
        };
        for &h in &holes {
            check_hole(h)?;
        }
        Ok(holes)
    }

    pub fn add(&mut self, p: Placed, lib: &IcLib) -> Result<usize, String> {
        let new_holes = self.holes_of(&p, lib)?;
        match &p {
            Placed::Wire { a, b, .. } | Placed::Resistor { a, b, .. } | Placed::Capacitor { a, b, .. } => {
                if a == b {
                    return Err("Hai đầu phải ở hai lỗ khác nhau.".into());
                }
            }
            Placed::Led { anode, cathode, .. } => {
                if anode == cathode {
                    return Err("Hai chân LED phải ở hai lỗ khác nhau.".into());
                }
            }
            Placed::Diode { anode, cathode, .. } => {
                if anode == cathode {
                    return Err("Hai chân diode phải ở hai lỗ khác nhau.".into());
                }
            }
            Placed::Supply { plus, minus, .. } => {
                if plus == minus {
                    return Err("Cực + và − của nguồn phải ở hai lỗ khác nhau.".into());
                }
            }
            Placed::Generator { out, gnd, .. } => {
                if out == gnd {
                    return Err("Đầu ra và GND của máy phát phải ở hai lỗ khác nhau.".into());
                }
            }
            _ => {}
        }

        // Kiểm tra trùng lỗ với chân linh kiện cứng (IC, DIP, 7 đoạn, biến trở, LCD, nút bấm)
        let is_rigid = |part: &Placed| {
            matches!(
                part,
                Placed::Ic { .. }
                    | Placed::Dip { .. }
                    | Placed::SevenSeg { .. }
                    | Placed::Pot { .. }
                    | Placed::Lcd { .. }
                    | Placed::LcdI2c { .. }
                    | Placed::Bjt { .. }
                    | Placed::Button { .. }
            )
        };
        let occupied: HashSet<Hole> = self
            .parts
            .iter()
            .filter(|part| is_rigid(part))
            .flat_map(|part| self.holes_of(part, lib).unwrap_or_default())
            .collect();

        if is_rigid(&p) {
            let all_occupied: HashSet<Hole> = self
                .parts
                .iter()
                .filter(|part| !matches!(part, Placed::Probe { .. }))
                .flat_map(|part| self.holes_of(part, lib).unwrap_or_default())
                .collect();
            if new_holes.iter().any(|h| all_occupied.contains(h)) {
                return Err("Vị trí cắm bị trùng với linh kiện khác.".into());
            }
        } else if !matches!(p, Placed::Probe { .. }) {
            if new_holes.iter().any(|h| occupied.contains(h)) {
                return Err("Lỗ đã có chân linh kiện cắm vào.".into());
            }
        }

        self.parts.push(p);
        Ok(self.parts.len() - 1)
    }

    pub fn remove(&mut self, i: usize) -> Placed {
        self.parts.remove(i)
    }

    pub fn part_at(&self, h: Hole, lib: &IcLib) -> Option<usize> {
        self.parts
            .iter()
            .enumerate()
            .rev()
            .find(|(_, p)| self.holes_of(p, lib).is_ok_and(|hs| hs.contains(&h)))
            .map(|(i, _)| i)
    }

    /// Tính trước linh kiện `idx` (và chỉ số của nó) nếu kéo một chân từ `from` sang `to`.
    pub fn preview_move_part(&self, from: Hole, to: Hole, lib: &IcLib) -> Result<(usize, Placed), String> {
        check_hole(to)?;
        let Some(idx) = self.part_at(from, lib) else {
            return Err("Không tìm thấy linh kiện để di chuyển.".into());
        };
        let old = self.parts[idx].clone();
        let updated = match old {
            Placed::Wire { a, b, color, bends } => {
                if a == from {
                    Placed::Wire { a: to, b, color, bends }
                } else {
                    Placed::Wire { a, b: to, color, bends }
                }
            }
            Placed::Resistor { a, b, ohms } => {
                if a == from {
                    Placed::Resistor { a: to, b, ohms }
                } else {
                    Placed::Resistor { a, b: to, ohms }
                }
            }
            Placed::Capacitor { a, b, farads, polarized } => {
                if a == from {
                    Placed::Capacitor { a: to, b, farads, polarized }
                } else {
                    Placed::Capacitor { a, b: to, farads, polarized }
                }
            }
            Placed::Led { anode, cathode, color } => {
                if anode == from {
                    Placed::Led { anode: to, cathode, color }
                } else {
                    Placed::Led { anode, cathode: to, color }
                }
            }
            Placed::Diode { anode, cathode, vf, vz } => {
                if anode == from {
                    Placed::Diode { anode: to, cathode, vf, vz }
                } else {
                    Placed::Diode { anode, cathode: to, vf, vz }
                }
            }
            Placed::Ic { kind, col, flip } => {
                let (tb, tc, _) = match to {
                    Hole::Main { col, row } => (0, col, row),
                    Hole::ExtMain { board, col, row } => (board, col, row),
                    _ => return Err("Chỉ có thể dời IC trên vùng lỗ giữa.".into()),
                };
                let (_, fc, _) = match from {
                    Hole::Main { col, row } => (0, col, row),
                    Hole::ExtMain { board, col, row } => (board, col, row),
                    _ => return Err("Vị trí nguồn không hợp lệ.".into()),
                };
                let span = lib
                    .get(&kind)
                    .map(|ic| {
                        let n = ic.n_pins();
                        if n == 3 { 3 } else { (n / 2) as u8 }
                    })
                    .unwrap_or(1);
                let dc = tc as i16 - fc as i16;
                let nc = (col % 64) as i16 + dc;
                if nc < 0 || nc + span as i16 > COLS as i16 {
                    return Err("Vị trí mới nằm ngoài breadboard.".into());
                }
                Placed::Ic { kind, col: tb as u16 * 64 + nc as u16, flip }
            }
            Placed::Dip { positions, col, flip, on } => {
                let (tb, tc, _) = match to {
                    Hole::Main { col, row } => (0, col, row),
                    Hole::ExtMain { board, col, row } => (board, col, row),
                    _ => return Err("Chỉ có thể dời DIP switch trên vùng lỗ giữa.".into()),
                };
                let (_, fc, _) = match from {
                    Hole::Main { col, row } => (0, col, row),
                    Hole::ExtMain { board, col, row } => (board, col, row),
                    _ => return Err("Vị trí nguồn không hợp lệ.".into()),
                };
                let dc = tc as i16 - fc as i16;
                let nc = (col % 64) as i16 + dc;
                if nc < 0 || nc + positions as i16 > COLS as i16 {
                    return Err("Vị trí mới nằm ngoài breadboard.".into());
                }
                Placed::Dip { positions, col: tb as u16 * 64 + nc as u16, flip, on }
            }
            Placed::SevenSeg { col, color, common_anode } => {
                let (tb, tc, _) = match to {
                    Hole::Main { col, row } => (0, col, row),
                    Hole::ExtMain { board, col, row } => (board, col, row),
                    _ => return Err("Chỉ có thể dời LED 7 đoạn trên vùng lỗ giữa.".into()),
                };
                let (_, fc, _) = match from {
                    Hole::Main { col, row } => (0, col, row),
                    Hole::ExtMain { board, col, row } => (board, col, row),
                    _ => return Err("Vị trí nguồn không hợp lệ.".into()),
                };
                let dc = tc as i16 - fc as i16;
                let nc = (col % 64) as i16 + dc;
                if nc < 0 || nc + 5 > COLS as i16 {
                    return Err("Vị trí mới nằm ngoài breadboard.".into());
                }
                Placed::SevenSeg { col: tb as u16 * 64 + nc as u16, color, common_anode }
            }
            Placed::Pot { col, row, ohms, pos } => {
                let (tb, tc, tr) = match to {
                    Hole::Main { col, row } => (0, col, row),
                    Hole::ExtMain { board, col, row } => (board, col, row),
                    _ => return Err("Chỉ có thể dời biến trở trên vùng lỗ giữa.".into()),
                };
                let (_, fc, fr) = match from {
                    Hole::Main { col, row } => (0, col, row),
                    Hole::ExtMain { board, col, row } => (board, col, row),
                    _ => return Err("Vị trí nguồn không hợp lệ.".into()),
                };
                let dc = tc as i16 - fc as i16;
                let dr = tr as i16 - fr as i16;
                let nc = (col % 64) as i16 + dc;
                if nc < 0 || nc + 3 > COLS as i16 {
                    return Err("Vị trí mới nằm ngoài breadboard.".into());
                }
                Placed::Pot {
                    col: tb as u16 * 64 + nc as u16,
                    row: (row as i16 + dr).clamp(0, (ROWS - 1) as i16) as u8,
                    ohms,
                    pos,
                }
            }
            Placed::Lcd { col, row, size, color } => {
                let (tb, tc, tr) = match to {
                    Hole::Main { col, row } => (0, col, row),
                    Hole::ExtMain { board, col, row } => (board, col, row),
                    _ => return Err("Chỉ có thể dời LCD trên vùng lỗ giữa.".into()),
                };
                let (_, fc, fr) = match from {
                    Hole::Main { col, row } => (0, col, row),
                    Hole::ExtMain { board, col, row } => (board, col, row),
                    _ => return Err("Vị trí nguồn không hợp lệ.".into()),
                };
                let dc = tc as i16 - fc as i16;
                let dr = tr as i16 - fr as i16;
                let nc = (col % 64) as i16 + dc;
                if nc < 0 || nc + 16 > COLS as i16 {
                    return Err("Vị trí mới nằm ngoài breadboard.".into());
                }
                Placed::Lcd {
                    col: tb as u16 * 64 + nc as u16,
                    row: (row as i16 + dr).clamp(0, (ROWS - 1) as i16) as u8,
                    size,
                    color,
                }
            }
            Placed::LcdI2c { col, row, addr, size, color, contrast } => {
                let (tb, tc, tr) = match to {
                    Hole::Main { col, row } => (0, col, row),
                    Hole::ExtMain { board, col, row } => (board, col, row),
                    _ => return Err("Chỉ có thể dời LCD I2C trên vùng lỗ giữa.".into()),
                };
                let (_, fc, fr) = match from {
                    Hole::Main { col, row } => (0, col, row),
                    Hole::ExtMain { board, col, row } => (board, col, row),
                    _ => return Err("Vị trí nguồn không hợp lệ.".into()),
                };
                let dc = tc as i16 - fc as i16;
                let dr = tr as i16 - fr as i16;
                let nc = (col % 64) as i16 + dc;
                if nc < 0 || nc + 4 > COLS as i16 {
                    return Err("Vị trí mới nằm ngoài breadboard.".into());
                }
                Placed::LcdI2c {
                    col: tb as u16 * 64 + nc as u16,
                    row: (row as i16 + dr).clamp(0, (ROWS - 1) as i16) as u8,
                    addr,
                    size,
                    color,
                    contrast,
                }
            }
            Placed::Bjt { col, row, pnp } => {
                let (tb, tc, tr) = match to {
                    Hole::Main { col, row } => (0, col, row),
                    Hole::ExtMain { board, col, row } => (board, col, row),
                    _ => return Err("Chỉ có thể dời transistor trên vùng lỗ giữa.".into()),
                };
                let (_, fc, fr) = match from {
                    Hole::Main { col, row } => (0, col, row),
                    Hole::ExtMain { board, col, row } => (board, col, row),
                    _ => return Err("Vị trí nguồn không hợp lệ.".into()),
                };
                let dc = tc as i16 - fc as i16;
                let dr = tr as i16 - fr as i16;
                let nc = (col % 64) as i16 + dc;
                if nc < 0 || nc + 3 > COLS as i16 {
                    return Err("Vị trí mới nằm ngoài breadboard.".into());
                }
                Placed::Bjt {
                    col: tb as u16 * 64 + nc as u16,
                    row: (row as i16 + dr).clamp(0, (ROWS - 1) as i16) as u8,
                    pnp,
                }
            }
            _ => return Err("Không hỗ trợ kéo dời linh kiện này.".into()),
        };
        Ok((idx, updated))
    }

    pub fn move_part(&mut self, from: Hole, to: Hole, lib: &IcLib) -> Result<(), String> {
        let (idx, updated) = self.preview_move_part(from, to, lib)?;
        let old = self.parts[idx].clone();

        self.parts.remove(idx);
        match self.add(updated, lib) {
            Ok(new_idx) => {
                // Giữ nguyên thứ tự phần tử càng tốt
                if new_idx != idx {
                    let item = self.parts.remove(new_idx);
                    self.parts.insert(idx.min(self.parts.len()), item);
                }
                Ok(())
            }
            Err(e) => {
                self.parts.insert(idx, old);
                Err(e)
            }
        }
    }

    /// Tính trước trạng thái linh kiện `idx` sau khi dời sao cho lỗ `anchor` (thuộc lưới giữa) đến lỗ `to`.
    pub fn preview_translate_part(&self, idx: usize, anchor: Hole, to: Hole) -> Result<Placed, String> {
        check_hole(to)?;
        let main = |h: Hole| match h {
            Hole::Main { col, row } => Some((0u8, col, row)),
            Hole::ExtMain { board, col, row } => Some((board, col, row)),
            _ => None,
        };
        let (Some((_, fc, fr)), Some((tb, tc, tr))) = (main(anchor), main(to)) else {
            return Err("Chỉ có thể dời linh kiện trong vùng lỗ giữa của breadboard.".into());
        };
        let dc = tc as i16 - fc as i16;
        let dr = tr as i16 - fr as i16;
        let Some(old) = self.parts.get(idx).cloned() else {
            return Err("Không tìm thấy linh kiện để di chuyển.".into());
        };
        let shift = |h: Hole| -> Result<Hole, String> {
            let Some((_, c, r)) = main(h) else {
                return Err("Linh kiện có chân ở ray nguồn/kit, hãy kéo từng chân.".into());
            };
            let nc = c as i16 + dc;
            let nr = r as i16 + dr;
            if nc < 0 || nc >= COLS as i16 || nr < 0 || nr >= ROWS as i16 {
                return Err("Vị trí mới nằm ngoài breadboard.".into());
            }
            Ok(Hole::main_at(tb, nc as u8, nr as u8))
        };
        let shift_col_span = |col: u16, span: u8| -> Result<u16, String> {
            let nc = (col % 64) as i16 + dc;
            if nc < 0 || nc + span as i16 > COLS as i16 {
                return Err("Vị trí mới nằm ngoài breadboard.".into());
            }
            Ok(tb as u16 * 64 + nc as u16)
        };
        match old {
            Placed::Wire { a, b, color, bends } => Ok(Placed::Wire { a: shift(a)?, b: shift(b)?, color, bends }),
            Placed::Resistor { a, b, ohms } => Ok(Placed::Resistor { a: shift(a)?, b: shift(b)?, ohms }),
            Placed::Capacitor { a, b, farads, polarized } => Ok(Placed::Capacitor { a: shift(a)?, b: shift(b)?, farads, polarized }),
            Placed::Led { anode, cathode, color } => Ok(Placed::Led { anode: shift(anode)?, cathode: shift(cathode)?, color }),
            Placed::Diode { anode, cathode, vf, vz } => Ok(Placed::Diode { anode: shift(anode)?, cathode: shift(cathode)?, vf, vz }),
            Placed::Ic { kind, col, flip } => Ok(Placed::Ic { kind, col: shift_col_span(col, 1)?, flip }),
            Placed::Dip { positions, col, flip, on } => Ok(Placed::Dip { positions, col: shift_col_span(col, positions)?, flip, on }),
            Placed::Button { col, pressed } => Ok(Placed::Button { col: shift_col_span(col, 3)?, pressed }),
            Placed::SevenSeg { col, color, common_anode } => Ok(Placed::SevenSeg {
                col: shift_col_span(col, 5)?,
                color,
                common_anode,
            }),
            Placed::Pot { col, row, ohms, pos } => {
                let nr = row as i16 + dr;
                if nr < 0 || nr >= ROWS as i16 {
                    return Err("Vị trí mới nằm ngoài breadboard.".into());
                }
                Ok(Placed::Pot { col: shift_col_span(col, 3)?, row: nr as u8, ohms, pos })
            }
            Placed::Lcd { col, row, size, color } => {
                let nr = row as i16 + dr;
                if nr < 0 || nr >= ROWS as i16 {
                    return Err("Vị trí mới nằm ngoài breadboard.".into());
                }
                Ok(Placed::Lcd { col: shift_col_span(col, 16)?, row: nr as u8, size, color })
            }
            Placed::LcdI2c { col, row, addr, size, color, contrast } => {
                let nr = row as i16 + dr;
                if nr < 0 || nr >= ROWS as i16 {
                    return Err("Vị trí mới nằm ngoài breadboard.".into());
                }
                Ok(Placed::LcdI2c { col: shift_col_span(col, 4)?, row: nr as u8, addr, size, color, contrast })
            }
            Placed::Bjt { col, row, pnp } => {
                let nr = row as i16 + dr;
                if nr < 0 || nr >= ROWS as i16 {
                    return Err("Vị trí mới nằm ngoài breadboard.".into());
                }
                Ok(Placed::Bjt { col: shift_col_span(col, 3)?, row: nr as u8, pnp })
            }
            Placed::Supply { plus, minus, volts, on } => Ok(Placed::Supply { plus: shift(plus)?, minus: shift(minus)?, volts, on }),
            Placed::Generator { out, gnd, freq, vpp, offset, on, wave } => Ok(Placed::Generator {
                out: shift(out)?,
                gnd: shift(gnd)?,
                freq,
                vpp,
                offset,
                on,
                wave,
            }),
            Placed::Probe { hole, ch } => Ok(Placed::Probe { hole: shift(hole)?, ch }),
        }
    }

    /// Kiểm tra xem linh kiện `idx` sau khi dời thành `updated` có hợp lệ (không trùng chân / không vượt biên) không.
    pub fn can_place_moved(&self, idx: usize, updated: &Placed, lib: &IcLib) -> bool {
        let mut tmp = self.clone();
        if idx >= tmp.parts.len() {
            return false;
        }
        tmp.parts.remove(idx);
        tmp.add(updated.clone(), lib).is_ok()
    }

    /// Dời nguyên cả linh kiện `idx` sao cho lỗ `anchor` (thuộc lưới giữa) đến lỗ `to`.
    pub fn translate_part(&mut self, idx: usize, anchor: Hole, to: Hole, lib: &IcLib) -> Result<(), String> {
        let updated = self.preview_translate_part(idx, anchor, to)?;
        let Some(old) = self.parts.get(idx).cloned() else {
            return Err("Không tìm thấy linh kiện để di chuyển.".into());
        };
        self.parts.remove(idx);
        match self.add(updated, lib) {
            Ok(new_idx) => {
                if new_idx != idx {
                    let item = self.parts.remove(new_idx);
                    self.parts.insert(idx.min(self.parts.len()), item);
                }
                Ok(())
            }
            Err(e) => {
                self.parts.insert(idx, old);
                Err(e)
            }
        }
    }

    pub fn build(&self, lib: &IcLib) -> Result<Built, String> {
        self.build_for(lib, BoardKind::De2)
    }

    pub fn build_for(&self, lib: &IcLib, kind: BoardKind) -> Result<Built, String> {
        let mut key_to_id: HashMap<NodeKey, usize> = HashMap::new();
        fn ensure_key(key_to_id: &mut HashMap<NodeKey, usize>, k: NodeKey, uf_size: &mut usize) -> usize {
            if let Some(&id) = key_to_id.get(&k) {
                id
            } else {
                let id = *uf_size;
                *uf_size += 1;
                key_to_id.insert(k, id);
                id
            }
        }

        let mut uf_size = 0usize;
        let mut wire_pairs = Vec::new();
        for p in &self.parts {
            let holes = self.holes_of(p, lib)?;
            for h in holes {
                ensure_key(&mut key_to_id, node_key(h), &mut uf_size);
            }
            if let Placed::Wire { a, b, .. } = p {
                let ia = ensure_key(&mut key_to_id, node_key(*a), &mut uf_size);
                let ib = ensure_key(&mut key_to_id, node_key(*b), &mut uf_size);
                wire_pairs.push((ia, ib));
            }
        }

        let mut ard_boards: Vec<u8> = key_to_id.keys().filter_map(|k| if let NodeKey::Arduino(b, _) = k { Some(*b) } else { None }).collect();
        if self.uno && !ard_boards.contains(&0) { ard_boards.push(0); }
        ard_boards.sort_unstable();
        ard_boards.dedup();
        for ab in &ard_boards {
            for pin in [70u8, 71, 72, 73, 74, 75] {
                ensure_key(&mut key_to_id, NodeKey::Arduino(*ab, pin), &mut uf_size);
            }
        }
        let mut l298_boards: Vec<u8> = key_to_id.keys().filter_map(|k| if let NodeKey::L298n(b, _) = k { Some(*b) } else { None }).collect();
        l298_boards.sort_unstable();
        l298_boards.dedup();
        for lb in &l298_boards {
            for pin in 0..=12u8 {
                ensure_key(&mut key_to_id, NodeKey::L298n(*lb, pin), &mut uf_size);
            }
        }
        let mut motor_boards: Vec<u8> = key_to_id.keys().filter_map(|k| if let NodeKey::Motor(b, _) = k { Some(*b) } else { None }).collect();
        motor_boards.sort_unstable();
        motor_boards.dedup();
        for mb in &motor_boards {
            ensure_key(&mut key_to_id, NodeKey::Motor(*mb, 0), &mut uf_size);
            ensure_key(&mut key_to_id, NodeKey::Motor(*mb, 1), &mut uf_size);
        }
        let mut servo_boards: Vec<u8> = key_to_id.keys().filter_map(|k| if let NodeKey::Servo(b, _) = k { Some(*b) } else { None }).collect();
        servo_boards.sort_unstable();
        servo_boards.dedup();
        for sb in &servo_boards {
            for pin in 0..3u8 {
                ensure_key(&mut key_to_id, NodeKey::Servo(*sb, pin), &mut uf_size);
            }
        }
        let mut hcsr04_boards: Vec<u8> = key_to_id.keys().filter_map(|k| if let NodeKey::Hcsr04(b, _) = k { Some(*b) } else { None }).collect();
        hcsr04_boards.sort_unstable();
        hcsr04_boards.dedup();
        for hb in &hcsr04_boards {
            for pin in 0..4u8 {
                ensure_key(&mut key_to_id, NodeKey::Hcsr04(*hb, pin), &mut uf_size);
            }
        }
        let mut scope_boards: Vec<u8> = key_to_id.keys().filter_map(|k| if let NodeKey::Scope(b, _) = k { Some(*b) } else { None }).collect();
        scope_boards.sort_unstable();
        scope_boards.dedup();
        for sb in &scope_boards {
            for pin in 0..4u8 {
                ensure_key(&mut key_to_id, NodeKey::Scope(*sb, pin), &mut uf_size);
            }
        }
        let mut supply_boards: Vec<u8> = key_to_id.keys().filter_map(|k| if let NodeKey::Supply(b, _) = k { Some(*b) } else { None }).collect();
        supply_boards.sort_unstable();
        supply_boards.dedup();
        for sb in &supply_boards {
            ensure_key(&mut key_to_id, NodeKey::Supply(*sb, 0), &mut uf_size);
            ensure_key(&mut key_to_id, NodeKey::Supply(*sb, 1), &mut uf_size);
        }
        let mut gen_boards: Vec<u8> = key_to_id.keys().filter_map(|k| if let NodeKey::Gen(b, _) = k { Some(*b) } else { None }).collect();
        gen_boards.sort_unstable();
        gen_boards.dedup();
        for gb in &gen_boards {
            ensure_key(&mut key_to_id, NodeKey::Gen(*gb, 0), &mut uf_size);
            ensure_key(&mut key_to_id, NodeKey::Gen(*gb, 1), &mut uf_size);
        }
        for fp in &self.free_parts {
            for pin in 0..fp.pin_count(lib) {
                ensure_key(&mut key_to_id, NodeKey::Free(fp.id, pin), &mut uf_size);
            }
        }
        let mut de2_kits: Vec<u8> = key_to_id.keys().filter_map(|k| if let NodeKey::De2(b, _) = k { Some(b / 2) } else { None }).collect();
        if self.de2 && !de2_kits.contains(&0) { de2_kits.push(0); }
        de2_kits.sort_unstable();
        de2_kits.dedup();
        let banks_per = if kind == BoardKind::De10 { 1 } else { 2 };
        for dk in &de2_kits {
            for lb in 0..banks_per {
                for pin in [DE2_VCC5, DE2_VCC33, 12, 30] {
                    ensure_key(&mut key_to_id, NodeKey::De2(dk * 2 + lb, pin), &mut uf_size);
                }
            }
        }

        let mut uf = UnionFind::new(uf_size.max(1));
        for (a, b) in wire_pairs {
            uf.union(a, b);
        }

        let mut root_to_net: HashMap<usize, Net> = HashMap::new();
        let mut n_nets = 0usize;
        let mut hole_nets = HashMap::new();
        for (&k, &id) in &key_to_id {
            let root = uf.find(id);
            let net = *root_to_net.entry(root).or_insert_with(|| {
                let n = n_nets;
                n_nets += 1;
                n
            });
            hole_nets.insert(k, net);
        }

        let net_of = |h: Hole| -> Net {
            hole_nets[&node_key(h)]
        };

        let mut circuit = Circuit { n_nets, parts: vec![] };
        let mut part_map = Vec::with_capacity(self.parts.len());
        let mut probes = Vec::new();
        let mut gpio = Vec::new();

        for p in &self.parts {
            let mut indices = Vec::new();
            match p {
                Placed::Wire { .. } => {}
                Placed::Resistor { a, b, ohms } => {
                    indices.push(circuit.parts.len());
                    circuit.parts.push(Part::Resistor { a: net_of(*a), b: net_of(*b), ohms: *ohms });
                }
                Placed::Capacitor { a, b, farads, polarized } => {
                    indices.push(circuit.parts.len());
                    circuit.parts.push(Part::Capacitor { a: net_of(*a), b: net_of(*b), farads: *farads, polarized: *polarized });
                }
                Placed::Led { anode, cathode, color } => {
                    indices.push(circuit.parts.len());
                    circuit.parts.push(Part::Led { a: net_of(*anode), k: net_of(*cathode), color: *color });
                }
                Placed::Diode { anode, cathode, vf, vz } => {
                    indices.push(circuit.parts.len());
                    circuit.parts.push(Part::Diode { a: net_of(*anode), k: net_of(*cathode), vf: *vf, vz: *vz });
                }
                Placed::Ic { kind: ic_name, col, flip } => {
                    let ic = lib.get(ic_name).ok_or_else(|| format!("Không tìm thấy IC '{ic_name}'."))?;
                    let n = ic.n_pins();
                    let pins = (1..=n).map(|q| net_of(dip_pin_hole(n, *col, *flip, q))).collect();
                    indices.push(circuit.parts.len());
                    circuit.parts.push(Part::Ic { ic, pins, label: ic_name.clone() });
                }
                Placed::Dip { positions, col, flip, on } => {
                    let n = (*positions as usize) * 2;
                    for sw in 0..*positions as usize {
                        let pa = dip_pin_hole(n, *col, *flip, sw + 1);
                        let pb = dip_pin_hole(n, *col, *flip, n - sw);
                        let closed = on.get(sw).copied().unwrap_or(false);
                        indices.push(circuit.parts.len());
                        circuit.parts.push(Part::Switch { a: net_of(pa), b: net_of(pb), closed });
                    }
                }
                Placed::Supply { plus, minus, volts, on } => {
                    indices.push(circuit.parts.len());
                    circuit.parts.push(Part::Supply {
                        plus: net_of(*plus),
                        minus: net_of(*minus),
                        volts: *volts,
                        on: *on,
                    });
                }
                Placed::Generator { out, gnd, freq, vpp, offset, on, wave } => {
                    indices.push(circuit.parts.len());
                    circuit.parts.push(Part::Generator {
                        out: net_of(*out),
                        gnd: net_of(*gnd),
                        freq: *freq,
                        v_high: offset + vpp * 0.5,
                        v_low: offset - vpp * 0.5,
                        high: false,
                        on: *on,
                        wave: *wave,
                    });
                }
                Placed::Probe { hole, ch } => {
                    probes.push((*ch, net_of(*hole)));
                }
                Placed::SevenSeg { col, color, common_anode } => {
                    let ps = seven_seg_pins(*col);
                    // g, f, a, b dùng com_bot (ps[2]); e, d, c, dp dùng com_top (ps[7])
                    // Nối luôn 2 chân common bên trong để dù cắm bên nào cũng sáng đúng
                    indices.push(circuit.parts.len());
                    circuit.parts.push(Part::Switch { a: net_of(ps[2]), b: net_of(ps[7]), closed: true });
                    for (seg_idx, com_idx) in [
                        (3, 2), // a
                        (4, 2), // b
                        (8, 7), // c
                        (6, 7), // d
                        (5, 7), // e
                        (1, 2), // f
                        (0, 2), // g
                        (9, 7), // dp
                    ] {
                        let (a, k) = if *common_anode {
                            (net_of(ps[com_idx]), net_of(ps[seg_idx]))
                        } else {
                            (net_of(ps[seg_idx]), net_of(ps[com_idx]))
                        };
                        indices.push(circuit.parts.len());
                        circuit.parts.push(Part::Led {
                            a,
                            k,
                            color: *color,
                        });
                    }
                }
                Placed::Pot { col, row, ohms, pos } => {
                    let ps = pot_pins(*col, *row);
                    indices.push(circuit.parts.len());
                    circuit.parts.push(Part::Pot {
                        a: net_of(ps[0]),
                        w: net_of(ps[1]),
                        b: net_of(ps[2]),
                        ohms: *ohms,
                        pos: *pos,
                    });
                }
                Placed::Lcd { col, row, size, .. } => {
                    let ps = lcd_pins(*col, *row).into_iter().map(&net_of).collect();
                    indices.push(circuit.parts.len());
                    circuit.parts.push(Part::Lcd {
                        pins: ps,
                        size: *size,
                        label: size.label().into(),
                    });
                }
                Placed::LcdI2c { col, row, addr, size, contrast, .. } => {
                    let ps = lcd_i2c_pins(*col, *row).into_iter().map(&net_of).collect();
                    indices.push(circuit.parts.len());
                    circuit.parts.push(Part::LcdI2c {
                        pins: ps,
                        addr: *addr,
                        size: *size,
                        contrast: *contrast,
                        label: format!("{} I2C", size.label()),
                    });
                }
                Placed::Bjt { col, row, pnp } => {
                    let ps = bjt_pins(*col, *row);
                    indices.push(circuit.parts.len());
                    circuit.parts.push(Part::Bjt {
                        e: net_of(ps[0]),
                        c: net_of(ps[1]),
                        b: net_of(ps[2]),
                        pnp: *pnp,
                        label: if *pnp { "BD140".into() } else { "BD139".into() },
                    });
                }
                Placed::Button { col, pressed } => {
                    let ps = button_pins(*col);
                    indices.push(circuit.parts.len());
                    circuit.parts.push(Part::Switch {
                        a: net_of(ps[0]),
                        b: net_of(ps[1]),
                        closed: *pressed,
                    });
                    indices.push(circuit.parts.len());
                    circuit.parts.push(Part::Switch {
                        a: net_of(ps[2]),
                        b: net_of(ps[3]),
                        closed: *pressed,
                    });
                }
            }
            part_map.push(indices);
        }

        let mut free_map: HashMap<u16, Vec<usize>> = HashMap::new();
        for fp in &self.free_parts {
            let mut indices = Vec::new();
            let pin_net = |pin: u8| net_of(Hole::Free { id: fp.id, pin });
            match &fp.kind {
                FreePartKind::Resistor { ohms } => {
                    indices.push(circuit.parts.len());
                    circuit.parts.push(Part::Resistor { a: pin_net(0), b: pin_net(1), ohms: *ohms });
                }
                FreePartKind::Capacitor { farads, polarized } => {
                    indices.push(circuit.parts.len());
                    circuit.parts.push(Part::Capacitor { a: pin_net(0), b: pin_net(1), farads: *farads, polarized: *polarized });
                }
                FreePartKind::Led { color } => {
                    indices.push(circuit.parts.len());
                    circuit.parts.push(Part::Led { a: pin_net(0), k: pin_net(1), color: *color });
                }
                FreePartKind::Diode { vf, vz } => {
                    indices.push(circuit.parts.len());
                    circuit.parts.push(Part::Diode { a: pin_net(0), k: pin_net(1), vf: *vf, vz: *vz });
                }
                FreePartKind::Button { pressed } => {
                    indices.push(circuit.parts.len());
                    circuit.parts.push(Part::Switch { a: pin_net(0), b: pin_net(1), closed: *pressed });
                    indices.push(circuit.parts.len());
                    circuit.parts.push(Part::Switch { a: pin_net(2), b: pin_net(3), closed: *pressed });
                }
                FreePartKind::Pot { ohms, pos } => {
                    indices.push(circuit.parts.len());
                    circuit.parts.push(Part::Pot { a: pin_net(0), w: pin_net(1), b: pin_net(2), ohms: *ohms, pos: *pos });
                }
                FreePartKind::Dip { positions, on } => {
                    let n = (*positions as usize) * 2;
                    for sw in 0..*positions as usize {
                        let closed = on.get(sw).copied().unwrap_or(false);
                        indices.push(circuit.parts.len());
                        circuit.parts.push(Part::Switch {
                            a: pin_net(sw as u8),
                            b: pin_net((n - 1 - sw) as u8),
                            closed,
                        });
                    }
                }
                FreePartKind::Ic { kind: ic_name } => {
                    let ic = lib.get(ic_name).ok_or_else(|| format!("Không tìm thấy IC '{ic_name}'."))?;
                    let n = ic.n_pins() as u8;
                    let pins = (0..n).map(pin_net).collect();
                    indices.push(circuit.parts.len());
                    circuit.parts.push(Part::Ic { ic, pins, label: ic_name.clone() });
                }
                FreePartKind::SevenSeg { color, common_anode } => {
                    indices.push(circuit.parts.len());
                    circuit.parts.push(Part::Switch { a: pin_net(2), b: pin_net(7), closed: true });
                    for (seg_idx, com_idx) in [
                        (3u8, 2u8), // a
                        (4, 2),     // b
                        (8, 7),     // c
                        (6, 7),     // d
                        (5, 7),     // e
                        (1, 2),     // f
                        (0, 2),     // g
                        (9, 7),     // dp
                    ] {
                        let (a, k) = if *common_anode {
                            (pin_net(com_idx), pin_net(seg_idx))
                        } else {
                            (pin_net(seg_idx), pin_net(com_idx))
                        };
                        indices.push(circuit.parts.len());
                        circuit.parts.push(Part::Led {
                            a,
                            k,
                            color: *color,
                        });
                    }
                }
                FreePartKind::Lcd { size, .. } => {
                    let pins = (0..16u8).map(pin_net).collect();
                    indices.push(circuit.parts.len());
                    circuit.parts.push(Part::Lcd {
                        pins,
                        size: *size,
                        label: size.label().into(),
                    });
                }
                FreePartKind::LcdI2c { addr, size, contrast, .. } => {
                    let pins = (0..4u8).map(pin_net).collect();
                    indices.push(circuit.parts.len());
                    circuit.parts.push(Part::LcdI2c {
                        pins,
                        addr: *addr,
                        size: *size,
                        contrast: *contrast,
                        label: format!("{} I2C", size.label()),
                    });
                }
                FreePartKind::Bjt { pnp } => {
                    indices.push(circuit.parts.len());
                    circuit.parts.push(Part::Bjt {
                        e: pin_net(0),
                        c: pin_net(1),
                        b: pin_net(2),
                        pnp: *pnp,
                        label: if *pnp { "BD140".into() } else { "BD139".into() },
                    });
                }
            }
            free_map.insert(fp.id, indices);
        }

        // Thêm nguồn nội bộ trên header của DE2/DE10 và các chân GPIO đang được nối dây
        for dk in &de2_kits {
            for lb in 0..banks_per {
                let bank = dk * 2 + lb;
                let gnd = hole_nets[&NodeKey::De2(bank, 12)];
                let gnd2 = hole_nets[&NodeKey::De2(bank, 30)];
                if gnd != gnd2 {
                    circuit.parts.push(Part::Switch { a: gnd, b: gnd2, closed: true });
                }
                let v5 = hole_nets[&NodeKey::De2(bank, DE2_VCC5)];
                let v33 = hole_nets[&NodeKey::De2(bank, DE2_VCC33)];
                circuit.parts.push(Part::Supply { plus: v5, minus: gnd, volts: 5.0, on: true });
                circuit.parts.push(Part::Supply { plus: v33, minus: gnd, volts: 3.3, on: true });
            }
        }
        if !de2_kits.is_empty() {
            let mut seen_gpio = HashSet::new();
            for (&k, &net) in &hole_nets {
                if let NodeKey::De2(bank, pin) = k {
                    if let Some(bit) = gpio_index(pin) {
                        let (mapped_bank, mapped_bit) = if kind == BoardKind::De10 && (bank % 2) == 1 && bit < 10 {
                            (bank - 1, bit + 20)
                        } else {
                            (bank, bit)
                        };
                        if seen_gpio.insert((mapped_bank, mapped_bit, net)) {
                            let pi = circuit.parts.len();
                            circuit.parts.push(Part::Gpio { net, level: Logic::Z });
                            gpio.push((mapped_bank, mapped_bit, pi));
                        }
                    }
                }
            }
        }

        let mut arduino = Vec::new();
        let mut arduino_gnd = Vec::new();
        for ab in &ard_boards {
            let g0 = hole_nets[&NodeKey::Arduino(*ab, 72)];
            let gnds = [
                g0,
                hole_nets[&NodeKey::Arduino(*ab, 73)],
                hole_nets[&NodeKey::Arduino(*ab, 74)],
                hole_nets[&NodeKey::Arduino(*ab, 75)],
            ];
            arduino_gnd.push((*ab, gnds));
            for gp in [73u8, 74, 75] {
                let gx = hole_nets[&NodeKey::Arduino(*ab, gp)];
                if gx != g0 {
                    circuit.parts.push(Part::Switch { a: g0, b: gx, closed: true });
                }
            }
            circuit.parts.push(Part::Supply { plus: hole_nets[&NodeKey::Arduino(*ab, 70)], minus: g0, volts: 5.0, on: true });
            circuit.parts.push(Part::Supply { plus: hole_nets[&NodeKey::Arduino(*ab, 71)], minus: g0, volts: 3.3, on: true });
        }
        if !ard_boards.is_empty() {
            for (&k, &net) in &hole_nets {
                if let NodeKey::Arduino(b, pin) = k {
                    if pin <= 69 {
                        let pi = circuit.parts.len();
                        circuit.parts.push(Part::Driver { net, volts: None, r_out: 40.0 });
                        arduino.push((b, pin, pi));
                    }
                }
            }
        }

        let mut l298n = Vec::new();
        for lb in &l298_boards {
            let nets: Vec<Net> = (0..=12u8).map(|pin| hole_nets[&NodeKey::L298n(*lb, pin)]).collect();
            let mut outs = [0usize; 5];
            for o in 0..4 {
                let pi = circuit.parts.len();
                circuit.parts.push(Part::Driver { net: nets[o], volts: None, r_out: 1.0 });
                outs[o] = pi;
            }
            // Ổn áp 78M05 trên bo L298N: hạ áp từ +12V (nets[4]) xuống +5V (nets[6])
            let reg_pi = circuit.parts.len();
            circuit.parts.push(Part::Driver { net: nets[6], volts: None, r_out: 0.5 });
            outs[4] = reg_pi;
            l298n.push((*lb, nets, outs));
        }
        let mut motor = Vec::new();
        for mb in &motor_boards {
            let np = hole_nets[&NodeKey::Motor(*mb, 0)];
            let nm = hole_nets[&NodeKey::Motor(*mb, 1)];
            circuit.parts.push(Part::Resistor { a: np, b: nm, ohms: 24.0 });
            motor.push((*mb, np, nm));
        }
        let mut servo = Vec::new();
        for sb in &servo_boards {
            let ng = hole_nets[&NodeKey::Servo(*sb, 0)];
            let nv = hole_nets[&NodeKey::Servo(*sb, 1)];
            let ns = hole_nets[&NodeKey::Servo(*sb, 2)];
            circuit.parts.push(Part::Resistor { a: nv, b: ng, ohms: 100.0 });
            circuit.parts.push(Part::Resistor { a: ns, b: ng, ohms: 100_000.0 });
            servo.push((*sb, ng, nv, ns));
        }
        let mut hcsr04 = Vec::new();
        for hb in &hcsr04_boards {
            let nv = hole_nets[&NodeKey::Hcsr04(*hb, 0)];
            let nt = hole_nets[&NodeKey::Hcsr04(*hb, 1)];
            let ne = hole_nets[&NodeKey::Hcsr04(*hb, 2)];
            let ng = hole_nets[&NodeKey::Hcsr04(*hb, 3)];
            circuit.parts.push(Part::Resistor { a: nv, b: ng, ohms: 330.0 });
            circuit.parts.push(Part::Resistor { a: nt, b: ng, ohms: 100_000.0 });
            let echo_pi = circuit.parts.len();
            circuit.parts.push(Part::Driver { net: ne, volts: None, r_out: 40.0 });
            hcsr04.push((*hb, nv, nt, ne, ng, echo_pi));
        }
        let mut scope = Vec::new();
        for sb in &scope_boards {
            let nets: Vec<Net> = (0..4u8).map(|pin| hole_nets[&NodeKey::Scope(*sb, pin)]).collect();
            for &pin_net in &nets[0..3] {
                circuit.parts.push(Part::Resistor { a: pin_net, b: nets[3], ohms: 1_000_000.0 });
            }
            scope.push((*sb, nets));
        }
        let supply_bench: Vec<(u8, Net, Net)> = supply_boards
            .iter()
            .map(|&sb| (sb, hole_nets[&NodeKey::Supply(sb, 0)], hole_nets[&NodeKey::Supply(sb, 1)]))
            .collect();
        let gen_bench: Vec<(u8, Net, Net)> = gen_boards
            .iter()
            .map(|&gb| (gb, hole_nets[&NodeKey::Gen(gb, 0)], hole_nets[&NodeKey::Gen(gb, 1)]))
            .collect();

        Ok(Built {
            circuit,
            part_map,
            free_map,
            probes,
            gpio,
            arduino,
            arduino_gnd,
            l298n,
            motor,
            servo,
            hcsr04,
            scope,
            supply_bench,
            gen_bench,
            hole_nets,
        })
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::circuit::Part;

    #[test]
    fn seven_seg_common_anode_and_cathode_polarity_and_color() {
        let lib = IcLib::default();
        for common_anode in [true, false] {
            let mut board = Board::default();
            board
                .add(
                    Placed::SevenSeg {
                        col: 10,
                        color: LedColor::Blue,
                        common_anode,
                    },
                    &lib,
                )
                .unwrap();
            // Hàng 7 (ps[2], ps[3]) nối chung cột trên nửa dưới breadboard (rows 5..=9)
            let com_tie = Hole::Main { col: 12, row: 9 };
            let seg_a_tie = Hole::Main { col: 13, row: 9 };
            let plus_hole = Hole::Rail { rail: 0, idx: 0 };
            let minus_hole = Hole::Rail { rail: 1, idx: 0 };
            let plus_tie = Hole::Rail { rail: 0, idx: 1 };
            let minus_tie = Hole::Rail { rail: 1, idx: 1 };
            board
                .add(
                    Placed::Supply {
                        plus: plus_hole,
                        minus: minus_hole,
                        volts: 5.0,
                        on: true,
                    },
                    &lib,
                )
                .unwrap();
            if common_anode {
                board
                    .add(Placed::Wire { a: plus_tie, b: com_tie, color: WireColor::Red, bends: vec![] }, &lib)
                    .unwrap();
                board
                    .add(Placed::Resistor { a: seg_a_tie, b: minus_tie, ohms: 330.0 }, &lib)
                    .unwrap();
            } else {
                board
                    .add(Placed::Wire { a: minus_tie, b: com_tie, color: WireColor::Black, bends: vec![] }, &lib)
                    .unwrap();
                board
                    .add(Placed::Resistor { a: plus_tie, b: seg_a_tie, ohms: 330.0 }, &lib)
                    .unwrap();
            }

            let built = board.build(&lib).unwrap();
            let ci = built.part_map[0][1]; // segment 'a'
            assert!(matches!(built.circuit.parts[ci], Part::Led { color: LedColor::Blue, .. }));
            let sol = built.circuit.solve(&mut crate::circuit::State::default());
            let br = sol.led.get(&ci).map(|l| l.brightness).unwrap_or(0.0);
            assert!(br > 0.1, "expected segment a to light up for common_anode={common_anode}, got {br}");
        }
    }

    #[test]
    fn servo_and_hcsr04_nets_built() {
        let lib = IcLib::default();
        let mut board = Board::default();
        board
            .add(
                Placed::Wire {
                    a: Hole::Arduino { board: 0, pin: 9 },
                    b: Hole::Servo { board: 0, pin: 2 },
                    color: WireColor::Orange,
                    bends: vec![],
                },
                &lib,
            )
            .unwrap();
        board
            .add(
                Placed::Wire {
                    a: Hole::Arduino { board: 0, pin: 7 },
                    b: Hole::Hcsr04 { board: 0, pin: 1 },
                    color: WireColor::Yellow,
                    bends: vec![],
                },
                &lib,
            )
            .unwrap();
        let built = board.build(&lib).unwrap();
        assert_eq!(built.servo.len(), 1);
        assert_eq!(built.hcsr04.len(), 1);
    }

    #[test]
    fn lcd_legacy_json_and_2004_roundtrip() {
        let legacy_placed: Placed = serde_json::from_str(r#"{"Lcd":{"col":5,"row":3}}"#).unwrap();
        assert_eq!(
            legacy_placed,
            Placed::Lcd { col: 5, row: 3, size: LcdSize::C16x2, color: LcdColor::Green }
        );
        let legacy_i2c: Placed = serde_json::from_str(r#"{"LcdI2c":{"col":5,"row":3,"addr":39}}"#).unwrap();
        assert_eq!(
            legacy_i2c,
            Placed::LcdI2c {
                col: 5,
                row: 3,
                addr: 39,
                size: LcdSize::C16x2,
                color: LcdColor::Blue,
                contrast: 0.70,
            }
        );
        let legacy_free: FreePart = serde_json::from_str(r#"{"id":1,"kind":"Lcd","x":10.0,"y":20.0,"rot":0}"#).unwrap();
        assert_eq!(
            legacy_free.kind,
            FreePartKind::Lcd { size: LcdSize::C16x2, color: LcdColor::Green }
        );

        let fp_2004 = FreePart {
            id: 2,
            kind: FreePartKind::LcdI2c {
                addr: 0x26,
                size: LcdSize::C20x4,
                color: LcdColor::Green,
                contrast: 0.55,
            },
            x: 100.0,
            y: 50.0,
            rot: 1,
        };
        let json = serde_json::to_string(&fp_2004).unwrap();
        let back: FreePart = serde_json::from_str(&json).unwrap();
        assert_eq!(back, fp_2004);
    }
}
