//! Prelab Lab 1, câu 6 và 7 (PDF tr.11-12): đọc trạng thái công tắc DIP và LED. Đáp án do lõi mạch tự tính.
use crate::circuit::{Circuit, LedColor, Part, State};
use crate::logic::Logic;

/// Câu 6: bốn hình DIP switch. `true` = cần gạt ở phía "ON" (dưới, nơi in chữ ON xoay ngược), thứ tự X, Y, Z, W
/// từ trái sang phải trong hình (công tắc 4,3,2,1 của DIP xoay 180°).
/// verified=false: vị trí cần gạt đọc từ hình PDF bằng mắt (hình 85-300 dpi), chưa có lời giải của giảng viên để đối chiếu.
pub const Q6_ON: [[bool; 4]; 4] = [
    [true, true, true, true],
    [false, true, false, true],
    [false, true, false, false],
    [false, false, false, false],
];

/// Mạch Hình 1.9 (bên phải): điện trở 10 kΩ kéo lên +5 V, công tắc nối xuống GND. Mức logic tại X, Y, Z, W.
pub fn q6_levels(on: [bool; 4]) -> [Logic; 4] {
    let mut out = [Logic::X; 4];
    for (i, o) in out.iter_mut().enumerate() {
        let mut c = Circuit { n_nets: 3, parts: vec![] }; // 0 = +5V, 1 = GND, 2 = tín hiệu
        c.parts.push(Part::Supply { plus: 0, minus: 1, volts: 5.0, on: true });
        c.parts.push(Part::Resistor { a: 0, b: 2, ohms: 10_000.0 });
        c.parts.push(Part::Switch { a: 2, b: 1, closed: on[i] });
        *o = c.solve(&mut State::default()).level[2];
    }
    out
}

/// Câu 7: LED sáng không. `active_low = true`: mạch bên trái (anode qua 1 kΩ lên +5 V, cathode nối f);
/// `false`: mạch bên phải (f qua 1 kΩ tới anode, cathode xuống GND).
pub fn q7_lit(active_low: bool, f: bool) -> bool {
    let mut c = Circuit { n_nets: 4, parts: vec![] }; // 0 = +5V, 1 = GND, 2 = f, 3 = giữa
    c.parts.push(Part::Supply { plus: 0, minus: 1, volts: 5.0, on: true });
    c.parts.push(Part::Drive { net: 2, level: Logic::from_bool(f) });
    if active_low {
        c.parts.push(Part::Resistor { a: 0, b: 3, ohms: 1000.0 });
        c.parts.push(Part::Led { a: 3, k: 2, color: LedColor::Red });
    } else {
        c.parts.push(Part::Resistor { a: 2, b: 3, ohms: 1000.0 });
        c.parts.push(Part::Led { a: 3, k: 1, color: LedColor::Red });
    }
    let led_idx = c.parts.len() - 1;
    let s = c.solve(&mut State::default());
    s.led[&led_idx].brightness >= 0.15
}

/// Câu 7: f1..f4 = 0,1,1,0; LED 1,2 ở mạch tích cực thấp, LED 3,4 ở mạch tích cực cao.
pub const Q7_F: [bool; 4] = [false, true, true, false];
pub fn q7_answers() -> [bool; 4] {
    [q7_lit(true, Q7_F[0]), q7_lit(true, Q7_F[1]), q7_lit(false, Q7_F[2]), q7_lit(false, Q7_F[3])]
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::logic::Logic::*;

    #[test]
    fn q6_answers() {
        // công tắc gạt ON = nối xuống GND = 0; OFF = kéo lên = 1
        assert_eq!(q6_levels(Q6_ON[0]), [L0, L0, L0, L0]);
        assert_eq!(q6_levels(Q6_ON[1]), [L1, L0, L1, L0]);
        assert_eq!(q6_levels(Q6_ON[2]), [L1, L0, L1, L1]);
        assert_eq!(q6_levels(Q6_ON[3]), [L1, L1, L1, L1]);
    }

    #[test]
    fn q7_answers_match_hand_analysis() {
        // f = 0,1,1,0: LED1 (f=0, tích cực thấp) sáng; LED2 (f=1) tắt; LED3 (f=1, tích cực cao) sáng; LED4 (f=0) tắt
        assert_eq!(q7_answers(), [true, false, true, false]);
    }
}
