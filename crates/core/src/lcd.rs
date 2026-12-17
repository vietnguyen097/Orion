//! Mô hình bộ điều khiển LCD HD44780U (module 16x2): lệnh, DDRAM, con trỏ.
//! Nguồn: docs/datasheets/HD44780U_hitachi.pdf — Table 6 (tr.24-25), mô tả lệnh (tr.26-27), bản đồ DDRAM (tr.10-12).
//! Không mô hình hóa thời gian bận (BF): coi mọi lệnh hoàn tất ngay; sinh viên vẫn nên trễ đủ lâu trên phần cứng thật.

#[derive(Debug, Clone)]
pub struct Hd44780 {
    pub ddram: [u8; 80],
    pub cgram: [u8; 64],
    /// bộ đếm địa chỉ AC (7 bit khi trỏ DDRAM, 6 bit khi trỏ CGRAM)
    pub ac: u8,
    pub in_cgram: bool,
    pub inc: bool,   // I/D
    pub shift: bool, // S của Entry Mode Set
    pub disp_on: bool,
    pub cursor_on: bool,
    pub blink: bool,
    pub dl8: bool,      // DL: 1 = giao tiếp 8 bit
    pub two_line: bool, // N
    pub font10: bool,   // F
    /// độ dịch màn hình (số ô, dương = sang trái)
    pub disp_shift: i32,
    /// lỗi/cảnh báo gặp phải khi sinh viên gửi lệnh
    pub notes: Vec<String>,
    pub function_set_seen: bool,
}

impl Default for Hd44780 {
    fn default() -> Self {
        Self::new()
    }
}

impl Hd44780 {
    /// Trạng thái sau khi cấp nguồn (datasheet "Initializing by Internal Reset Circuit"): display off, clear, I/D=1, S=0,
    /// DL=1 (8 bit), N=0 (1 dòng), F=0.
    pub fn new() -> Hd44780 {
        Hd44780 { ddram: [0x20; 80], cgram: [0; 64], ac: 0, in_cgram: false, inc: true, shift: false, disp_on: false, cursor_on: false, blink: false, dl8: true, two_line: false, font10: false, disp_shift: 0, notes: vec![], function_set_seen: false }
    }

    fn note(&mut self, s: &str) {
        if !self.notes.iter().any(|n| n == s) && self.notes.len() < 20 {
            self.notes.push(s.to_string());
        }
    }

    /// Ghi một byte (xảy ra khi E đi từ cao xuống thấp, R/W = 0).
    pub fn write(&mut self, rs: bool, data: u8) {
        if rs {
            self.write_data(data);
        } else {
            self.instruction(data);
        }
    }

    fn instruction(&mut self, d: u8) {
        if !self.function_set_seen && d & 0xE0 != 0x20 && d != 0x01 && d != 0x02 {
            // datasheet tr.27: Function Set nên ở đầu chương trình
            self.note("Chưa gửi Function Set (0x38 cho 8 bit, 2 dòng) trước các lệnh khác.");
        }
        match d {
            0x01 => {
                self.ddram = [0x20; 80];
                self.ac = 0;
                self.in_cgram = false;
                self.inc = true;
                self.disp_shift = 0;
            }
            0x02 | 0x03 => {
                self.ac = 0;
                self.in_cgram = false;
                self.disp_shift = 0;
            }
            d if d & 0xFC == 0x04 => {
                self.inc = d & 2 != 0;
                self.shift = d & 1 != 0;
            }
            d if d & 0xF8 == 0x08 => {
                self.disp_on = d & 4 != 0;
                self.cursor_on = d & 2 != 0;
                self.blink = d & 1 != 0;
            }
            d if d & 0xF0 == 0x10 => {
                let (sc, rl) = (d & 8 != 0, d & 4 != 0);
                if sc {
                    self.disp_shift += if rl { -1 } else { 1 };
                } else if !self.in_cgram {
                    self.ac = self.step_addr(self.ac, rl);
                }
            }
            d if d & 0xE0 == 0x20 => {
                if self.function_set_seen && ((d & 0x10 != 0) != self.dl8) {
                    self.note("Function Set đổi độ rộng bus sau khi đã đặt: không có tác dụng (datasheet tr.27).");
                }
                self.dl8 = d & 0x10 != 0;
                self.two_line = d & 0x08 != 0;
                self.font10 = d & 0x04 != 0;
                self.function_set_seen = true;
            }
            d if d & 0xC0 == 0x40 => {
                self.in_cgram = true;
                self.ac = d & 0x3F;
            }
            d if d & 0x80 != 0 => {
                self.in_cgram = false;
                self.ac = d & 0x7F;
            }
            _ => {}
        }
    }

    /// Địa chỉ DDRAM hợp lệ: 1 dòng 00..4F; 2 dòng: dòng 1 00..27, dòng 2 40..67 (datasheet tr.10-12).
    fn ddram_index(&self, a: u8) -> Option<usize> {
        if self.two_line {
            match a {
                0x00..=0x27 => Some(a as usize),
                0x40..=0x67 => Some(40 + (a - 0x40) as usize),
                _ => None,
            }
        } else if a <= 0x4F {
            Some(a as usize)
        } else {
            None
        }
    }

    fn step_addr(&self, a: u8, right: bool) -> u8 {
        if self.in_cgram {
            return (a.wrapping_add(if right { 1 } else { 0xFF })) & 0x3F;
        }
        let a = a & 0x7F;
        if self.two_line {
            match (a, right) {
                (0x27, true) => 0x40,
                (0x67, true) => 0x00,
                (0x40, false) => 0x27,
                (0x00, false) => 0x67,
                (x, true) => x + 1,
                (x, false) => x.wrapping_sub(1) & 0x7F,
            }
        } else {
            match (a, right) {
                (0x4F, true) => 0x00,
                (0x00, false) => 0x4F,
                (x, true) => x + 1,
                (x, false) => x - 1,
            }
        }
    }

    fn write_data(&mut self, d: u8) {
        if self.in_cgram {
            self.cgram[(self.ac & 0x3F) as usize] = d;
        } else if let Some(i) = self.ddram_index(self.ac) {
            self.ddram[i] = d;
        } else {
            self.note("Ghi dữ liệu vào địa chỉ DDRAM ngoài vùng hiển thị (cần Set DDRAM Address 0x80 hoặc 0xC0).");
        }
        if self.shift && !self.in_cgram {
            self.disp_shift += if self.inc { 1 } else { -1 };
        }
        self.ac = self.step_addr(self.ac, self.inc);
    }

    /// Ký tự hiển thị cho mã (ROM A00 gần đúng: ASCII 0x20..0x7D như nhau; 0x5C = ¥, 0x7E = →, 0x7F = ←).
    pub fn glyph(code: u8) -> char {
        match code {
            0x20..=0x5B | 0x5D..=0x7D => code as char,
            0x5C => '¥',
            0x7E => '→',
            0x7F => '←',
            _ => '?',
        }
    }

    /// Hai dòng 16 ký tự đang nhìn thấy (khi màn hình tắt thì rỗng).
    pub fn lines(&self) -> [String; 2] {
        if !self.disp_on {
            return [" ".repeat(16), " ".repeat(16)];
        }
        let mut out = [String::new(), String::new()];
        for col in 0..16i32 {
            let k = col + self.disp_shift;
            let kk = k.rem_euclid(40) as usize;
            let c1 = self.ddram[kk];
            out[0].push(Self::glyph(c1));
            if self.two_line {
                out[1].push(Self::glyph(self.ddram[40 + kk]));
            } else {
                // 1 dòng: ký tự 16..39 xuất hiện sau khi dịch; dòng 2 trống
                out[1].push(' ');
            }
        }
        out
    }

    /// Vị trí con trỏ (dòng, cột) nếu nằm trong vùng nhìn thấy.
    pub fn cursor_pos(&self) -> Option<(usize, usize)> {
        if self.in_cgram {
            return None;
        }
        let (line, off) = if self.two_line && (0x40..=0x67).contains(&self.ac) { (1, (self.ac - 0x40) as i32) } else if self.ac <= 0x27 || !self.two_line { (0, self.ac as i32) } else { return None };
        let col = off - self.disp_shift;
        (0..16).contains(&col).then_some((line, col as usize))
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn send(l: &mut Hd44780, cmds: &[(bool, u8)]) {
        for (rs, d) in cmds {
            l.write(*rs, *d);
        }
    }

    fn text(s: &str) -> Vec<(bool, u8)> {
        s.bytes().map(|b| (true, b)).collect()
    }

    #[test]
    fn power_on_state_is_display_off() {
        let l = Hd44780::new();
        assert!(!l.disp_on && l.dl8 && !l.two_line && l.inc);
        assert_eq!(l.lines()[0].trim(), "");
    }

    /// Chuỗi khởi tạo trong PDF Lab 5 (tr.114-117): 0x38, 0x0C (hoặc 0x0F), 0x06, 0x01, 0x80 rồi ghi ký tự.
    #[test]
    fn lab5_init_sequence_and_two_lines() {
        let mut l = Hd44780::new();
        send(&mut l, &[(false, 0x38), (false, 0x0C), (false, 0x06), (false, 0x01), (false, 0x80)]);
        assert!(l.two_line && l.disp_on && !l.cursor_on);
        send(&mut l, &text("Thi Nghiem 5 KTS"));
        send(&mut l, &[(false, 0xC0)]);
        send(&mut l, &text("BM Dien Tu DHBK"));
        let t = l.lines();
        assert_eq!(t[0], "Thi Nghiem 5 KTS");
        assert_eq!(t[1], "BM Dien Tu DHBK ");
        assert!(l.notes.is_empty(), "{:?}", l.notes);
    }

    #[test]
    fn address_counter_and_ddram_map() {
        let mut l = Hd44780::new();
        send(&mut l, &[(false, 0x38), (false, 0x0C)]);
        // dòng 2 bắt đầu ở 0x40; hết dòng 1 (0x27) nhảy sang 0x40
        send(&mut l, &[(false, 0x80 | 0x27), (true, b'A'), (true, b'B')]);
        assert_eq!(l.ddram[0x27], b'A');
        assert_eq!(l.ddram[40], b'B');
        assert_eq!(l.ac, 0x41);
        // Return Home đưa AC về 0, không xoá nội dung
        send(&mut l, &[(false, 0x02)]);
        assert_eq!((l.ac, l.ddram[0x27]), (0, b'A'));
        // Clear Display: xoá, AC = 0, I/D = 1
        send(&mut l, &[(false, 0x04), (false, 0x01)]);
        assert!(l.inc && l.ddram.iter().all(|c| *c == 0x20) && l.ac == 0);
    }

    #[test]
    fn entry_mode_decrement_and_display_shift() {
        let mut l = Hd44780::new();
        send(&mut l, &[(false, 0x38), (false, 0x0C), (false, 0x04), (false, 0x8F)]); // I/D = 0
        send(&mut l, &text("AB"));
        assert_eq!((l.ddram[15], l.ddram[14], l.ac), (b'A', b'B', 13));
        // dịch màn hình sang trái 1 ô (S/C=1, R/L=0): ký tự thứ 2 của DDRAM hiện ở cột 0
        let mut m = Hd44780::new();
        send(&mut m, &[(false, 0x38), (false, 0x0C), (false, 0x80)]);
        send(&mut m, &text("XYZ"));
        send(&mut m, &[(false, 0x18)]);
        assert!(m.lines()[0].starts_with("YZ"));
    }

    #[test]
    fn missing_function_set_and_bad_address_are_reported() {
        let mut l = Hd44780::new();
        send(&mut l, &[(false, 0x0C), (false, 0xD0), (true, b'X')]);
        assert!(l.notes.iter().any(|n| n.contains("Function Set")));
        // 1 dòng: địa chỉ 0xD0 -> 0x50 (>0x4F) không hợp lệ
        assert!(l.notes.iter().any(|n| n.contains("ngoài vùng")), "{:?}", l.notes);
    }

    #[test]
    fn cgram_write_does_not_touch_ddram() {
        let mut l = Hd44780::new();
        send(&mut l, &[(false, 0x38), (false, 0x40), (true, 0x1F), (true, 0x0A)]);
        assert_eq!((l.cgram[0], l.cgram[1], l.ac), (0x1F, 0x0A, 2));
        assert!(l.ddram.iter().all(|c| *c == 0x20));
    }
}
