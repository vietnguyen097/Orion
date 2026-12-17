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
    /// Nibble cao đang chờ nibble thấp khi ở chế độ 4 bit (`dl8 == false`).
    pub pending_nibble: Option<u8>,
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
        Hd44780 { ddram: [0x20; 80], cgram: [0; 64], ac: 0, in_cgram: false, inc: true, shift: false, disp_on: false, cursor_on: false, blink: false, dl8: true, two_line: false, font10: false, disp_shift: 0, notes: vec![], function_set_seen: false, pending_nibble: None }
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

    /// Ghi 4 bit (D7..D4) cho chế độ giao tiếp 4 bit (ví dụ qua PCF8574 I2C backpack).
    pub fn write_nibble(&mut self, rs: bool, nibble: u8) {
        let nib = nibble & 0x0F;
        if self.dl8 {
            // Khi mới cấp nguồn (8-bit): xung E đầu tiên xử lý nibble cao như 4 bit trên của lệnh (vd 0x30 -> 0x20 chuyển sang 4-bit).
            self.write(rs, nib << 4);
        } else if let Some(hi) = self.pending_nibble.take() {
            self.write(rs, (hi << 4) | nib);
        } else {
            self.pending_nibble = Some(nib);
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
                let want_8 = d & 0x10 != 0;
                if self.function_set_seen && (want_8 != self.dl8) && !(!want_8 && self.dl8 && d == 0x20) {
                    self.note("Function Set đổi độ rộng bus sau khi đã đặt: không có tác dụng (datasheet tr.27).");
                }
                self.dl8 = want_8;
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

    /// Mã byte đang hiển thị ở từng ô (2 dòng x 16 cột); khi màn hình tắt trả về khoảng trắng 0x20.
    pub fn visible_codes(&self) -> [[u8; 16]; 2] {
        let mut out = [[0x20u8; 16]; 2];
        if !self.disp_on {
            return out;
        }
        for col in 0..16i32 {
            let kk = (col + self.disp_shift).rem_euclid(40) as usize;
            out[0][col as usize] = self.ddram[kk];
            if self.two_line {
                out[1][col as usize] = self.ddram[40 + kk];
            }
        }
        out
    }

    /// Mã byte đang hiển thị ở từng ô cho màn hình `rows` dòng x `cols` cột (hỗ trợ 16x2 và 20x4).
    pub fn visible_codes_grid(&self, cols: usize, rows: usize) -> Vec<Vec<u8>> {
        let mut out = vec![vec![0x20u8; cols]; rows];
        if !self.disp_on {
            return out;
        }
        if rows == 4 {
            for col in 0..cols as i32 {
                let k0 = (col + self.disp_shift).rem_euclid(40) as usize;
                out[0][col as usize] = self.ddram[k0];
                if self.two_line {
                    out[1][col as usize] = self.ddram[40 + k0];
                    let k2 = (cols as i32 + col + self.disp_shift).rem_euclid(40) as usize;
                    out[2][col as usize] = self.ddram[k2];
                    out[3][col as usize] = self.ddram[40 + k2];
                }
            }
        } else {
            for col in 0..cols as i32 {
                let kk = (col + self.disp_shift).rem_euclid(40) as usize;
                if rows > 0 {
                    out[0][col as usize] = self.ddram[kk];
                }
                if rows > 1 && self.two_line {
                    out[1][col as usize] = self.ddram[40 + kk];
                }
            }
        }
        out
    }

    /// Các dòng ký tự đang nhìn thấy cho màn hình `rows` dòng x `cols` cột.
    pub fn lines_grid(&self, cols: usize, rows: usize) -> Vec<String> {
        self.visible_codes_grid(cols, rows)
            .into_iter()
            .map(|r| r.into_iter().map(Self::glyph).collect())
            .collect()
    }

    /// Ma trận điểm ảnh 5x8 (bit 4 = trái nhất, bit 0 = phải nhất) theo ROM HD44780UA00.
    pub fn rom_bitmap(code: u8) -> [u8; 8] {
        match code {
            0x20 => [0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00], // ' '
            0x21 => [0x04, 0x04, 0x04, 0x04, 0x04, 0x00, 0x04, 0x00], // '!'
            0x22 => [0x0A, 0x0A, 0x0A, 0x00, 0x00, 0x00, 0x00, 0x00], // '"'
            0x23 => [0x0A, 0x0A, 0x1F, 0x0A, 0x1F, 0x0A, 0x0A, 0x00], // '#'
            0x24 => [0x04, 0x0F, 0x14, 0x0E, 0x05, 0x1E, 0x04, 0x00], // '$'
            0x25 => [0x18, 0x19, 0x02, 0x04, 0x08, 0x13, 0x03, 0x00], // '%'
            0x26 => [0x0C, 0x12, 0x14, 0x08, 0x15, 0x12, 0x0D, 0x00], // '&'
            0x27 => [0x0C, 0x04, 0x08, 0x00, 0x00, 0x00, 0x00, 0x00], // '\''
            0x28 => [0x02, 0x04, 0x08, 0x08, 0x08, 0x04, 0x02, 0x00], // '('
            0x29 => [0x08, 0x04, 0x02, 0x02, 0x02, 0x04, 0x08, 0x00], // ')'
            0x2A => [0x00, 0x04, 0x15, 0x0E, 0x15, 0x04, 0x00, 0x00], // '*'
            0x2B => [0x00, 0x04, 0x04, 0x1F, 0x04, 0x04, 0x00, 0x00], // '+'
            0x2C => [0x00, 0x00, 0x00, 0x00, 0x0C, 0x04, 0x08, 0x00], // ','
            0x2D => [0x00, 0x00, 0x00, 0x1F, 0x00, 0x00, 0x00, 0x00], // '-'
            0x2E => [0x00, 0x00, 0x00, 0x00, 0x00, 0x0C, 0x0C, 0x00], // '.'
            0x2F => [0x00, 0x01, 0x02, 0x04, 0x08, 0x10, 0x00, 0x00], // '/'
            0x30 => [0x0E, 0x11, 0x13, 0x15, 0x19, 0x11, 0x0E, 0x00], // '0'
            0x31 => [0x04, 0x0C, 0x04, 0x04, 0x04, 0x04, 0x0E, 0x00], // '1'
            0x32 => [0x0E, 0x11, 0x01, 0x06, 0x08, 0x10, 0x1F, 0x00], // '2'
            0x33 => [0x1F, 0x02, 0x04, 0x02, 0x01, 0x11, 0x0E, 0x00], // '3'
            0x34 => [0x02, 0x06, 0x0A, 0x12, 0x1F, 0x02, 0x02, 0x00], // '4'
            0x35 => [0x1F, 0x10, 0x1E, 0x01, 0x01, 0x11, 0x0E, 0x00], // '5'
            0x36 => [0x06, 0x08, 0x10, 0x1E, 0x11, 0x11, 0x0E, 0x00], // '6'
            0x37 => [0x1F, 0x01, 0x02, 0x04, 0x08, 0x08, 0x08, 0x00], // '7'
            0x38 => [0x0E, 0x11, 0x11, 0x0E, 0x11, 0x11, 0x0E, 0x00], // '8'
            0x39 => [0x0E, 0x11, 0x11, 0x0F, 0x01, 0x02, 0x0C, 0x00], // '9'
            0x3A => [0x00, 0x0C, 0x0C, 0x00, 0x0C, 0x0C, 0x00, 0x00], // ':'
            0x3B => [0x00, 0x0C, 0x0C, 0x00, 0x0C, 0x04, 0x08, 0x00], // ';'
            0x3C => [0x02, 0x04, 0x08, 0x10, 0x08, 0x04, 0x02, 0x00], // '<'
            0x3D => [0x00, 0x00, 0x1F, 0x00, 0x1F, 0x00, 0x00, 0x00], // '='
            0x3E => [0x08, 0x04, 0x02, 0x01, 0x02, 0x04, 0x08, 0x00], // '>'
            0x3F => [0x0E, 0x11, 0x01, 0x02, 0x04, 0x00, 0x04, 0x00], // '?'
            0x40 => [0x0E, 0x11, 0x17, 0x15, 0x17, 0x10, 0x0E, 0x00], // '@'
            0x41 => [0x0E, 0x11, 0x11, 0x11, 0x1F, 0x11, 0x11, 0x00], // 'A'
            0x42 => [0x1E, 0x11, 0x11, 0x1E, 0x11, 0x11, 0x1E, 0x00], // 'B'
            0x43 => [0x0E, 0x11, 0x10, 0x10, 0x10, 0x11, 0x0E, 0x00], // 'C'
            0x44 => [0x1E, 0x11, 0x11, 0x11, 0x11, 0x11, 0x1E, 0x00], // 'D'
            0x45 => [0x1F, 0x10, 0x10, 0x1E, 0x10, 0x10, 0x1F, 0x00], // 'E'
            0x46 => [0x1F, 0x10, 0x10, 0x1E, 0x10, 0x10, 0x10, 0x00], // 'F'
            0x47 => [0x0E, 0x11, 0x10, 0x17, 0x11, 0x11, 0x0F, 0x00], // 'G'
            0x48 => [0x11, 0x11, 0x11, 0x1F, 0x11, 0x11, 0x11, 0x00], // 'H'
            0x49 => [0x0E, 0x04, 0x04, 0x04, 0x04, 0x04, 0x0E, 0x00], // 'I'
            0x4A => [0x07, 0x02, 0x02, 0x02, 0x02, 0x12, 0x0C, 0x00], // 'J'
            0x4B => [0x11, 0x12, 0x14, 0x18, 0x14, 0x12, 0x11, 0x00], // 'K'
            0x4C => [0x10, 0x10, 0x10, 0x10, 0x10, 0x10, 0x1F, 0x00], // 'L'
            0x4D => [0x11, 0x1B, 0x15, 0x15, 0x11, 0x11, 0x11, 0x00], // 'M'
            0x4E => [0x11, 0x11, 0x19, 0x15, 0x13, 0x11, 0x11, 0x00], // 'N'
            0x4F => [0x0E, 0x11, 0x11, 0x11, 0x11, 0x11, 0x0E, 0x00], // 'O'
            0x50 => [0x1E, 0x11, 0x11, 0x1E, 0x10, 0x10, 0x10, 0x00], // 'P'
            0x51 => [0x0E, 0x11, 0x11, 0x11, 0x15, 0x12, 0x0D, 0x00], // 'Q'
            0x52 => [0x1E, 0x11, 0x11, 0x1E, 0x14, 0x12, 0x11, 0x00], // 'R'
            0x53 => [0x0F, 0x10, 0x10, 0x0E, 0x01, 0x01, 0x1E, 0x00], // 'S'
            0x54 => [0x1F, 0x04, 0x04, 0x04, 0x04, 0x04, 0x04, 0x00], // 'T'
            0x55 => [0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x0E, 0x00], // 'U'
            0x56 => [0x11, 0x11, 0x11, 0x11, 0x11, 0x0A, 0x04, 0x00], // 'V'
            0x57 => [0x11, 0x11, 0x11, 0x15, 0x15, 0x1B, 0x11, 0x00], // 'W'
            0x58 => [0x11, 0x11, 0x0A, 0x04, 0x0A, 0x11, 0x11, 0x00], // 'X'
            0x59 => [0x11, 0x11, 0x0A, 0x04, 0x04, 0x04, 0x04, 0x00], // 'Y'
            0x5A => [0x1F, 0x01, 0x02, 0x04, 0x08, 0x10, 0x1F, 0x00], // 'Z'
            0x5B => [0x0E, 0x08, 0x08, 0x08, 0x08, 0x08, 0x0E, 0x00], // '['
            0x5C => [0x11, 0x0A, 0x1F, 0x04, 0x1F, 0x04, 0x04, 0x00], // '¥' (ROM A00)
            0x5D => [0x0E, 0x02, 0x02, 0x02, 0x02, 0x02, 0x0E, 0x00], // ']'
            0x5E => [0x04, 0x0A, 0x11, 0x00, 0x00, 0x00, 0x00, 0x00], // '^'
            0x5F => [0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x1F, 0x00], // '_'
            0x60 => [0x08, 0x04, 0x02, 0x00, 0x00, 0x00, 0x00, 0x00], // '`'
            0x61 => [0x00, 0x00, 0x0E, 0x01, 0x0F, 0x11, 0x0F, 0x00], // 'a'
            0x62 => [0x10, 0x10, 0x16, 0x19, 0x11, 0x11, 0x1E, 0x00], // 'b'
            0x63 => [0x00, 0x00, 0x0E, 0x10, 0x10, 0x11, 0x0E, 0x00], // 'c'
            0x64 => [0x01, 0x01, 0x0D, 0x13, 0x11, 0x11, 0x0F, 0x00], // 'd'
            0x65 => [0x00, 0x00, 0x0E, 0x11, 0x1F, 0x10, 0x0E, 0x00], // 'e'
            0x66 => [0x06, 0x09, 0x08, 0x1C, 0x08, 0x08, 0x08, 0x00], // 'f'
            0x67 => [0x00, 0x00, 0x0F, 0x11, 0x0F, 0x01, 0x0E, 0x00], // 'g'
            0x68 => [0x10, 0x10, 0x16, 0x19, 0x11, 0x11, 0x11, 0x00], // 'h'
            0x69 => [0x04, 0x00, 0x0C, 0x04, 0x04, 0x04, 0x0E, 0x00], // 'i'
            0x6A => [0x02, 0x00, 0x06, 0x02, 0x02, 0x12, 0x0C, 0x00], // 'j'
            0x6B => [0x10, 0x10, 0x12, 0x14, 0x18, 0x14, 0x12, 0x00], // 'k'
            0x6C => [0x0C, 0x04, 0x04, 0x04, 0x04, 0x04, 0x0E, 0x00], // 'l'
            0x6D => [0x00, 0x00, 0x1A, 0x15, 0x15, 0x11, 0x11, 0x00], // 'm'
            0x6E => [0x00, 0x00, 0x16, 0x19, 0x11, 0x11, 0x11, 0x00], // 'n'
            0x6F => [0x00, 0x00, 0x0E, 0x11, 0x11, 0x11, 0x0E, 0x00], // 'o'
            0x70 => [0x00, 0x00, 0x1E, 0x11, 0x1E, 0x10, 0x10, 0x00], // 'p'
            0x71 => [0x00, 0x00, 0x0D, 0x13, 0x0F, 0x01, 0x01, 0x00], // 'q'
            0x72 => [0x00, 0x00, 0x16, 0x19, 0x10, 0x10, 0x10, 0x00], // 'r'
            0x73 => [0x00, 0x00, 0x0E, 0x10, 0x0E, 0x01, 0x1E, 0x00], // 's'
            0x74 => [0x08, 0x08, 0x1C, 0x08, 0x08, 0x09, 0x06, 0x00], // 't'
            0x75 => [0x00, 0x00, 0x11, 0x11, 0x11, 0x13, 0x0D, 0x00], // 'u'
            0x76 => [0x00, 0x00, 0x11, 0x11, 0x11, 0x0A, 0x04, 0x00], // 'v'
            0x77 => [0x00, 0x00, 0x11, 0x11, 0x15, 0x15, 0x0A, 0x00], // 'w'
            0x78 => [0x00, 0x00, 0x11, 0x0A, 0x04, 0x0A, 0x11, 0x00], // 'x'
            0x79 => [0x00, 0x00, 0x11, 0x11, 0x0F, 0x01, 0x0E, 0x00], // 'y'
            0x7A => [0x00, 0x00, 0x1F, 0x02, 0x04, 0x08, 0x1F, 0x00], // 'z'
            0x7B => [0x02, 0x04, 0x04, 0x08, 0x04, 0x04, 0x02, 0x00], // '{'
            0x7C => [0x04, 0x04, 0x04, 0x04, 0x04, 0x04, 0x04, 0x00], // '|'
            0x7D => [0x08, 0x04, 0x04, 0x02, 0x04, 0x04, 0x08, 0x00], // '}'
            0x7E => [0x00, 0x04, 0x02, 0x1F, 0x02, 0x04, 0x00, 0x00], // '→'
            0x7F => [0x00, 0x04, 0x08, 0x1F, 0x08, 0x04, 0x00, 0x00], // '←'
            0xDF => [0x0C, 0x12, 0x12, 0x0C, 0x00, 0x00, 0x00, 0x00], // '°'
            0xE0 => [0x00, 0x00, 0x0D, 0x12, 0x12, 0x0D, 0x00, 0x00], // 'α'
            0xE4 => [0x00, 0x00, 0x12, 0x12, 0x12, 0x1D, 0x10, 0x00], // 'μ'
            0xF4 => [0x0E, 0x11, 0x11, 0x11, 0x0A, 0x0A, 0x1B, 0x00], // 'Ω'
            0xF7 => [0x00, 0x00, 0x1F, 0x0A, 0x0A, 0x0A, 0x11, 0x00], // 'π'
            0xFF => [0x1F, 0x1F, 0x1F, 0x1F, 0x1F, 0x1F, 0x1F, 0x1F], // full block
            _ => [0x0E, 0x11, 0x01, 0x02, 0x04, 0x00, 0x04, 0x00],    // '?'
        }
    }

    /// Trả về bitmap 5x8 cho mã ký tự (0..15 đọc từ CGRAM; còn lại đọc từ ROM).
    pub fn char_bitmap(&self, code: u8) -> [u8; 8] {
        if code < 16 {
            let slot = (code & 0x07) as usize;
            let mut bm = [0u8; 8];
            for r in 0..8 {
                bm[r] = self.cgram[slot * 8 + r] & 0x1F;
            }
            bm
        } else {
            Self::rom_bitmap(code)
        }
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

    /// Vị trí con trỏ (dòng, cột) cho màn hình `rows` dòng x `cols` cột.
    pub fn cursor_pos_grid(&self, cols: usize, rows: usize) -> Option<(usize, usize)> {
        if self.in_cgram {
            return None;
        }
        if rows == 4 {
            if self.two_line {
                if self.ac <= 0x27 {
                    let off = (self.ac as i32 - self.disp_shift).rem_euclid(40) as usize;
                    if off < cols {
                        Some((0, off))
                    } else if off < cols * 2 {
                        Some((2, off - cols))
                    } else {
                        None
                    }
                } else if (0x40..=0x67).contains(&self.ac) {
                    let off = ((self.ac - 0x40) as i32 - self.disp_shift).rem_euclid(40) as usize;
                    if off < cols {
                        Some((1, off))
                    } else if off < cols * 2 {
                        Some((3, off - cols))
                    } else {
                        None
                    }
                } else {
                    None
                }
            } else {
                let col = self.ac as i32 - self.disp_shift;
                (0..cols as i32).contains(&col).then_some((0, col as usize))
            }
        } else {
            let (line, off) = if self.two_line && (0x40..=0x67).contains(&self.ac) {
                (1, (self.ac - 0x40) as i32)
            } else if self.ac <= 0x27 || !self.two_line {
                (0, self.ac as i32)
            } else {
                return None;
            };
            if line >= rows {
                return None;
            }
            let col = off - self.disp_shift;
            (0..cols as i32).contains(&col).then_some((line, col as usize))
        }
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

    #[test]
    fn four_bit_nibble_mode_works() {
        let mut l = Hd44780::new();
        for n in [0x03, 0x03, 0x03, 0x02] {
            l.write_nibble(false, n);
        }
        assert!(!l.dl8);
        let send4 = |l: &mut Hd44780, rs: bool, b: u8| {
            l.write_nibble(rs, b >> 4);
            l.write_nibble(rs, b & 0x0F);
        };
        send4(&mut l, false, 0x28); // 4-bit, 2 lines
        send4(&mut l, false, 0x0C); // display ON
        send4(&mut l, false, 0x01); // clear
        send4(&mut l, false, 0x06); // entry mode
        for b in b"Hello I2C!" {
            send4(&mut l, true, *b);
        }
        send4(&mut l, false, 0xC0);
        for b in b"Orion" {
            send4(&mut l, true, *b);
        }
        let lines = l.lines();
        assert_eq!(lines[0], "Hello I2C!      ");
        assert_eq!(lines[1], "Orion           ");
        assert!(l.notes.is_empty(), "{:?}", l.notes);
    }

    #[test]
    fn custom_char_bitmap_and_visible_codes() {
        let mut l = Hd44780::new();
        send(&mut l, &[(false, 0x38), (false, 0x0C), (false, 0x06)]);
        let heart = [0b00000u8, 0b00000, 0b11011, 0b11111, 0b01110, 0b00100, 0b00000, 0b00000];
        send(&mut l, &[(false, 0x40)]); // Set CGRAM addr 0
        for &row in &heart {
            send(&mut l, &[(true, row)]);
        }
        send(&mut l, &[(false, 0x80), (true, 0x00), (true, 0x08), (true, b'A')]);
        let codes = l.visible_codes();
        assert_eq!(codes[0][0], 0x00);
        assert_eq!(codes[0][1], 0x08);
        assert_eq!(codes[0][2], b'A');
        assert_eq!(l.char_bitmap(0x00), heart);
        assert_eq!(l.char_bitmap(0x08), heart);
        assert_eq!(l.char_bitmap(b'A'), Hd44780::rom_bitmap(b'A'));
        assert_eq!(Hd44780::rom_bitmap(b' '), [0; 8]);
    }

    #[test]
    fn lcd_20x4_ddram_grid_and_cursor() {
        let mut l = Hd44780::new();
        send(&mut l, &[(false, 0x38), (false, 0x0C), (false, 0x06), (false, 0x01)]);
        send(&mut l, &[(false, 0x80)]);
        send(&mut l, &text("Line 1 - 2004 LCD"));
        send(&mut l, &[(false, 0xC0)]);
        send(&mut l, &text("Line 2 - Row 1"));
        send(&mut l, &[(false, 0x80 | 0x14)]);
        send(&mut l, &text("Line 3 - Row 2"));
        send(&mut l, &[(false, 0x80 | 0x54)]);
        send(&mut l, &text("Line 4 - Row 3"));

        let lines = l.lines_grid(20, 4);
        assert_eq!(lines.len(), 4);
        assert_eq!(lines[0], "Line 1 - 2004 LCD   ");
        assert_eq!(lines[1], "Line 2 - Row 1      ");
        assert_eq!(lines[2], "Line 3 - Row 2      ");
        assert_eq!(lines[3], "Line 4 - Row 3      ");

        let codes = l.visible_codes_grid(20, 4);
        assert_eq!(codes[2][0], b'L');
        assert_eq!(codes[3][13], b'3');

        send(&mut l, &[(false, 0x80 | (0x14 + 5))]);
        assert_eq!(l.cursor_pos_grid(20, 4), Some((2, 5)));
        send(&mut l, &[(false, 0x80 | (0x54 + 10))]);
        assert_eq!(l.cursor_pos_grid(20, 4), Some((3, 10)));
    }
}
