//! Mặt bo Arduino (Uno R3, Nano V3.0, Mega 2560) và tọa độ các chân cắm trên canvas.
use eframe::egui::{self, Align2, Color32, FontId, Painter, Pos2, Rect, Sense, Stroke, StrokeKind, Vec2};

#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum ArduinoKind {
    #[default]
    Uno,
    Nano,
    Mega,
}

impl ArduinoKind {
    pub fn name(self) -> &'static str {
        match self {
            Self::Uno => "Arduino Uno",
            Self::Nano => "Arduino Nano",
            Self::Mega => "Arduino Mega 2560",
        }
    }
    pub fn short(self) -> &'static str {
        match self {
            Self::Uno => "Uno",
            Self::Nano => "Nano",
            Self::Mega => "Mega",
        }
    }
}

pub fn board_size(kind: ArduinoKind) -> Vec2 {
    match kind {
        ArduinoKind::Uno => Vec2::new(390.0, 270.0),
        ArduinoKind::Nano => Vec2::new(340.0, 128.0),
        ArduinoKind::Mega => Vec2::new(660.0, 290.0),
    }
}

pub fn all_pins(kind: ArduinoKind) -> &'static [u8] {
    match kind {
        ArduinoKind::Uno => &[
            0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12, 13,
            54, 55, 56, 57, 58, 59, 70, 71, 72, 73, 74, 76, 77, 79, 80,
        ],
        ArduinoKind::Nano => &[
            0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12, 13,
            54, 55, 56, 57, 58, 59, 60, 61, 70, 71, 72, 73, 76, 77, 78, 80,
        ],
        ArduinoKind::Mega => &[
            0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12, 13, 14, 15, 16, 17, 18, 19, 20, 21,
            22, 23, 24, 25, 26, 27, 28, 29, 30, 31, 32, 33, 34, 35, 36, 37, 38, 39,
            40, 41, 42, 43, 44, 45, 46, 47, 48, 49, 50, 51, 52, 53,
            54, 55, 56, 57, 58, 59, 60, 61, 62, 63, 64, 65, 66, 67, 68, 69,
            70, 71, 72, 73, 74, 75, 76, 77, 79, 80,
        ],
    }
}

/// Tọa độ tâm lỗ chân `pin` trong hệ tọa độ cục bộ `0..board_size(kind)`.
pub fn pin_pos(kind: ArduinoKind, pin: u8) -> Option<Pos2> {
    let step = 13.0;
    match kind {
        ArduinoKind::Uno => {
            let (px, py, ph) = (40.0, 24.0, 224.0);
            let top_y = py + 12.0;
            let x_top = match pin {
                80 => Some(px + 76.0),
                72 => Some(px + 76.0 + step),
                8..=13 => Some(px + 76.0 + (15 - pin) as f32 * step),
                0..=7 => Some(px + 188.0 + (7 - pin) as f32 * step),
                _ => None,
            };
            if let Some(x) = x_top { return Some(Pos2::new(x, top_y)); }
            let bot_y = py + ph - 12.0;
            let x_bot = match pin {
                79 => Some(px + 104.0),
                77 => Some(px + 104.0 + step),
                71 => Some(px + 104.0 + 2.0 * step),
                70 => Some(px + 104.0 + 3.0 * step),
                73 => Some(px + 104.0 + 4.0 * step),
                74 => Some(px + 104.0 + 5.0 * step),
                76 => Some(px + 104.0 + 6.0 * step),
                54..=59 => Some(px + 216.0 + (pin - 54) as f32 * step),
                _ => None,
            };
            x_bot.map(|x| Pos2::new(x, bot_y))
        }
        ArduinoKind::Nano => {
            let (x0, s) = (56.0, 17.5);
            let top_seq: [u8; 15] = [12, 11, 10, 9, 8, 7, 6, 5, 4, 3, 2, 72, 77, 0, 1];
            if let Some(i) = top_seq.iter().position(|&p| p == pin) {
                return Some(Pos2::new(x0 + i as f32 * s, 14.0));
            }
            let bot_seq: [u8; 15] = [13, 71, 80, 54, 55, 56, 57, 58, 59, 60, 61, 70, 78, 73, 76];
            if let Some(i) = bot_seq.iter().position(|&p| p == pin) {
                return Some(Pos2::new(x0 + i as f32 * s, 114.0));
            }
            None
        }
        ArduinoKind::Mega => {
            let (px, py, ph) = (64.0, 16.0, 258.0);
            let top_y = py + 12.0;
            let x_top = match pin {
                80 => Some(px + 96.0),
                72 => Some(px + 96.0 + step),
                8..=13 => Some(px + 96.0 + (15 - pin) as f32 * step),
                0..=7 => Some(px + 208.0 + (7 - pin) as f32 * step),
                14..=21 => Some(px + 320.0 + (pin - 14) as f32 * step),
                _ => None,
            };
            if let Some(x) = x_top { return Some(Pos2::new(x, top_y)); }
            let bot_y = py + ph - 12.0;
            let x_bot = match pin {
                79 => Some(px + 122.0),
                77 => Some(px + 122.0 + step),
                71 => Some(px + 122.0 + 2.0 * step),
                70 => Some(px + 122.0 + 3.0 * step),
                73 => Some(px + 122.0 + 4.0 * step),
                74 => Some(px + 122.0 + 5.0 * step),
                76 => Some(px + 122.0 + 6.0 * step),
                54..=61 => Some(px + 234.0 + (pin - 54) as f32 * step),
                62..=69 => Some(px + 348.0 + (pin - 62) as f32 * step),
                _ => None,
            };
            if let Some(x) = x_bot { return Some(Pos2::new(x, bot_y)); }
            if (22..=53).contains(&pin) {
                let row = ((pin - 22) / 2) as f32;
                let col = ((pin - 22) % 2) as f32;
                return Some(Pos2::new(px + 542.0 + col * step, py + 24.0 + row * 12.6));
            }
            if pin == 75 {
                return Some(Pos2::new(px + 542.0 + step, py + 24.0 + 16.0 * 12.6));
            }
            None
        }
    }
}

/// Vẽ bo Arduino lên `p` trong `rect`. Trả `(reset_clicked, over_control)`.
pub fn paint_on_canvas(
    ui: &egui::Ui,
    p: &Painter,
    rect: Rect,
    kind: ArduinoKind,
    on: bool,
    led_l: bool,
    tx_flash: f32,
    rx_flash: f32,
) -> (bool, bool) {
    match kind {
        ArduinoKind::Nano => paint_nano(ui, p, rect, on, led_l, tx_flash, rx_flash),
        ArduinoKind::Mega => paint_mega(ui, p, rect, on, led_l, tx_flash, rx_flash),
        ArduinoKind::Uno => paint_uno(ui, p, rect, on, led_l, tx_flash, rx_flash),
    }
}

fn paint_uno(ui: &egui::Ui, p: &Painter, rect: Rect, on: bool, led_l: bool, tx_flash: f32, rx_flash: f32) -> (bool, bool) {
    let k = rect.width() / 390.0;
    let pt = |x: f32, y: f32| rect.min + Vec2::new(x, y) * k;
    let rc = |x: f32, y: f32, w: f32, h: f32| Rect::from_min_size(pt(x, y), Vec2::new(w, h) * k);
    let (px, py, pw, ph) = (40.0, 24.0, 335.0, 224.0);

    let pcb = rc(px, py, pw, ph);
    p.rect_filled(pcb, 6.0 * k, Color32::from_rgb(0x2c, 0x62, 0x94));
    p.rect_stroke(pcb, 6.0 * k, Stroke::new(1.5_f32 * k.max(0.7), Color32::from_rgb(0x1d, 0x45, 0x6b)), StrokeKind::Inside);

    for (hx, hy) in [(px + 62.0, py + 13.0), (px + 62.0, py + ph - 13.0), (px + pw - 14.0, py + 76.0), (px + pw - 14.0, py + ph - 36.0)] {
        p.circle_filled(pt(hx, hy), 6.5 * k, Color32::from_rgb(0xf4, 0xf5, 0xf7));
        p.circle_stroke(pt(hx, hy), 6.5 * k, Stroke::new(2.0_f32 * k, Color32::from_rgb(0xc8, 0xb0, 0x68)));
    }

    p.rect_filled(rc(px - 24.0, py + 38.0, 62.0, 50.0), 2.0 * k, Color32::from_rgb(0xd4, 0xd8, 0xdc));
    p.rect_stroke(rc(px - 24.0, py + 38.0, 62.0, 50.0), 2.0 * k, Stroke::new(1.2_f32 * k, Color32::from_rgb(0x9a, 0xa0, 0xa8)), StrokeKind::Inside);
    p.rect_filled(rc(px - 12.0, py + 158.0, 48.0, 38.0), 3.0 * k, Color32::from_rgb(0x2e, 0x31, 0x36));
    p.rect_filled(rc(px + 40.0, py + 98.0, 42.0, 16.0), 7.0 * k, Color32::from_rgb(0xc8, 0xcc, 0xd0));
    p.rect_filled(rc(px + 64.0, py + 52.0, 22.0, 22.0), 2.0 * k, Color32::from_rgb(0x2a, 0x2d, 0x32));
    for cx in [px + 54.0, px + 82.0] {
        p.circle_filled(pt(cx, py + 186.0), 12.0 * k, Color32::from_rgb(0xc6, 0xca, 0xce));
        p.circle_stroke(pt(cx, py + 186.0), 12.0 * k, Stroke::new(1.5_f32 * k, Color32::from_rgb(0x60, 0x64, 0x6a)));
    }

    let rst_rect = rc(px + 12.0, py + 8.0, 26.0, 26.0);
    let rst_resp = ui.interact(rst_rect, ui.id().with("uno_reset"), Sense::click());
    p.rect_filled(rst_rect, 3.0 * k, Color32::from_rgb(0xdc, 0xde, 0xe2));
    p.circle_filled(rst_rect.center(), 7.5 * k, if rst_resp.is_pointer_button_down_on() { Color32::from_rgb(0xb8, 0x45, 0x35) } else { Color32::from_rgb(0x98, 0x52, 0x42) });

    let mcu = rc(px + 114.0, py + 128.0, 186.0, 38.0);
    p.rect_filled(mcu, 3.0 * k, Color32::from_rgb(0x2c, 0x2f, 0x34));
    for i in 0..14 {
        let mx = px + 122.0 + i as f32 * 13.0;
        p.rect_filled(rc(mx - 2.0, py + 124.0, 4.0, 4.0), 0.5, Color32::from_rgb(0xc2, 0xc6, 0xcc));
        p.rect_filled(rc(mx - 2.0, py + 166.0, 4.0, 4.0), 0.5, Color32::from_rgb(0xc2, 0xc6, 0xcc));
    }

    if k >= 0.35 {
        p.text(pt(px + 188.0, py + 62.0), Align2::CENTER_CENTER, "ARDUINO", FontId::proportional(13.0 * k), Color32::WHITE);
        p.rect_stroke(rc(px + 226.0, py + 46.0, 44.0, 22.0), 10.0 * k, Stroke::new(1.5_f32 * k, Color32::WHITE), StrokeKind::Inside);
        p.text(pt(px + 248.0, py + 57.0), Align2::CENTER_CENTER, "UNO", FontId::proportional(12.0 * k), Color32::WHITE);
        p.text(pt(px + 228.0, py + 40.5), Align2::CENTER_CENTER, "DIGITAL (PWM~)", FontId::proportional(7.2 * k), Color32::from_gray(235));
        p.text(pt(px + 165.0, py + ph - 45.5), Align2::CENTER_CENTER, "POWER", FontId::proportional(7.2 * k), Color32::from_gray(235));
        p.text(pt(px + 249.0, py + ph - 45.5), Align2::CENTER_CENTER, "ANALOG IN", FontId::proportional(7.2 * k), Color32::from_gray(235));
    }

    paint_leds(p, pt, rc, k, px + 114.0, py + 46.0, px + 286.0, py + 62.0, on, led_l, tx_flash, rx_flash);

    for (hx, n) in [(px + 76.0, 10), (px + 188.0, 8)] {
        p.rect_filled(rc(hx - 6.5, py + 5.5, n as f32 * 13.0, 13.0), 1.5, Color32::from_rgb(0x28, 0x2b, 0x30));
    }
    for (hx, n) in [(px + 104.0, 7), (px + 216.0, 6)] {
        p.rect_filled(rc(hx - 6.5, py + ph - 18.5, n as f32 * 13.0, 13.0), 1.5, Color32::from_rgb(0x28, 0x2b, 0x30));
    }

    let names: &[(u8, &str, bool)] = &[
        (80, "AREF", true), (72, "GND", true), (13, "13", true), (12, "12", true), (11, "~11", true), (10, "~10", true), (9, "~9", true), (8, "8", true),
        (7, "7", true), (6, "~6", true), (5, "~5", true), (4, "4", true), (3, "~3", true), (2, "2", true), (1, "TX1", true), (0, "RX0", true),
        (79, "IOREF", false), (77, "RST", false), (71, "3.3V", false), (70, "5V", false), (73, "GND", false), (74, "GND", false), (76, "Vin", false),
        (54, "A0", false), (55, "A1", false), (56, "A2", false), (57, "A3", false), (58, "A4", false), (59, "A5", false),
    ];
    for &(pin, lbl, top) in names {
        if let Some(lp) = pin_pos(ArduinoKind::Uno, pin) {
            let c = rect.min + lp.to_vec2() * k;
            p.rect_filled(Rect::from_center_size(c, Vec2::splat(7.5 * k)), 1.0, Color32::from_rgb(0x14, 0x16, 0x19));
            if k >= 0.45 {
                paint_pin_label_vert(p, c, top, 9.0 * k, lbl, FontId::proportional(6.0 * k), Color32::from_gray(235));
            }
        }
    }
    (rst_resp.clicked(), rst_resp.hovered())
}

fn paint_nano(ui: &egui::Ui, p: &Painter, rect: Rect, on: bool, led_l: bool, tx_flash: f32, rx_flash: f32) -> (bool, bool) {
    let k = rect.width() / 340.0;
    let pt = |x: f32, y: f32| rect.min + Vec2::new(x, y) * k;
    let rc = |x: f32, y: f32, w: f32, h: f32| Rect::from_min_size(pt(x, y), Vec2::new(w, h) * k);

    let pcb = rc(16.0, 2.0, 322.0, 124.0);
    p.rect_filled(pcb, 4.0 * k, Color32::from_rgb(0x1c, 0x5c, 0x94));
    p.rect_stroke(pcb, 4.0 * k, Stroke::new(1.5_f32 * k.max(0.7), Color32::from_rgb(0x12, 0x3e, 0x66)), StrokeKind::Inside);

    for (hx, hy) in [(26.0, 12.0), (26.0, 116.0), (328.0, 12.0), (328.0, 116.0)] {
        p.circle_filled(pt(hx, hy), 5.0 * k, Color32::from_rgb(0xf4, 0xf5, 0xf7));
        p.circle_stroke(pt(hx, hy), 5.0 * k, Stroke::new(1.5_f32 * k, Color32::from_rgb(0xc8, 0xb0, 0x68)));
    }
    p.rect_filled(rc(2.0, 36.0, 54.0, 56.0), 2.0 * k, Color32::from_rgb(0xd8, 0xdc, 0xe0));
    p.rect_stroke(rc(2.0, 36.0, 54.0, 56.0), 2.0 * k, Stroke::new(1.2_f32 * k, Color32::from_rgb(0x88, 0x8e, 0x96)), StrokeKind::Inside);

    let c = pt(124.0, 64.0);
    let r = 24.0 * k;
    let diamond = vec![Pos2::new(c.x, c.y - r), Pos2::new(c.x + r, c.y), Pos2::new(c.x, c.y + r), Pos2::new(c.x - r, c.y)];
    p.add(egui::Shape::convex_polygon(diamond, Color32::from_rgb(0x2e, 0x32, 0x38), Stroke::new(1.5_f32 * k, Color32::from_rgb(0xb8, 0xbe, 0xc6))));

    let rst_rect = rc(186.0, 52.0, 24.0, 24.0);
    let rst_resp = ui.interact(rst_rect, ui.id().with("nano_reset"), Sense::click());
    p.rect_filled(rst_rect, 2.0 * k, Color32::from_rgb(0xc0, 0xc4, 0xc8));
    p.circle_filled(rst_rect.center(), 6.5 * k, if rst_resp.is_pointer_button_down_on() { Color32::from_rgb(0x50, 0x50, 0x55) } else { Color32::from_rgb(0x20, 0x22, 0x26) });

    for (ly, lbl, col) in [
        (36.0, "TX", if on && tx_flash > 0.05 { Color32::from_rgb(255, 165, 35) } else { Color32::from_rgb(90, 92, 96) }),
        (52.0, "RX", if on && rx_flash > 0.05 { Color32::from_rgb(255, 165, 35) } else { Color32::from_rgb(90, 92, 96) }),
        (68.0, "PWR", if on { Color32::from_rgb(75, 225, 95) } else { Color32::from_rgb(80, 100, 82) }),
        (88.0, "L", if on && led_l { Color32::from_rgb(255, 200, 40) } else { Color32::from_rgb(90, 92, 96) }),
    ] {
        p.rect_filled(rc(232.0, ly - 3.5, 12.0, 7.0), 1.0, col);
        if k >= 0.45 {
            p.text(pt(247.0, ly), Align2::LEFT_CENTER, lbl, FontId::proportional(7.5 * k), Color32::WHITE);
        }
    }

    p.rect_filled(rc(304.0, 38.0, 28.0, 50.0), 2.0 * k, Color32::from_rgb(0x28, 0x2b, 0x30));
    for ix in [311.0, 325.0] {
        for iy in [47.0, 63.0, 79.0] {
            p.circle_filled(pt(ix, iy), 3.0 * k, Color32::WHITE);
        }
    }
    if k >= 0.4 {
        p.text(pt(282.0, 64.0), Align2::CENTER_CENTER, "NANO\nV3.0", FontId::proportional(9.5 * k), Color32::WHITE);
    }

    let labels: &[(u8, &str, bool)] = &[
        (12, "D12", true), (11, "D11", true), (10, "D10", true), (9, "D9", true), (8, "D8", true), (7, "D7", true), (6, "D6", true), (5, "D5", true),
        (4, "D4", true), (3, "D3", true), (2, "D2", true), (72, "GND", true), (77, "RST", true), (0, "RX1", true), (1, "TX1", true),
        (13, "D13", false), (71, "3V3", false), (80, "REF", false), (54, "A0", false), (55, "A1", false), (56, "A2", false), (57, "A3", false),
        (58, "A4", false), (59, "A5", false), (60, "A6", false), (61, "A7", false), (70, "5V", false), (78, "RST", false), (73, "GND", false), (76, "VIN", false),
    ];
    for &(pin, lbl, top) in labels {
        if let Some(lp) = pin_pos(ArduinoKind::Nano, pin) {
            let c = rect.min + lp.to_vec2() * k;
            p.circle_filled(c, 5.2 * k, Color32::from_rgb(0xb0, 0xb6, 0xbe));
            p.circle_filled(c, 3.2 * k, Color32::from_rgb(0xf4, 0xf5, 0xf7));
            if k >= 0.45 {
                p.text(c + Vec2::new(0.0, if top { 9.5 * k } else { -9.5 * k }), Align2::CENTER_CENTER, lbl, FontId::proportional(6.5 * k), Color32::WHITE);
            }
        }
    }
    (rst_resp.clicked(), rst_resp.hovered())
}

fn paint_mega(ui: &egui::Ui, p: &Painter, rect: Rect, on: bool, led_l: bool, tx_flash: f32, rx_flash: f32) -> (bool, bool) {
    let k = rect.width() / 660.0;
    let pt = |x: f32, y: f32| rect.min + Vec2::new(x, y) * k;
    let rc = |x: f32, y: f32, w: f32, h: f32| Rect::from_min_size(pt(x, y), Vec2::new(w, h) * k);
    let (px, py, pw, ph) = (64.0, 16.0, 584.0, 258.0);

    let pcb = rc(px, py, pw, ph);
    p.rect_filled(pcb, 6.0 * k, Color32::from_rgb(0x2c, 0x62, 0x94));
    p.rect_stroke(pcb, 6.0 * k, Stroke::new(1.5_f32 * k.max(0.7), Color32::from_rgb(0x1d, 0x45, 0x6b)), StrokeKind::Inside);

    p.rect_filled(rc(14.0, py + 44.0, 74.0, 52.0), 2.0 * k, Color32::from_rgb(0xd4, 0xd8, 0xdc));
    p.rect_filled(rc(36.0, py + 178.0, 62.0, 44.0), 3.0 * k, Color32::from_rgb(0x26, 0x28, 0x2c));
    p.rect_filled(rc(px + 68.0, py + 114.0, 48.0, 18.0), 8.0 * k, Color32::from_rgb(0xc8, 0xcc, 0xd0));
    for cx in [px + 94.0, px + 126.0] {
        p.circle_filled(pt(cx, py + 210.0), 12.0 * k, Color32::from_rgb(0xc6, 0xca, 0xce));
    }

    let mcu = rc(px + 220.0, py + 86.0, 74.0, 74.0);
    p.rect_filled(mcu, 2.0 * k, Color32::from_rgb(0x28, 0x2b, 0x30));
    p.rect_stroke(mcu, 2.0 * k, Stroke::new(2.0_f32 * k, Color32::from_rgb(0xb8, 0xbe, 0xc6)), StrokeKind::Inside);

    let rst_rect = rc(px + 372.0, py + 112.0, 26.0, 26.0);
    let rst_resp = ui.interact(rst_rect, ui.id().with("mega_reset"), Sense::click());
    p.rect_filled(rst_rect, 3.0 * k, Color32::from_rgb(0x2c, 0x30, 0x34));
    p.circle_filled(rst_rect.center(), 7.5 * k, if rst_resp.is_pointer_button_down_on() { Color32::from_rgb(0xf0, 0x45, 0x35) } else { Color32::from_rgb(0xd0, 0x28, 0x20) });

    if k >= 0.35 {
        p.text(pt(px + 257.0, py + 176.0), Align2::CENTER_CENTER, "MEGA 2560", FontId::proportional(13.0 * k), Color32::WHITE);
        p.text(pt(px + 188.0, py + 44.0), Align2::CENTER_CENTER, "PWM", FontId::proportional(7.5 * k), Color32::from_gray(235));
        p.text(pt(px + 365.0, py + 44.0), Align2::CENTER_CENTER, "COMMUNICATION", FontId::proportional(7.5 * k), Color32::from_gray(235));
        p.text(pt(px + 168.0, py + ph - 46.0), Align2::CENTER_CENTER, "POWER", FontId::proportional(7.5 * k), Color32::from_gray(235));
        p.text(pt(px + 340.0, py + ph - 46.0), Align2::CENTER_CENTER, "ANALOG IN", FontId::proportional(7.5 * k), Color32::from_gray(235));
    }

    paint_leds(p, pt, rc, k, px + 148.0, py + 62.0, px + 392.0, py + 72.0, on, led_l, tx_flash, rx_flash);

    for (hx, n) in [(px + 96.0, 10), (px + 208.0, 8), (px + 320.0, 8)] {
        p.rect_filled(rc(hx - 6.5, py + 5.5, n as f32 * 13.0, 13.0), 1.5, Color32::from_rgb(0x24, 0x27, 0x2c));
    }
    for (hx, n) in [(px + 122.0, 7), (px + 234.0, 8), (px + 348.0, 8)] {
        p.rect_filled(rc(hx - 6.5, py + ph - 18.5, n as f32 * 13.0, 13.0), 1.5, Color32::from_rgb(0x24, 0x27, 0x2c));
    }
    p.rect_filled(rc(px + 535.5, py + 17.5, 26.0, 17.0 * 12.6 + 6.0), 1.5, Color32::from_rgb(0x24, 0x27, 0x2c));

    for &pin in all_pins(ArduinoKind::Mega) {
        if let Some(lp) = pin_pos(ArduinoKind::Mega, pin) {
            let c = rect.min + lp.to_vec2() * k;
            p.rect_filled(Rect::from_center_size(c, Vec2::splat(7.2 * k)), 1.0, Color32::from_rgb(0x12, 0x14, 0x17));
            if k >= 0.45 {
                let lbl = match pin {
                    0 => "0".into(), 1 => "1".into(), 2..=21 => format!("{pin}"),
                    22..=53 => format!("{pin}"), 54..=69 => format!("A{}", pin - 54),
                    70 => "5V".into(), 71 => "3V3".into(), 72..=75 => "GND".into(),
                    76 => "Vin".into(), 77 => "RST".into(), 79 => "IO".into(), _ => "REF".into(),
                };
                if (22..=53).contains(&pin) || pin == 75 {
                    let is_even = pin % 2 == 0;
                    let offset = Vec2::new(if is_even { -11.0 * k } else { 11.0 * k }, 0.0);
                    p.text(c + offset, Align2::CENTER_CENTER, lbl, FontId::proportional(5.8 * k), Color32::from_gray(235));
                } else {
                    let is_top = pin <= 21 || pin == 72 || pin == 80;
                    paint_pin_label_vert(p, c, is_top, 9.0 * k, &lbl, FontId::proportional(5.8 * k), Color32::from_gray(235));
                }
            }
        }
    }
    (rst_resp.clicked(), rst_resp.hovered())
}

fn paint_pin_label_vert(p: &Painter, pin_center: Pos2, top_header: bool, gap: f32, text: &str, font: FontId, color: Color32) {
    let galley = p.fonts(|f| f.layout_no_wrap(text.to_owned(), font, color));
    let sz = galley.size();
    let x = pin_center.x - sz.y * 0.5;
    let y = if top_header { pin_center.y + gap + sz.x } else { pin_center.y - gap };
    p.add(egui::epaint::TextShape::new(Pos2::new(x, y), galley, color).with_angle(-std::f32::consts::FRAC_PI_2));
}

fn paint_leds(
    p: &Painter,
    pt: impl Fn(f32, f32) -> Pos2,
    rc: impl Fn(f32, f32, f32, f32) -> Rect,
    k: f32,
    lx: f32,
    ly: f32,
    onx: f32,
    ony: f32,
    on: bool,
    led_l: bool,
    tx_flash: f32,
    rx_flash: f32,
) {
    let leds = [
        (lx, ly, "L", if on && led_l { Color32::from_rgb(255, 200, 40) } else { Color32::from_rgb(90, 92, 96) }),
        (lx, ly + 18.0, "TX", if on && tx_flash > 0.05 { Color32::from_rgb(255, 165, 35) } else { Color32::from_rgb(90, 92, 96) }),
        (lx, ly + 30.0, "RX", if on && rx_flash > 0.05 { Color32::from_rgb(255, 165, 35) } else { Color32::from_rgb(90, 92, 96) }),
        (onx, ony, "ON", if on { Color32::from_rgb(75, 225, 95) } else { Color32::from_rgb(80, 100, 82) }),
    ];
    for (x, y, lbl, col) in leds {
        p.rect_filled(rc(x, y - 3.0, 10.0, 6.0), 1.0, col);
        if k >= 0.4 {
            p.text(pt(x - 4.0, y), Align2::RIGHT_CENTER, lbl, FontId::proportional(7.5 * k), Color32::WHITE);
        }
    }
}
