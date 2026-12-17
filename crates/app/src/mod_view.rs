//! Mặt module L298N và Động cơ DC TT trên canvas.
use eframe::egui::{Align2, Color32, FontId, Painter, Pos2, Rect, Stroke, StrokeKind, Vec2};

pub const L298N_SIZE: Vec2 = Vec2::new(220.0, 224.0);
pub const MOTOR_SIZE: Vec2 = Vec2::new(116.0, 186.0);
pub const SERVO_SIZE: Vec2 = Vec2::new(68.0, 166.0);
pub const HCSR04_SIZE: Vec2 = Vec2::new(180.0, 122.0);
pub const VOM_SIZE: Vec2 = Vec2::new(150.0, 270.0);

/// Tọa độ 3 giắc cắm VOM: 0 = A/mA (I), 1 = COM, 2 = V/Ω.
pub fn vom_pin_pos(pin: u8) -> Option<Pos2> {
    match pin {
        0 => Some(Pos2::new(34.0, 224.0)),  // A mA
        1 => Some(Pos2::new(75.0, 234.0)),  // COM
        2 => Some(Pos2::new(116.0, 224.0)), // V Ω Hz
        _ => None,
    }
}

/// Tọa độ chân L298N: 0..=3 (OUT1..OUT4), 4=+12V, 5=GND, 6=+5V, 7=ENA, 8..=11=IN1..IN4, 12=ENB.
pub fn l298n_pin_pos(pin: u8) -> Option<Pos2> {
    match pin {
        0 => Some(Pos2::new(18.0, 128.0)),  // OUT1
        1 => Some(Pos2::new(18.0, 154.0)),  // OUT2
        2 => Some(Pos2::new(202.0, 154.0)), // OUT3
        3 => Some(Pos2::new(202.0, 128.0)), // OUT4
        4 => Some(Pos2::new(42.0, 202.0)),  // +12V
        5 => Some(Pos2::new(68.0, 202.0)),  // GND
        6 => Some(Pos2::new(94.0, 202.0)),  // +5V
        7 => Some(Pos2::new(124.0, 198.0)), // ENA
        8 => Some(Pos2::new(138.0, 198.0)), // IN1
        9 => Some(Pos2::new(152.0, 198.0)), // IN2
        10 => Some(Pos2::new(166.0, 198.0)),// IN3
        11 => Some(Pos2::new(180.0, 198.0)),// IN4
        12 => Some(Pos2::new(194.0, 198.0)),// ENB
        _ => None,
    }
}

/// Tọa độ 2 cực Động cơ DC: 0 = +, 1 = -.
pub fn motor_pin_pos(pin: u8) -> Option<Pos2> {
    match pin {
        0 => Some(Pos2::new(26.0, 158.0)), // + (đỏ)
        1 => Some(Pos2::new(26.0, 144.0)), // - (đen)
        _ => None,
    }
}

/// Tọa độ 3 chân Servo SG90: 0 = GND (nâu), 1 = VCC (đỏ), 2 = SIG (cam).
pub fn servo_pin_pos(pin: u8) -> Option<Pos2> {
    match pin {
        0 => Some(Pos2::new(21.0, 14.0)),
        1 => Some(Pos2::new(34.0, 14.0)),
        2 => Some(Pos2::new(47.0, 14.0)),
        _ => None,
    }
}

/// Tọa độ 4 chân HC-SR04: 0 = VCC, 1 = TRIG, 2 = ECHO, 3 = GND.
pub fn hcsr04_pin_pos(pin: u8) -> Option<Pos2> {
    match pin {
        0 => Some(Pos2::new(72.0, 114.0)),
        1 => Some(Pos2::new(84.0, 114.0)),
        2 => Some(Pos2::new(96.0, 114.0)),
        3 => Some(Pos2::new(108.0, 114.0)),
        _ => None,
    }
}

pub fn paint_l298n(p: &Painter, rect: Rect, powered: bool) {
    let k = rect.width() / L298N_SIZE.x;
    let pt = |x: f32, y: f32| rect.min + Vec2::new(x, y) * k;
    let rc = |x: f32, y: f32, w: f32, h: f32| Rect::from_min_size(pt(x, y), Vec2::new(w, h) * k);

    // PCB đỏ L298N
    let pcb = rc(0.0, 12.0, 220.0, 210.0);
    p.rect_filled(pcb, 4.0 * k, Color32::from_rgb(0xa8, 0x20, 0x1a));
    p.rect_stroke(pcb, 4.0 * k, Stroke::new(1.5_f32 * k.max(0.7), Color32::from_rgb(0x78, 0x14, 0x10)), StrokeKind::Inside);

    // 4 lỗ bắt ốc góc
    for (hx, hy) in [(12.0, 24.0), (208.0, 24.0), (12.0, 210.0), (208.0, 210.0)] {
        p.circle_filled(pt(hx, hy), 7.0 * k, Color32::from_rgb(0xf4, 0xf5, 0xf7));
        p.circle_stroke(pt(hx, hy), 7.0 * k, Stroke::new(2.0_f32 * k, Color32::from_rgb(0xd4, 0xd8, 0xdc)));
    }

    // Tản nhiệt nhôm đen + IC L298N
    p.rect_filled(rc(48.0, 22.0, 124.0, 56.0), 2.0 * k, Color32::from_rgb(0x28, 0x2b, 0x30));
    for fx in [48.0, 77.0, 106.0, 135.0, 164.0] {
        p.rect_filled(rc(fx, 2.0, 8.0, 26.0), 1.0, Color32::from_rgb(0x28, 0x2b, 0x30));
    }
    p.rect_filled(rc(58.0, 56.0, 104.0, 22.0), 1.5 * k, Color32::from_rgb(0x3a, 0x3e, 0x44));
    for i in 0..7 {
        let px = 68.0 + i as f32 * 14.0;
        p.rect_filled(rc(px - 2.0, 78.0, 4.0, 14.0), 0.5, Color32::from_rgb(0xc8, 0xcc, 0xd0));
    }

    // 8 diode bảo vệ (4 trái, 4 phải)
    for dy in [40.0, 54.0, 68.0, 82.0] {
        p.rect_filled(rc(12.0, dy, 16.0, 8.0), 1.0, Color32::from_rgb(0x24, 0x26, 0x2a));
        p.rect_filled(rc(192.0, dy, 16.0, 8.0), 1.0, Color32::from_rgb(0x24, 0x26, 0x2a));
    }

    // 2 tụ điện 220uF + ổn áp 78M05
    for (cx, cy) in [(82.0, 126.0), (144.0, 156.0)] {
        p.circle_filled(pt(cx, cy), 17.0 * k, Color32::from_rgb(0x24, 0x27, 0x2c));
        p.circle_filled(pt(cx, cy), 14.0 * k, Color32::from_rgb(0xd4, 0xd8, 0xdc));
    }
    p.rect_filled(rc(118.0, 102.0, 26.0, 22.0), 1.5, Color32::from_rgb(0x24, 0x27, 0x2c));

    // Đèn LED báo nguồn
    p.rect_filled(rc(104.0, 162.0, 6.0, 10.0), 1.0, if powered { Color32::from_rgb(255, 65, 55) } else { Color32::from_rgb(100, 40, 40) });

    // 3 khối domino xanh dương (OUT1/2, OUT3/4, +12V/GND/+5V)
    for r in [rc(4.0, 114.0, 34.0, 54.0), rc(182.0, 114.0, 34.0, 54.0), rc(28.0, 186.0, 80.0, 32.0)] {
        p.rect_filled(r, 2.0 * k, Color32::from_rgb(0x2d, 0x78, 0xc4));
        p.rect_stroke(r, 2.0 * k, Stroke::new(1.2_f32 * k, Color32::from_rgb(0x1b, 0x4e, 0x82)), StrokeKind::Inside);
    }
    // Khối header đen dưới phải (ENA..ENB)
    p.rect_filled(rc(116.0, 190.0, 86.0, 16.0), 1.5, Color32::from_rgb(0x22, 0x25, 0x2a));

    let labels: &[(u8, &str, Vec2)] = &[
        (0, "OUT1", Vec2::new(0.0, -22.0)), (1, "OUT2", Vec2::new(0.0, 22.0)),
        (3, "OUT4", Vec2::new(0.0, -22.0)), (2, "OUT3", Vec2::new(0.0, 22.0)),
        (4, "+12V", Vec2::new(0.0, -22.0)), (5, "GND", Vec2::new(0.0, -22.0)), (6, "+5V", Vec2::new(0.0, -22.0)),
        (7, "ENA", Vec2::new(0.0, 14.0)), (8, "IN1", Vec2::new(0.0, 14.0)), (9, "IN2", Vec2::new(0.0, 14.0)),
        (10, "IN3", Vec2::new(0.0, 14.0)), (11, "IN4", Vec2::new(0.0, 14.0)), (12, "ENB", Vec2::new(0.0, 14.0)),
    ];
    for &(pin, lbl, off) in labels {
        if let Some(lp) = l298n_pin_pos(pin) {
            let c = rect.min + lp.to_vec2() * k;
            if pin <= 6 {
                p.circle_filled(c, 8.5 * k, Color32::from_rgb(0xc8, 0xcc, 0xd0));
                p.circle_stroke(c, 8.5 * k, Stroke::new(1.2_f32 * k, Color32::from_rgb(0x60, 0x64, 0x6a)));
                p.line_segment([c - Vec2::new(5.5 * k, 0.0), c + Vec2::new(5.5 * k, 0.0)], Stroke::new(1.5_f32 * k, Color32::from_rgb(0x60, 0x64, 0x6a)));
            } else {
                p.rect_filled(Rect::from_center_size(c, Vec2::splat(7.5 * k)), 1.0, Color32::from_rgb(0x14, 0x16, 0x19));
                p.circle_filled(c, 1.8 * k, Color32::from_rgb(0xd4, 0xb8, 0x60));
            }
            if k >= 0.35 {
                p.text(c + off * k, Align2::CENTER_CENTER, lbl, FontId::proportional(6.8 * k), Color32::WHITE);
            }
        }
    }
}

pub fn paint_motor(p: &Painter, rect: Rect, angle: f32, volts: f64) {
    let k = rect.width() / MOTOR_SIZE.x;
    let pt = |x: f32, y: f32| rect.min + Vec2::new(x, y) * k;
    let rc = |x: f32, y: f32, w: f32, h: f32| Rect::from_min_size(pt(x, y), Vec2::new(w, h) * k);

    // Trục trắng ngang + đầu trục vàng trên cùng
    p.rect_filled(rc(6.0, 44.0, 104.0, 14.0), 4.0 * k, Color32::from_rgb(0xe8, 0xeb, 0xf0));
    p.rect_stroke(rc(6.0, 44.0, 104.0, 14.0), 4.0 * k, Stroke::new(1.0_f32 * k, Color32::from_rgb(0xc4, 0xc8, 0xd0)), StrokeKind::Inside);
    p.rect_filled(rc(54.0, 4.0, 8.0, 14.0), 1.5 * k, Color32::from_rgb(0xe5, 0xd4, 0x3c));

    // Hộp số vàng
    p.rect_filled(rc(28.0, 18.0, 60.0, 102.0), 3.0 * k, Color32::from_rgb(0xe6, 0xd6, 0x3c));
    p.rect_stroke(rc(28.0, 18.0, 60.0, 102.0), 3.0 * k, Stroke::new(1.2_f32 * k, Color32::from_rgb(0xb8, 0xa6, 0x24)), StrokeKind::Inside);
    p.rect_filled(rc(32.0, 120.0, 52.0, 24.0), 3.0 * k, Color32::from_rgb(0xe6, 0xd6, 0x3c));

    // Đĩa quay trên thân hộp số để thấy rõ chiều quay và tốc độ
    let c = pt(58.0, 68.0);
    let r = 16.0 * k;
    p.circle_filled(c, r, Color32::from_rgb(0xf5, 0xf6, 0xf8));
    p.circle_stroke(c, r, Stroke::new(1.5_f32 * k, Color32::from_rgb(0x88, 0x8e, 0x96)));
    for s in 0..3 {
        let a = angle + s as f32 * (std::f32::consts::TAU / 3.0);
        p.line_segment([c, c + Vec2::angled(a) * (r * 0.82)], Stroke::new(2.2_f32 * k.max(0.8), Color32::from_rgb(0x3a, 0x42, 0x4e)));
    }
    p.circle_filled(c, 3.2 * k, Color32::from_rgb(0x3a, 0x42, 0x4e));

    // Thân motor bạc + nắp đen dưới cùng
    p.rect_filled(rc(35.0, 144.0, 46.0, 28.0), 1.5 * k, Color32::from_rgb(0xd8, 0xdc, 0xe2));
    p.rect_filled(rc(35.0, 168.0, 46.0, 12.0), 1.5 * k, Color32::from_rgb(0x2c, 0x30, 0x36));

    // 2 cực nối dây bên trái: - (đen) trên, + (đỏ) dưới
    for (pin, col, lbl) in [(1u8, Color32::from_rgb(0x2c, 0x30, 0x36), "−"), (0u8, Color32::from_rgb(0xb8, 0x2c, 0x24), "+")] {
        if let Some(lp) = motor_pin_pos(pin) {
            let cp = rect.min + lp.to_vec2() * k;
            p.rect_filled(Rect::from_min_size(cp - Vec2::new(4.0 * k, 4.0 * k), Vec2::new(14.0 * k, 8.0 * k)), 2.0 * k, col);
            p.circle_filled(cp, 3.5 * k, Color32::from_rgb(0xc8, 0xcc, 0xd2));
            if k >= 0.45 {
                p.text(cp - Vec2::new(10.0 * k, 0.0), Align2::CENTER_CENTER, lbl, FontId::proportional(9.0 * k), Color32::from_rgb(0x3a, 0x42, 0x4e));
            }
        }
    }
    if k >= 0.45 && volts.abs() >= 0.5 {
        let rpm = (volts * 18.0).round() as i32;
        p.text(pt(58.0, 104.0), Align2::CENTER_CENTER, format!("{rpm} RPM"), FontId::proportional(9.5 * k), Color32::from_rgb(0x28, 0x30, 0x3a));
    }
}

pub fn paint_servo(p: &Painter, rect: Rect, angle_deg: f32, powered: bool) {
    let k = rect.width() / SERVO_SIZE.x;
    let pt = |x: f32, y: f32| rect.min + Vec2::new(x, y) * k;
    let rc = |x: f32, y: f32, w: f32, h: f32| Rect::from_min_size(pt(x, y), Vec2::new(w, h) * k);

    // 3 dây nối (nâu, đỏ, cam) uốn cong mượt từ đầu nối đen xuống thân servo
    let wire_specs = [
        (Color32::from_rgb(0x5c, 0x36, 0x24), 21.0_f32, 23.0_f32, 28.0_f32),
        (Color32::from_rgb(0xb2, 0x2b, 0x24), 34.0_f32, 34.0_f32, 34.0_f32),
        (Color32::from_rgb(0xde, 0x7c, 0x2a), 47.0_f32, 45.0_f32, 40.0_f32),
    ];
    for &(col, x0, xm, x1) in &wire_specs {
        let mut pts = Vec::with_capacity(9);
        for i in 0..=8 {
            let t = i as f32 / 8.0;
            let mt = 1.0 - t;
            let x = mt * mt * x0 + 2.0 * mt * t * xm + t * t * x1;
            let y = 30.0 + t * 26.0;
            pts.push(pt(x, y));
        }
        p.add(eframe::egui::Shape::line(pts, Stroke::new(4.2_f32 * k.max(0.7), col)));
    }

    // Đầu nối đen 3 chân phía trên
    let hdr = rc(13.0, 4.0, 42.0, 28.0);
    p.rect_filled(hdr, 2.5 * k, Color32::from_rgb(0x26, 0x28, 0x2c));
    p.rect_stroke(hdr, 2.5 * k, Stroke::new(1.0_f32 * k, Color32::from_rgb(0x16, 0x18, 0x1a)), StrokeKind::Inside);
    p.line_segment([pt(15.0, 23.5), pt(53.0, 23.5)], Stroke::new(1.0_f32 * k, Color32::from_rgb(0x3c, 0x40, 0x46)));
    for pin in 0..3u8 {
        if let Some(lp) = servo_pin_pos(pin) {
            let c = rect.min + lp.to_vec2() * k;
            p.rect_filled(Rect::from_center_size(c, Vec2::splat(7.2 * k)), 1.0, Color32::from_rgb(0x14, 0x15, 0x17));
            p.rect_filled(Rect::from_center_size(c, Vec2::splat(3.6 * k)), 0.5, Color32::from_rgb(0x4a, 0x4e, 0x54));
        }
    }

    // Thân servo xanh dương SG90
    let body_dark = Color32::from_rgb(0x2d, 0x55, 0x82);
    let body_mid = Color32::from_rgb(0x47, 0x7b, 0xb5);
    let body_light = Color32::from_rgb(0x63, 0x99, 0xd4);
    let recess_bg = Color32::from_rgb(0x28, 0x4d, 0x78);

    // Khối thân tổng thể bo góc nhẹ
    let full_body = rc(10.0, 52.0, 48.0, 110.0);
    p.rect_filled(full_body, 3.0 * k, body_dark);
    p.rect_filled(rc(10.0, 66.0, 48.0, 82.0), 1.5 * k, body_mid);
    p.rect_stroke(full_body, 3.0 * k, Stroke::new(1.0_f32 * k, Color32::from_rgb(0x22, 0x42, 0x66)), StrokeKind::Inside);

    // 4 tai gá góc trên & dưới + khuyết bắt vít ở cả mép trên lẫn mép dưới
    for (fx, fy) in [(12.5, 54.0), (47.5, 54.0), (12.5, 150.5), (47.5, 150.5)] {
        p.rect_filled(rc(fx, fy, 8.0, 8.5), 1.5 * k, body_mid);
        p.circle_filled(pt(fx + 4.0, fy + 4.25), 2.5 * k, body_light);
    }
    let cutout_col = Color32::from_rgb(0xf8, 0xfa, 0xfc);
    p.circle_filled(pt(34.0, 58.5), 4.2 * k, cutout_col);
    p.rect_filled(rc(31.8, 52.0, 4.4, 6.5), 0.0, cutout_col);
    p.circle_filled(pt(34.0, 155.5), 4.2 * k, cutout_col);
    p.rect_filled(rc(31.8, 155.5, 4.4, 6.5), 0.0, cutout_col);

    // Hộp bánh răng nhìn xuyên vỏ xanh (vành số 8 mượt)
    let gear_c1 = pt(34.0, 97.0);
    let gear_c2 = pt(34.0, 121.0);
    p.circle_filled(gear_c1, 18.0 * k, recess_bg);
    p.circle_filled(gear_c2, 13.5 * k, recess_bg);
    p.circle_filled(gear_c1, 15.8 * k, Color32::from_rgb(0x6e, 0xa8, 0xe8));
    p.circle_filled(gear_c2, 11.8 * k, Color32::from_rgb(0x7c, 0xb4, 0xf0));
    // Khía răng mịn bên trong vành tối
    for &(gc, gr, teeth) in &[(gear_c1, 15.8 * k, 24usize), (gear_c2, 11.8 * k, 18usize)] {
        for ti in 0..teeth {
            let a = (ti as f32) * std::f32::consts::TAU / (teeth as f32);
            p.circle_filled(gc + Vec2::angled(a) * gr, 0.9 * k, recess_bg);
        }
        p.circle_stroke(gc, gr, Stroke::new(1.0_f32 * k, Color32::from_rgb(0x52, 0x86, 0xc2)));
    }

    // Cần servo trắng chữ thập bo tròn mượt (90° = thẳng đứng)
    let rot_rad = (angle_deg - 90.0).to_radians();
    let (sin_a, cos_a) = rot_rad.sin_cos();
    let rot_pt = |dx: f32, dy: f32| -> Pos2 {
        gear_c1 + Vec2::new(dx * cos_a - dy * sin_a, dx * sin_a + dy * cos_a) * k
    };

    let horn_fill = Color32::from_rgb(0xef, 0xf1, 0xf4);
    let horn_stroke = Color32::from_rgb(0x7e, 0x84, 0x8e);

    // Helper tạo đa giác lồi cho 1 cánh có đầu bán nguyệt mượt (dir = (0,-1), (1,0), (0,1), (-1,0))
    let make_arm_poly = |dir_x: f32, dir_y: f32, len: f32, r_tip: f32, r_base: f32| -> Vec<Pos2> {
        let perp_x = -dir_y;
        let perp_y = dir_x;
        let cx = dir_x * (len - r_tip);
        let cy = dir_y * (len - r_tip);
        let base_a = dir_y.atan2(dir_x);
        let mut pts = Vec::with_capacity(14);
        pts.push(rot_pt(-perp_x * r_base, -perp_y * r_base));
        for i in 0..=8 {
            let a = base_a - std::f32::consts::FRAC_PI_2 + (i as f32 / 8.0) * std::f32::consts::PI;
            pts.push(rot_pt(cx + a.cos() * r_tip, cy + a.sin() * r_tip));
        }
        pts.push(rot_pt(perp_x * r_base, perp_y * r_base));
        pts
    };

    // Tô nền 4 cánh + tâm tròn (không vẽ viền từng cánh để tránh đường nối cắt ngang)
    for &(dx, dy, len, r_tip, r_base) in &[
        (0.0_f32, -1.0_f32, 46.0_f32, 3.8_f32, 6.2_f32),
        (1.0_f32, 0.0_f32, 21.0_f32, 4.2_f32, 6.2_f32),
        (0.0_f32, 1.0_f32, 46.0_f32, 4.2_f32, 6.4_f32),
        (-1.0_f32, 0.0_f32, 21.0_f32, 4.2_f32, 6.2_f32),
    ] {
        let poly = make_arm_poly(dx, dy, len, r_tip, r_base);
        p.add(eframe::egui::Shape::convex_polygon(poly, horn_fill, Stroke::NONE));
    }
    p.circle_filled(gear_c1, 9.5 * k, horn_fill);

    // Vẽ đường viền ngoài liền mạch quanh toàn bộ chữ thập
    let mut outline = Vec::with_capacity(48);
    for &(dx, dy, len, r_tip) in &[
        (0.0_f32, -1.0_f32, 46.0_f32, 3.8_f32),
        (1.0_f32, 0.0_f32, 21.0_f32, 4.2_f32),
        (0.0_f32, 1.0_f32, 46.0_f32, 4.2_f32),
        (-1.0_f32, 0.0_f32, 21.0_f32, 4.2_f32),
    ] {
        let cx = dx * (len - r_tip);
        let cy = dy * (len - r_tip);
        let base_a = dy.atan2(dx);
        for i in 0..=8 {
            let a = base_a - std::f32::consts::FRAC_PI_2 + (i as f32 / 8.0) * std::f32::consts::PI;
            outline.push(rot_pt(cx + a.cos() * r_tip, cy + a.sin() * r_tip));
        }
        // Điểm góc lõm mượt nối sang cánh kế tiếp
        let ndx = -dy;
        let ndy = dx;
        outline.push(rot_pt((dx + ndx) * 6.8, (dy + ndy) * 6.8));
    }
    p.add(eframe::egui::Shape::closed_line(outline, Stroke::new(1.05_f32 * k.max(0.7), horn_stroke)));

    // Tâm trục liền mạch (không vẽ vòng cắt ngang cánh)
    p.circle_filled(gear_c1, 8.6 * k, horn_fill);

    // Các lỗ nhỏ trên cần servo
    for dy in [-39.0, -32.5, -26.0, -19.5, -13.0, 13.0, 19.0, 25.0, 31.0, 37.0, 41.5] {
        let col = if dy <= -19.5 { Color32::from_rgb(0x7c, 0x2c, 0x24) } else { Color32::from_rgb(0x64, 0x8c, 0xb8) };
        p.circle_filled(rot_pt(0.0, dy), 1.3 * k, col);
    }
    for dx in [-15.2, -10.6, 10.6, 15.2] {
        p.circle_filled(rot_pt(dx, 0.0), 1.3 * k, Color32::from_rgb(0x64, 0x8c, 0xb8));
    }

    // Vít chữ thập ở tâm trục
    p.circle_filled(gear_c1, 4.8 * k, Color32::from_rgb(0xd8, 0xdc, 0xe2));
    p.circle_stroke(gear_c1, 4.8 * k, Stroke::new(0.85_f32 * k, horn_stroke));
    p.line_segment([rot_pt(-2.6, 0.0), rot_pt(2.6, 0.0)], Stroke::new(1.25_f32 * k.max(0.7), Color32::from_rgb(0x4c, 0x52, 0x5a)));
    p.line_segment([rot_pt(0.0, -2.6), rot_pt(0.0, 2.6)], Stroke::new(1.25_f32 * k.max(0.7), Color32::from_rgb(0x4c, 0x52, 0x5a)));

    if k >= 0.45 && powered {
        p.text(pt(34.0, 141.0), Align2::CENTER_CENTER, format!("{:.0}°", angle_deg.clamp(0.0, 180.0)), FontId::proportional(8.2 * k), Color32::WHITE);
    }
}

pub fn paint_hcsr04(p: &Painter, rect: Rect, dist_cm: f32, powered: bool) {
    let k = rect.width() / HCSR04_SIZE.x;
    let pt = |x: f32, y: f32| rect.min + Vec2::new(x, y) * k;
    let rc = |x: f32, y: f32, w: f32, h: f32| Rect::from_min_size(pt(x, y), Vec2::new(w, h) * k);

    // PCB xanh dương đậm HC-SR04
    let pcb = rc(0.0, 0.0, 180.0, 96.0);
    p.rect_filled(pcb, 4.0 * k, Color32::from_rgb(0x18, 0x35, 0x63));
    p.rect_stroke(pcb, 4.0 * k, Stroke::new(1.4_f32 * k.max(0.7), Color32::from_rgb(0x0f, 0x22, 0x42)), StrokeKind::Inside);

    // 4 lỗ bắt ốc góc
    for (hx, hy) in [(7.0, 7.0), (173.0, 7.0), (7.0, 89.0), (173.0, 89.0)] {
        p.circle_filled(pt(hx, hy), 3.8 * k, Color32::from_rgb(0xf2, 0xf4, 0xf7));
        p.circle_stroke(pt(hx, hy), 3.8 * k, Stroke::new(1.2_f32 * k, Color32::from_rgb(0xb8, 0xbe, 0xc6)));
    }

    // Thạch anh bạc phía trên giữa
    let xtal = rc(70.0, 5.0, 40.0, 16.0);
    p.rect_filled(xtal, 8.0 * k, Color32::from_rgb(0xd0, 0xd4, 0xda));
    p.rect_filled(rc(73.0, 7.5, 34.0, 11.0), 5.5 * k, Color32::from_rgb(0x98, 0x9c, 0xa2));

    if k >= 0.38 {
        p.text(pt(90.0, 32.0), Align2::CENTER_CENTER, "HC-SR04", FontId::proportional(11.0 * k), Color32::WHITE);
    }

    // 2 đầu phát/thu siêu âm (T trái, R phải)
    for &(cx, cy, tag) in &[(38.0_f32, 48.0_f32, "T"), (142.0_f32, 48.0_f32, "R")] {
        let c = pt(cx, cy);
        p.circle_filled(c + Vec2::new(0.0, 3.0 * k), 32.0 * k, Color32::from_rgb(0x20, 0x2a, 0x3c));
        p.circle_filled(c, 32.0 * k, Color32::from_rgb(0xd4, 0xd6, 0xd9));
        p.circle_filled(c, 25.5 * k, Color32::from_rgb(0x4e, 0x52, 0x58));
        p.circle_filled(c, 21.0 * k, Color32::from_rgb(0x9e, 0x9e, 0x36));
        p.circle_filled(c, 15.5 * k, Color32::from_rgb(0x88, 0x8a, 0x8e));
        if k >= 0.4 {
            let tx = if tag == "T" { 18.0 } else { 162.0 };
            p.text(pt(tx, 86.0), Align2::CENTER_CENTER, tag, FontId::proportional(11.0 * k), Color32::WHITE);
        }
    }

    // 4 chân cắm Vcc, TRIG, ECHO, GND ở cạnh dưới
    let labels = ["Vcc", "TRIG", "ECHO", "GND"];
    for (idx, lbl) in labels.iter().enumerate() {
        if let Some(lp) = hcsr04_pin_pos(idx as u8) {
            let c = rect.min + lp.to_vec2() * k;
            let pad_c = pt(lp.x, 86.0);
            let pin_rect = Rect::from_min_max(
                Pos2::new(c.x - 1.6 * k, pad_c.y),
                Pos2::new(c.x + 1.6 * k, c.y + 1.6 * k),
            );
            p.rect_filled(pin_rect, 1.0, Color32::from_rgb(0xc8, 0xcc, 0xd2));
            p.rect_filled(Rect::from_center_size(pad_c, Vec2::new(6.8 * k, 11.0 * k)), 3.0 * k, Color32::from_rgb(0x9a, 0x9e, 0xa4));
            p.circle_filled(pad_c, 1.8 * k, Color32::from_rgb(0xdc, 0xe0, 0xe4));
            if k >= 0.4 {
                let galley = p.fonts(|f| f.layout_no_wrap((*lbl).to_owned(), FontId::proportional(6.5 * k), Color32::WHITE));
                let half = galley.size() * 0.5;
                let angle = -std::f32::consts::FRAC_PI_2;
                let (sin, cos) = angle.sin_cos();
                let rot = Vec2::new(half.x * cos - half.y * sin, half.x * sin + half.y * cos);
                p.add(eframe::egui::epaint::TextShape::new(pt(lp.x, 68.0) - rot, galley, Color32::WHITE).with_angle(angle));
            }
        }
    }

    if k >= 0.45 && powered {
        p.text(pt(90.0, 48.0), Align2::CENTER_CENTER, format!("{dist_cm:.0} cm"), FontId::proportional(8.8 * k), Color32::from_rgb(0x90, 0xf0, 0xb8));
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum VomActiveMode {
    Volt,
    Ohm,
    Amp,
}

#[derive(Debug, Clone)]
pub struct VomDisplay {
    pub powered: bool,
    pub active_mode: VomActiveMode,
    pub is_ac: bool,
    pub is_live_warn: bool,
    pub negative: bool,
    pub digits: String,
    pub unit: String,
    pub bar_frac: f32,
}

fn seg_mask(ch: char) -> u8 {
    // Bitmask: 0=A(top), 1=B(top-right), 2=C(bot-right), 3=D(bot), 4=E(bot-left), 5=F(top-left), 6=G(mid)
    match ch {
        '0' | 'O' => 0b0111111,
        '1' => 0b0000110,
        '2' => 0b1011011,
        '3' => 0b1001111,
        '4' => 0b1100110,
        '5' => 0b1101101,
        '6' => 0b1111101,
        '7' => 0b0000111,
        '8' => 0b1111111,
        '9' => 0b1101111,
        'L' => 0b0111000,
        '-' => 0b1000000,
        _ => 0,
    }
}

fn paint_7seg_digit(p: &Painter, origin: Pos2, w: f32, h: f32, t: f32, mask: u8, lit_col: Color32, ghost_col: Color32) {
    let x0 = origin.x;
    let x1 = origin.x + w;
    let y0 = origin.y;
    let ym = origin.y + h * 0.5;
    let y1 = origin.y + h;
    let ht = t * 0.5;
    let g = (t * 0.35).max(0.5);

    let h_seg = |cx0: f32, cx1: f32, cy: f32| -> Vec<Pos2> {
        vec![
            Pos2::new(cx0 + g, cy),
            Pos2::new(cx0 + g + ht, cy - ht),
            Pos2::new(cx1 - g - ht, cy - ht),
            Pos2::new(cx1 - g, cy),
            Pos2::new(cx1 - g - ht, cy + ht),
            Pos2::new(cx0 + g + ht, cy + ht),
        ]
    };
    let v_seg = |cx: f32, cy0: f32, cy1: f32| -> Vec<Pos2> {
        vec![
            Pos2::new(cx, cy0 + g),
            Pos2::new(cx + ht, cy0 + g + ht),
            Pos2::new(cx + ht, cy1 - g - ht),
            Pos2::new(cx, cy1 - g),
            Pos2::new(cx - ht, cy1 - g - ht),
            Pos2::new(cx - ht, cy0 + g + ht),
        ]
    };

    let segs = [
        h_seg(x0 + ht, x1 - ht, y0 + ht),
        v_seg(x1 - ht, y0 + ht, ym),
        v_seg(x1 - ht, ym, y1 - ht),
        h_seg(x0 + ht, x1 - ht, y1 - ht),
        v_seg(x0 + ht, ym, y1 - ht),
        v_seg(x0 + ht, y0 + ht, ym),
        h_seg(x0 + ht, x1 - ht, ym),
    ];

    for (bit, pts) in segs.into_iter().enumerate() {
        let col = if (mask >> bit) & 1 != 0 { lit_col } else { ghost_col };
        p.add(eframe::egui::Shape::convex_polygon(pts, col, Stroke::NONE));
    }
}

fn paint_7seg_display(
    p: &Painter,
    area: Rect,
    k: f32,
    negative: bool,
    digits_str: &str,
    lit_col: Color32,
    ghost_col: Color32,
) {
    // Parse up to 4 digit slots + optional decimal point after each slot
    let mut slots: Vec<(char, bool)> = Vec::with_capacity(4);
    for ch in digits_str.chars() {
        if ch == '.' {
            if let Some(last) = slots.last_mut() {
                last.1 = true;
            }
        } else if slots.len() < 4 {
            slots.push((ch, false));
        }
    }
    let is_ol = digits_str.trim() == "OL";
    let mut padded = [(' ', false); 4];
    if is_ol {
        padded[1] = ('O', false);
        padded[2] = ('L', false);
    } else {
        let offset = 4usize.saturating_sub(slots.len());
        for (i, &slot) in slots.iter().enumerate() {
            if offset + i < 4 {
                padded[offset + i] = slot;
            }
        }
    }

    let sign_w = 6.5 * k;
    let gap = 3.2 * k;
    let digit_w = ((area.width() - sign_w - gap * 4.0) / 4.0).max(4.0);
    let digit_h = area.height();
    let seg_t = (2.4 * k).max(1.1);

    // Minus sign
    let minus_col = if negative { lit_col } else { ghost_col };
    let my = area.center().y;
    p.rect_filled(
        Rect::from_center_size(Pos2::new(area.left() + sign_w * 0.45, my), Vec2::new(sign_w * 0.85, seg_t)),
        0.5 * k,
        minus_col,
    );

    let mut x = area.left() + sign_w + gap;
    for &(ch, has_dot) in &padded {
        paint_7seg_digit(
            p,
            Pos2::new(x, area.top()),
            digit_w,
            digit_h,
            seg_t,
            seg_mask(ch),
            lit_col,
            ghost_col,
        );
        let dot_c = Pos2::new(x + digit_w + gap * 0.48, area.bottom() - seg_t * 0.65);
        p.circle_filled(dot_c, (1.35 * k).max(0.7), if has_dot { lit_col } else { ghost_col });
        x += digit_w + gap;
    }
}

pub fn paint_vom(
    ui: &eframe::egui::Ui,
    p: &Painter,
    rect: Rect,
    vi: usize,
    disp: &VomDisplay,
) -> (bool, bool, bool) {
    let k = rect.width() / VOM_SIZE.x;
    let pt = |x: f32, y: f32| rect.min + Vec2::new(x, y) * k;
    let rc = |x: f32, y: f32, w: f32, h: f32| Rect::from_min_size(pt(x, y), Vec2::new(w, h) * k);

    // 1. Vỏ bảo vệ cao su vàng Fluke-style + gân cầm nắm hai bên
    let holster = rc(1.5, 1.5, 147.0, 267.0);
    p.rect_filled(holster, 15.0 * k, Color32::from_rgb(0xe2, 0xa4, 0x1e));
    p.rect_stroke(holster, 15.0 * k, Stroke::new(1.5 * k.max(0.7), Color32::from_rgb(0x9c, 0x6d, 0x0b)), StrokeKind::Inside);
    for ry in (76..=192).step_by(10) {
        let yf = ry as f32;
        p.rect_filled(rc(0.5, yf, 4.0, 5.0), 1.5 * k, Color32::from_rgb(0xbe, 0x86, 0x12));
        p.rect_filled(rc(145.5, yf, 4.0, 5.0), 1.5 * k, Color32::from_rgb(0xbe, 0x86, 0x12));
    }

    // 2. Thân mặt trước xám than mờ
    let body = rc(8.0, 7.0, 134.0, 256.0);
    p.rect_filled(body, 11.0 * k, Color32::from_rgb(0x24, 0x28, 0x30));
    p.rect_stroke(body, 11.0 * k, Stroke::new(1.2 * k.max(0.6), Color32::from_rgb(0x14, 0x16, 0x1a)), StrokeKind::Inside);

    let face = rc(12.0, 11.0, 126.0, 248.0);
    p.rect_filled(face, 8.5 * k, Color32::from_rgb(0x1d, 0x21, 0x28));

    // 3. Nhãn trên cùng: VOM + TRUE RMS badge + DIGITAL MULTIMETER
    if k >= 0.35 {
        p.text(pt(18.0, 21.0), Align2::LEFT_CENTER, "VOM", FontId::proportional(10.0 * k), Color32::WHITE);
        let rms_pill = rc(45.0, 15.5, 34.0, 10.5);
        p.rect_filled(rms_pill, 2.5 * k, Color32::from_rgb(0xe2, 0xa4, 0x1e));
        p.text(rms_pill.center(), Align2::CENTER_CENTER, "TRUE RMS", FontId::proportional(4.8 * k), Color32::from_rgb(0x18, 0x1a, 0x1e));
        p.text(pt(132.0, 21.0), Align2::RIGHT_CENTER, "MULTIMETER", FontId::proportional(5.0 * k), Color32::from_gray(195));
    }

    // 4. Màn hình LCD lõm (backlit sage-green khi bật)
    let lcd_bezel = rc(16.0, 33.0, 118.0, 75.0);
    p.rect_filled(lcd_bezel, 5.0 * k, Color32::from_rgb(0x10, 0x12, 0x16));
    let lcd = rc(20.0, 37.0, 110.0, 67.0);
    let lcd_bg = if disp.powered {
        Color32::from_rgb(0xc2, 0xd1, 0xb8)
    } else {
        Color32::from_rgb(0x76, 0x80, 0x73)
    };
    p.rect_filled(lcd, 3.0 * k, lcd_bg);
    p.line_segment([pt(20.5, 37.8), pt(129.5, 37.8)], Stroke::new(1.0 * k, Color32::from_rgba_unmultiplied(0, 0, 0, 45)));

    let ink = Color32::from_rgb(0x16, 0x1c, 0x17);
    let ghost = Color32::from_rgba_unmultiplied(0x16, 0x1c, 0x17, 22);

    if disp.powered && k >= 0.32 {
        // Hàng chỉ thị trên cùng: AC/DC/Ω | TRUE RMS / LIVE | AUTO
        let left_badge = match disp.active_mode {
            VomActiveMode::Ohm => "Ω",
            VomActiveMode::Volt | VomActiveMode::Amp => {
                if disp.is_ac { "AC" } else { "DC" }
            }
        };
        p.text(pt(24.0, 44.0), Align2::LEFT_CENTER, left_badge, FontId::proportional(6.8 * k), ink);

        if disp.is_live_warn {
            let warn_rc = rc(48.0, 39.5, 42.0, 9.5);
            p.rect_filled(warn_rc, 2.0 * k, ink);
            p.text(warn_rc.center(), Align2::CENTER_CENTER, "LIVE!", FontId::proportional(5.5 * k), lcd_bg);
        } else if disp.is_ac {
            p.text(pt(72.0, 44.0), Align2::CENTER_CENTER, "TRUE RMS", FontId::proportional(5.3 * k), ink);
        }
        p.text(pt(126.0, 44.0), Align2::RIGHT_CENTER, "AUTO", FontId::proportional(5.8 * k), ink);

        // 4 chữ số 7 đoạn + đơn vị
        let seg_area = rc(23.0, 55.0, 72.0, 28.0);
        paint_7seg_display(p, seg_area, k, disp.negative, &disp.digits, ink, ghost);
        p.text(pt(126.0, 76.0), Align2::RIGHT_BOTTOM, &disp.unit, FontId::proportional(11.5 * k), ink);

        // Thanh bar graph tương tự dưới đáy LCD (20 vạch)
        let n_bars = 20usize;
        let lit_bars = (disp.bar_frac.clamp(0.0, 1.0) * n_bars as f32).round() as usize;
        for bi in 0..n_bars {
            let bx = 24.0 + bi as f32 * 5.1;
            let tall = if bi % 5 == 0 { 6.5 } else { 4.2 };
            let by = 99.0 - tall;
            let col = if bi < lit_bars { ink } else { ghost };
            p.rect_filled(rc(bx, by, 3.2, tall), 0.5 * k, col);
        }
    }

    // 5. Hàng điều khiển: CHỈ có nút trái (V / Ω); bên phải là dải đèn báo chế độ V / Ω / I (không có nút)
    let sel_rc = rc(20.0, 118.0, 48.0, 22.0);
    let sel_resp = ui
        .interact(sel_rc, ui.id().with(("vom_sel", vi)), eframe::egui::Sense::click())
        .on_hover_text("Chuyển đo Điện áp (V) / Điện trở (Ω)");
    if sel_resp.hovered() {
        ui.ctx().set_cursor_icon(eframe::egui::CursorIcon::PointingHand);
    }
    let sel_bg = if sel_resp.hovered() {
        Color32::from_rgb(0x4a, 0x96, 0xf2)
    } else {
        Color32::from_rgb(0x2e, 0x76, 0xd4)
    };
    p.rect_filled(sel_rc, 4.5 * k, sel_bg);
    p.rect_stroke(sel_rc, 4.5 * k, Stroke::new(1.0 * k, Color32::from_rgb(0x18, 0x42, 0x7a)), StrokeKind::Inside);
    p.line_segment([pt(23.0, 119.5), pt(65.0, 119.5)], Stroke::new(0.9 * k, Color32::from_rgba_unmultiplied(255, 255, 255, 85)));
    if k >= 0.35 {
        p.text(sel_rc.center(), Align2::CENTER_CENTER, "V / Ω", FontId::proportional(7.5 * k), Color32::WHITE);
    }

    // Dải báo chế độ tự động bên phải (thay thế nút thừa bên phải)
    let ind_rc = rc(76.0, 118.0, 54.0, 22.0);
    p.rect_filled(ind_rc, 4.0 * k, Color32::from_rgb(0x15, 0x18, 0x1e));
    p.rect_stroke(ind_rc, 4.0 * k, Stroke::new(0.8 * k, Color32::from_rgb(0x32, 0x38, 0x44)), StrokeKind::Inside);
    let modes = [
        (VomActiveMode::Volt, "V", 85.0_f32),
        (VomActiveMode::Ohm, "Ω", 103.0_f32),
        (VomActiveMode::Amp, "I", 121.0_f32),
    ];
    for (m, lbl, cx) in modes {
        let active = disp.powered && disp.active_mode == m;
        let led_col = if active {
            match m {
                VomActiveMode::Amp => Color32::from_rgb(0xf5, 0xb8, 0x2e),
                _ => Color32::from_rgb(0x4a, 0xde, 0x80),
            }
        } else {
            Color32::from_rgb(0x2c, 0x32, 0x3a)
        };
        p.circle_filled(pt(cx, 124.5), 2.2 * k, led_col);
        if k >= 0.35 {
            let txt_col = if active { Color32::WHITE } else { Color32::from_gray(135) };
            p.text(pt(cx, 134.0), Align2::CENTER_CENTER, lbl, FontId::proportional(6.5 * k), txt_col);
        }
    }

    // 6. Nút nguồn đỏ ở giữa + đèn báo nguồn nhỏ
    let pwr_ring = rc(59.0, 146.0, 32.0, 30.0);
    p.rect_filled(pwr_ring, 8.0 * k, Color32::from_rgb(0x12, 0x14, 0x18));
    let pwr_rc = rc(61.0, 148.0, 28.0, 26.0);
    let pwr_resp = ui
        .interact(pwr_rc, ui.id().with(("vom_pwr", vi)), eframe::egui::Sense::click())
        .on_hover_text("Bật / Tắt VOM");
    if pwr_resp.hovered() {
        ui.ctx().set_cursor_icon(eframe::egui::CursorIcon::PointingHand);
    }
    let pwr_col = if pwr_resp.hovered() {
        Color32::from_rgb(0xe8, 0x45, 0x38)
    } else {
        Color32::from_rgb(0xc8, 0x2e, 0x24)
    };
    p.rect_filled(pwr_rc, 6.5 * k, pwr_col);
    p.circle_stroke(pwr_rc.center() + Vec2::new(0.0, 1.0 * k), 5.6 * k, Stroke::new(1.6 * k, Color32::WHITE));
    p.line_segment(
        [pwr_rc.center() - Vec2::new(0.0, 6.5 * k), pwr_rc.center() + Vec2::new(0.0, 1.0 * k)],
        Stroke::new(1.6 * k, Color32::WHITE),
    );
    let pwr_led = if disp.powered { Color32::from_rgb(0x4a, 0xde, 0x80) } else { Color32::from_rgb(0x3a, 0x22, 0x22) };
    p.circle_filled(pt(102.0, 161.0), 2.3 * k, pwr_led);

    // 7. Khoang giắc cắm dưới đáy (A mA | COM | V Ω)
    let jack_bay = rc(15.0, 184.0, 120.0, 72.0);
    p.rect_filled(jack_bay, 7.0 * k, Color32::from_rgb(0x16, 0x18, 0x1d));
    p.rect_stroke(jack_bay, 7.0 * k, Stroke::new(0.9 * k, Color32::from_rgb(0x2e, 0x33, 0x3d)), StrokeKind::Inside);

    if k >= 0.35 {
        p.text(pt(21.0, 191.0), Align2::LEFT_CENTER, "4000 COUNTS", FontId::proportional(4.8 * k), Color32::from_gray(175));
        p.text(pt(129.0, 191.0), Align2::RIGHT_CENTER, "AUTO AC/DC", FontId::proportional(4.8 * k), Color32::from_rgb(0xe2, 0xa4, 0x1e));
        p.text(pt(34.0, 203.0), Align2::CENTER_CENTER, "A mA", FontId::proportional(6.8 * k), Color32::WHITE);
        p.text(pt(75.0, 212.0), Align2::CENTER_CENTER, "COM", FontId::proportional(6.8 * k), Color32::WHITE);
        p.text(pt(116.0, 203.0), Align2::CENTER_CENTER, "V Ω", FontId::proportional(6.8 * k), Color32::WHITE);
        p.text(pt(34.0, 247.0), Align2::CENTER_CENTER, "10A FUSED", FontId::proportional(4.6 * k), Color32::from_gray(175));
        p.text(pt(116.0, 247.0), Align2::CENTER_CENTER, "600V CAT II", FontId::proportional(4.6 * k), Color32::from_gray(175));
    }

    // 3 giắc cắm bọc bảo vệ (shrouded banana jacks)
    let amp_active = disp.powered && disp.active_mode == VomActiveMode::Amp;
    let vohm_active = disp.powered && disp.active_mode != VomActiveMode::Amp;
    for (idx, ring_col, active) in [
        (0u8, Color32::from_rgb(0xd4, 0x36, 0x2c), amp_active),
        (1u8, Color32::from_rgb(0xd8, 0xdc, 0xe2), disp.powered),
        (2u8, Color32::from_rgb(0xd4, 0x36, 0x2c), vohm_active),
    ] {
        if let Some(lp) = vom_pin_pos(idx) {
            let c = rect.min + lp.to_vec2() * k;
            if active {
                p.circle_stroke(c, 13.5 * k, Stroke::new(1.1 * k, Color32::from_rgba_unmultiplied(0xe2, 0xa4, 0x1e, 140)));
            }
            p.circle_filled(c, 11.8 * k, ring_col);
            p.circle_filled(c, 8.2 * k, Color32::from_rgb(0x14, 0x16, 0x1a));
            p.circle_stroke(c, 5.4 * k, Stroke::new(1.2 * k, Color32::from_rgb(0x88, 0x8e, 0x98)));
            p.circle_filled(c, 2.2 * k, Color32::from_rgb(0x0b, 0x0c, 0x0e));
        }
    }

    let over_ctrl = pwr_resp.hovered()
        || sel_resp.hovered()
        || pwr_resp.is_pointer_button_down_on()
        || sel_resp.is_pointer_button_down_on();
    (pwr_resp.clicked(), sel_resp.clicked(), over_ctrl)
}
