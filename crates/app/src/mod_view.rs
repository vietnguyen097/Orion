//! Mặt module L298N và Động cơ DC TT trên canvas.
use eframe::egui::{Align2, Color32, FontId, Painter, Pos2, Rect, Stroke, StrokeKind, Vec2};

pub const L298N_SIZE: Vec2 = Vec2::new(220.0, 224.0);
pub const MOTOR_SIZE: Vec2 = Vec2::new(116.0, 186.0);
pub const SERVO_SIZE: Vec2 = Vec2::new(68.0, 166.0);
pub const HCSR04_SIZE: Vec2 = Vec2::new(180.0, 122.0);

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
            p.rect_filled(Rect::from_center_size(c, Vec2::new(3.2 * k, 28.0 * k)), 1.0, Color32::from_rgb(0xc8, 0xcc, 0xd2));
            p.rect_filled(Rect::from_center_size(pad_c, Vec2::new(6.8 * k, 11.0 * k)), 3.0 * k, Color32::from_rgb(0x9a, 0x9e, 0xa4));
            p.circle_filled(pad_c, 1.8 * k, Color32::from_rgb(0xdc, 0xe0, 0xe4));
            if k >= 0.4 {
                p.text(pt(lp.x, 70.0), Align2::CENTER_CENTER, *lbl, FontId::proportional(6.5 * k), Color32::WHITE);
            }
        }
    }

    if k >= 0.45 && powered {
        p.text(pt(90.0, 48.0), Align2::CENTER_CENTER, format!("{dist_cm:.0} cm"), FontId::proportional(8.8 * k), Color32::from_rgb(0x90, 0xf0, 0xb8));
    }
}
