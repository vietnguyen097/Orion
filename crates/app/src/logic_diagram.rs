//! Vẽ sơ đồ mạch logic (NOT – AND – OR) của hàm cho theo bảng minterm, sau khi rút gọn bằng Quine–McCluskey.
use eframe::egui::{self, Align2, Color32, FontId, Pos2, Rect, Sense, Stroke, Vec2};
use orion_core::logic_min::{minimize, Product};

pub fn show(ui: &mut egui::Ui, n: usize, minterms: &[u32]) {
    let names = ["x", "y", "z", "w", "v", "u"];
    let prods: Vec<Product> = minimize(n, minterms);
    if prods.is_empty() {
        ui.label("Hàm luôn bằng 0.");
        return;
    }
    let expr: Vec<String> = prods
        .iter()
        .map(|p| {
            let t: String = p.iter().enumerate().filter_map(|(k, l)| l.map(|v| format!("{}{}", if v { "" } else { "!" }, names[k]))).collect::<Vec<_>>().join(" & ");
            if t.is_empty() { "1".into() } else { t }
        })
        .collect();
    ui.label(egui::RichText::new(format!("f = {}", expr.iter().map(|e| format!("({e})")).collect::<Vec<_>>().join(" + "))).monospace());

    let rows = prods.len().max(n);
    let h = 60.0 + rows as f32 * 56.0;
    let (resp, p) = ui.allocate_painter(Vec2::new(ui.available_width().min(640.0), h), Sense::hover());
    let r = resp.rect;
    let ink = Color32::from_gray(210);
    let wire = Stroke::new(1.4f32, Color32::from_rgb(120, 170, 230));
    let font = FontId::monospace(12.0);
    // đầu vào bên trái; cổng NOT dùng chung cho mỗi biến bị đảo (chia tỉ lệ theo bề rộng cột giữa)
    let w = r.width();
    let var_x = r.left() + (w * 0.055).clamp(20.0, 30.0);
    let var_y = |k: usize| r.top() + 30.0 + k as f32 * 42.0;
    let not_x = r.left() + (w * 0.17).clamp(58.0, 100.0);
    let negated: Vec<bool> = (0..n).map(|k| prods.iter().any(|p| p[k] == Some(false))).collect();
    for k in 0..n {
        p.text(Pos2::new(var_x - 8.0, var_y(k)), Align2::RIGHT_CENTER, names[k], font.clone(), ink);
        p.line_segment([Pos2::new(var_x - 4.0, var_y(k)), Pos2::new(var_x + 8.0, var_y(k))], wire);
        if negated[k] {
            let b = Rect::from_center_size(Pos2::new(not_x, var_y(k)), Vec2::new(34.0, 20.0));
            p.line_segment([Pos2::new(var_x + 8.0, var_y(k)), Pos2::new(b.left(), var_y(k))], wire);
            p.rect_stroke(b, 3.0, Stroke::new(1.4f32, ink), egui::StrokeKind::Inside);
            p.text(b.center(), Align2::CENTER_CENTER, "NOT", FontId::proportional(10.0), ink);
        }
    }
    // cổng AND cho mỗi tích, cổng OR ở cuối (giữ khoảng cách an toàn ngay cả ở khung 1250x800)
    let and_x = r.left() + (w * 0.56).clamp(175.0, 310.0);
    let or_x = (r.right() - (w * 0.15).clamp(56.0, 108.0)).max(and_x + 88.0);
    let or_y = r.top() + h / 2.0;
    let or_box = Rect::from_center_size(Pos2::new(or_x, or_y), Vec2::new(46.0, (prods.len().max(2) as f32) * 22.0));
    for (i, prod) in prods.iter().enumerate() {
        let lits: Vec<(usize, bool)> = prod.iter().enumerate().filter_map(|(k, l)| l.map(|v| (k, v))).collect();
        let cy = r.top() + 40.0 + i as f32 * 56.0;
        let b = Rect::from_center_size(Pos2::new(and_x, cy), Vec2::new(50.0, 14.0 + lits.len().max(1) as f32 * 12.0));
        let bus_left = not_x + 26.0;
        let bus_span = (b.left() - 12.0 - bus_left).max(8.0);
        for (j, (k, v)) in lits.iter().enumerate() {
            let y = b.top() + 8.0 + j as f32 * 12.0 + if lits.len() == 1 { 2.0 } else { 0.0 };
            let (sx, sy) = if *v { (var_x + 8.0, var_y(*k)) } else { (not_x + 17.0, var_y(*k)) };
            // đường gấp khúc: ra ngang tới cột riêng rồi xuống/lên vào cổng
            let gx = bus_left + ((i * 7 + j * 3) as f32 % bus_span);
            p.line_segment([Pos2::new(sx, sy), Pos2::new(gx, sy)], wire);
            p.line_segment([Pos2::new(gx, sy), Pos2::new(gx, y)], wire);
            p.line_segment([Pos2::new(gx, y), Pos2::new(b.left(), y)], wire);
            p.circle_filled(Pos2::new(gx, sy), 2.0, wire.color);
        }
        p.rect_stroke(b, 3.0, Stroke::new(1.4f32, ink), egui::StrokeKind::Inside);
        p.text(b.center(), Align2::CENTER_CENTER, if lits.len() == 1 { "·" } else { "AND" }, FontId::proportional(11.0), ink);
        let oy = or_box.top() + 11.0 + i as f32 * 22.0;
        let gap = (or_box.left() - b.right()).max(10.0);
        let ox = b.right() + gap * (0.35 + (i % 3) as f32 * 0.16);
        p.line_segment([Pos2::new(b.right(), cy), Pos2::new(ox, cy)], wire);
        p.line_segment([Pos2::new(ox, cy), Pos2::new(ox, oy)], wire);
        p.line_segment([Pos2::new(ox, oy), Pos2::new(or_box.left(), oy)], wire);
    }
    p.rect_stroke(or_box, 3.0, Stroke::new(1.4f32, ink), egui::StrokeKind::Inside);
    p.text(or_box.center(), Align2::CENTER_CENTER, if prods.len() == 1 { "·" } else { "OR" }, FontId::proportional(11.0), ink);
    let out_len = (r.right() - or_box.right() - 18.0).clamp(14.0, 36.0);
    p.line_segment([Pos2::new(or_box.right(), or_y), Pos2::new(or_box.right() + out_len, or_y)], wire);
    p.text(Pos2::new(or_box.right() + out_len + 4.0, or_y), Align2::LEFT_CENTER, "f", font, ink);
}
