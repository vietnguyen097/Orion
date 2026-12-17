//! Há»‡ thiáº¿t káº¿ chung cá»§a Orion: mÃ u, chá»¯, khoáº£ng cÃ¡ch vÃ  cÃ¡c widget dÃ¹ng láº¡i (thanh Ä‘iá»u hÆ°á»›ng, tab viÃªn thuá»‘c, tháº», chip, nÃºt vai trÃ², Ä‘á»“ng há»“, huy hiá»‡u káº¿t quáº£).
//! NguyÃªn táº¯c: ná»n tá»‘i 3 lá»›p (ná»n â€“ tháº» â€“ tháº» ná»•i), má»™t mÃ u nháº¥n Ä‘á»“ng thau cho hÃ nh Ä‘á»™ng/lá»±a chá»n Ä‘ang chá»n, xanh lá»¥c lam cho tÃ­n hiá»‡u,
//! mÃ u tráº¡ng thÃ¡i (xanh/vÃ ng/Ä‘á») chá»‰ dÃ¹ng cho nghÄ©a tráº¡ng thÃ¡i; chá»¯ phá»¥ xÃ¡m xanh; bo gÃ³c 8 px; khoáº£ng cÃ¡ch theo bá»™i sá»‘ 4; vÃ¹ng báº¥m >= 28 px.
//!
//! ## Báº£ng vai trÃ² nÃºt thá»‘ng nháº¥t cho cáº£ hai phÃ²ng (KTS & Giáº£i tÃ­ch máº¡ch)
//! - `ActionRole::Primary`: hÃ nh Ä‘á»™ng chÃ­nh (`Má»Ÿ bo áº£o`, `Náº¡p & cháº¡y`, `VÃ o bÃ n thi`, `Náº¡p lÃªn bo áº£o`, `Kiá»ƒm tra`) -> `ButtonKind::Primary`, `Shape::Pill` (Ä‘áº·t bÃªn trÃ¡i nhÃ³m hÃ nh Ä‘á»™ng).
//! - `ActionRole::StartExam`: nÃºt báº¯t Ä‘áº§u bÃ i thi ná»•i báº­t -> `ButtonKind::Primary`, `Shape::Chamfer`.
//! - `ActionRole::Grade`: cháº¥m Ä‘iá»ƒm / ná»™p bÃ i (`Cháº¥m`, `Ná»™p bÃ i`, `Ná»™p bÃ i & Cháº¥m Ä‘iá»ƒm`, `Kiá»ƒm tra thiáº¿t káº¿`) -> `ButtonKind::Grade`, `Shape::Pill`.
//! - `ActionRole::Info`: trá»£ giÃºp / kiá»ƒm tra cÃº phÃ¡p / náº¡p máº«u / cÃ i Ä‘áº·t theo máº«u / táº¡o cÃ¢u má»›i -> `ButtonKind::Info`, `Shape::Pill`.
//! - `ActionRole::Save`: lÆ°u / táº¡o khung / xuáº¥t tá»‡p (`Táº¡o khung`, `Xuáº¥t Quartus`, `Xuáº¥t CSV + bÃ¡o cÃ¡o .docx`, `Xuáº¥t netlist SPICE (.cir)`, `Táº£i káº¿t quáº£ (CSV)`, `LÆ°u phiÃªn`) -> `ButtonKind::Warm`, `Shape::Pill`.
//! - `ActionRole::Record`: ghi sá»‘ Ä‘o vÃ o báº£ng / sá»• thá»±c hÃ nh (`Ghi`, `Ghi bá»™ sá»‘ Ä‘o hiá»‡n táº¡i`) -> `ButtonKind::Ok`, `Shape::Pill`.
//! - `ActionRole::ToggleOn`: cÃ´ng táº¯c / cháº¿ Ä‘á»™ Ä‘ang báº­t (`Tá»± náº¡p`, `Tá»± Ä‘áº¥u DC/AC`, `Cháº¡y 1 Hz`, `Cháº¡y liÃªn tá»¥c`) -> `ButtonKind::Ok`, `Shape::Pill`.
//! - `ActionRole::Danger`: thao tÃ¡c xoÃ¡ / gá»¡ háº¿t, Ä‘áº·t bÃªn pháº£i hÃ ng (`XoÃ¡ háº¿t`, `Gá»¡ háº¿t dÃ¢y`, `Gá»¡`, `XoÃ¡`) -> `ButtonKind::Danger`, `Shape::Pill`.
//! - `ActionRole::Ghost`: nÃºt phá»¥ / quay vá» / hÆ°á»›ng dáº«n Ä‘ang táº¯t -> `ButtonKind::Ghost`, `Shape::Pill`.
//! - `icon_button`: biá»ƒu tÆ°á»£ng Ä‘Æ¡n (`Undo`=Ghost, `Save`=Warm, `Folder`=Ghost), `Shape::Round`, 32x32 px.
use eframe::egui::{self, Align2, Color32, CornerRadius, FontFamily, FontId, Pos2, Rect, Response, RichText, Sense, Stroke, TextStyle, Ui, Vec2};

pub const fn rgb(h: u32) -> Color32 {
    Color32::from_rgb((h >> 16) as u8, (h >> 8) as u8, h as u8)
}

pub const BG: Color32 = rgb(0xf5f7fa);
pub const SURFACE: Color32 = rgb(0xffffff);
pub const SURFACE2: Color32 = rgb(0xf1f5f9);
pub const SURFACE3: Color32 = rgb(0xe2e8f0);
pub const BORDER: Color32 = rgb(0xdbe2ea);
pub const TEXT: Color32 = rgb(0x1e293b);
pub const MUTED: Color32 = rgb(0x64748b);
pub const ACCENT: Color32 = rgb(0x2563eb);
pub const ACCENT_SOFT: Color32 = rgb(0xdbeafe);
pub const SIGNAL: Color32 = rgb(0x0284c7);
pub const OK: Color32 = rgb(0x16a34a);
pub const WARN: Color32 = rgb(0xd97706);
pub const BAD: Color32 = rgb(0xdc2626);

const LAVENDER: Color32 = rgb(0x3b82f6);

/// Ná»™i suy 3 Ä‘iá»ƒm mÃ u mÆ°á»£t tá»« trÃ¡i sang pháº£i (Xanh Neon â†’ TÃ­m Oáº£i HÆ°Æ¡ng â†’ Há»“ng Sakura).
fn tri_mix(left: Color32, mid: Color32, right: Color32, t: f32) -> Color32 {
    let t = t.clamp(0.0, 1.0);
    if t < 0.5 {
        mix(left, mid, t * 2.0)
    } else {
        mix(mid, right, (t - 0.5) * 2.0)
    }
}

/// Váº½ viá»n bo gÃ³c chuyá»ƒn mÃ u liÃªn tá»¥c tá»« trÃ¡i sang pháº£i (dÃ¹ng máº£ng stack cá»‘ Ä‘á»‹nh, khÃ´ng cáº¥p phÃ¡t heap má»—i frame).
pub fn paint_gradient_border(p: &egui::Painter, rect: Rect, radius: f32, width: f32, alpha: f32) {
    let r = radius.min(rect.width() * 0.5).min(rect.height() * 0.5).max(0.0);
    let mut pts = [Pos2::ZERO; 20];
    let mut idx = 0;
    for (corner, center) in [
        rect.right_bottom() - Vec2::splat(r),
        rect.left_bottom() + Vec2::new(r, -r),
        rect.left_top() + Vec2::splat(r),
        rect.right_top() + Vec2::new(-r, r),
    ].into_iter().enumerate() {
        for step in 0..=4 {
            let angle = (corner as f32 + step as f32 * 0.25) * std::f32::consts::FRAC_PI_2;
            pts[idx] = center + r * Vec2::angled(angle);
            idx += 1;
        }
    }
    let span = rect.width().max(1.0);
    for i in 0..20 {
        let a = pts[i];
        let b = pts[(i + 1) % 20];
        let t = (((a.x + b.x) * 0.5 - rect.left()) / span).clamp(0.0, 1.0);
        let col = tri_mix(SIGNAL, LAVENDER, ACCENT, t).gamma_multiply(alpha);
        p.line_segment([a, b], Stroke::new(width, col));
    }
}

pub fn theme(ctx: &egui::Context) {
    let mut v = egui::Visuals::light();
    v.panel_fill = BG;
    v.window_fill = SURFACE;
    v.extreme_bg_color = rgb(0xffffff);
    v.faint_bg_color = SURFACE2;
    v.window_stroke = Stroke::new(1.0_f32, BORDER);
    v.window_shadow = egui::Shadow { offset: [0, 6], blur: 18, spread: 0, color: Color32::from_black_alpha(28) };
    v.popup_shadow = v.window_shadow;
    v.selection.bg_fill = ACCENT_SOFT;
    v.selection.stroke = Stroke::new(1.0_f32, ACCENT);
    v.hyperlink_color = ACCENT;
    v.override_text_color = Some(TEXT);
    let r = CornerRadius::same(8);
    for (w, bg, line) in [
        (&mut v.widgets.noninteractive, SURFACE, BORDER),
        (&mut v.widgets.inactive, SURFACE2, BORDER),
        (&mut v.widgets.hovered, SURFACE3, rgb(0x94a3b8)),
        (&mut v.widgets.active, ACCENT_SOFT, ACCENT),
        (&mut v.widgets.open, SURFACE, BORDER),
    ] {
        w.corner_radius = r;
        w.bg_fill = bg;
        w.weak_bg_fill = bg;
        w.bg_stroke = Stroke::new(1.0_f32, line);
        w.fg_stroke = Stroke::new(1.2_f32, TEXT);
    }
    v.widgets.noninteractive.fg_stroke = Stroke::new(1.0_f32, MUTED);
    ctx.set_visuals(v);
    ctx.style_mut(|s| {
        s.text_styles = [
            (TextStyle::Small, FontId::new(12.5, FontFamily::Proportional)),
            (TextStyle::Body, FontId::new(15.0, FontFamily::Proportional)),
            (TextStyle::Button, FontId::new(15.0, FontFamily::Proportional)),
            (TextStyle::Heading, FontId::new(22.0, FontFamily::Name("semibold".into()))),
            (TextStyle::Monospace, FontId::new(14.5, FontFamily::Monospace)),
        ]
        .into();
        s.spacing.item_spacing = egui::vec2(8.0, 8.0);
        s.spacing.button_padding = egui::vec2(12.0, 6.0);
        s.spacing.interact_size.y = 30.0;
        s.spacing.indent = 16.0;
        s.spacing.window_margin = egui::Margin::same(14);
        s.spacing.scroll.bar_width = 8.0;
        s.spacing.scroll.foreground_color = false;
    });
}

/// Khung ná»n cho cÃ¡c thanh trÃªn cÃ¹ng (sÃ¡ng, sáº¡ch kiá»ƒu Orion).
pub fn bar_frame() -> egui::Frame {
    egui::Frame::new()
        .fill(SURFACE)
        .inner_margin(egui::Margin::symmetric(14, 8))
        .stroke(Stroke::new(1.0_f32, BORDER))
}

/// Biá»ƒu tÆ°á»£ng Orion: huy hiá»‡u chá»¯ V máº¡ch Ä‘iá»‡n chuyá»ƒn sáº¯c Xanh Neon â†’ TÃ­m Oáº£i HÆ°Æ¡ng â†’ Há»“ng Sakura trÃªn ná»n kÃ­nh tá»‘i.
pub fn logo(ui: &mut Ui) {
    let (r, p) = ui.allocate_painter(Vec2::splat(32.0), Sense::hover());
    let rect = r.rect;
    // Nền squircle kính tối
    p.rect_filled(rect, 9.0, rgb(0x090e18));
    // Vệt sáng cực quang rất nhẹ bên trong logo
    p.circle_filled(rect.left_top() + Vec2::new(8.0, 8.0), 11.0, Color32::from_rgba_unmultiplied(56, 232, 255, 22));
    p.circle_filled(rect.right_bottom() - Vec2::new(8.0, 8.0), 11.0, Color32::from_rgba_unmultiplied(244, 151, 208, 24));
    // Viền chuyển sắc liên tục Xanh Neon -> Tím Oải Hương -> Hồng Sakura
    paint_gradient_border(&p, rect.shrink(0.6), 8.5, 1.4, 0.95);

    // Tọa độ chuẩn hóa các ngôi sao chính của chòm sao Orion
    let pt = |nx: f32, ny: f32| -> Pos2 {
        Pos2::new(
            rect.left() + 5.5 + nx * (rect.width() - 11.0),
            rect.top() + 5.0 + ny * (rect.height() - 10.0),
        )
    };
    let betelgeuse = pt(0.18, 0.14); // Vai trái (sao đỏ-cam)
    let bellatrix  = pt(0.78, 0.18); // Vai phải (xanh trắng)
    let mintaka    = pt(0.63, 0.45); // Đai phải
    let alnilam    = pt(0.50, 0.50); // Đai giữa
    let alnitak    = pt(0.37, 0.55); // Đai trái
    let saiph      = pt(0.26, 0.86); // Chân trái
    let rigel      = pt(0.82, 0.82); // Chân phải (sao xanh sáng)

    // Đường nối chòm sao mảnh phát sáng nhẹ
    let line_col = LAVENDER.gamma_multiply(0.55);
    let belt_col = SIGNAL.gamma_multiply(0.7);
    for (a, b) in [
        (betelgeuse, bellatrix),
        (betelgeuse, alnitak),
        (bellatrix, mintaka),
        (alnitak, saiph),
        (mintaka, rigel),
        (saiph, rigel),
    ] {
        p.line_segment([a, b], Stroke::new(1.05_f32, line_col));
    }
    p.line_segment([alnitak, alnilam], Stroke::new(1.2_f32, belt_col));
    p.line_segment([alnilam, mintaka], Stroke::new(1.2_f32, belt_col));

    // Vẽ từng ngôi sao với quầng sáng
    let stars = [
        (betelgeuse, 2.2_f32, rgb(0xff9b6a)),
        (bellatrix,  1.8_f32, SIGNAL),
        (mintaka,    1.5_f32, rgb(0xe8f4ff)),
        (alnilam,    1.7_f32, SIGNAL),
        (alnitak,    1.5_f32, rgb(0xe8f4ff)),
        (saiph,      1.6_f32, rgb(0xd4e8ff)),
        (rigel,      2.3_f32, SIGNAL),
    ];
    for (pos, rad, col) in stars {
        p.circle_filled(pos, rad * 2.1, col.gamma_multiply(0.22));
        p.circle_filled(pos, rad, col);
        p.circle_filled(pos, rad * 0.45, Color32::WHITE);
    }
}

/// NÃºt chá»n Ä‘oáº¡n (segmented): tráº£ vá» true náº¿u Ä‘á»•i lá»±a chá»n.
pub fn segmented(ui: &mut Ui, cur: &mut usize, labels: &[&str]) -> bool {
    let before = *cur;
    let font = FontId::new(15.0, FontFamily::Name("semibold".into()));
    let pad = Vec2::new(16.0, 6.0);
    let gal: Vec<_> = labels.iter().map(|l| ui.painter().layout_no_wrap((*l).to_string(), font.clone(), TEXT)).collect();
    let total: f32 = gal.iter().map(|g| g.size().x + pad.x * 2.0).sum();
    let h = 34.0;
    let (rect, _) = ui.allocate_exact_size(Vec2::new(total + 6.0, h), Sense::hover());
    ui.painter().rect_filled(rect, 10.0, SURFACE2);
    ui.painter().rect_stroke(rect, 10.0, Stroke::new(1.0_f32, BORDER), egui::StrokeKind::Inside);
    let mut x = rect.left() + 3.0;
    for (i, g) in gal.iter().enumerate() {
        let w = g.size().x + pad.x * 2.0;
        let r = Rect::from_min_size(Pos2::new(x, rect.top() + 3.0), Vec2::new(w, h - 6.0));
        let resp = ui.interact(r, ui.id().with(("seg", i, labels[i])), Sense::click());
        let on = *cur == i;
        if on {
            ui.painter().rect_filled(r, 8.0, SURFACE);
            ui.painter().rect_stroke(r, 8.0, Stroke::new(1.2_f32, ACCENT), egui::StrokeKind::Inside);
        } else if resp.hovered() {
            ui.painter().rect_filled(r, 8.0, SURFACE3);
        }
        ui.painter().text(r.center(), Align2::CENTER_CENTER, labels[i], font.clone(), if on { ACCENT } else { MUTED });
        if resp.clicked() {
            *cur = i;
        }
        x += w;
    }
    *cur != before
}

/// HÃ ng tab gáº¡ch chÃ¢n; tab Ä‘ang chá»n cÃ³ váº¡ch mÃ u nháº¥n.
#[allow(dead_code)]
pub fn tabs(ui: &mut Ui, cur: &mut usize, labels: &[&str]) -> bool {
    let before = *cur;
    let font = FontId::new(15.0, FontFamily::Proportional);
    let semi = FontId::new(15.0, FontFamily::Name("semibold".into()));
    ui.horizontal(|ui| {
        ui.spacing_mut().item_spacing.x = 4.0;
        for (i, l) in labels.iter().enumerate() {
            let on = *cur == i;
            let g = ui.painter().layout_no_wrap((*l).to_string(), if on { semi.clone() } else { font.clone() }, TEXT);
            let (r, resp) = ui.allocate_exact_size(Vec2::new(g.size().x + 26.0, 34.0), Sense::click());
            if resp.hovered() && !on {
                ui.painter().rect_filled(r.shrink2(Vec2::new(0.0, 3.0)), 6.0, SURFACE2);
            }
            ui.painter().text(r.center() - Vec2::new(0.0, 1.0), Align2::CENTER_CENTER, *l, if on { semi.clone() } else { font.clone() }, if on { TEXT } else { MUTED });
            if on {
                ui.painter().rect_filled(Rect::from_min_size(Pos2::new(r.left() + 8.0, r.bottom() - 3.0), Vec2::new(r.width() - 16.0, 3.0)), 2.0, ACCENT);
            }
            if resp.clicked() {
                *cur = i;
            }
        }
    });
    *cur != before
}

/// Tháº» cÃ³ tiÃªu Ä‘á» nhá» viáº¿t hoa.
pub fn card<R>(ui: &mut Ui, title: Option<&str>, add: impl FnOnce(&mut Ui) -> R) -> R {
    egui::Frame::new()
        .fill(SURFACE)
        .stroke(Stroke::new(1.0_f32, BORDER))
        .shadow(egui::Shadow { offset: [0, 4], blur: 14, spread: 0, color: Color32::from_black_alpha(52) })
        .corner_radius(CornerRadius::same(12))
        .inner_margin(egui::Margin::same(14))
        .show(ui, |ui| {
            ui.set_width(ui.available_width());
            if let Some(t) = title {
                ui.label(RichText::new(t.to_uppercase()).size(11.5).color(MUTED).strong());
                ui.add_space(2.0);
            }
            add(ui)
        })
        .inner
}

#[derive(Clone, Copy)]
pub enum Kind {
    Ok,
    Warn,
    Bad,
    Info,
    Neutral,
}

/// NhÃ£n tráº¡ng thÃ¡i nhá» dáº¡ng viÃªn thuá»‘c.
pub fn chip(ui: &mut Ui, text: &str, kind: Kind) {
    let (fg, bg) = match kind {
        Kind::Ok => (OK, rgb(0x14291f)),
        Kind::Warn => (WARN, rgb(0x2e2411)),
        Kind::Bad => (BAD, rgb(0x2f1a18)),
        Kind::Info => (SIGNAL, rgb(0x102630)),
        Kind::Neutral => (MUTED, SURFACE2),
    };
    let g = ui.painter().layout_no_wrap(text.to_string(), FontId::new(12.5, FontFamily::Proportional), fg);
    let (r, _) = ui.allocate_exact_size(Vec2::new(g.size().x + 18.0, 22.0), Sense::hover());
    ui.painter().rect_filled(r, 11.0, bg);
    ui.painter().rect_stroke(r, 11.0, Stroke::new(1.0_f32, fg.gamma_multiply(0.45)), egui::StrokeKind::Inside);
    ui.painter().text(r.center(), Align2::CENTER_CENTER, text, FontId::new(12.5, FontFamily::Proportional), fg);
}

/// Äá»“ng há»“ Ä‘áº¿m ngÆ°á»£c ná»•i báº­t dáº¡ng pill sá»‘ Ä‘iá»‡n tá»­ cho phÃ²ng thi.
pub fn timer_pill(ui: &mut Ui, remaining_secs: u64, total_secs: u64) {
    let mins = remaining_secs / 60;
    let secs = remaining_secs % 60;
    let text = if remaining_secs == 0 {
        "Háº¾T GIá»œ".to_string()
    } else {
        format!("{mins:02}:{secs:02}")
    };

    let (bg, stroke_col, text_col) = if remaining_secs == 0 {
        (rgb(0x351414), BAD, BAD)
    } else if remaining_secs <= 180 {
        // dÆ°á»›i 3 phÃºt: cáº£nh bÃ¡o Ä‘á» kháº©n cáº¥p
        (rgb(0x381515), BAD, BAD)
    } else if remaining_secs <= 600 {
        // dÆ°á»›i 10 phÃºt: cáº£nh bÃ¡o vÃ ng
        (rgb(0x342410), WARN, WARN)
    } else {
        (rgb(0x13222e), SIGNAL, Color32::WHITE)
    };

    let font = FontId::new(17.0, FontFamily::Monospace);
    let g = ui.painter().layout_no_wrap(text.clone(), font.clone(), text_col);
    let size = Vec2::new(g.size().x + 36.0, 32.0);
    let (r, resp) = ui.allocate_exact_size(size, Sense::hover());

    ui.painter().rect_filled(r, 16.0, bg);
    ui.painter().rect_stroke(r, 16.0, Stroke::new(1.5_f32, stroke_col), egui::StrokeKind::Inside);

    // Cháº¥m chá»‰ bÃ¡o tráº¡ng thÃ¡i (nháº¥p nhÃ¡y nháº¹ náº¿u sáº¯p háº¿t giá»)
    let dot_center = Pos2::new(r.left() + 14.0, r.center().y);
    ui.painter().circle_filled(dot_center, 4.0, stroke_col);

    ui.painter().galley(Pos2::new(r.left() + 25.0, r.center().y - g.size().y / 2.0), g, text_col);

    let pct = if total_secs > 0 {
        (remaining_secs as f32 / total_secs as f32).clamp(0.0, 1.0)
    } else {
        0.0
    };
    resp.on_hover_text(format!("Thá»i gian lÃ m bÃ i: cÃ²n {mins} phÃºt {secs} giÃ¢y ({:.0}%)", pct * 100.0));
}

/// Khá»‘i tháº» thÃ´ng tin (stats) dÃ¹ng cho Ä‘iá»ƒm thi vÃ  tÃ³m táº¯t káº¿t quáº£
pub fn stat_box(ui: &mut Ui, label: &str, val: &str, sub: &str, kind: Kind) {
    let (accent_col, bg_col) = match kind {
        Kind::Ok => (OK, rgb(0x12251a)),
        Kind::Warn => (WARN, rgb(0x281f0e)),
        Kind::Bad => (BAD, rgb(0x2b1515)),
        Kind::Info => (SIGNAL, rgb(0x0e2029)),
        Kind::Neutral => (TEXT, SURFACE2),
    };

    egui::Frame::new()
        .fill(bg_col)
        .stroke(Stroke::new(1.0_f32, accent_col.gamma_multiply(0.4)))
        .corner_radius(CornerRadius::same(10))
        .inner_margin(egui::Margin::symmetric(14, 10))
        .show(ui, |ui| {
            ui.label(RichText::new(label.to_uppercase()).size(11.0).color(MUTED).strong());
            ui.add_space(2.0);
            ui.label(RichText::new(val).size(24.0).color(accent_col).strong());
            if !sub.is_empty() {
                ui.add_space(1.0);
                ui.label(RichText::new(sub).size(12.0).color(MUTED));
            }
        });
}

/// NÃºt hÃ nh Ä‘á»™ng chÃ­nh (Ä‘á»“ng thau).
#[allow(dead_code)]
pub fn primary(ui: &mut Ui, text: &str, enabled: bool) -> Response {
    ui.add_enabled(enabled, egui::Button::new(RichText::new(text).strong().color(rgb(0x241a05))).fill(ACCENT).stroke(Stroke::NONE).min_size(Vec2::new(0.0, 32.0)))
}

/// NÃºt hÃ nh Ä‘á»™ng nguy hiá»ƒm / quan trá»ng (Äá»).
#[allow(dead_code)]
pub fn danger(ui: &mut Ui, text: &str, enabled: bool) -> Response {
    ui.add_enabled(enabled, egui::Button::new(RichText::new(text).strong().color(rgb(0xffd8d6))).fill(rgb(0x71343b)).stroke(Stroke::new(1.0_f32, BAD.gamma_multiply(0.7))).min_size(Vec2::new(0.0, 32.0)))
}

/// Váº½ biá»ƒu tÆ°á»£ng tráº¡ng thÃ¡i ÄÃºng/Sai báº±ng painter thuáº§n (khÃ´ng dÃ¹ng emoji).
pub fn draw_status_icon(p: &egui::Painter, center: Pos2, radius: f32, ok: bool) {
    let (bg, stroke) = if ok {
        (rgb(0x163520), OK)
    } else {
        (rgb(0x381515), BAD)
    };
    p.circle_filled(center, radius, bg);
    p.circle_stroke(center, radius, Stroke::new(1.0_f32, stroke));
    let r_inner = radius * 0.55;
    if ok {
        // Dáº¥u tÃ­ch v
        let p1 = center + Vec2::new(-r_inner * 0.7, -r_inner * 0.1);
        let p2 = center + Vec2::new(-r_inner * 0.1, r_inner * 0.6);
        let p3 = center + Vec2::new(r_inner * 0.7, -r_inner * 0.6);
        p.line_segment([p1, p2], Stroke::new(2.0_f32, OK));
        p.line_segment([p2, p3], Stroke::new(2.0_f32, OK));
    } else {
        // Dáº¥u x
        let d = r_inner * 0.65;
        p.line_segment([center + Vec2::new(-d, -d), center + Vec2::new(d, d)], Stroke::new(2.0_f32, BAD));
        p.line_segment([center + Vec2::new(d, -d), center + Vec2::new(-d, d)], Stroke::new(2.0_f32, BAD));
    }
}

/// Huy hiá»‡u tráº¡ng thÃ¡i dÃ¹ng chung cho káº¿t quáº£ Ä‘Ãºng/sai hoáº·c chÆ°a hoÃ n thÃ nh giá»¯a hai phÃ²ng.
pub fn status_badge(ui: &mut Ui, ok: Option<bool>, label: &str) {
    ui.horizontal(|ui| {
        let (rect, _) = ui.allocate_exact_size(Vec2::splat(20.0), Sense::hover());
        match ok {
            Some(is_ok) => draw_status_icon(ui.painter(), rect.center(), 8.5, is_ok),
            None => { ui.painter().circle_stroke(rect.center(), 8.0, Stroke::new(1.2_f32, MUTED)); }
        }
        let col = match ok {
            Some(true) => OK,
            Some(false) => BAD,
            None => TEXT,
        };
        ui.add(egui::Label::new(RichText::new(label).strong().color(col)).wrap());
    });
}

/// NÃºt cÃ´ng táº¯c rocker báº­t/táº¯t (nhÆ° cÃ´ng táº¯c nguá»“n mÃ¡y mÃ³c), cÃ³ tráº¡ng thÃ¡i OK/BAD rÃµ rÃ ng.
pub fn rocker_switch(ui: &mut Ui, label: &str, on: &mut bool) -> Response {
    let height = 30.0;
    let text = if *on { format!("{label}: BẬT") } else { format!("{label}: TẮT") };
    let (bg, stroke_col, fg_col) = if *on {
        (rgb(0xdcfce7), OK, rgb(0x15803d))
    } else {
        (rgb(0xfee2e2), BAD, rgb(0xb91c1c))
    };

    let font = FontId::new(13.5, FontFamily::Name("semibold".into()));
    let galley = ui.painter().layout_no_wrap(text.clone(), font, fg_col);
    let width = (galley.size().x + 48.0).max(110.0);

    let (rect, resp) = ui.allocate_exact_size(Vec2::new(width, height), Sense::click());
    if resp.clicked() {
        *on = !*on;
    }

    let p = ui.painter();
    let bg_color = if resp.hovered() {
        if *on { rgb(0xbbf7d0) } else { rgb(0xfecaca) }
    } else {
        bg
    };
    p.rect_filled(rect, 6.0, bg_color);
    p.rect_stroke(rect, 6.0, Stroke::new(1.4_f32, stroke_col), egui::StrokeKind::Inside);

    // ÄÃ¨n LED chá»‰ bÃ¡o tráº¡ng thÃ¡i trÃªn cÃ´ng táº¯c
    let ind_x = if *on { rect.right() - 14.0 } else { rect.left() + 14.0 };
    let ind_center = Pos2::new(ind_x, rect.center().y);
    p.circle_filled(ind_center, 4.5, stroke_col);
    if *on {
        p.circle_stroke(ind_center, 6.5, Stroke::new(1.0_f32, stroke_col.gamma_multiply(0.4)));
    }

    let text_pos = if *on {
        Pos2::new(rect.left() + 10.0, rect.center().y - galley.size().y / 2.0)
    } else {
        Pos2::new(rect.left() + 26.0, rect.center().y - galley.size().y / 2.0)
    };
    p.galley(text_pos, galley, fg_col);

    resp.on_hover_cursor(egui::CursorIcon::PointingHand)
}

/// NÃºt phá»¥, viá»n máº£nh.
#[allow(dead_code)]
pub fn secondary(ui: &mut Ui, text: &str, enabled: bool) -> Response {
    ui.add_enabled(enabled, egui::Button::new(text).min_size(Vec2::new(0.0, 32.0)))
}

pub fn muted(ui: &mut Ui, text: &str) {
    ui.label(RichText::new(text).color(MUTED).size(13.0));
}

/// Má»¥c Ä‘iá»u hÆ°á»›ng dáº¡ng danh sÃ¡ch (sidebar): váº¡ch nháº¥n bÃªn trÃ¡i khi Ä‘ang chá»n, nhÃ£n phá»¥ (tiáº¿n Ä‘á»™) bÃªn pháº£i.
pub fn nav_item(ui: &mut Ui, on: bool, text: &str, badge: Option<&str>, indent: f32) -> Response {
    let w = ui.available_width();
    let font = FontId::new(14.5, if on { FontFamily::Name("semibold".into()) } else { FontFamily::Proportional });
    let badge_w = badge.map(|b| ui.painter().layout_no_wrap(b.to_string(), FontId::new(12.0, FontFamily::Proportional), MUTED).size().x + 10.0).unwrap_or(0.0);
    let wrap = (w - 24.0 - indent - badge_w).max(40.0);
    let g = ui.painter().layout(overbar(text), font, if on { TEXT } else { rgb(0xb4c2d4) }, wrap);
    let h = (g.size().y + 14.0).max(34.0);
    let (r, resp) = ui.allocate_exact_size(Vec2::new(w, h), Sense::click());
    if on {
        ui.painter().rect_filled(r, 8.0, rgb(0x121c2c));
        paint_gradient_border(ui.painter(), r.shrink(0.5), 8.0, 1.1, 0.78);
        // Váº¡ch nháº¥n dá»c gradient xanh neon â†’ tÃ­m â†’ há»“ng sakura
        let bar = Rect::from_min_size(Pos2::new(r.left() + 1.5, r.top() + 6.0), Vec2::new(3.0, r.height() - 12.0));
        let mut grad = egui::Mesh::default();
        grad.colored_vertex(bar.left_top(), SIGNAL);
        grad.colored_vertex(bar.right_top(), SIGNAL);
        grad.colored_vertex(bar.right_bottom(), ACCENT);
        grad.colored_vertex(bar.left_bottom(), ACCENT);
        grad.add_triangle(0, 1, 2);
        grad.add_triangle(0, 2, 3);
        ui.painter().add(grad);
    } else if resp.hovered() {
        ui.painter().rect_filled(r, 8.0, SURFACE2);
    }
    ui.painter().galley(Pos2::new(r.left() + 12.0 + indent, r.center().y - g.size().y / 2.0), g, TEXT);
    if let Some(b) = badge {
        ui.painter().text(Pos2::new(r.right() - 8.0, r.center().y), Align2::RIGHT_CENTER, b, FontId::new(12.0, FontFamily::Proportional), MUTED);
    }
    resp
}

/// NhÃ£n nhÃ³m nhá» viáº¿t hoa trong sidebar.
pub fn group_label(ui: &mut Ui, text: &str) {
    ui.add_space(6.0);
    ui.label(RichText::new(text.to_uppercase()).size(11.5).color(MUTED).strong());
}

/// Font khÃ´ng váº½ Ä‘Æ°á»£c dáº¥u gáº¡ch trÃªn ghÃ©p (U+0304) nÃªn xÌ„ hiá»‡n thÃ nh "?": Ä‘á»•i "xÌ„" thÃ nh "!x" (kÃ½ hiá»‡u Ä‘áº£o kiá»ƒu Verilog).
pub fn overbar(text: &str) -> String {
    let cs: Vec<char> = text.chars().collect();
    let mut out = String::new();
    let mut i = 0;
    while i < cs.len() {
        if i + 1 < cs.len() && cs[i + 1] == '\u{0304}' {
            out.push('!');
            out.push(cs[i]);
            i += 2;
        } else if cs[i] == '\u{0233}' {
            out.push_str("!y");
            i += 1;
        } else if cs[i] == '\u{0304}' {
            i += 1;
        } else {
            out.push(cs[i]);
            i += 1;
        }
    }
    out
}

#[cfg(test)]
mod tests {
    use super::overbar;
    #[test]
    fn replaces_combining_overbar() {
        assert_eq!(overbar("f = x\u{0304}y + z"), "f = !xy + z");
        assert_eq!(overbar("abc"), "abc");
    }
}

/// Máº·t bÃ n gá»— (vÃ¢n ngang) lÃ m ná»n cho bo máº¡ch vÃ  breadboard, cho cáº£m giÃ¡c bÃ n thÃ­ nghiá»‡m tháº­t. XÃ¡c Ä‘á»‹nh, khÃ´ng dÃ¹ng sá»‘ ngáº«u nhiÃªn.
pub fn wood(p: &egui::Painter, rect: Rect) {
    p.rect_filled(rect, 0.0, rgb(0x8f6137));
    let mut y = rect.top();
    let mut i: u32 = 0;
    while y < rect.bottom() {
        let h = 3.0 + ((i * 7 + 3) % 5) as f32;
        let tone = match (i * 13 + 5) % 4 {
            0 => rgb(0x98693d),
            1 => rgb(0x855a32),
            2 => rgb(0x9b6e42),
            _ => rgb(0x8a5d35),
        };
        p.rect_filled(Rect::from_min_max(Pos2::new(rect.left(), y), Pos2::new(rect.right(), (y + h).min(rect.bottom()))), 0.0, tone);
        // vÃ i vá»‡t vÃ¢n máº£nh
        if i % 3 == 0 {
            let x0 = rect.left() + ((i * 97) % 400) as f32;
            p.line_segment([Pos2::new(x0, y + h * 0.5), Pos2::new((x0 + 260.0).min(rect.right()), y + h * 0.5)], Stroke::new(1.0_f32, Color32::from_black_alpha(26)));
        }
        y += h;
        i += 1;
    }
}
#[derive(Clone, Copy, PartialEq, Eq)]
pub enum ButtonKind {
    Primary,
    Info,
    Grade,
    Warm,
    Danger,
    Ok,
    Ghost,
}

#[derive(Clone, Copy)]
#[allow(dead_code)]
pub enum Shape {
    Pill,
    Round,
    Chamfer,
    Square,
}

#[derive(Clone, Copy)]
#[allow(dead_code)]
pub enum Icon {
    Play,
    Stop,
    Undo,
    Settings,
    Folder,
    Save,
    Menu,
}

fn mix(a: Color32, b: Color32, t: f32) -> Color32 {
    let channel = |x: u8, y: u8| egui::lerp(x as f32..=y as f32, t).round() as u8;
    Color32::from_rgb(channel(a.r(), b.r()), channel(a.g(), b.g()), channel(a.b(), b.b()))
}

fn paint_button(ui: &Ui, response: &Response, kind: ButtonKind, shape: Shape) -> (Rect, Color32) {
    use ButtonKind::*;
    let (start, end, text) = match kind {
        Primary => (rgb(0x2563eb), rgb(0x1d4ed8), rgb(0xffffff)),
        Info => (rgb(0xeff6ff), rgb(0xdbeafe), rgb(0x1d4ed8)),
        Grade => (rgb(0x7c3aed), rgb(0x6d28d9), rgb(0xffffff)),
        Warm => (rgb(0xfef3c7), rgb(0xfde68a), rgb(0xb45309)),
        Danger => (rgb(0xfee2e2), rgb(0xfecaca), rgb(0xb91c1c)),
        Ok => (rgb(0xdcfce7), rgb(0xbbf7d0), rgb(0x15803d)),
        Ghost => (rgb(0xffffff), rgb(0xf8fafc), TEXT),
    };
    let pressed = response.is_pointer_button_down_on();
    let hovered = response.hovered();
    let (start, end, text) = if !response.enabled() {
        (rgb(0x222a36), rgb(0x2a3340), rgb(0xb8c2d0))
    } else {
        let shade = |color| {
            if pressed {
                mix(color, Color32::BLACK, 0.12)
            } else if hovered {
                mix(color, Color32::WHITE, 0.10)
            } else {
                color
            }
        };
        (shade(start), shade(end), text)
    };
    let rect = response.rect.shrink(0.5).translate(Vec2::new(0.0, if pressed { 1.0 } else { 0.0 }));
    let points = match shape {
        Shape::Chamfer => vec![
            rect.left_top(), rect.right_top() - Vec2::new(12.0, 0.0),
            rect.right_top() + Vec2::new(0.0, 12.0), rect.right_bottom(), rect.left_bottom(),
        ],
        _ => {
            let radius = match shape {
                Shape::Pill => rect.height() * 0.5,
                Shape::Round => {
                    if (rect.width() - rect.height()).abs() < 1.0 {
                        rect.height() * 0.5
                    } else {
                        8.0
                    }
                }
                _ => 5.0,
            };
            let mut points = Vec::with_capacity(28);
            for (corner, center) in [
                rect.right_bottom() - Vec2::splat(radius),
                rect.left_bottom() + Vec2::new(radius, -radius),
                rect.left_top() + Vec2::splat(radius),
                rect.right_top() + Vec2::new(-radius, radius),
            ].into_iter().enumerate() {
                for step in 0..=6 {
                    let angle = (corner as f32 + step as f32 / 6.0) * std::f32::consts::FRAC_PI_2;
                    points.push(center + radius * Vec2::angled(angle));
                }
            }
            points
        }
    };
    let painter = ui.painter();
    if response.enabled() && !pressed {
        // BÃ³ng má»m ráº¥t nháº¹ phÃ­a dÆ°á»›i táº¡o Ä‘á»™ ná»•i tinh táº¿
        let shadow_pts: Vec<Pos2> = points.iter().map(|&pt| pt + Vec2::new(0.0, 1.5)).collect();
        painter.add(egui::Shape::closed_line(shadow_pts, Stroke::new(2.0_f32, Color32::from_black_alpha(55))));
    }
    if response.enabled() && hovered && !pressed {
        if matches!(kind, Primary | Grade) {
            for width in [3.0_f32, 6.5] {
                painter.add(egui::Shape::closed_line(points.clone(), Stroke::new(width, end.gamma_multiply(0.22))));
            }
        } else if kind != Ghost {
            painter.add(egui::Shape::closed_line(points.clone(), Stroke::new(3.5_f32, end.gamma_multiply(0.24))));
        }
    }
    let mut mesh = egui::Mesh::default();
    mesh.colored_vertex(rect.center(), mix(start, end, 0.5));
    for &point in &points {
        let tx = ((point.x - rect.left()) / rect.width().max(1.0)).clamp(0.0, 1.0);
        let ty = ((point.y - rect.top()) / rect.height().max(1.0)).clamp(0.0, 1.0);
        let base = mix(start, end, tx);
        let shaded = mix(mix(base, Color32::WHITE, 0.05), mix(base, Color32::BLACK, 0.08), ty);
        mesh.colored_vertex(point, shaded);
    }
    for index in 0..points.len() as u32 {
        mesh.add_triangle(0, index + 1, (index + 1) % points.len() as u32 + 1);
    }
    painter.add(mesh);
    // Vá»‡t sÃ¡ng specular máº£nh á»Ÿ Ä‘á»‰nh trÃªn nÃºt (cáº£m giÃ¡c kÃ­nh / kim loáº¡i phay)
    if response.enabled() && !pressed && rect.width() > 26.0 {
        let inset = if matches!(shape, Shape::Pill) { (rect.height() * 0.45).min(rect.width() * 0.35) } else { 8.0 };
        let rim_alpha = if kind == Primary { 85 } else { 34 };
        painter.line_segment(
            [Pos2::new(rect.left() + inset, rect.top() + 1.0), Pos2::new(rect.right() - inset, rect.top() + 1.0)],
            Stroke::new(1.0_f32, Color32::from_white_alpha(rim_alpha)),
        );
    }
    let outline = if response.has_focus() {
        rgb(0xf1f8ff)
    } else if !response.enabled() {
        rgb(0x293445)
    } else if kind == Ghost {
        if hovered { rgb(0x4b7496) } else { rgb(0x26374f) }
    } else {
        mix(end, Color32::WHITE, if hovered { 0.36 } else { 0.18 }).gamma_multiply(0.88)
    };
    if response.enabled() && kind == Ghost && hovered {
        let r = match shape {
            Shape::Pill => rect.height() * 0.5,
            Shape::Round => if (rect.width() - rect.height()).abs() < 1.0 { rect.height() * 0.5 } else { 8.0 },
            _ => 5.0,
        };
        paint_gradient_border(painter, rect, r, 1.15, 0.85);
    } else {
        painter.add(egui::Shape::closed_line(points, Stroke::new(1.0_f32, outline)));
    }
    (rect, text)
}

pub fn fancy_button(ui: &mut Ui, label: &str, kind: ButtonKind, shape: Shape, enabled: bool) -> Response {
    let font = FontId::new(13.5, FontFamily::Name("semibold".into()));
    let galley = ui.painter().layout_no_wrap(label.to_owned(), font, TEXT);
    let height = match shape {
        Shape::Chamfer => 38.0,
        Shape::Square => 26.0,
        _ => 32.0,
    };
    let width = galley.size().x + 24.0;
    // KhÃ´ng dÃ¹ng add_enabled_ui: scope con lÃ m horizontal_wrapped khÃ´ng xuá»‘ng hÃ ng Ä‘Æ°á»£c.
    let was_enabled = ui.is_enabled();
    if !enabled {
        ui.disable();
    }
    let (_, response) = ui.allocate_exact_size(Vec2::new(width, height), Sense::click());
    if !enabled && was_enabled {
        #[allow(deprecated)]
        ui.set_enabled(true);
    }
    response.widget_info(|| egui::WidgetInfo::labeled(egui::WidgetType::Button, response.enabled(), label));
    if ui.is_rect_visible(response.rect) {
        let (face, color) = paint_button(ui, &response, kind, shape);
        ui.painter().galley_with_override_text_color(face.center() - galley.size() * 0.5, galley, color);
    }
    response.on_hover_cursor(egui::CursorIcon::PointingHand)
}

pub fn icon_button(ui: &mut Ui, icon: Icon, kind: ButtonKind, tooltip: &str) -> Response {
    let (_, response) = ui.allocate_exact_size(Vec2::splat(32.0), Sense::click());
    response.widget_info(|| egui::WidgetInfo::labeled(egui::WidgetType::Button, response.enabled(), tooltip));
    if ui.is_rect_visible(response.rect) {
        let (face, color) = paint_button(ui, &response, kind, Shape::Round);
        let painter = ui.painter();
        let center = face.center();
        let stroke = Stroke::new(1.6_f32, color);
        let at = |x, y| center + Vec2::new(x, y);
        let line = |points: &[(f32, f32)]| {
            painter.add(egui::Shape::line(points.iter().map(|&(x, y)| at(x, y)).collect(), stroke));
        };
        let rect = |left, top, right, bottom| Rect::from_min_max(at(left, top), at(right, bottom));
        match icon {
            Icon::Play => {
                painter.add(egui::Shape::convex_polygon(vec![at(-4.0, -6.0), at(6.0, 0.0), at(-4.0, 6.0)], color, Stroke::NONE));
            }
            Icon::Stop => { painter.rect_filled(rect(-5.0, -5.0, 5.0, 5.0), 1.0, color); }
            Icon::Undo => {
                line(&[(-6.0, -1.0), (2.0, -1.0), (5.0, 1.0), (5.0, 4.0), (2.0, 6.0)]);
                line(&[(-2.0, -5.0), (-6.0, -1.0), (-2.0, 3.0)]);
            }
            Icon::Settings => {
                painter.circle_stroke(center, 4.8, stroke);
                for index in 0..8 {
                    let direction = Vec2::angled(index as f32 * std::f32::consts::FRAC_PI_4);
                    painter.line_segment([center + direction * 4.5, center + direction * 7.0], stroke);
                }
            }
            Icon::Folder => {
                line(&[(-7.0, 5.0), (-7.0, -5.0), (-2.0, -5.0), (0.0, -3.0),
                    (7.0, -3.0), (7.0, 5.0), (-7.0, 5.0)]);
            }
            Icon::Save => {
                line(&[(-6.0, 6.0), (-6.0, -6.0), (3.0, -6.0), (6.0, -3.0), (6.0, 6.0), (-6.0, 6.0)]);
                line(&[(-2.0, -6.0), (-2.0, -2.0), (2.0, -2.0)]);
                line(&[(-3.0, 6.0), (-3.0, 2.0), (3.0, 2.0), (3.0, 6.0)]);
            }
            Icon::Menu => {
                for y in [-4.0, 0.0, 4.0] { line(&[(-6.0, y), (6.0, y)]); }
            }
        }
    }
    response.on_hover_cursor(egui::CursorIcon::PointingHand).on_hover_text(tooltip)
}

const FX_PATH: &str = "saves/ui_fx.txt";
// 15 FPS cho ná»n cá»±c quang chuyá»ƒn Ä‘á»™ng siÃªu cháº­m: mÆ°á»£t nhÆ° nhau nhÆ°ng giáº£m ~50% CPU/GPU khi ráº£nh.
const FX_INTERVAL: std::time::Duration = std::time::Duration::from_nanos(66_666_667);

fn read_fx(path: &std::path::Path) -> bool {
    std::fs::read_to_string(path).map_or(true, |s| s.trim() != "0")
}

fn write_fx(path: &std::path::Path, enabled: bool) -> std::io::Result<()> {
    if let Some(parent) = path.parent() {
        std::fs::create_dir_all(parent)?;
    }
    std::fs::write(path, if enabled { "1\n" } else { "0\n" })
}

pub fn load_fx() -> bool {
    match std::env::var("ORION_UI_FX").as_deref() {
        Ok("0") => false,
        Ok("1") => true,
        _ => read_fx(&orion_core::wsl::repo_root().join(FX_PATH)),
    }
}

pub fn set_fx(enabled: bool) -> std::io::Result<()> {
    write_fx(&orion_core::wsl::repo_root().join(FX_PATH), enabled)
}

pub fn background_fill(_ctx: &egui::Context) -> Color32 {
    BG
}

pub fn central_panel(ctx: &egui::Context) -> egui::CentralPanel {
    egui::CentralPanel::default().frame(egui::Frame::central_panel(&ctx.style()).fill(rgb(0xf8fafc)))
}

#[derive(Clone, Copy, Default)]
struct FxClock {
    last: Option<f64>,
    motion: f32,
}

impl FxClock {
    fn step(&mut self, time: f64, running: bool) -> Option<std::time::Duration> {
        if !running {
            self.last = None;
            return None;
        }
        let interval = FX_INTERVAL.as_secs_f64();
        let elapsed = time - *self.last.get_or_insert(time);
        if elapsed >= interval {
            self.motion += elapsed.min(interval * 2.0) as f32;
            self.last = Some(time);
            Some(FX_INTERVAL)
        } else {
            Some(std::time::Duration::from_secs_f64(interval - elapsed))
        }
    }
}

pub fn background(ctx: &egui::Context, enabled: bool, _time: f64) {
    ctx.data_mut(|data| data.insert_temp(egui::Id::new("orion_fx_enabled"), enabled));
}

/// Vai trÃ² nÃºt dÃ¹ng chung cho cáº£ hai phÃ²ng (KTS & Giáº£i tÃ­ch máº¡ch).
#[derive(Clone, Copy, PartialEq, Eq)]
pub enum ActionRole {
    Primary,
    StartExam,
    Grade,
    Info,
    Save,
    Record,
    ToggleOn,
    Danger,
    Ghost,
}

impl ActionRole {
    fn kind_shape(self) -> (ButtonKind, Shape) {
        match self {
            Self::Primary => (ButtonKind::Primary, Shape::Pill),
            Self::StartExam => (ButtonKind::Primary, Shape::Chamfer),
            Self::Grade => (ButtonKind::Grade, Shape::Pill),
            Self::Info => (ButtonKind::Info, Shape::Pill),
            Self::Save => (ButtonKind::Warm, Shape::Pill),
            Self::Record | Self::ToggleOn => (ButtonKind::Ok, Shape::Pill),
            Self::Danger => (ButtonKind::Danger, Shape::Pill),
            Self::Ghost => (ButtonKind::Ghost, Shape::Pill),
        }
    }
}

pub fn action_button(ui: &mut Ui, role: ActionRole, label: &str, enabled: bool) -> Response {
    let (kind, shape) = role.kind_shape();
    fancy_button(ui, label, kind, shape, enabled)
}

/// PhiÃªn báº£n nÃºt vai trÃ² gá»n hÆ¡n cho Ã´ báº£ng sá»‘ liá»‡u (váº«n Ä‘áº£m báº£o chiá»u cao >= 28 px).
pub fn table_button(ui: &mut Ui, role: ActionRole, label: &str, enabled: bool) -> Response {
    let (kind, _) = role.kind_shape();
    let font = FontId::new(13.0, FontFamily::Name("semibold".into()));
    let galley = ui.painter().layout_no_wrap(label.to_owned(), font, TEXT);
    let width = (galley.size().x + 16.0).max(28.0);
    let was_enabled = ui.is_enabled();
    if !enabled {
        ui.disable();
    }
    let (_, response) = ui.allocate_exact_size(Vec2::new(width, 28.0), Sense::click());
    if !enabled && was_enabled {
        #[allow(deprecated)]
        ui.set_enabled(true);
    }
    response.widget_info(|| egui::WidgetInfo::labeled(egui::WidgetType::Button, response.enabled(), label));
    if ui.is_rect_visible(response.rect) {
        let (face, color) = paint_button(ui, &response, kind, Shape::Pill);
        ui.painter().galley_with_override_text_color(face.center() - galley.size() * 0.5, galley, color);
    }
    response.on_hover_cursor(egui::CursorIcon::PointingHand)
}

pub fn pill_tabs(ui: &mut Ui, current: &mut usize, labels: &[&str]) {
    ui.horizontal_wrapped(|ui| {
        ui.spacing_mut().item_spacing = Vec2::splat(4.0);
        for (index, label) in labels.iter().enumerate() {
            let selected = *current == index;
            let kind = if selected { ButtonKind::Info } else { ButtonKind::Ghost };
            let response = fancy_button(ui, label, kind, Shape::Pill, true);
            if selected {
                let line = Rect::from_center_size(response.rect.center_bottom() - Vec2::new(0.0, 3.0), Vec2::new(22.0, 2.0));
                ui.painter().rect_filled(line.expand(2.0), 3.0, SIGNAL.gamma_multiply(0.24));
                ui.painter().rect_filled(line, 1.0, SIGNAL);
            }
            if response.clicked() {
                *current = index;
            }
        }
    });
}

#[cfg(test)]
mod fx_tests {
    use super::*;

    #[test]
    fn gradient_interpolates_channels() {
        let start = rgb(0x102030);
        let end = rgb(0x304010);
        assert_eq!(mix(start, end, 0.0), start);
        assert_eq!(mix(start, end, 0.5), rgb(0x203020));
        assert_eq!(mix(start, end, 1.0), end);
    }

    #[test]
    fn animation_is_capped_and_stops_when_busy() {
        let mut clock = FxClock::default();
        assert_eq!(clock.step(0.0, true), Some(FX_INTERVAL));
        assert!(clock.step(0.01, true).unwrap() < FX_INTERVAL);
        assert_eq!(clock.motion, 0.0);
        assert_eq!(clock.step(0.070, true), Some(FX_INTERVAL));
        let motion = clock.motion;
        assert!(motion > 0.0);
        assert_eq!(clock.step(1.0, false), None);
        assert_eq!(clock.step(10.0, true), Some(FX_INTERVAL));
        assert_eq!(clock.motion, motion);
    }

    #[test]
    fn preference_round_trips_and_defaults_to_on() {
        let dir = orion_core::wsl::repo_root().join("target/ui-fx-tests");
        let path = dir.join(format!("{}.txt", std::process::id()));
        assert!(read_fx(&path));
        write_fx(&path, false).unwrap();
        assert!(!read_fx(&path));
        write_fx(&path, true).unwrap();
        assert!(read_fx(&path));
        std::fs::write(&path, "khÃ´ng há»£p lá»‡").unwrap();
        assert!(read_fx(&path));
        std::fs::remove_file(path).unwrap();
    }
}


/// Thanh tiáº¿n Ä‘á»™ máº£nh bo trÃ²n vá»›i dáº£i mÃ u xanh neon â†’ há»“ng sakura (Ä‘áº¡t 100% chuyá»ƒn sang mÃ u hoÃ n thÃ nh).
pub fn progress_bar(ui: &mut Ui, frac: f32, col: Color32) {
    let w = ui.available_width().max(40.0);
    let (rect, _) = ui.allocate_exact_size(Vec2::new(w, 6.0), Sense::hover());
    ui.painter().rect_filled(rect, 3.0, rgb(0x1a1f36));
    let f = frac.clamp(0.0, 1.0);
    let fill_w = (rect.width() * f).max(if f > 0.0 { 6.0 } else { 0.0 });
    if fill_w > 0.0 {
        let fill = Rect::from_min_size(rect.min, Vec2::new(fill_w.min(rect.width()), rect.height()));
        if f >= 0.999 {
            ui.painter().rect_filled(fill, 3.0, col);
        } else {
            let mut grad = egui::Mesh::default();
            grad.colored_vertex(fill.left_top(), SIGNAL);
            grad.colored_vertex(fill.right_top(), ACCENT);
            grad.colored_vertex(fill.right_bottom(), ACCENT);
            grad.colored_vertex(fill.left_bottom(), SIGNAL);
            grad.add_triangle(0, 1, 2);
            grad.add_triangle(0, 2, 3);
            ui.painter().add(grad);
        }
    }
}

/// Khung ná»n Ä‘áº·c cho Ã´ nháº­p/hiá»ƒn thá»‹ mÃ£ vÃ  ghi chÃº: ná»n hiá»‡u á»©ng khÃ´ng Ä‘Æ°á»£c xuyÃªn qua.
pub fn code_box<R>(ui: &mut egui::Ui, add: impl FnOnce(&mut egui::Ui) -> R) -> R {
    egui::Frame::new()
        .fill(rgb(0x080c12))
        .stroke(Stroke::new(1.0_f32, BORDER))
        .corner_radius(CornerRadius::same(10))
        .inner_margin(egui::Margin::same(8))
        .show(ui, add)
        .inner
}
