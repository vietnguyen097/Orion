//! Mặt bo FPGA và vùng thao tác dùng chung hệ tọa độ.
use eframe::egui::{self, Align2, Color32, FontId, Pos2, Rect, Sense, Stroke, StrokeKind, Vec2};
use std::collections::HashMap;
use orion_core::circuit::LcdView;
use orion_core::de2::{self, Board, BoardKind};
use orion_core::hdl::Port;

pub struct Input {
    /// Chỉ số công tắc vừa được gạt.
    pub toggled: Vec<u32>,
    /// Bit i = KEYi đang nhấn.
    pub keys: u32,
}

const SIZE: Vec2 = Vec2::new(750.0, 570.0);
pub const BOARD_SIZE: Vec2 = SIZE;
const INK: Color32 = Color32::from_rgb(215, 226, 231);
const DARK: Color32 = Color32::from_rgb(23, 29, 33);
const GOLD: Color32 = Color32::from_rgb(204, 172, 104);
const RED: Color32 = Color32::from_rgb(255, 77, 61);
const GREEN: Color32 = Color32::from_rgb(138, 239, 124);

fn rgb(r: u8, g: u8, b: u8) -> Color32 {
    Color32::from_rgb(r, g, b)
}

fn rect(x: f32, y: f32, w: f32, h: f32) -> Rect {
    Rect::from_min_size(Pos2::new(x, y), Vec2::new(w, h))
}

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
enum View {
    #[default]
    Full,
    Fpga,
    Controls,
    Gpio,
    Power,
}

impl View {
    const ALL: [(Self, &'static str); 5] = [
        (Self::Full, "Toàn bàn"),
        (Self::Fpga, "FPGA"),
        (Self::Controls, "SW & KEY"),
        (Self::Gpio, "GPIO"),
        (Self::Power, "Nguồn & USB"),
    ];

    fn region(self, kind: BoardKind) -> Rect {
        match (self, kind) {
            (Self::Full, _) => Rect::from_min_size(Pos2::ZERO, SIZE).expand(10.0),
            (Self::Fpga, BoardKind::De2) => rect(22.0, 220.0, 588.0, 258.0),
            (Self::Fpga, BoardKind::De10) => rect(31.0, 157.0, 580.0, 307.0),
            (Self::Controls, _) => rect(18.0, 472.0, 710.0, 97.0),
            (Self::Gpio, BoardKind::De2) => rect(612.0, 109.0, 135.0, 307.0),
            (Self::Gpio, BoardKind::De10) => rect(598.0, 122.0, 145.0, 318.0),
            (Self::Power, BoardKind::De2) => rect(-8.0, -10.0, 228.0, 133.0),
            (Self::Power, BoardKind::De10) => rect(-8.0, -10.0, 342.0, 133.0),
        }
    }
}

fn tabs(ui: &mut egui::Ui, kind: BoardKind) -> View {
    let id = ui.id().with(("board_view", kind.device()));
    let mut view = ui
        .data(|data| data.get_temp::<View>(id))
        .unwrap_or_default();
    if std::env::var_os("ORION_SHOT").is_some() {
        if let Some((initial, _)) = std::env::var("ORION_SHOT_VIEW")
            .ok()
            .and_then(|value| value.parse::<usize>().ok())
            .and_then(|index| View::ALL.get(index))
        {
            view = *initial;
        }
    }
    egui::Frame::new()
        .fill(crate::ui_kit::SURFACE)
        .stroke(Stroke::new(1.0_f32, crate::ui_kit::BORDER))
        .corner_radius(8)
        .inner_margin(egui::Margin::symmetric(6, 4))
        .show(ui, |ui| {
            ui.horizontal_wrapped(|ui| {
                ui.spacing_mut().item_spacing.x = 4.0;
                ui.spacing_mut().button_padding = Vec2::new(10.0, 5.0);
                for (tab, label) in View::ALL {
                    let selected = tab == view;
                    let text_color = if selected {
                        crate::ui_kit::ACCENT
                    } else {
                        crate::ui_kit::MUTED
                    };
                    let label = egui::RichText::new(label).strong().size(13.5).color(text_color);
                    let button = egui::Button::new(label)
                        .corner_radius(6)
                        .stroke(if selected {
                            Stroke::new(1.0_f32, crate::ui_kit::ACCENT)
                        } else {
                            Stroke::NONE
                        })
                        .fill(if selected {
                            crate::ui_kit::ACCENT_SOFT
                        } else {
                            Color32::TRANSPARENT
                        });
                    let resp = ui.add(button);
                    if !selected && resp.hovered() {
                        ui.painter().rect_filled(resp.rect, 6.0, crate::ui_kit::SURFACE2);
                    }
                    if resp.clicked() {
                        view = tab;
                    }
                }
            });
        });
    ui.data_mut(|data| data.insert_temp(id, view));
    view
}

struct Camera {
    region: Rect,
    screen: Rect,
    scale: f32,
}

impl Camera {
    fn scale(region: Rect, width: f32) -> f32 {
        (width / region.width())
            .min(450.0 / region.height())
            .min(2.25)
    }

    fn point(&self, p: Pos2) -> Pos2 {
        self.screen.min + (p - self.region.min) * self.scale
    }

    fn project(&self, bounds: Rect) -> Rect {
        Rect::from_min_max(self.point(bounds.min), self.point(bounds.max))
    }

    fn hit(&self, bounds: Rect) -> Option<Rect> {
        let visible = self.project(bounds).intersect(self.screen);
        visible.is_positive().then_some(visible)
    }
}

struct Art<'a> {
    p: &'a egui::Painter,
    camera: &'a Camera,
}

impl Art<'_> {
    fn fill(&self, bounds: Rect, radius: f32, color: Color32) {
        self.p.rect_filled(
            self.camera.project(bounds),
            radius * self.camera.scale,
            color,
        );
    }

    fn outline(&self, bounds: Rect, radius: f32, color: Color32) {
        self.p.rect_stroke(
            self.camera.project(bounds),
            radius * self.camera.scale,
            Stroke::new(self.camera.scale, color),
            StrokeKind::Inside,
        );
    }

    fn dot(&self, x: f32, y: f32, radius: f32, color: Color32) {
        self.p.circle_filled(
            self.camera.point(Pos2::new(x, y)),
            radius * self.camera.scale,
            color,
        );
    }

    fn line(&self, points: &[(f32, f32)], width: f32, color: Color32) {
        let points = points
            .iter()
            .map(|&(x, y)| self.camera.point(Pos2::new(x, y)))
            .collect();
        self.p.add(egui::Shape::line(
            points,
            Stroke::new(width * self.camera.scale, color),
        ));
    }

    fn label(&self, x: f32, y: f32, label: &str, size: f32, color: Color32) {
        if size * self.camera.scale < 3.5 {
            return;
        }
        let center = self.camera.point(Pos2::new(x, y));
        if !self.camera.screen.contains(center) {
            return;
        }
        let galley = self.p.layout_no_wrap(
            label.to_owned(),
            FontId::monospace((size * self.camera.scale).max(5.0)),
            color,
        );
        let bounds = Rect::from_center_size(center, galley.size());
        if self.camera.screen.contains_rect(bounds) {
            self.p.galley(bounds.min, galley, color);
        }
    }

    fn package(&self, bounds: Rect, radius: f32, color: Color32) {
        self.fill(
            bounds.translate(Vec2::new(3.0, 5.0)),
            radius,
            Color32::from_black_alpha(92),
        );
        self.fill(bounds, radius, color);
        self.outline(bounds, radius, Color32::from_white_alpha(66));
    }

    fn chip(&self, bounds: Rect, title: &str, family: &str, device: &str) {
        let large = !family.is_empty();
        let center = bounds.center();
        self.outline(
            bounds.expand(5.0),
            2.0,
            if large { GOLD } else { rgb(105, 135, 151) },
        );
        for i in 0..(bounds.width() / 5.0) as usize {
            let x = bounds.left() + 2.0 + i as f32 * 5.0;
            for y in [bounds.top() - 4.0, bounds.bottom() + 1.0] {
                self.fill(rect(x, y, 2.0, 3.0), 0.0, rgb(152, 156, 143));
            }
        }
        self.package(bounds, 3.0, rgb(35, 42, 45));
        self.outline(bounds.shrink(4.0), 2.0, rgb(57, 67, 69));
        self.dot(
            bounds.left() + 8.0,
            bounds.top() + 8.0,
            2.0,
            rgb(112, 125, 121),
        );
        if large {
            self.label(center.x, center.y - 24.0, title, 18.0, INK);
            self.label(center.x, center.y, family, 13.0, INK);
            self.label(center.x, center.y + 23.0, device, 9.0, rgb(169, 184, 188));
        } else {
            self.label(center.x, center.y, title, 8.0, INK);
        }
    }

    fn metal_port(&self, bounds: Rect, title: &str, face: Color32, slots: usize) {
        self.package(bounds, 4.0, rgb(91, 111, 123));
        self.fill(bounds.shrink2(Vec2::new(3.0, 4.0)), 2.0, face);
        self.fill(
            rect(
                bounds.min.x + 4.0,
                bounds.min.y + 4.0,
                bounds.width() - 8.0,
                4.0,
            ),
            1.0,
            Color32::from_white_alpha(105),
        );
        if slots != 0 {
            let slot_width = (bounds.width() - 8.0) / slots as f32;
            for slot in 0..slots {
                let x = bounds.min.x + 4.0 + slot_width * slot as f32;
                self.fill(
                    rect(
                        x + 1.0,
                        bounds.min.y + 12.0,
                        slot_width - 2.0,
                        bounds.height() * 0.43,
                    ),
                    2.0,
                    rgb(36, 46, 53),
                );
                self.fill(
                    rect(x + 3.0, bounds.min.y + 14.0, slot_width - 6.0, 4.0),
                    1.0,
                    rgb(210, 217, 206),
                );
            }
        }
        match title {
            "VGA" | "RS-232" => {
                let inset = bounds.shrink2(Vec2::new(12.0, 13.0));
                self.fill(
                    inset,
                    5.0,
                    if title == "VGA" {
                        rgb(65, 95, 125)
                    } else {
                        rgb(75, 86, 92)
                    },
                );
                self.outline(inset, 5.0, rgb(162, 174, 177));
                let rows = if title == "VGA" {
                    [5, 5, 5].as_slice()
                } else {
                    [5, 4].as_slice()
                };
                for (row, &pins) in rows.iter().enumerate() {
                    for col in 0..pins {
                        self.dot(
                            inset.min.x
                                + (col as f32 + 1.0 + (5 - pins) as f32 * 0.5) * inset.width()
                                    / 6.0,
                            inset.min.y
                                + (row as f32 + 1.0) * inset.height() / (rows.len() + 1) as f32,
                            1.6,
                            rgb(203, 197, 166),
                        );
                    }
                }
                for x in [bounds.min.x + 7.0, bounds.max.x - 7.0] {
                    self.dot(x, bounds.center().y, 2.5, DARK);
                }
            }
            "MIC" | "LINE IN" | "LINE OUT" | "VIDEO IN" => {
                self.dot(
                    bounds.center().x,
                    bounds.min.y + 20.0,
                    5.8,
                    face.gamma_multiply(0.48),
                );
                self.dot(bounds.center().x, bounds.min.y + 20.0, 3.2, DARK);
            }
            "SD CARD" => {
                self.fill(
                    rect(
                        bounds.min.x + 9.0,
                        bounds.max.y - 11.0,
                        bounds.width() - 18.0,
                        5.0,
                    ),
                    1.0,
                    DARK,
                );
            }
            _ => {}
        }
        self.label(bounds.center().x, bounds.max.y + 10.0, title, 8.5, INK);
    }

    fn header(&self, bounds: Rect, name: &str) {
        self.outline(bounds.expand(5.0), 2.0, rgb(133, 156, 174));
        self.package(bounds, 3.0, rgb(17, 23, 29));
        self.fill(bounds.shrink(5.0), 2.0, Color32::BLACK);
        for col in 0..2 {
            let x = bounds.center().x + (col as f32 - 0.5) * 13.0;
            for row in 0..20 {
                let y = bounds.min.y + 10.0 + row as f32 * (bounds.height() - 20.0) / 19.0;
                self.fill(rect(x - 3.0, y - 3.0, 6.0, 6.0), 1.0, GOLD);
                self.dot(x, y, 1.65, rgb(53, 41, 24));
            }
        }
        self.label(bounds.center().x, bounds.min.y - 14.0, name, 9.0, INK);
    }

    fn led(&self, x: f32, y: f32, on: bool, color: Color32) {
        // Viền đế hàn kim loại SMD
        self.fill(rect(x - 4.5, y - 6.0, 9.0, 12.0), 1.5, rgb(38, 44, 52));
        self.fill(rect(x - 3.8, y - 5.2, 7.6, 10.4), 1.0, rgb(20, 24, 28));
        if on {
            // Hào quang phát sáng tỏa rộng
            self.dot(x, y, 11.5, color.gamma_multiply(0.18));
            self.dot(x, y, 8.0, color.gamma_multiply(0.42));
            self.dot(x, y, 5.5, color.gamma_multiply(0.70));
        }
        let lamp = rect(x - 2.8, y - 4.2, 5.6, 8.4);
        self.fill(
            lamp,
            1.2,
            if on {
                color
            } else {
                color.gamma_multiply(0.24)
            },
        );
        self.outline(lamp, 1.0, Color32::from_white_alpha(if on { 90 } else { 40 }));
        if on {
            // Điểm sáng phản chiếu (lens specular highlight)
            self.dot(x - 0.8, y - 1.8, 1.3, Color32::from_white_alpha(220));
        }
    }

    fn lcd(&self, bounds: Rect, view: Option<&LcdView>) {
        self.package(bounds, 5.0, rgb(35, 94, 85));
        for x in [bounds.min.x + 6.0, bounds.max.x - 6.0] {
            for y in [bounds.min.y + 6.0, bounds.max.y - 6.0] {
                self.dot(x, y, 5.0, GOLD);
            }
        }
        for pin in 0..16 {
            self.fill(
                rect(
                    bounds.min.x + 20.0 + pin as f32 * 12.4,
                    bounds.min.y + 3.0,
                    3.0,
                    5.0,
                ),
                1.0,
                GOLD,
            );
        }
        let frame = bounds.shrink(13.0);
        self.package(frame, 3.0, DARK);
        let screen = frame.shrink(8.0);
        let view = view.filter(|view| view.powered);
        self.fill(
            screen,
            1.0,
            match view {
                Some(view) if view.backlight => rgb(165, 199, 121),
                Some(_) => rgb(111, 148, 127),
                None => rgb(105, 133, 126),
            },
        );
        self.outline(screen, 1.0, rgb(141, 166, 153));
        if let Some(view) = view {
            let p = self
                .p
                .with_clip_rect(self.camera.project(screen).intersect(self.p.clip_rect()));
            if self.camera.scale >= 0.15 {
                for (row, line) in view.lines.iter().enumerate() {
                    p.text(
                        self.camera.point(Pos2::new(
                            screen.min.x + 7.0,
                            screen.center().y - 13.0 + row as f32 * 25.0,
                        )),
                        Align2::LEFT_CENTER,
                        line,
                        FontId::monospace(19.0 * self.camera.scale),
                        rgb(22, 41, 31),
                    );
                }
            }
        }
    }
}

fn controls(kind: BoardKind, keys: bool) -> impl Iterator<Item = (u32, Rect)> {
    let (count, start, step, width, y, height) = match (kind, keys) {
        (BoardKind::De2, false) => (kind.sw(), 34.0, 27.6, 24.0, 534.0, 37.0),
        (BoardKind::De10, false) => (kind.sw(), 51.0, 48.0, 30.0, 533.0, 41.0),
        (_, true) => (kind.key(), 555.0, 47.0, 35.0, 534.0, 39.0),
    };
    (0..count).map(move |left| {
        (
            count - 1 - left,
            Rect::from_center_size(
                Pos2::new(start + left as f32 * step, y),
                Vec2::new(width, height),
            ),
        )
    })
}

fn power_bounds() -> Rect {
    rect(10.0, 72.0, 30.0, 31.0)
}

fn background(art: &Art<'_>, kind: BoardKind) {
    let bounds = Rect::from_min_size(Pos2::ZERO, SIZE);
    art.package(bounds, 7.0, if kind == BoardKind::De10 { rgb(32, 38, 45) } else { rgb(45, 62, 85) });
    let inner = bounds.shrink(2.0);
    let mut mesh = egui::Mesh::default();
    let colors = if kind == BoardKind::De10 {
        // PCB màu đen tuyền cao cấp của Terasic DE10-Standard
        [
            rgb(28, 33, 38),
            rgb(22, 26, 31),
            rgb(16, 19, 23),
            rgb(24, 28, 33),
        ]
    } else {
        // PCB màu xanh navy đặc trưng của Altera DE2
        [
            rgb(42, 60, 84),
            rgb(33, 50, 72),
            rgb(24, 38, 56),
            rgb(36, 52, 75),
        ]
    };
    let inner = inner.shrink(3.0);
    for (point, color) in [
        inner.left_top(),
        inner.right_top(),
        inner.right_bottom(),
        inner.left_bottom(),
    ]
    .into_iter()
    .zip(colors)
    {
        mesh.colored_vertex(art.camera.point(point), color);
    }
    mesh.add_triangle(0, 1, 2);
    mesh.add_triangle(0, 2, 3);
    art.p.add(egui::Shape::mesh(mesh));

    // Vân và điểm hàn gợi đường mạch trên PCB (mạ vàng ENIG cho DE10, đồng thiếc cho DE2).
    let trace_color = if kind == BoardKind::De10 { rgb(85, 95, 80) } else { rgb(78, 100, 120) };
    let gold_pad = if kind == BoardKind::De10 { rgb(185, 155, 95) } else { rgb(145, 137, 101) };
    for i in 0..56 {
        let x = 24.0 + ((i * 97) % 606) as f32;
        let y = 82.0 + ((i * 59) % 405) as f32;
        let tail = x + 25.0 + (i % 6) as f32 * 5.0;
        art.line(
            &[
                (x, y),
                (x + 17.0, y - 17.0),
                (tail, y - 17.0),
                (tail + 20.0, y - 37.0),
            ],
            0.85,
            trace_color,
        );
        art.dot(x, y, 1.65, rgb(135, 146, 132));
        for pad in 0..3 {
            art.fill(
                rect(tail - pad as f32 * 9.0, y - 12.0, 4.5, 2.7),
                0.5,
                gold_pad,
            );
        }
    }
    let bus = if kind == BoardKind::De2 { 452.0 } else { 294.0 };
    let bus_color = if kind == BoardKind::De10 { rgb(130, 115, 80) } else { rgb(80, 104, 122) };
    for lane in 0..8 {
        let offset = lane as f32 * 3.6;
        art.line(
            &[
                (bus + offset, 286.0),
                (bus + offset, 359.0 + offset),
                (bus + 60.0 + offset, 419.0 + offset),
                (bus + 60.0 + offset, 487.0),
            ],
            0.8,
            bus_color,
        );
    }
    art.outline(bounds.shrink(11.0), 2.0, if kind == BoardKind::De10 { rgb(90, 105, 115) } else { rgb(129, 148, 165) });
    for (x, y) in [(13.0, 12.0), (737.0, 12.0), (13.0, 555.0), (737.0, 555.0)] {
        art.dot(x + 2.0, y + 3.0, 8.0, rgb(18, 22, 26));
        art.dot(x, y, 8.0, rgb(195, 187, 160));
        art.dot(x, y, 5.6, rgb(220, 228, 224));
        art.line(&[(x - 3.0, y), (x + 3.0, y)], 1.15, rgb(74, 83, 86));
        art.line(&[(x, y - 3.0), (x, y + 3.0)], 1.15, rgb(74, 83, 86));
    }
}

fn ports_and_power(art: &Art<'_>, kind: BoardKind, enabled: bool) {
    let silver = rgb(201, 217, 224);
    let white = rgb(222, 226, 209);
    let ports = match kind {
        BoardKind::De2 => &[
            (61.0, 42.0, "USB-BLASTER", white, 1),
            (114.0, 42.0, "USB DEVICE", white, 1),
            (167.0, 42.0, "USB HOST", white, 1),
            (226.0, 25.0, "MIC", rgb(196, 118, 155), 0),
            (258.0, 25.0, "LINE IN", rgb(111, 174, 223), 0),
            (290.0, 25.0, "LINE OUT", rgb(137, 178, 138), 0),
            (334.0, 29.0, "VIDEO IN", rgb(228, 193, 95), 0),
            (385.0, 78.0, "VGA", silver, 0),
            (484.0, 66.0, "ETHERNET", white, 1),
            (574.0, 110.0, "RS-232", silver, 0),
            (696.0, 40.0, "PS/2", silver, 1),
        ][..],
        BoardKind::De10 => &[
            (74.0, 77.0, "USB-BLASTER II", white, 1),
            (172.0, 58.0, "USB-UART", silver, 1),
            (247.0, 79.0, "USB HOST", silver, 2),
            (346.0, 76.0, "GIGABIT LAN", white, 1),
            (443.0, 97.0, "VGA", silver, 0),
            (563.0, 28.0, "MIC", rgb(196, 118, 155), 0),
            (601.0, 28.0, "LINE IN", rgb(111, 174, 223), 0),
            (639.0, 28.0, "LINE OUT", rgb(137, 178, 138), 0),
            (686.0, 36.0, "VIDEO IN", rgb(228, 193, 95), 0),
        ][..],
    };

    art.metal_port(rect(24.0, 0.0, 27.0, 47.0), "DC IN", rgb(42, 48, 54), 0);
    art.fill(rect(29.0, -6.0, 17.0, 19.0), 3.0, DARK);
    for &(x, width, name, color, slots) in ports {
        art.metal_port(rect(x, 1.0, width, 52.0), name, color, slots);
    }
    let center = power_bounds().center();
    art.dot(center.x + 3.0, center.y + 4.0, 13.5, rgb(33, 38, 45));
    art.dot(center.x, center.y, 12.8, rgb(155, 61, 54));
    art.dot(center.x - 1.5, center.y - 2.0, 10.5, rgb(219, 110, 101));
    art.dot(center.x - 3.8, center.y - 5.0, 4.0, rgb(235, 151, 139));
    art.led(44.0, center.y, enabled, GREEN);
    art.label(center.x + 5.0, 107.0, "POWER", 8.0, INK);
    for (x, y, r) in [
        (82.0, 88.0, 9.0),
        (115.0, 88.0, 8.5),
        (147.0, 89.0, 6.5),
        (180.0, 90.0, 7.5),
        (320.0, 90.0, 7.5),
        (344.0, 90.0, 7.5),
        (85.0, 140.0, 9.0),
        (77.0, 157.0, 9.0),
        (354.0, 294.0, 9.0),
        (383.0, 294.0, 8.5),
        (596.0, 215.0, 8.5),
    ] {
        art.dot(x + 4.0, y + 5.0, r, rgb(35, 48, 62));
        art.dot(x, y, r, rgb(177, 185, 184));
        art.dot(x - 1.0, y - 1.0, r - 1.3, rgb(218, 222, 214));
        art.line(
            &[(x - 3.5, y - 1.5), (x + 3.5, y + 1.5)],
            1.0,
            rgb(124, 127, 123),
        );
        art.line(
            &[(x + 1.5, y - 3.5), (x - 1.5, y + 3.5)],
            1.0,
            rgb(124, 127, 123),
        );
    }
}

fn headers(kind: BoardKind) -> &'static [(Rect, &'static str, &'static str)] {
    const DE2: [(Rect, &str, &str); 2] = [
        (
            Rect::from_min_max(Pos2::new(638.0, 130.0), Pos2::new(677.0, 408.0)),
            "JP1",
            "GPIO_0 (JP1)",
        ),
        (
            Rect::from_min_max(Pos2::new(687.0, 130.0), Pos2::new(726.0, 408.0)),
            "JP2",
            "GPIO_1 (JP2)",
        ),
    ];
    const DE10: [(Rect, &str, &str); 1] = [(
        Rect::from_min_max(Pos2::new(660.0, 144.0), Pos2::new(715.0, 414.0)),
        "GPIO",
        "GPIO · 40 vị trí, 36 chân tín hiệu",
    )];
    match kind {
        BoardKind::De2 => &DE2,
        BoardKind::De10 => &DE10,
    }
}

fn components(art: &Art<'_>, kind: BoardKind, lcd_view: Option<&LcdView>) {
    match kind {
        BoardKind::De2 => {
            for (bounds, name) in [
                (rect(139.0, 174.0, 35.0, 43.0), "USB"),
                (rect(196.0, 160.0, 53.0, 57.0), "TV DECODER"),
                (rect(282.0, 165.0, 44.0, 46.0), "AUD I/O"),
                (rect(432.0, 149.0, 35.0, 47.0), "VGA"),
                (rect(516.0, 119.0, 36.0, 46.0), "ETHERNET"),
                (rect(352.0, 330.0, 87.0, 49.0), "1-MB SRAM"),
                (rect(364.0, 407.0, 72.0, 51.0), "SRAM 512KB"),
                (rect(491.0, 410.0, 65.0, 47.0), "FLASH"),
            ] {
                art.chip(bounds, name, "", "");
            }
            art.label(395.0, 239.0, "terasic", 14.0, INK);
            art.label(526.0, 238.0, "ALTERA UNIVERSITY PROGRAM", 9.0, INK);
            art.chip(
                rect(463.0, 261.0, 128.0, 132.0),
                "ALTERA",
                "Cyclone II",
                kind.device(),
            );
            art.label(197.0, 239.0, "LCD MODULE 16×2", 8.0, INK);
            art.lcd(rect(55.0, 246.0, 282.0, 137.0), lcd_view);
            art.package(rect(25.0, 278.0, 19.0, 39.0), 2.0, rgb(174, 187, 171));
            art.fill(rect(29.0, 282.0, 11.0, 14.0), 2.0, DARK);
            art.label(34.0, 325.0, "RUN/PROG", 7.0, INK);
            art.metal_port(
                rect(639.0, 422.0, 89.0, 44.0),
                "SD CARD",
                rgb(169, 176, 176),
                0,
            );
            art.package(rect(728.0, 518.0, 22.0, 23.0), 4.0, GOLD);
            art.dot(739.0, 529.0, 5.4, rgb(124, 91, 32));
            art.dot(739.0, 529.0, 2.4, DARK);
            art.label(720.0, 509.0, "SMA", 8.0, INK);
            art.label(520.0, 472.0, "DE2", 19.0, INK);
        }
        BoardKind::De10 => {
            for (bounds, name) in [
                (rect(174.0, 105.0, 65.0, 44.0), "USB PHY"),
                (rect(400.0, 111.0, 80.0, 41.0), "ETHERNET PHY"),
                (rect(540.0, 115.0, 45.0, 44.0), "AUDIO"),
                (rect(58.0, 219.0, 84.0, 51.0), "SDRAM"),
                (rect(171.0, 221.0, 85.0, 48.0), "DDR3"),
                (rect(171.0, 288.0, 85.0, 48.0), "DDR3"),
                (rect(514.0, 295.0, 63.0, 41.0), "FLASH"),
            ] {
                art.chip(bounds, name, "", "");
            }
            art.label(109.0, 177.0, "terasic", 19.0, INK);
            art.label(129.0, 199.0, "DE10-Standard", 17.0, INK);
            art.label(405.0, 177.0, "FPGA / HPS", 11.0, INK);
            art.chip(
                rect(311.0, 190.0, 187.0, 166.0),
                "ALTERA",
                "Cyclone V SE",
                kind.device(),
            );
            art.label(683.0, 428.0, "2×20", 10.0, INK);
            art.metal_port(
                rect(55.0, 287.0, 83.0, 45.0),
                "MICROSD",
                rgb(172, 182, 185),
                1,
            );
        }
    }
}

fn width_of(ports: &[Port], name: &str) -> u32 {
    ports.iter().find(|p| p.name == name).map_or(0, |p| p.width)
}

fn outputs(
    art: &Art<'_>,
    kind: BoardKind,
    ports: &[Port],
    outs: &HashMap<String, u64>,
    running: bool,
) {
    let bit = |name: &str, index| {
        running
            && (index < width_of(ports, name) || outs.contains_key(name))
            && outs.get(name).is_some_and(|value| value >> index & 1 != 0)
    };
    for (i, bounds) in controls(kind, false) {
        art.led(bounds.center().x, 493.0, bit("LEDR", i), RED);
    }
    art.label(51.0, 481.0, "LEDR", 9.0, INK);
    for left in 0..kind.ledg() {
        art.led(
            543.0 + left as f32 * 22.0,
            493.0,
            bit("LEDG", 7 - left),
            GREEN,
        );
    }
    if kind == BoardKind::De2 {
        art.label(543.0, 481.0, "LEDG", 9.0, INK);
        art.led(115.0, 393.0, bit("LEDG", 8), GREEN);
    }
    let (start, pitch, top, factor) = match kind {
        BoardKind::De2 => (31.0, 42.0, 407.0, 1.0),
        BoardKind::De10 => (45.0, 75.0, 378.0, 1.32),
    };
    let segments = [
        (8.0, 7.0, 17.0, 3.5),
        (25.0, 11.0, 3.5, 14.0),
        (25.0, 27.0, 3.5, 14.0),
        (8.0, 41.5, 17.0, 3.5),
        (4.5, 27.0, 3.5, 14.0),
        (4.5, 11.0, 3.5, 14.0),
        (8.0, 24.0, 17.0, 3.5),
    ];
    for left in 0..kind.hex() {
        let name = format!("HEX{}", kind.hex() - 1 - left);
        let x = start + pitch * left as f32;
        art.package(
            rect(x, top, 33.0 * factor, 51.0 * factor),
            3.0,
            rgb(24, 20, 24),
        );
        art.outline(
            rect(x, top, 33.0 * factor, 51.0 * factor),
            3.0,
            rgb(52, 58, 66),
        );
        let value = if running && (width_of(ports, &name) == 7 || outs.contains_key(&name)) {
            outs.get(&name).copied().unwrap_or(127)
        } else {
            127
        };
        for ((dx, dy, w, h), lit) in segments.into_iter().zip(de2::seg_lit(value)) {
            let seg_box = rect(x + dx * factor, top + dy * factor, w * factor, h * factor);
            if lit {
                art.fill(seg_box.expand(1.0 * factor), 1.6, RED.gamma_multiply(0.25));
                art.fill(seg_box, 1.4, RED);
            } else {
                art.fill(seg_box, 1.4, rgb(45, 25, 28));
            }
        }
        art.label(x + 16.5 * factor, top + 58.0 * factor, &name, 8.5, INK);
    }
}

pub fn show(
    ui: &mut egui::Ui,
    kind: BoardKind,
    board: &Board,
    ports: &[Port],
    outs: &HashMap<String, u64>,
    lcd_view: Option<&LcdView>,
) -> Input {
    show_with_power(ui, kind, board, ports, outs, lcd_view, None, true).0
}

/// Trạng thái nguồn và trạng thái đã nạp mạch được theo dõi riêng.
pub fn show_with_power(
    ui: &mut egui::Ui,
    kind: BoardKind,
    board: &Board,
    ports: &[Port],
    outs: &HashMap<String, u64>,
    lcd_view: Option<&LcdView>,
    kit_power: Option<bool>,
    running: bool,
) -> (Input, bool) {
    let view = tabs(ui, kind);
    ui.add_space(6.0);
    if view == View::Controls {
        ui.scope(|ui| {
            ui.spacing_mut().scroll.floating = false;
            egui::ScrollArea::horizontal()
                .id_salt("fpga_controls")
                .show(ui, |ui| {
                    draw_board(ui, view, kind, board, ports, outs, lcd_view, kit_power, running)
                })
                .inner
        })
        .inner
    } else {
        draw_board(ui, view, kind, board, ports, outs, lcd_view, kit_power, running)
    }
}

/// Tọa độ tâm chân GPIO (1..=40) theo hệ tọa độ mặt bo (0..BOARD_SIZE).
pub fn gpio_pin_pos(kind: BoardKind, bank: u8, pin: u8) -> Option<Pos2> {
    let (bounds, _, _) = headers(kind).get(bank as usize)?;
    if !(1..=40).contains(&pin) {
        return None;
    }
    let row = ((pin - 1) / 2) as f32;
    let col = ((pin - 1) % 2) as f32;
    let x = bounds.center().x + (col - 0.5) * 13.0;
    let y = bounds.min.y + 10.0 + row * (bounds.height() - 20.0) / 19.0;
    Some(Pos2::new(x, y))
}

/// Vẽ mặt bo DE2/DE10 trực tiếp lên bàn thí nghiệm tại vùng `screen` (tọa độ màn hình).
/// Trả về `(input, power_clicked, over_control)`.
pub fn paint_on_canvas(
    ui: &mut egui::Ui,
    painter: &egui::Painter,
    screen: Rect,
    kind: BoardKind,
    board: &Board,
    ports: &[Port],
    outs: &HashMap<String, u64>,
    lcd_view: Option<&LcdView>,
    kit_power: Option<bool>,
    running: bool,
) -> (Input, bool, bool) {
    let region = Rect::from_min_size(Pos2::ZERO, SIZE);
    let scale = (screen.width() / region.width()).min(screen.height() / region.height());
    let camera = Camera {
        region,
        screen,
        scale,
    };
    draw_at(
        ui,
        painter,
        &camera,
        View::Full,
        kind,
        board,
        ports,
        outs,
        lcd_view,
        kit_power,
        running,
        true,
    )
}

fn draw_board(
    ui: &mut egui::Ui,
    view: View,
    kind: BoardKind,
    board: &Board,
    ports: &[Port],
    outs: &HashMap<String, u64>,
    lcd_view: Option<&LcdView>,
    kit_power: Option<bool>,
    running: bool,
) -> (Input, bool) {
    let region = view.region(kind);
    let min_width = if view == View::Controls {
        let switch_width = controls(kind, false).next().unwrap().1.width();
        region.width() * 28.0 / switch_width
    } else {
        1.0
    };
    let width = ui.available_width().max(min_width);
    let scale = Camera::scale(region, width);
    let (row, _) =
        ui.allocate_exact_size(Vec2::new(width, region.height() * scale), Sense::hover());
    let screen = Rect::from_center_size(row.center(), region.size() * scale);
    let camera = Camera {
        region,
        screen,
        scale,
    };
    let painter = ui.painter_at(screen);
    let (input, power_clicked, _) = draw_at(
        ui,
        &painter,
        &camera,
        view,
        kind,
        board,
        ports,
        outs,
        lcd_view,
        kit_power,
        running,
        false,
    );
    if kind == BoardKind::De10 && matches!(view, View::Full | View::Fpga) {
        if let Some(lcd) = lcd_view.filter(|_| running) {
            ui.label("LCD rời");
            let scale = (width / 290.0).min(0.8);
            let size = Vec2::new(290.0, 120.0) * scale;
            let (row, _) = ui.allocate_exact_size(Vec2::new(width, size.y), Sense::hover());
            let screen = Rect::from_center_size(row.center(), size);
            let camera = Camera {
                region: rect(0.0, 0.0, 290.0, 120.0),
                screen,
                scale,
            };
            let painter = ui.painter_at(screen);
            Art {
                p: &painter,
                camera: &camera,
            }
            .lcd(rect(0.0, 0.0, 282.0, 114.0), Some(lcd));
        }
    }
    (input, power_clicked)
}

fn draw_at(
    ui: &mut egui::Ui,
    painter: &egui::Painter,
    camera: &Camera,
    view: View,
    kind: BoardKind,
    board: &Board,
    ports: &[Port],
    outs: &HashMap<String, u64>,
    lcd_view: Option<&LcdView>,
    kit_power: Option<bool>,
    running: bool,
    on_workbench: bool,
) -> (Input, bool, bool) {
    let art = Art {
        p: painter,
        camera,
    };

    let power_on = kit_power.unwrap_or(true);
    background(&art, kind);
    ports_and_power(&art, kind, power_on);
    components(&art, kind, lcd_view.filter(|_| running));
    for &(bounds, label, tooltip) in headers(kind) {
        art.header(bounds, label);
        if !on_workbench {
            if let Some(hit) = camera.hit(bounds) {
                ui.interact(hit, ui.id().with((kind.device(), label)), Sense::hover())
                    .on_hover_text(tooltip);
            }
        }
    }
    outputs(&art, kind, ports, outs, running);

    let mut input = Input {
        toggled: vec![],
        keys: 0,
    };
    let mut over_control = false;
    for keys in [false, true] {
        let name = if keys { "KEY" } else { "SW" };
        for (i, bounds) in controls(kind, keys) {
            let Some(hit) = camera.hit(bounds) else {
                continue;
            };
            let wired = i < width_of(ports, name);
            let usable = on_workbench || wired || kind == BoardKind::De10;
            let sense = match (usable, keys) {
                (false, _) => Sense::hover(),
                (true, false) => Sense::click(),
                (true, true) => Sense::click_and_drag(),
            };
            let response = ui.interact(
                hit,
                ui.id().with((kind.device(), view as u8, on_workbench, name, i)),
                sense,
            );
            if response.hovered() || response.is_pointer_button_down_on() {
                over_control = true;
            }
            let center = bounds.center();
            let (x, y) = (center.x, center.y);
            let selected = if keys {
                let held = usable && response.is_pointer_button_down_on();
                if held {
                    input.keys |= 1 << i;
                }
                art.package(
                    rect(x - 16.0, y - 16.0, 32.0, 32.0),
                    3.0,
                    rgb(134, 151, 150),
                );
                art.dot(x, y, 13.0, rgb(67, 81, 84));
                art.dot(
                    x,
                    y + if held { 1.5 } else { -1.0 },
                    10.5,
                    if held { rgb(87, 125, 136) } else { DARK },
                );
                held
            } else {
                if usable && response.clicked() {
                    input.toggled.push(i);
                }
                let up = board.sw >> i & 1 != 0;
                art.package(rect(x - 9.0, y - 17.0, 18.0, 34.0), 2.0, rgb(142, 158, 160));
                art.fill(rect(x - 6.0, y - 14.0, 12.0, 28.0), 1.0, DARK);
                let top = y + if up { -12.0 } else { 1.0 };
                art.fill(
                    rect(x - 5.2, top, 10.4, 11.0),
                    1.0,
                    if up {
                        rgb(220, 233, 234)
                    } else {
                        rgb(188, 201, 204)
                    },
                );
                for offset in [3.0, 6.0, 9.0] {
                    art.line(
                        &[(x - 4.0, top + offset), (x + 4.0, top + offset)],
                        0.8,
                        rgb(106, 122, 128),
                    );
                }
                up
            };
            if response.hovered() && usable || response.has_focus() {
                art.outline(bounds, 3.0, rgb(150, 200, 247));
            }
            let label = format!("{name}{i}");
            art.label(x, 559.0, &label, 10.0, INK);
            let state = if keys {
                if selected {
                    "Đang nhấn (0)"
                } else {
                    "Giữ chuột để nhấn (0)"
                }
            } else if selected {
                "1"
            } else {
                "0"
            };
            response.on_hover_text(format!(
                "{label} · {state}{}",
                if wired || on_workbench { "" } else { " · Chưa nối" }
            ));
        }
    }

    let mut power_clicked = false;
    if let Some(hit) = camera.hit(power_bounds()) {
        let response = ui.interact(
            hit,
            ui.id().with((kind.device(), view as u8, on_workbench, "power")),
            if kit_power.is_some() {
                Sense::click()
            } else {
                Sense::hover()
            },
        );
        if response.hovered() {
            over_control = true;
        }
        power_clicked = kit_power.is_some() && response.clicked();
        if kit_power.is_some() && (response.hovered() || response.has_focus()) {
            art.outline(power_bounds(), 5.0, rgb(150, 200, 247));
        }
        response.on_hover_text(if power_on {
            "Nguồn bật"
        } else {
            "Nguồn tắt"
        });
    }
    (input, power_clicked, over_control)
}

#[cfg(test)]
mod tests {
    use super::*;

    fn hits(areas: impl Iterator<Item = (u32, Rect)>, point: Pos2) -> Vec<u32> {
        areas
            .filter_map(|(i, area)| area.contains(point).then_some(i))
            .collect()
    }

    fn check_row(keys: bool) {
        for kind in [BoardKind::De2, BoardKind::De10] {
            let row: Vec<_> = controls(kind, keys).collect();
            for (left, (i, bounds)) in row.iter().enumerate() {
                assert_eq!(*i as usize, row.len() - left - 1);
                assert_eq!(hits(controls(kind, keys), bounds.center()), [*i]);
                assert!(
                    hits(controls(kind, keys), bounds.center() - Vec2::new(0.0, 45.0)).is_empty()
                );
            }
            for pair in row.windows(2) {
                assert!(hits(
                    controls(kind, keys),
                    pair[0].1.center().lerp(pair[1].1.center(), 0.5)
                )
                .is_empty());
            }
        }
    }

    #[test]
    fn sw_hit_test() {
        check_row(false);
    }

    #[test]
    fn key_hit_test() {
        check_row(true);
    }

    fn check_view(view: View, controls_visible: bool, power_visible: bool) {
        for kind in [BoardKind::De2, BoardKind::De10] {
            for width in [295.0, 500.0, 900.0] {
                let region = view.region(kind);
                let scale = Camera::scale(region, width);
                let camera = Camera {
                    region,
                    screen: Rect::from_min_size(Pos2::new(65.0, 123.0), region.size() * scale),
                    scale,
                };
                assert!(camera.screen.width() <= width + 0.01);
                assert_eq!(camera.hit(power_bounds()).is_some(), power_visible);
                for &(bounds, _, _) in headers(kind) {
                    assert_eq!(
                        camera.hit(bounds).is_some(),
                        matches!(view, View::Full | View::Gpio)
                    );
                }
                if view != View::Full {
                    assert!(scale > Camera::scale(View::Full.region(kind), width));
                }
                for keys in [false, true] {
                    let areas: Vec<_> = controls(kind, keys)
                        .filter_map(|(i, area)| Some((i, camera.hit(area)?)))
                        .collect();
                    for (i, bounds) in controls(kind, keys) {
                        let point = camera.point(bounds.center());
                        let expected = if controls_visible { vec![i] } else { vec![] };
                        assert_eq!(
                            hits(areas.iter().copied(), point),
                            expected,
                            "{kind:?} {view:?}"
                        );
                    }
                    assert_eq!(
                        areas.len(),
                        if controls_visible {
                            controls(kind, keys).count()
                        } else {
                            0
                        }
                    );
                }
            }
        }
    }

    #[test]
    fn full_view() {
        check_view(View::Full, true, true);
    }
    #[test]
    fn fpga_view() {
        check_view(View::Fpga, false, false);
    }
    #[test]
    fn controls_view() {
        check_view(View::Controls, true, false);
    }
    #[test]
    fn gpio_view() {
        check_view(View::Gpio, false, false);
    }
    #[test]
    fn power_view() {
        check_view(View::Power, false, true);
    }
}
