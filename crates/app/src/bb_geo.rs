//! Hình học breadboard (data/boards/breadboard830.json, sinh từ breadboard2.svg) và vẽ nền bằng chính SVG đó.
//! Tọa độ trong file JSON tính theo đơn vị SVG (1 lỗ = 7,2 đơn vị).
use eframe::egui;
use serde::Deserialize;
use orion_core::breadboard::Hole;
use orion_core::wsl;

#[derive(Deserialize, Clone)]
pub struct Rail {
    pub y: f32,
    pub x: Vec<f32>,
}

#[derive(Deserialize, Clone)]
pub struct Rails {
    pub top_plus: Rail,
    pub top_minus: Rail,
    pub bot_plus: Rail,
    pub bot_minus: Rail,
}

#[derive(Deserialize, Clone)]
pub struct Geo {
    pub svg: String,
    pub width: f32,
    pub height: f32,
    pub pitch: f32,
    pub row_y: Vec<f32>,
    pub col_x: Vec<f32>,
    pub rails: Rails,
}

/// Dải phía trên breadboard dành cho header GPIO của DE2 (đơn vị SVG).
pub const TOP: f32 = 52.0;
/// Toạ độ x bắt đầu của hai header (đơn vị SVG) và khoảng cách chân (0,1").
pub const HDR_X0: [f32; 2] = [14.0, 214.0];

impl Geo {
    pub fn load() -> Result<Geo, String> {
        let p = wsl::repo_root().join("data/boards/breadboard830.json");
        let t = std::fs::read_to_string(&p)
            .unwrap_or_else(|_| include_str!("../../../data/boards/breadboard830.json").to_string());
        serde_json::from_str(&t).map_err(|e| format!("{}: {e}", p.display()))
    }

    /// Vị trí tâm lỗ theo đơn vị SVG (an toàn, không panic nếu chỉ số vượt biên khi preview kéo thả).
    pub fn pos(&self, h: Hole) -> (f32, f32) {
        match h.as_local() {
            Hole::Main { col, row } => {
                let ci = col as usize;
                let ri = row as usize;
                let x = if let Some(&v) = self.col_x.get(ci) {
                    v
                } else if let Some(&last) = self.col_x.last() {
                    last + (ci - (self.col_x.len() - 1)) as f32 * self.pitch
                } else {
                    ci as f32 * self.pitch
                };
                let y = if let Some(&v) = self.row_y.get(ri) {
                    v + TOP
                } else if let Some(&last) = self.row_y.last() {
                    last + (ri - (self.row_y.len() - 1)) as f32 * self.pitch + TOP
                } else {
                    ri as f32 * self.pitch + TOP
                };
                (x, y)
            }
            Hole::De2 { bank, pin } => {
                // 2 hàng x 20 cột: chân lẻ ở hàng trên, chân chẵn ở hàng dưới (giống header 2x20 nhìn từ trên)
                let p = pin.saturating_sub(1);
                let (c, r) = ((p / 2) as f32, (p % 2) as f32);
                let x0 = HDR_X0.get(bank as usize).copied().unwrap_or(HDR_X0[0]);
                (x0 + c * self.pitch, 24.0 + r * self.pitch)
            }
            Hole::Rail { rail, idx } => {
                let r = match rail {
                    0 => &self.rails.top_plus,
                    1 => &self.rails.top_minus,
                    2 => &self.rails.bot_plus,
                    _ => &self.rails.bot_minus,
                };
                let ii = idx as usize;
                let x = if let Some(&v) = r.x.get(ii) {
                    v
                } else if let Some(&last) = r.x.last() {
                    last + (ii - (r.x.len() - 1)) as f32 * self.pitch
                } else {
                    ii as f32 * self.pitch
                };
                (x, r.y + TOP)
            }
            Hole::Arduino { .. }
            | Hole::L298n { .. }
            | Hole::Motor { .. }
            | Hole::Servo { .. }
            | Hole::Hcsr04 { .. }
            | Hole::Scope { .. }
            | Hole::Supply { .. }
            | Hole::Gen { .. }
            | Hole::Vom { .. }
            | Hole::Free { .. }
            | Hole::ExtMain { .. }
            | Hole::ExtRail { .. } => (0.0, TOP),
        }
    }

    /// Mọi lỗ (để tìm lỗ gần con trỏ).
    pub fn all_holes(&self) -> Vec<Hole> {
        let mut v = vec![];
        for col in 0..self.col_x.len() as u8 {
            for row in 0..10u8 {
                v.push(Hole::Main { col, row });
            }
        }
        for rail in 0..4u8 {
            for idx in 0..self.rails.top_plus.x.len() as u8 {
                v.push(Hole::Rail { rail, idx });
            }
        }
        for bank in 0..2u8 {
            for pin in 1..=40u8 {
                v.push(Hole::De2 { bank, pin });
            }
        }
        v
    }

    /// Rasterize SVG thành texture (độ phân giải gấp `k` lần đơn vị SVG).
    pub fn texture(&self, ctx: &egui::Context, k: f32) -> Result<egui::TextureHandle, String> {
        let p = wsl::repo_root().join(&self.svg);
        let data = match std::fs::read(&p) {
            Ok(d) => d,
            Err(_) if self.svg == "assets/breadboard/breadboard2.svg" => {
                include_bytes!("../../../assets/breadboard/breadboard2.svg").to_vec()
            }
            Err(e) => return Err(format!("{}: {e}", p.display())),
        };
        let tree = resvg::usvg::Tree::from_data(&data, &resvg::usvg::Options::default()).map_err(|e| e.to_string())?;
        let (w, h) = ((self.width * k).ceil() as u32, (self.height * k).ceil() as u32);
        let mut pm = resvg::tiny_skia::Pixmap::new(w, h).ok_or("không tạo được ảnh")?;
        resvg::render(&tree, resvg::tiny_skia::Transform::from_scale(w as f32 / tree.size().width(), h as f32 / tree.size().height()), &mut pm.as_mut());
        let img = egui::ColorImage::from_rgba_premultiplied([w as usize, h as usize], pm.data());
        Ok(ctx.load_texture("breadboard", img, egui::TextureOptions::LINEAR))
    }
}

/// Điểm trên màn hình.
/// Hình linh kiện SVG kèm vị trí các chân (đọc từ phần tử `connectorNpin` trong SVG).
#[allow(dead_code)]
pub struct Sprite {
    pub tex: egui::TextureHandle,
    /// kích thước theo đơn vị viewBox
    pub size: (f32, f32),
    /// tâm chân k (0-based) theo đơn vị viewBox
    pub pins: Vec<(f32, f32)>,
}

#[allow(dead_code)]
fn attr(tag: &str, name: &str) -> Option<f32> {
    let key = format!(" {name}=\"");
    let i = tag.find(&key)? + key.len();
    let j = tag[i..].find('"')? + i;
    tag[i..j].trim_end_matches("px").parse().ok()
}

#[allow(dead_code)]
impl Sprite {
    pub fn load(ctx: &egui::Context, rel: &str, n_pins: usize, k: f32) -> Option<Sprite> {
        let data = std::fs::read(wsl::repo_root().join(rel)).ok()?;
        let text = String::from_utf8_lossy(&data).into_owned();
        let vb = text.find("viewBox=\"")? + 9;
        let v: Vec<f32> = text[vb..vb + text[vb..].find('"')?].split_whitespace().filter_map(|x| x.parse().ok()).collect();
        let (w, h) = (v[2], v[3]);
        let mut pins = vec![];
        for n in 0..n_pins {
            let id = format!("id=\"connector{n}pin\"");
            let at = text.find(&id)?;
            let start = text[..at].rfind('<')?;
            let end = text[at..].find('>')? + at;
            let tag = &text[start..end];
            let c = if let (Some(cx), Some(cy)) = (attr(tag, "cx"), attr(tag, "cy")) {
                (cx, cy)
            } else {
                let (x, y, ww, hh) = (attr(tag, "x")?, attr(tag, "y")?, attr(tag, "width")?, attr(tag, "height")?);
                (x + ww / 2.0, y + hh / 2.0)
            };
            pins.push(c);
        }
        let tree = resvg::usvg::Tree::from_data(&data, &resvg::usvg::Options::default()).ok()?;
        let (pw, ph) = ((w * k).ceil() as u32, (h * k).ceil() as u32);
        let mut pm = resvg::tiny_skia::Pixmap::new(pw, ph)?;
        resvg::render(&tree, resvg::tiny_skia::Transform::from_scale(pw as f32 / tree.size().width(), ph as f32 / tree.size().height()), &mut pm.as_mut());
        let img = egui::ColorImage::from_rgba_premultiplied([pw as usize, ph as usize], pm.data());
        Some(Sprite { tex: ctx.load_texture(rel, img, egui::TextureOptions::LINEAR), size: (w, h), pins })
    }
}
