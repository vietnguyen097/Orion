//! Ghi vùng chữ của khung hình được chụp bằng ORION_SHOT khi bật kiểm tra bố cục.
use eframe::egui::{self, Context, Rect, Shape};
use std::{fmt::Write, path::PathBuf, sync::Arc};

const SNAPSHOT: &str = "orion_layout_snapshot";

pub(crate) fn install(ctx: &Context) {
    let Some(path) = std::env::var_os("ORION_SHOT").map(PathBuf::from) else {
        return;
    };
    if std::env::var_os("ORION_SHOT_LAYOUT").is_none() {
        return;
    }
    ctx.on_end_pass("Orion layout audit", Arc::new(move |ctx| {
        if !ctx.data(|data| data.get_temp::<bool>(egui::Id::new(SNAPSHOT)).unwrap_or(false)) {
            return;
        }
        let layers: Vec<_> = ctx.memory(|memory| memory.layer_ids().collect());
        let mut output = String::new();
        ctx.graphics(|graphics| {
            for (layer, id) in layers.into_iter().enumerate() {
                if let Some(list) = graphics.get(id) {
                    for (shape_id, item) in list.all_entries().enumerate() {
                        write_rows(&mut output, layer, shape_id, item.clip_rect, &item.shape);
                    }
                }
            }
        });
        if let Err(err) = std::fs::write(path.with_extension("layout.tsv"), output) {
            eprintln!("ORION_SHOT_LAYOUT: {err}");
        }
    }));
}

pub(crate) fn mark_frame(ctx: &Context) {
    ctx.data_mut(|data| data.insert_temp(egui::Id::new(SNAPSHOT), true));
}

fn write_rows(output: &mut String, layer: usize, id: usize, clip: Rect, shape: &Shape) {
    match shape {
        Shape::Text(text) if text.angle == 0.0 => {
            let label = text.galley.text().split_whitespace().collect::<Vec<_>>().join(" ");
            for row in &text.galley.rows {
                let full = row.visuals.mesh_bounds.translate(text.pos.to_vec2());
                let visible = full.intersect(clip);
                if visible.is_positive() {
                    let _ = writeln!(output, "{layer}\t{id}\t{}\t{}\t{}\t{}\t{}\t{}\t{}\t{}\t{label}",
                        visible.min.x, visible.min.y, visible.max.x, visible.max.y,
                        full.min.x, full.min.y, full.max.x, full.max.y);
                }
            }
        }
        Shape::Vec(shapes) => {
            for shape in shapes {
                write_rows(output, layer, id, clip, shape);
            }
        }
        _ => {}
    }
}
