//! Cẩm nang tra nhanh Verilog/SystemVerilog cho Lab 2, 4, 5 (tự soạn). Tìm theo tên lệnh hoặc từ tiếng Việt.
use eframe::egui::{self, RichText};

/// (cú pháp, khi nào dùng, ví dụ, từ khoá tìm kiếm)
const REF: &[(&str, &str, &str, &str)] = &[
    ("module … endmodule", "Khai báo một khối mạch", "module fa(input a, b, ci, output s, co);\n  assign s = a ^ b ^ ci;\n  assign co = (a & b) | (ci & (a ^ b));\nendmodule", "module khối mạch khai báo"),
    ("input / output", "Chiều chân của cổng", "input CLOCK_50, input [17:0] SW, output [17:0] LEDR", "cổng chân port"),
    ("wire / reg / logic", "Dây (tổ hợp) hoặc biến lưu giá trị", "wire [3:0] sum;\nreg [24:0] cnt;", "dây biến wire reg logic"),
    ("assign", "Nối ngõ ra liên tục (mạch tổ hợp)", "assign LEDR[0] = SW[0] & SW[1];", "assign tổ hợp nối"),
    ("always @*", "Mạch tổ hợp viết bằng if/case", "always @* begin\n  case (SW[1:0])\n    2'b00: y = 0;\n    default: y = 1;\n  endcase\nend", "always tổ hợp comb"),
    ("always @(posedge clk)", "Thanh ghi / mạch tuần tự (cạnh lên)", "always @(posedge CLOCK_50)\n  q <= d;", "always posedge thanh ghi tuần tự flip-flop"),
    ("if / else", "Chọn theo điều kiện", "if (!KEY[0]) cnt <= 0;\nelse cnt <= cnt + 1;", "if else điều kiện reset"),
    ("case / default", "Chọn nhiều nhánh (giải mã LED 7 đoạn)", "case (d)\n  4'd0: seg = 7'b1000000;\n  default: seg = 7'b1111111;\nendcase", "case giải mã decoder led 7 đoạn"),
    ("= và <=", "= trong tổ hợp, <= (không chặn) cho thanh ghi", "always @(posedge clk) a <= b;\nalways @* x = a & b;", "gán chặn không chặn blocking"),
    ("& | ^ ~", "AND, OR, XOR, NOT theo từng bit", "assign y = ~(a & b);", "and or xor not toán tử bit"),
    ("&& || !", "Kết hợp điều kiện đúng/sai", "if (en && !rst) …", "logic điều kiện"),
    ("== != < >", "So sánh", "wire tick = (cnt == 25'd24_999_999);", "so sánh bằng khác"),
    ("? :", "Chọn một trong hai giá trị (mux 2→1)", "assign y = s ? b : a;", "mux chọn ba ngôi"),
    ("[i]  [msb:lsb]", "Lấy 1 bit / nhóm bit", "assign LEDR[3:0] = SW[7:4];", "bit nhóm bit cắt"),
    ("{a, b}", "Ghép bit", "assign y = {1'b0, a};", "ghép nối concatenation"),
    ("{n{a}}", "Lặp lại nhóm bit", "assign y = {4{sel}};", "lặp replicate"),
    ("<<  >>", "Dịch bit", "assign y = 8'b1 << idx;", "dịch shift"),
    ("parameter", "Đặt tên hằng số", "parameter DIV = 50_000_000;", "hằng số tham số parameter"),
    ("Bộ chia tần (cờ 1 s)", "Tạo cờ tick mỗi 1 giây từ clock 50 MHz", "reg [25:0] cnt;\nwire tick = (cnt == 26'd49_999_999);\nalways @(posedge CLOCK_50)\n  if (!KEY[0] || tick) cnt <= 0;\n  else cnt <= cnt + 1;", "chia tần đếm 1 giây tick bộ đếm clock 50mhz"),
    ("Bộ đếm lên", "Đếm theo xung", "always @(posedge clk)\n  if (rst) q <= 0; else q <= q + 1;", "bộ đếm counter"),
    ("Máy trạng thái (FSM)", "State register + next-state + output", "reg [1:0] st;\nalways @(posedge clk)\n  if (rst) st <= 0;\n  else case (st)\n    0: if (go) st <= 1;\n    1: st <= 2;\n    default: st <= 0;\n  endcase", "fsm trạng thái state machine đèn giao thông"),
    ("function", "Tái dùng biểu thức (giải mã 7 đoạn)", "function [6:0] seven(input [3:0] d);\n  case (d)\n    4'd0: seven = 7'b1000000;\n    default: seven = 7'b1111111;\n  endcase\nendfunction", "function hàm giải mã"),
    ("generate / for", "Sinh cấu trúc lặp khi tổng hợp", "genvar i;\ngenerate for (i = 0; i < 4; i = i + 1) begin: g\n  assign y[i] = ~a[i];\nend endgenerate", "generate for lặp"),
    (".port(signal)", "Nối module con theo tên", "fa u0(.a(SW[0]), .b(SW[1]), .ci(SW[2]), .s(LEDR[0]), .co(LEDR[1]));", "module con instance nối cổng"),
    ("LED 7 đoạn DE2 (HEX)", "Đoạn sáng khi bit = 0 (cực dương chung)", "// {g,f,e,d,c,b,a}: 0 → 7'b1000000, 1 → 7'b1111001", "hex 7 đoạn anode chung de2 seven segment"),
    ("KEY[i] của DE2", "Nút nhấn: nhả = 1, nhấn = 0", "if (!KEY[0]) rst <= 1;", "key nút nhấn reset active low"),
    ("Chú thích", "// một dòng, /* nhiều dòng */", "// bit 0 là bit thấp nhất", "chú thích comment"),
];

#[derive(Default)]
pub struct VerilogRef {
    pub open: bool,
    pub query: String,
}

impl VerilogRef {
    pub fn show(&mut self, ctx: &egui::Context) {
        if !self.open {
            return;
        }
        let mut open = true;
        egui::Window::new("Cẩm nang Verilog / SystemVerilog").open(&mut open).default_size([560.0, 520.0]).show(ctx, |ui| {
            ui.horizontal(|ui| {
                ui.label("Tìm:");
                ui.add(egui::TextEdit::singleline(&mut self.query).hint_text("always, case, bộ đếm, chia tần, hex…").desired_width(320.0));
            });
            let q = self.query.trim().to_lowercase();
            egui::ScrollArea::vertical().show(ui, |ui| {
                let mut n = 0;
                for (syn, when, ex, kw) in REF {
                    if !q.is_empty() && !format!("{syn} {when} {kw}").to_lowercase().contains(&q) {
                        continue;
                    }
                    n += 1;
                    ui.add_space(4.0);
                    ui.label(RichText::new(*syn).strong().monospace());
                    ui.label(*when);
                    ui.label(RichText::new(*ex).monospace().small());
                    ui.separator();
                }
                if n == 0 {
                    ui.label("Không có mục khớp.");
                }
            });
        });
        self.open = open;
    }
}

#[cfg(test)]
mod tests {
    use super::REF;
    #[test]
    fn entries_are_complete() {
        assert!(REF.len() >= 25);
        assert!(REF.iter().all(|(a, b, c, d)| !a.is_empty() && !b.is_empty() && !c.is_empty() && !d.is_empty()));
    }
}
