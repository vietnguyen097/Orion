# Orion — Phòng thí nghiệm ảo Kỹ thuật số & Điện tử

**Orion** là ứng dụng desktop viết bằng **Rust** (`eframe` / `egui`) cung cấp không gian thí nghiệm ảo tương tác cho Kỹ thuật số, Vi điều khiển và FPGA/HDL: cắm mạch trên Breadboard 830 lỗ với thư viện IC họ `74LS` / `74HC` / Analog, lập trình Arduino (Uno / Nano / Mega) bằng trình thông dịch C/C++ thuần Rust, mô phỏng kit FPGA DE2/DE2-115/DE10 với SystemVerilog (thuần Rust hoặc Verilator qua WSL), và kết nối các module ngoại vi như L298N, động cơ DC, Servo, HC-SR04.

---

## Tính năng chính

- **Breadboard 830 lỗ & Thư viện IC phong phú (`data/ic/`)**:
  - Cắm IC, đi dây trực quan, cấp nguồn, đọc trạng thái LED và kiểm tra nối dây (`bb.rs`, `bb_geo.rs`, `bb_guide.rs`).
  - Hỗ trợ hơn 40 linh kiện/IC định nghĩa bằng JSON:
    - **74LS**: `74LS00`, `74LS02`, `74LS04`, `74LS08`, `74LS32`, `74LS47`, `74LS74`, `74LS86`, `74LS125`, `74LS126`, `74LS138`, `74LS151`, `74LS283`.
    - **74HC / CMOS**: `74HC00`, `74HC02`, `74HC04`, `74HC08`, `74HC10`, `74HC11`, `74HC14`, `74HC20`, `74HC21`, `74HC27`, `74HC32`, `74HC73`, `74HC74`, `74HC75`, `74HC86`, `74HC93`, `74HC132`, `74HC283`, `74HC595`, `74HC4017`, `CD4511`, `PCF8574`.
    - **Timer, Analog, Nguồn & Công suất**: `555`, `556`, `741`, `LM339`, `LM393`, `4N35`, `L293D`, `LM7805`, `AMS1117-3.3`, `AMS1117-5.0`.
  - Mô phỏng logic 4 mức (`0`, `1`, `X`, `Z`) kèm cường độ tín hiệu và đặc tính điện theo họ IC (`logic.rs`, `ic_behav.rs`, `circuit.rs`, `seq.rs`).
- **Arduino ảo & Trình thông dịch C/C++ thuần Rust (`uno_view.rs`, `uno_sim.rs`)**:
  - Hỗ trợ **Arduino Uno R3**, **Arduino Nano V3.0**, **Arduino Mega 2560**.
  - Chạy trực tiếp mã Arduino C/C++ và nạp thư viện Arduino từ thư mục mà không cần trình biên dịch ngoài hay phần cứng thật.
- **Module ngoại vi & Cơ cấu chấp hành (`mod_view.rs`, `lcd.rs`)**:
  - Mạch cầu H **L298N**, **động cơ DC TT**, **Servo**, cảm biến siêu âm **HC-SR04**, và mô hình **LCD ký tự**.
- **Kit FPGA DE2 / DE2-115 / DE10 ảo & Mô phỏng HDL (`de2.rs`, `de2_view.rs`, `hdl.rs`, `sv_sim.rs`)**:
  - Tương tác trực tiếp công tắc (`SW`), nút nhấn (`KEY`), LED đơn, LED 7 đoạn (`HEX`), hỗ trợ chế độ luyện thao tác phần cứng (nguồn, cáp USB-Blaster, Programmer ảo) và theo dõi dự án Quartus (`quartus.rs`).
  - Hỗ trợ mô phỏng SystemVerilog thuần Rust (`sv_sim.rs`) khi không có WSL, hoặc gọi **Verilator** qua **WSL** (`hdl.rs`, `wsl.rs`, `hdl/tools/vl.sh`) để lint, mô phỏng, xuất/đọc dạng sóng `.vcd` (`vcd.rs`) và đồng mô phỏng FPGA + Breadboard (`cosim.rs`).
- **Công cụ dòng lệnh (`orion-cli`)**:
  - Hỗ trợ `lint`, `sim` và đọc tín hiệu từ file `.vcd` (`wave`) ngay trên terminal.

---

## Install

Tải trực tiếp file thực thi cho Windows và mở lên sử dụng ngay (không cần cài đặt):

- 👉 **[Tải Orion cho Windows (`orion.exe`)](https://github.com/vietnguyen097/Orion/raw/main/dist/orion.exe)**

> **Lưu ý:** Sau khi tải về, chỉ cần nhấp đúp vào `orion.exe` để chạy ứng dụng. Nếu Windows SmartScreen hiện cảnh báo, chọn **More info** → **Run anyway**. (Nếu dùng tính năng mô phỏng Verilator qua WSL khi chạy file `.exe` độc lập, cần trỏ biến môi trường `ORION_ROOT` tới thư mục chứa `data/` và `hdl/`).

---

## Cấu trúc dự án

```text
Orion/
├── Cargo.toml                  # Workspace Rust gồm 3 crate: core, app, cli
├── Cargo.lock
├── crates/
│   ├── core/                   # Lõi mô phỏng thuần (không GUI)
│   │   ├── build.rs            # Nhúng sẵn thư viện IC từ data/ic/ khi biên dịch
│   │   └── src/
│   │       ├── lib.rs          # Khai báo các module của lõi
│   │       ├── logic.rs        # Logic 4 mức (0/1/X/Z) + strength
│   │       ├── logic_min.rs    # Rút gọn biểu thức / bảng chân trị
│   │       ├── ic.rs           # Nạp & mô phỏng thư viện IC từ data/ic/
│   │       ├── ic_behav.rs     # Đặc tính vật lý theo họ IC & mô hình hành vi
│   │       ├── breadboard.rs   # Mô hình breadboard 830 lỗ & kết nối dây/chân
│   │       ├── circuit.rs      # Bộ giải mạch trên breadboard
│   │       ├── seq.rs          # Mô phỏng & kiểm tra mạch tuần tự
│   │       ├── uno_sim.rs      # Trình thông dịch Arduino C/C++ thuần Rust
│   │       ├── sv_sim.rs       # Bộ mô phỏng SystemVerilog thuần Rust
│   │       ├── hdl.rs          # Tích hợp Verilator (lint, sim, live) qua WSL
│   │       ├── hdl_lab.rs      # Dữ liệu & kiểm tra bài Lab HDL
│   │       ├── cosim.rs        # Đồng mô phỏng FPGA + Breadboard
│   │       ├── de2.rs          # Mô hình kit DE2 / DE2-115 / DE10 & ánh xạ chân
│   │       ├── quartus.rs      # Đọc dự án Quartus của người dùng
│   │       ├── sim.rs          # Giao tiếp mô phỏng live với driver C++
│   │       ├── vcd.rs          # Đọc file dạng sóng .vcd
│   │       ├── lcd.rs          # Mô hình LCD ký tự
│   │       ├── lab.rs          # Định nghĩa bài Lab & chấm bước lắp mạch
│   │       ├── prelab.rs       # Kiểm tra câu hỏi prelab
│   │       ├── exam.rs         # Sinh & chấm đề thi thử
│   │       └── wsl.rs          # Tìm thư mục gốc repo & gọi wsl.exe
│   │
│   ├── app/                    # Ứng dụng desktop (egui / eframe)
│   │   └── src/
│   │       ├── main.rs         # Cửa sổ chính & vòng lặp ứng dụng
│   │       ├── ui_kit.rs       # Theme, bảng màu, font, hiệu ứng giao diện
│   │       ├── bb.rs           # Không gian Breadboard, Arduino, Module, FPGA
│   │       ├── bb_geo.rs       # Hình học lỗ cắm & rasterize SVG
│   │       ├── bb_guide.rs     # Hỗ trợ kiểm tra nối dây
│   │       ├── de2_view.rs     # Giao diện bo DE2 / DE2-115 / DE10 tương tác
│   │       ├── uno_view.rs     # Giao diện bo Arduino Uno / Nano / Mega
│   │       ├── mod_view.rs     # Giao diện L298N, Động cơ DC, Servo, HC-SR04
│   │       ├── logic_diagram.rs# Vẽ sơ đồ cổng logic minh họa
│   │       ├── verilog_ref.rs  # Cẩm nang tra cứu nhanh cú pháp Verilog
│   │       └── layout_audit.rs # Kiểm tra bố cục UI khi test
│   │
│   └── cli/                    # Công cụ dòng lệnh (orion-cli)
│       └── src/main.rs
│
├── data/
│   ├── boards/                 # Hình học breadboard (breadboard830.json)
│   └── ic/                     # Định nghĩa chân & bảng chân trị các IC (.json)
│
├── assets/
│   ├── breadboard/             # SVG breadboard & IC (kèm ATTRIBUTION.md)
│   ├── de2/                    # Ảnh bo mạch DE2 (kèm ATTRIBUTION.md)
│   ├── fonts/                  # Font BeVietnamPro (giấy phép OFL.txt)
│   └── orion.ico, orion_icon_64.rgba, orion_icon_preview.png
│
└── hdl/                        # Driver C++ & script biên dịch Verilator
    ├── template/test/          # tb_top.cpp, live.cpp
    └── tools/vl.sh             # Script bash chạy Verilator trong WSL
```

---

## Yêu cầu hệ thống

- **Rust** (`cargo` phiên bản hỗ trợ Rust Edition 2021).
- *(Tùy chọn)* **WSL + Verilator** nếu muốn chạy lint/mô phỏng HDL bằng Verilator (khi không có WSL/Verilator, ứng dụng vẫn chạy đầy đủ phần Breadboard, Arduino và bộ mô phỏng SystemVerilog thuần Rust `sv_sim`).

---

## Hướng dẫn chạy & kiểm thử

```powershell
# Chạy ứng dụng desktop (debug)
cargo run -p orion-app

# Chạy ứng dụng desktop (release, tối ưu kích thước & tốc độ)
cargo run --release -p orion-app

# Kiểm tra biên dịch toàn bộ workspace
cargo check --workspace

# Chạy unit test giao diện (không cần WSL)
cargo test -p orion-app

# Chạy toàn bộ test trong workspace
cargo test --workspace -- --test-threads=1
```

### Sử dụng CLI (`orion-cli`)

```powershell
cargo run -p orion-cli -- lint <thu_muc_du_an>
cargo run -p orion-cli -- sim <thu_muc_du_an>
cargo run -p orion-cli -- wave <file.vcd>
```

Có thể thêm cờ `--fixed` trước `<thu_muc_du_an>` để dùng bản trong `<thu_muc_du_an>/fixed/`.

### Biến môi trường hỗ trợ (tùy chọn)

- `ORION_SIZE=1280x800`: cố định kích thước cửa sổ khi khởi động.
- `ORION_ROOT=<đường_dẫn>`: chỉ định thư mục gốc chứa `data/` và `hdl/` khi chạy file `.exe` độc lập.
- `ORION_WSL_DISTRO=<tên_distro>`: chọn distro WSL chạy Verilator.
- `ORION_QPATH=<đường_dẫn>`: nạp sẵn thư mục dự án Quartus khi khởi động.
- `ORION_TAB=<số>`: chọn tab khởi động.

---

## Bản quyền tài nguyên

- Font `BeVietnamPro`: xem [assets/fonts/OFL.txt](assets/fonts/OFL.txt).
- Tài nguyên đồ họa Breadboard & DE2: xem [assets/breadboard/ATTRIBUTION.md](assets/breadboard/ATTRIBUTION.md) và [assets/de2/ATTRIBUTION.md](assets/de2/ATTRIBUTION.md).
