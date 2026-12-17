//! orion: chạy lint / mô phỏng / xem dạng sóng từ dòng lệnh.
//!   orion lint <thư_mục_dự_án>      (như `make lint`)
//!   orion sim  <thư_mục_dự_án>      (như `make sim`, ghi waveform.vcd)
//!   orion wave <file.vcd>           (liệt kê tín hiệu + giá trị cuối)
//! Thêm `--fixed` trước thư mục để dùng bản sửa trong <dự_án>/fixed/.
use std::path::PathBuf;
use orion_core::{hdl, vcd::Vcd, wsl};

fn main() {
    let args: Vec<String> = std::env::args().skip(1).collect();
    let fixed = args.iter().any(|a| a == "--fixed");
    let rest: Vec<&String> = args.iter().filter(|a| *a != "--fixed").collect();
    let code = match rest.as_slice() {
        [c, p] if c.as_str() == "lint" => run_lint(project(p, fixed)),
        [c, p] if c.as_str() == "sim" => run_sim(project(p, fixed)),
        [c, p] if c.as_str() == "wave" => run_wave(p),
        _ => {
            eprintln!("Dùng: orion <lint|sim> [--fixed] <thư_mục_dự_án> | orion wave <file.vcd>");
            2
        }
    };
    std::process::exit(code);
}

fn project(p: &str, fixed: bool) -> PathBuf {
    let path = PathBuf::from(p);
    let path = if path.exists() { path } else { wsl::repo_root().join("hdl").join(p) }; // cho phép gõ "ex01"
    if fixed {
        hdl::stage_fixed(&path).unwrap_or_else(|e| {
            eprintln!("{e}");
            std::process::exit(2)
        })
    } else {
        path
    }
}

fn run_lint(p: PathBuf) -> i32 {
    match hdl::lint(&p) {
        Ok(r) => {
            print!("{}", r.output);
            if r.ok { println!("LINT: không lỗi") }
            if r.ok { 0 } else { 1 }
        }
        Err(e) => {
            eprintln!("{e}");
            2
        }
    }
}

fn run_sim(p: PathBuf) -> i32 {
    match hdl::sim(&p) {
        Ok(r) => {
            print!("{}", r.output);
            match (&r.assertion, r.ok) {
                (Some((f, l, c)), _) => println!("SIM: assertion fail ở {f}:{l}, chu kỳ {c}"),
                (None, true) => println!("SIM: đạt (không assertion nào fail)"),
                (None, false) => println!("SIM: thất bại"),
            }
            if let Some(v) = r.vcd { println!("Dạng sóng: {}", v.display()) }
            if r.ok { 0 } else { 1 }
        }
        Err(e) => {
            eprintln!("{e}");
            2
        }
    }
}

fn run_wave(p: &str) -> i32 {
    let text = match std::fs::read_to_string(p) {
        Ok(t) => t,
        Err(e) => {
            eprintln!("{p}: {e}");
            return 2;
        }
    };
    match Vcd::parse(&text) {
        Ok(v) => {
            println!("{} tín hiệu, thời gian tới {}", v.signals.len(), v.end_time);
            for s in &v.signals {
                println!("{:<40} {:>3} bit  {} lần đổi", s.name, s.width, s.changes.len());
            }
            0
        }
        Err(e) => {
            eprintln!("{e}");
            2
        }
    }
}
