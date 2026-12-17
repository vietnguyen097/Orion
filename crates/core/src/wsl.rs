//! Gọi lệnh trong WSL (Ubuntu) và đổi đường dẫn Windows -> /mnt/<ổ>/...
use std::path::{Path, PathBuf};
use std::process::Command;

/// Đổi `D:\Orion\hdl\ex01` thành `/mnt/d/Orion/hdl/ex01`. Chỉ hỗ trợ đường dẫn có ổ đĩa.
pub fn to_wsl_path(p: &Path) -> String {
    let s = p.to_string_lossy().replace('\\', "/");
    let s = s.strip_prefix("//?/").unwrap_or(&s).to_string(); // bỏ tiền tố \?\ của canonicalize
    let b = s.as_bytes();
    if b.len() >= 2 && b[1] == b':' {
        format!("/mnt/{}{}", (b[0] as char).to_ascii_lowercase(), &s[2..])
    } else {
        s
    }
}

fn strip_verbatim(p: PathBuf) -> PathBuf {
    let s = p.to_string_lossy().to_string();
    PathBuf::from(s.strip_prefix(r"\\?\").unwrap_or(&s).to_string())
}

/// Thư mục gốc dự án (chứa data/ và hdl/tools): biến môi trường ORION_ROOT, nếu không thì suy từ vị trí exe, thư mục làm việc hoặc lúc biên dịch.
pub fn repo_root() -> PathBuf {
    if let Ok(r) = std::env::var("ORION_ROOT") {
        return PathBuf::from(r);
    }
    // bản đóng gói: thư mục chứa exe có data/ bên cạnh
    if let Ok(exe) = std::env::current_exe() {
        if let Some(dir) = exe.parent() {
            if dir.join("data").is_dir() {
                return strip_verbatim(dir.to_path_buf());
            }
        }
    }
    if let Ok(cwd) = std::env::current_dir() {
        if cwd.join("data").is_dir() {
            return strip_verbatim(cwd);
        }
    }
    if let Ok(p) = Path::new(env!("CARGO_MANIFEST_DIR")).join("../..").canonicalize() {
        if p.join("data").is_dir() {
            return strip_verbatim(p);
        }
    }
    PathBuf::from(".")
}

/// Lệnh `wsl.exe [-d distro] -- bash <script> ...` (distro lấy từ ORION_WSL_DISTRO, mặc định = distro mặc định).
pub fn bash_script(script_args: &[String]) -> Command {
    let mut c = Command::new("wsl.exe");
    if let Ok(d) = std::env::var("ORION_WSL_DISTRO") {
        c.args(["-d", &d]);
    }
    c.arg("--").arg("bash").arg(to_wsl_path(&repo_root().join("hdl/tools/vl.sh")));
    c.args(script_args);
    #[cfg(windows)]
    {
        use std::os::windows::process::CommandExt;
        c.creation_flags(0x0800_0000); // CREATE_NO_WINDOW: không bật cửa sổ console khi chạy từ app GUI
    }
    c
}

/// WSL có chạy được không (dùng để bỏ qua test khi máy khác).
pub fn available() -> bool {
    Command::new("wsl.exe").args(["--", "true"]).output().map(|o| o.status.success()).unwrap_or(false)
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn path_conversion() {
        assert_eq!(to_wsl_path(Path::new(r"D:\Orion\hdl\ex01")), "/mnt/d/Orion/hdl/ex01");
        assert_eq!(to_wsl_path(Path::new(r"\\?\C:\Users\x")), "/mnt/c/Users/x");
    }
}
