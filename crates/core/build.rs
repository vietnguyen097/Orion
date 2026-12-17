use std::env;
use std::fs;
use std::path::PathBuf;

fn main() {
    let manifest_dir = PathBuf::from(env::var("CARGO_MANIFEST_DIR").unwrap());
    let ic_dir = manifest_dir.join("../../data/ic");
    println!("cargo:rerun-if-changed={}", ic_dir.display());

    let mut files = Vec::new();
    if let Ok(rd) = fs::read_dir(&ic_dir) {
        for entry in rd.flatten() {
            let p = entry.path();
            if p.extension().and_then(|s| s.to_str()) == Some("json") {
                println!("cargo:rerun-if-changed={}", p.display());
                files.push(p);
            }
        }
    }
    files.sort();

    let mut out = String::from("pub(crate) const EMBEDDED_ICS: &[(&str, &str)] = &[\n");
    for p in files {
        let name = p.file_name().unwrap().to_string_lossy().into_owned();
        let abs = p.canonicalize().unwrap_or(p);
        let s = abs.to_string_lossy().replace('\\', "/");
        let clean = s.strip_prefix("//?/").unwrap_or(&s);
        out.push_str(&format!("    ({name:?}, include_str!({clean:?})),\n"));
    }
    out.push_str("];\n");

    let out_dir = PathBuf::from(env::var("OUT_DIR").unwrap());
    fs::write(out_dir.join("embedded_ics.rs"), out).unwrap();
}
