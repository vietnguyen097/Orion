//! Định nghĩa IC từ file JSON trong data/ic (thêm IC mới = thêm file, không sửa code).
use crate::logic::{Expr, Logic};
use serde::{Deserialize, Serialize};
use std::collections::BTreeMap;
use std::path::Path;

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum PinKind {
    In,
    Out,
    OutOc,  // open-collector: chỉ kéo xuống thấp, mức 1 = thả (Z)
    Out3s,  // 3 trạng thái, có biểu thức enable
    IoOc,   // vừa vào vừa ra open-collector (BI/RBO của 74LS47)
    Analog, // chân tương tự / công suất / nguồn phụ (555, 741, 4N35, ổn áp, L293D...)
    Nc,     // không nối bên trong
    Vcc,
    Gnd,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct PinDef {
    pub n: usize,
    pub name: String,
    pub kind: PinKind,
    /// Datasheet cho phép để hở (hiểu là mức cao), vd RBI của 74LS47.
    #[serde(default)]
    pub open_ok: bool,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct DffUnit {
    pub d: String,
    pub clk: String,
    pub pre: String,
    pub clr: String,
    pub q: String,
    pub qn: String,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct SeqDef {
    #[serde(rename = "type")]
    pub kind: String,
    pub units: Vec<DffUnit>,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct IcDef {
    pub name: String,
    #[serde(default)]
    pub category: String,
    pub title: String,
    pub package: String,
    pub family: String,
    pub verified: bool,
    pub source: String,
    pub pins: Vec<PinDef>,
    /// ngõ ra -> biểu thức giá trị
    #[serde(default)]
    pub comb: BTreeMap<String, String>,
    /// ngõ ra 3 trạng thái -> biểu thức enable (1 = đang lái)
    #[serde(default)]
    pub enable: BTreeMap<String, String>,
    #[serde(default)]
    pub seq: Option<SeqDef>,
    /// Ngõ vào Schmitt Trigger (có độ trễ ngưỡng VT+ / VT- chống nhiễu, vd 74HC14, 74HC132).
    #[serde(default)]
    pub schmitt: bool,
    /// Tên mô hình hành vi đặc biệt (cho IC tuần tự phức tạp, I2C, tương tự, ổn áp, cầu H...).
    #[serde(default)]
    pub behavior: Option<String>,
}

/// IC đã biên dịch biểu thức, sẵn sàng tính.
#[derive(Debug, Clone)]
pub struct Ic {
    pub def: IcDef,
    pub comb: Vec<(String, Expr)>,
    pub enable: BTreeMap<String, Expr>,
}

impl Ic {
    pub fn compile(def: IcDef) -> Result<Ic, String> {
        let mut comb = vec![];
        for (k, v) in &def.comb {
            comb.push((k.clone(), Expr::parse(v).map_err(|e| format!("{}.{k}: {e}", def.name))?));
        }
        let mut enable = BTreeMap::new();
        for (k, v) in &def.enable {
            enable.insert(k.clone(), Expr::parse(v).map_err(|e| format!("{}.{k} enable: {e}", def.name))?);
        }
        let ic = Ic { def, comb, enable };
        ic.validate()?;
        Ok(ic)
    }

    pub fn n_pins(&self) -> usize {
        self.def.pins.len()
    }
    pub fn pin(&self, name: &str) -> Option<&PinDef> {
        self.def.pins.iter().find(|p| p.name == name)
    }
    pub fn pin_by_n(&self, n: usize) -> Option<&PinDef> {
        self.def.pins.iter().find(|p| p.n == n)
    }

    /// Kiểm tra dữ liệu: đủ chân 1..N không trùng, có VCC/GND, biểu thức chỉ dùng tên chân có thật.
    pub fn validate(&self) -> Result<(), String> {
        let n = self.def.pins.len();
        for i in 1..=n {
            if self.def.pins.iter().filter(|p| p.n == i).count() != 1 {
                return Err(format!("{}: chân {i} thiếu hoặc trùng", self.def.name));
            }
        }
        let allow_custom_power = matches!(
            self.def.behavior.as_deref(),
            Some("opto_4n35" | "reg_7805" | "reg_1117" | "reg_1117_33" | "reg_1117_50" | "opamp_741" | "hbridge_l293d")
        );
        if !allow_custom_power {
            for k in [PinKind::Vcc, PinKind::Gnd] {
                if self.def.pins.iter().filter(|p| p.kind == k).count() != 1 {
                    return Err(format!("{}: cần đúng 1 chân {k:?}", self.def.name));
                }
            }
        }
        let mut vars = vec![];
        for (out, e) in &self.comb {
            match self.pin(out) {
                Some(p) if matches!(p.kind, PinKind::Out | PinKind::OutOc | PinKind::Out3s | PinKind::IoOc) => {}
                _ => return Err(format!("{}: '{out}' không phải chân ngõ ra", self.def.name)),
            }
            e.vars(&mut vars);
        }
        for e in self.enable.values() {
            e.vars(&mut vars);
        }
        for v in vars {
            if self.pin(&v).is_none() {
                return Err(format!("{}: biểu thức dùng tên lạ '{v}'", self.def.name));
            }
        }
        Ok(())
    }

    /// Tính mọi ngõ ra tổ hợp từ mức các chân (hàm `get` trả mức của chân theo tên).
    /// Trả về (tên chân, mức *logic* của chân, có đang lái không).
    pub fn eval_comb(&self, get: &dyn Fn(&str) -> Logic) -> Vec<(String, Logic, bool)> {
        let mut out = vec![];
        for (name, e) in &self.comb {
            let v = e.eval(get);
            match self.enable.get(name).map(|en| en.eval(get)) {
                None | Some(Logic::L1) => out.push((name.clone(), v, true)),
                Some(Logic::L0) => out.push((name.clone(), v, false)), // 3 trạng thái: thả (Z)
                Some(_) => out.push((name.clone(), Logic::X, true)),   // enable không xác định: lái ở mức X
            }
        }
        out
    }
}

/// Thư viện IC nạp từ thư mục data/ic.
#[derive(Debug, Default, Clone)]
pub struct IcLib {
    pub ics: BTreeMap<String, std::sync::Arc<Ic>>,
}

include!(concat!(env!("OUT_DIR"), "/embedded_ics.rs"));

impl IcLib {
    pub fn load_dir(dir: &Path) -> Result<IcLib, String> {
        let mut lib = IcLib::default();
        let rd = std::fs::read_dir(dir).map_err(|e| format!("{}: {e}", dir.display()))?;
        let mut files: Vec<_> = rd.flatten().map(|e| e.path()).filter(|p| p.extension().map(|x| x == "json").unwrap_or(false)).collect();
        files.sort();
        for f in files {
            let txt = std::fs::read_to_string(&f).map_err(|e| format!("{}: {e}", f.display()))?;
            let def: IcDef = serde_json::from_str(&txt).map_err(|e| format!("{}: {e}", f.display()))?;
            let ic = Ic::compile(def)?;
            lib.ics.insert(ic.def.name.clone(), std::sync::Arc::new(ic));
        }
        Ok(lib)
    }
    pub fn load_embedded() -> Result<IcLib, String> {
        let mut lib = IcLib::default();
        for &(name, txt) in EMBEDDED_ICS {
            let def: IcDef = serde_json::from_str(txt).map_err(|e| format!("{name}: {e}"))?;
            let ic = Ic::compile(def)?;
            lib.ics.insert(ic.def.name.clone(), std::sync::Arc::new(ic));
        }
        Ok(lib)
    }
    pub fn load_default() -> Result<IcLib, String> {
        let dir = crate::wsl::repo_root().join("data/ic");
        if let Ok(lib) = Self::load_dir(&dir) {
            if !lib.ics.is_empty() {
                return Ok(lib);
            }
        }
        Self::load_embedded()
    }
    pub fn get(&self, name: &str) -> Option<std::sync::Arc<Ic>> {
        self.ics.get(name).cloned()
    }
}
