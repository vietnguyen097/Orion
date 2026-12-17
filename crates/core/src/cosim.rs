//! Mô phỏng chung DE2 (SystemVerilog chạy trong Verilator) + mạch trên breadboard qua header GPIO.
//! Mỗi lần ngõ ra GPIO của FPGA đổi mức, mạch ngoài được giải lại (nên LCD bắt được từng xung E, LED nhấp nháy đúng).
use crate::breadboard::{Board, Built};
use crate::de2::BoardKind;
use crate::hdl::{LiveSession, Res};
use crate::ic::IcLib;
use crate::logic::Logic;
use crate::sim::Sim;
use std::path::Path;

pub struct CoSim {
    pub live: LiveSession,
    pub sim: Sim,
    built_gpio: Vec<(u8, u8, usize)>,
    /// Giá trị GPIO của DE10 hoặc GPIO_0 và GPIO_1 của DE2.
    pub gpio_out: [u64; 2],
    pub sw: u64,
    pub key: u64,
    /// số chu kỳ CLOCK_50 đã chạy
    pub cycles: u64,
    pub overflow: bool,
}

impl CoSim {
    /// `project`: thư mục SystemVerilog đã chuẩn bị (có quartus/wrapper.sv và filelist), wrapper có cổng GPIO_0/GPIO_1 (output).
    pub fn new(project: &Path, board: &Board, lib: &IcLib) -> Res<CoSim> {
        let mut live = LiveSession::start(project)?;
        let kind = if live.ports.iter().any(|p| p.name == "GPIO" && !p.is_input) {
            BoardKind::De10
        } else {
            BoardKind::De2
        };
        let built: Built = board.build_for(lib, kind)?;
        live.watch(true)?;
        let key = if live.ports.iter().any(|p| p.name == "KEY") { 0xF } else { 0 };
        let mut c = CoSim { sim: Sim::new(built.circuit.clone(), built.probes.clone()), built_gpio: built.gpio.clone(), live, gpio_out: [0; 2], sw: 0, key, cycles: 0, overflow: false };
        c.push_inputs()?;
        Ok(c)
    }

    fn update_gpio(&mut self, port: &str, value: u64) -> bool {
        match port {
            "GPIO" | "GPIO_0" => self.gpio_out[0] = value,
            "GPIO_1" => self.gpio_out[1] = value,
            _ => return false,
        }
        true
    }

    fn push_inputs(&mut self) -> Res<()> {
        if self.live.ports.iter().any(|p| p.name == "SW") {
            self.live.set("SW", self.sw)?;
        }
        if self.live.ports.iter().any(|p| p.name == "KEY") {
            self.live.set("KEY", self.key)?;
        }
        self.live.eval()?;
        let o = self.live.get()?;
        for (port, value) in o {
            self.update_gpio(&port, value);
        }
        self.apply_gpio();
        self.sim.resolve();
        // bỏ các sự kiện sinh ra do đổi đầu vào (đã áp dụng ở trên)
        let _ = self.live.events()?;
        Ok(())
    }

    fn apply_gpio(&mut self) {
        for &(bank, k, pi) in &self.built_gpio {
            let lv = Logic::from_bool(self.gpio_out[bank as usize] >> k & 1 == 1);
            if let crate::circuit::Part::Gpio { level, .. } = &mut self.sim.circuit.parts[pi] {
                *level = lv;
            }
        }
    }

    pub fn set_sw(&mut self, sw: u64) -> Res<()> {
        self.sw = sw;
        self.push_inputs()
    }

    pub fn set_key(&mut self, key: u64) -> Res<()> {
        self.key = key;
        self.push_inputs()
    }

    /// Chạy `cycles` chu kỳ CLOCK_50; mạch ngoài được giải lại tại từng thay đổi của GPIO.
    pub fn run(&mut self, cycles: u64) -> Res<()> {
        self.live.tick("CLOCK_50", cycles, u64::MAX / 2)?;
        self.cycles += cycles;
        let (evs, over) = self.live.events()?;
        self.overflow |= over;
        // chỉ giải lại khi giá trị GPIO thật sự đổi; nếu quá nhiều sự kiện thì lấy mẫu, luôn giữ sự kiện cuối
        let budget = 3000usize;
        let skip = (evs.len() / budget).max(1);
        let n = evs.len();
        for (i, (half, port, val)) in evs.into_iter().enumerate() {
            if !self.update_gpio(&port, val) { continue; }
            if i % skip == 0 || i + 1 == n {
                self.apply_gpio();
                self.sim.t = half as f64 / 2.0 / 50_000_000.0;
                self.sim.resolve();
            }
        }
        self.apply_gpio();
        self.sim.resolve();
        Ok(())
    }
}
