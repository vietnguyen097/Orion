//! Mô phỏng theo thời gian: máy phát xung đổi mức theo tần số, mạch giải lại ở mỗi cạnh, ghi dạng sóng cho dao động ký.
//! Bỏ qua trễ lan truyền của IC (chu kỳ 1 kHz >> vài chục ns): mọi thay đổi xảy ra tức thời tại cạnh xung.
use crate::circuit::{Circuit, Net, Part, Solution, State};
use std::collections::{HashMap, VecDeque};

#[derive(Debug, Clone, Copy)]
pub struct MeterChannel {
    pub id: u16,
    pub pos: Net,
    pub neg: Net,
    pub scale: f64,
    pub is_current: bool,
}

#[derive(Debug, Clone, Copy, Default)]
pub struct MeterReading {
    pub value: f64,
    pub is_ac: bool,
    pub dc_mean: f64,
    pub ac_rms: f64,
    pub total_rms: f64,
}

#[derive(Debug, Clone, PartialEq)]
struct PwmState {
    freq: f64,
    duty: f64,
    v_high: f64,
    v_low: f64,
    high: bool,
    next_t: f64,
    cycle: u64,
}

#[derive(Debug, Clone)]
pub struct Sim {
    pub circuit: Circuit,
    pub state: State,
    pub sol: Solution,
    pub t: f64,
    /// đầu đo: (kênh, net)
    pub probes: Vec<(u8, Net)>,
    /// dạng sóng: (thời điểm, điện áp từng đầu đo) — giá trị giữ nguyên tới mẫu kế tiếp
    pub trace: Vec<(f64, Vec<f64>)>,
    gens: Vec<usize>,
    next: Vec<f64>,
    n_half: Vec<u64>,
    /// (dạng sóng, trung bình, biên độ) của từng máy phát
    shape: Vec<(u8, f64, f64)>,
    pwms: HashMap<usize, PwmState>,
    v_avg: Vec<f64>,
    led_avg: HashMap<usize, f64>,
    has_caps: bool,
    meter_channels: Vec<MeterChannel>,
    meter_samples: Vec<VecDeque<(f64, f64)>>,
}

const MAX_TRACE: usize = 200_000;
const MAX_METER_SAMPLES: usize = 4096;
/// Số mẫu mỗi chu kỳ cho sóng sin / tam giác.
const SAMPLES: f64 = 64.0;

fn shape(wave: u8, phase: f64) -> f64 {
    let p = phase.rem_euclid(1.0);
    match wave {
        1 => (p * std::f64::consts::TAU).sin(),
        2 => if p < 0.25 { 4.0 * p } else if p < 0.75 { 2.0 - 4.0 * p } else { 4.0 * p - 4.0 },
        _ => 1.0,
    }
}

impl Sim {
    pub fn new(mut circuit: Circuit, probes: Vec<(u8, Net)>) -> Sim {
        let gens: Vec<usize> = circuit.parts.iter().enumerate().filter(|(_, p)| matches!(p, Part::Generator { .. })).map(|(i, _)| i).collect();
        let mut next = vec![];
        let mut shapes = vec![];
        for &i in &gens {
            if let Part::Generator { freq, v_high, v_low, wave, .. } = &mut circuit.parts[i] {
                let (mid, amp) = ((*v_high + *v_low) * 0.5, (*v_high - *v_low) * 0.5);
                shapes.push((*wave, mid, amp));
                if *wave == 0 {
                    next.push(0.5 / freq.max(1e-9));
                } else {
                    let v0 = mid + amp * shape(*wave, 0.0);
                    *v_high = v0;
                    *v_low = v0;
                    next.push(1.0 / (SAMPLES * freq.max(1e-9)));
                }
            }
        }
        let n = gens.len();
        let has_caps = circuit.parts.iter().any(|p| matches!(p, Part::Capacitor { .. }));
        let mut s = Sim {
            circuit,
            state: State::default(),
            sol: Solution::default(),
            t: 0.0,
            probes,
            trace: vec![],
            gens,
            next,
            n_half: vec![1; n],
            shape: shapes,
            pwms: HashMap::new(),
            v_avg: vec![],
            led_avg: HashMap::new(),
            has_caps,
            meter_channels: vec![],
            meter_samples: vec![],
        };
        s.resolve();
        s
    }

    pub fn has_pwm(&self) -> bool {
        !self.pwms.is_empty()
    }

    pub fn has_capacitors(&self) -> bool {
        self.has_caps
    }

    pub fn max_pwm_hz(&self) -> f64 {
        self.pwms.values().map(|p| p.freq).fold(0.0_f64, f64::max)
    }

    pub fn set_meter_channels(&mut self, channels: Vec<MeterChannel>) {
        let n = channels.len();
        self.meter_channels = channels;
        self.meter_samples = vec![VecDeque::new(); n];
    }

    pub fn has_meter_channels(&self) -> bool {
        !self.meter_channels.is_empty()
    }

    pub fn min_active_freq(&self) -> Option<f64> {
        let g_min = self
            .circuit
            .parts
            .iter()
            .filter_map(|p| match p {
                Part::Generator { on: true, freq, .. } if *freq > 0.0 => Some(*freq),
                _ => None,
            })
            .fold(None, |acc: Option<f64>, f| Some(acc.map_or(f, |a| a.min(f))));
        let p_min = self
            .pwms
            .values()
            .filter(|p| p.freq > 0.0)
            .map(|p| p.freq)
            .fold(None, |acc: Option<f64>, f| Some(acc.map_or(f, |a| a.min(f))));
        match (g_min, p_min) {
            (Some(a), Some(b)) => Some(a.min(b)),
            (Some(a), None) => Some(a),
            (None, Some(b)) => Some(b),
            (None, None) => None,
        }
    }

    pub fn meter_reading(&self, id: u16) -> Option<MeterReading> {
        let idx = self.meter_channels.iter().position(|c| c.id == id)?;
        let ch = self.meter_channels[idx];
        let inst = if !self.sol.floating.get(ch.pos).copied().unwrap_or(true)
            && !self.sol.floating.get(ch.neg).copied().unwrap_or(true)
        {
            (self.sol.v[ch.pos] - self.sol.v[ch.neg]) * ch.scale
        } else {
            0.0
        };
        let samples = &self.meter_samples[idx];
        if samples.is_empty() {
            return Some(MeterReading {
                value: inst,
                is_ac: false,
                dc_mean: inst,
                ac_rms: 0.0,
                total_rms: inst.abs(),
            });
        }
        let max_span = self
            .min_active_freq()
            .map(|f| (2.5 / f.max(1e-3)).clamp(0.25, 4.0))
            .unwrap_or(0.25);
        let mut span = 0.0_f64;
        let mut win_start = samples.len();
        let mut count = 0usize;
        for i in (0..samples.len()).rev() {
            span += samples[i].0;
            win_start = i;
            count += 1;
            if span >= max_span && count >= 128 {
                break;
            }
        }
        let mut min_v = f64::INFINITY;
        let mut max_v = f64::NEG_INFINITY;
        let mut sum_v = 0.0_f64;
        let mut sum_dt = 0.0_f64;
        for i in win_start..samples.len() {
            let (dt, v) = samples[i];
            min_v = min_v.min(v);
            max_v = max_v.max(v);
            sum_v += v * dt;
            sum_dt += dt;
        }
        let floor = if ch.is_current { 1e-5 } else { 2e-3 };
        if sum_dt <= 1e-15 || (max_v - min_v) <= floor {
            return Some(MeterReading {
                value: inst,
                is_ac: false,
                dc_mean: inst,
                ac_rms: 0.0,
                total_rms: inst.abs(),
            });
        }
        let rough_mean = sum_v / sum_dt;
        let mut crossings: Vec<usize> = Vec::with_capacity(5);
        for k in ((win_start + 1)..samples.len()).rev() {
            if samples[k - 1].1 <= rough_mean && samples[k].1 > rough_mean {
                crossings.push(k);
                if crossings.len() >= 5 {
                    break;
                }
            }
        }
        if crossings.len() >= 2 {
            let end_idx = crossings[0];
            let start_idx = *crossings.last().unwrap();
            let mut cyc_dt = 0.0_f64;
            let mut cyc_v = 0.0_f64;
            let mut cyc_v2 = 0.0_f64;
            for i in start_idx..end_idx {
                let (dt, v) = samples[i];
                cyc_dt += dt;
                cyc_v += v * dt;
                cyc_v2 += v * v * dt;
            }
            if cyc_dt > 1e-15 {
                let mean = cyc_v / cyc_dt;
                let total_rms = (cyc_v2 / cyc_dt).max(0.0).sqrt();
                let ac_rms = (total_rms * total_rms - mean * mean).max(0.0).sqrt();
                let is_ac = ac_rms > floor && ac_rms >= 0.05 * total_rms;
                return Some(MeterReading {
                    value: if is_ac { total_rms } else { mean },
                    is_ac,
                    dc_mean: mean,
                    ac_rms,
                    total_rms,
                });
            }
        }
        Some(MeterReading {
            value: inst,
            is_ac: false,
            dc_mean: inst,
            ac_rms: 0.0,
            total_rms: inst.abs(),
        })
    }

    pub fn net_avg_v(&self, net: Net) -> f64 {
        if !self.pwms.is_empty() {
            if let Some(&v) = self.v_avg.get(net) {
                return v;
            }
        }
        self.sol.v.get(net).copied().unwrap_or(0.0)
    }

    pub fn apply_avg_to_sol(&self, sol: &mut Solution) {
        if self.pwms.is_empty() || self.led_avg.is_empty() {
            return;
        }
        for (&idx, &br) in &self.led_avg {
            if let Some(l) = sol.led.get_mut(&idx) {
                l.brightness = br;
            }
        }
    }

    /// Đặt hoặc tắt nguồn xung PWM trên một `Part::Driver`. Trả về `true` nếu trạng thái thay đổi.
    pub fn set_pwm(&mut self, part: usize, spec: Option<(f64, f64, f64, f64)>) -> bool {
        match spec {
            None => {
                self.pwms.remove(&part).is_some()
            }
            Some((freq, duty, v_high, v_low)) => {
                let freq = freq.max(1e-3);
                let duty = duty.clamp(0.0, 1.0);
                if let Some(cur) = self.pwms.get(&part) {
                    if (cur.freq - freq).abs() < 1e-6
                        && (cur.duty - duty).abs() < 1e-6
                        && (cur.v_high - v_high).abs() < 1e-6
                        && (cur.v_low - v_low).abs() < 1e-6
                    {
                        return false;
                    }
                }
                let cycle = (self.t * freq).floor().max(0.0) as u64;
                let phase = (self.t * freq) - cycle as f64;
                let high = phase < duty;
                let next_t = if high {
                    (cycle as f64 + duty) / freq
                } else {
                    (cycle as f64 + 1.0) / freq
                };
                if let Some(Part::Driver { volts, .. }) = self.circuit.parts.get_mut(part) {
                    *volts = Some(if high { v_high } else { v_low });
                }
                self.pwms.insert(part, PwmState { freq, duty, v_high, v_low, high, next_t, cycle });
                true
            }
        }
    }
    /// Giải lại mạch ở thời điểm hiện tại (sau khi đổi công tắc...), giữ nguyên trạng thái flip-flop, và ghi một mẫu.
    pub fn resolve(&mut self) {
        self.resolve_dt(if self.has_caps { 1e-7 } else { 0.0 });
    }

    fn resolve_dt(&mut self, dt: f64) {
        self.sol = self.circuit.solve_dt(&mut self.state, dt);
        let v = self.probes.iter().map(|(_, n)| self.sol.v[*n]).collect();
        self.trace.push((self.t, v));
        if self.trace.len() > MAX_TRACE {
            self.trace.drain(0..MAX_TRACE / 4);
        }
    }

    pub fn set_switch(&mut self, part: usize, closed: bool) {
        if let Part::Switch { closed: c, .. } = &mut self.circuit.parts[part] {
            *c = closed;
        }
    }

    /// Thời điểm cạnh kế tiếp của máy phát hoặc PWM (nếu có).
    pub fn next_edge(&self) -> Option<f64> {
        let g = self.next.iter().cloned().fold(None, |a: Option<f64>, x| Some(a.map_or(x, |y| y.min(x))));
        let p = self.pwms.values().map(|p| p.next_t).fold(None, |a: Option<f64>, x| Some(a.map_or(x, |y| y.min(x))));
        match (g, p) {
            (Some(a), Some(b)) => Some(a.min(b)),
            (Some(a), None) => Some(a),
            (None, Some(b)) => Some(b),
            (None, None) => None,
        }
        .filter(|x| x.is_finite())
    }

    /// Chạy tới thời điểm t_end: tại mỗi cạnh của máy phát/PWM, đổi mức và giải lại mạch.
    pub fn step_to(&mut self, t_end: f64) {
        let t_start = self.t;
        let mut v_acc = vec![0.0_f64; self.sol.v.len()];
        let mut led_acc: HashMap<usize, f64> = HashMap::new();
        let mut dt_acc = 0.0_f64;
        fn accum(
            sol: &Solution,
            dt: f64,
            v_acc: &mut Vec<f64>,
            led_acc: &mut HashMap<usize, f64>,
            dt_acc: &mut f64,
            meter_channels: &[MeterChannel],
            meter_samples: &mut [VecDeque<(f64, f64)>],
        ) {
            if dt <= 0.0 {
                return;
            }
            if v_acc.len() != sol.v.len() {
                v_acc.resize(sol.v.len(), 0.0);
            }
            for (i, &val) in sol.v.iter().enumerate() {
                v_acc[i] += val * dt;
            }
            for (&idx, l) in &sol.led {
                *led_acc.entry(idx).or_insert(0.0) += l.brightness * dt;
            }
            if dt > 1e-15 {
                for (idx, ch) in meter_channels.iter().enumerate() {
                    let val = if !sol.floating.get(ch.pos).copied().unwrap_or(true)
                        && !sol.floating.get(ch.neg).copied().unwrap_or(true)
                    {
                        (sol.v[ch.pos] - sol.v[ch.neg]) * ch.scale
                    } else {
                        0.0
                    };
                    if let Some(q) = meter_samples.get_mut(idx) {
                        q.push_back((dt, val));
                        if q.len() > MAX_METER_SAMPLES {
                            q.pop_front();
                        }
                    }
                }
            }
            *dt_acc += dt;
        }

        while let Some(te) = self.next_edge() {
            if te > t_end {
                break;
            }
            if self.has_caps && te > self.t + 1e-12 {
                let span = te - self.t;
                let n_sub = if span < 1e-7 { 1 } else { (span / 5e-4).ceil().clamp(16.0, 64.0) as usize };
                let dt = span / n_sub as f64;
                for k in 0..n_sub {
                    self.t = if k + 1 == n_sub { te } else { self.t + dt };
                    self.resolve_dt(dt);
                    accum(&self.sol, dt, &mut v_acc, &mut led_acc, &mut dt_acc, &self.meter_channels, &mut self.meter_samples);
                }
            } else {
                accum(&self.sol, te - self.t, &mut v_acc, &mut led_acc, &mut dt_acc, &self.meter_channels, &mut self.meter_samples);
                let has_square = self.shape.iter().any(|(w, _, _)| *w == 0) || !self.pwms.is_empty();
                if has_square && self.trace.last().is_some_and(|(lt, _)| *lt < te) {
                    let v = self.probes.iter().map(|(_, n)| self.sol.v[*n]).collect();
                    self.trace.push((te, v));
                }
                self.t = te;
            }
            for k in 0..self.gens.len() {
                if self.next[k] <= te + 1e-15 {
                    let (wave, mid, amp) = self.shape[k];
                    if let Part::Generator { high, freq, v_high, v_low, .. } = &mut self.circuit.parts[self.gens[k]] {
                        self.n_half[k] += 1;
                        if wave == 0 {
                            *high = !*high;
                            self.next[k] = self.n_half[k] as f64 * 0.5 / freq.max(1e-9);
                        } else {
                            let val = mid + amp * shape(wave, te * *freq);
                            *v_high = val;
                            *v_low = val;
                            self.next[k] = self.n_half[k] as f64 / (SAMPLES * freq.max(1e-9));
                        }
                    }
                }
            }
            for (&part_idx, pwm) in &mut self.pwms {
                if pwm.next_t <= te + 1e-15 {
                    pwm.high = !pwm.high;
                    if pwm.high {
                        pwm.cycle += 1;
                        pwm.next_t = (pwm.cycle as f64 + pwm.duty) / pwm.freq;
                    } else {
                        pwm.next_t = (pwm.cycle as f64 + 1.0) / pwm.freq;
                    }
                    if let Some(Part::Driver { volts, .. }) = self.circuit.parts.get_mut(part_idx) {
                        *volts = Some(if pwm.high { pwm.v_high } else { pwm.v_low });
                    }
                }
            }
            self.resolve();
        }
        if self.has_caps && t_end > self.t + 1e-12 {
            let span = t_end - self.t;
            let n_sub = if span < 1e-7 { 1 } else { (span / 5e-4).ceil().clamp(16.0, 64.0) as usize };
            let dt = span / n_sub as f64;
            for k in 0..n_sub {
                self.t = if k + 1 == n_sub { t_end } else { self.t + dt };
                self.resolve_dt(dt);
                accum(&self.sol, dt, &mut v_acc, &mut led_acc, &mut dt_acc, &self.meter_channels, &mut self.meter_samples);
            }
        } else {
            accum(&self.sol, t_end - self.t, &mut v_acc, &mut led_acc, &mut dt_acc, &self.meter_channels, &mut self.meter_samples);
            self.t = t_end;
        }
        if dt_acc > 1e-12 && t_end > t_start {
            self.v_avg = v_acc.into_iter().map(|x| x / dt_acc).collect();
            self.led_avg = led_acc.into_iter().map(|(k, v)| (k, v / dt_acc)).collect();
        }
        if self.shape.iter().all(|(w, _, _)| *w == 0) {
            let v = self.probes.iter().map(|(_, n)| self.sol.v[*n]).collect();
            self.trace.push((self.t, v));
        }
    }

    /// Chạy nhanh để dao động ký có sẵn dạng sóng trong cửa sổ `window` giây (giới hạn số cạnh để không treo máy).
    pub fn warm_up(&mut self, window: f64, max_edges: f64) {
        if let Some(first) = self.next_edge() {
            let dt_edge = (first - self.t).max(1e-6);
            let target = self.t + window.min(dt_edge * max_edges);
            if target > self.t {
                self.step_to(target);
            }
        }
    }

    /// Chạy `n` nửa chu kỳ của máy phát đầu tiên (n=1 -> tới cạnh kế tiếp).
    pub fn step_edges(&mut self, n: usize) {
        for _ in 0..n {
            if let Some(te) = self.next_edge() {
                self.step_to(te);
            }
        }
    }

    pub fn generator_high(&self) -> Option<bool> {
        self.gens.first().and_then(|&i| if let Part::Generator { high, .. } = self.circuit.parts[i] { Some(high) } else { None })
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn meter_reading_dc_and_true_rms() {
        // Pure DC (+5 V and -5 V)
        let c_dc = Circuit {
            n_nets: 2,
            parts: vec![Part::Supply { plus: 1, minus: 0, volts: 5.0, on: true }],
        };
        let mut sim_dc = Sim::new(c_dc, vec![]);
        sim_dc.set_meter_channels(vec![
            MeterChannel { id: 0, pos: 1, neg: 0, scale: 1.0, is_current: false },
            MeterChannel { id: 1, pos: 0, neg: 1, scale: 1.0, is_current: false },
        ]);
        sim_dc.step_to(0.05);
        let r_pos = sim_dc.meter_reading(0).unwrap();
        let r_neg = sim_dc.meter_reading(1).unwrap();
        assert!(!r_pos.is_ac);
        assert!((r_pos.value - 5.0).abs() < 1e-6);
        assert!(!r_neg.is_ac);
        assert!((r_neg.value + 5.0).abs() < 1e-6);

        // AC Sine 10 Vpp (±5 V) at 50 Hz and 1000 Hz -> True RMS = 5 / sqrt(2) ≈ 3.5355 V
        for freq in [50.0, 1000.0] {
            let c_sin = Circuit {
                n_nets: 2,
                parts: vec![Part::Generator {
                    out: 1, gnd: 0, freq, v_high: 5.0, v_low: -5.0, high: false, on: true, wave: 1,
                }],
            };
            let mut sim_sin = Sim::new(c_sin, vec![]);
            sim_sin.set_meter_channels(vec![MeterChannel { id: 0, pos: 1, neg: 0, scale: 1.0, is_current: false }]);
            sim_sin.step_to(6.0 / freq);
            let r_sin = sim_sin.meter_reading(0).unwrap();
            assert!(r_sin.is_ac, "freq={freq}");
            assert!((r_sin.value - 5.0 / std::f64::consts::SQRT_2).abs() < 0.02, "freq={freq} val={}", r_sin.value);
        }

        // AC Square 10 Vpp (±5 V) at 1000 Hz -> True RMS = 5.0 V
        let c_sq = Circuit {
            n_nets: 2,
            parts: vec![Part::Generator {
                out: 1, gnd: 0, freq: 1000.0, v_high: 5.0, v_low: -5.0, high: false, on: true, wave: 0,
            }],
        };
        let mut sim_sq = Sim::new(c_sq, vec![]);
        sim_sq.set_meter_channels(vec![MeterChannel { id: 0, pos: 1, neg: 0, scale: 1.0, is_current: false }]);
        sim_sq.step_to(0.01);
        let r_sq = sim_sq.meter_reading(0).unwrap();
        assert!(r_sq.is_ac);
        assert!((r_sq.value - 5.0).abs() < 0.02, "val={}", r_sq.value);

        // AC Triangle 10 Vpp (±5 V) at 1000 Hz -> True RMS = 5 / sqrt(3) ≈ 2.8868 V
        let c_tri = Circuit {
            n_nets: 2,
            parts: vec![Part::Generator {
                out: 1, gnd: 0, freq: 1000.0, v_high: 5.0, v_low: -5.0, high: false, on: true, wave: 2,
            }],
        };
        let mut sim_tri = Sim::new(c_tri, vec![]);
        sim_tri.set_meter_channels(vec![MeterChannel { id: 0, pos: 1, neg: 0, scale: 1.0, is_current: false }]);
        sim_tri.step_to(0.01);
        let r_tri = sim_tri.meter_reading(0).unwrap();
        assert!(r_tri.is_ac);
        assert!((r_tri.value - 5.0 / 3.0_f64.sqrt()).abs() < 0.02, "val={}", r_tri.value);

        // Unipolar Square 0..5 V -> True RMS = sqrt((0 + 25)/2) ≈ 3.5355 V
        let c_uni = Circuit {
            n_nets: 2,
            parts: vec![Part::Generator {
                out: 1, gnd: 0, freq: 1000.0, v_high: 5.0, v_low: 0.0, high: false, on: true, wave: 0,
            }],
        };
        let mut sim_uni = Sim::new(c_uni, vec![]);
        sim_uni.set_meter_channels(vec![MeterChannel { id: 0, pos: 1, neg: 0, scale: 1.0, is_current: false }]);
        sim_uni.step_to(0.01);
        let r_uni = sim_uni.meter_reading(0).unwrap();
        assert!(r_uni.is_ac);
        assert!((r_uni.value - 5.0 / std::f64::consts::SQRT_2).abs() < 0.02, "val={}", r_uni.value);

        // DC and AC current through 0.01 Ohm shunt + 1 kOhm load
        let c_idc = Circuit {
            n_nets: 3,
            parts: vec![
                Part::Supply { plus: 1, minus: 0, volts: 5.0, on: true },
                Part::Resistor { a: 1, b: 2, ohms: 1000.0 },
                Part::Resistor { a: 2, b: 0, ohms: 0.01 },
            ],
        };
        let mut sim_idc = Sim::new(c_idc, vec![]);
        sim_idc.set_meter_channels(vec![MeterChannel { id: 1, pos: 2, neg: 0, scale: 100.0, is_current: true }]);
        sim_idc.step_to(0.01);
        let r_idc = sim_idc.meter_reading(1).unwrap();
        assert!(!r_idc.is_ac);
        assert!((r_idc.value - 0.005).abs() < 1e-4, "idc={}", r_idc.value);

        let c_iac = Circuit {
            n_nets: 3,
            parts: vec![
                Part::Generator { out: 1, gnd: 0, freq: 1000.0, v_high: 5.0, v_low: -5.0, high: false, on: true, wave: 1 },
                Part::Resistor { a: 1, b: 2, ohms: 1000.0 },
                Part::Resistor { a: 2, b: 0, ohms: 0.01 },
            ],
        };
        let mut sim_iac = Sim::new(c_iac, vec![]);
        sim_iac.set_meter_channels(vec![MeterChannel { id: 1, pos: 2, neg: 0, scale: 100.0, is_current: true }]);
        sim_iac.step_to(0.01);
        let r_iac = sim_iac.meter_reading(1).unwrap();
        assert!(r_iac.is_ac);
        assert!((r_iac.value - 0.005 / std::f64::consts::SQRT_2).abs() < 1e-4, "iac={}", r_iac.value);
    }
}
