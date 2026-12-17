//! Mô phỏng theo thời gian: máy phát xung đổi mức theo tần số, mạch giải lại ở mỗi cạnh, ghi dạng sóng cho dao động ký.
//! Bỏ qua trễ lan truyền của IC (chu kỳ 1 kHz >> vài chục ns): mọi thay đổi xảy ra tức thời tại cạnh xung.
use crate::circuit::{Circuit, Net, Part, Solution, State};
use std::collections::HashMap;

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
}

const MAX_TRACE: usize = 200_000;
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
        let accum = |sol: &Solution, dt: f64, v_acc: &mut Vec<f64>, led_acc: &mut HashMap<usize, f64>, dt_acc: &mut f64| {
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
            *dt_acc += dt;
        };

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
                    accum(&self.sol, dt, &mut v_acc, &mut led_acc, &mut dt_acc);
                }
            } else {
                accum(&self.sol, te - self.t, &mut v_acc, &mut led_acc, &mut dt_acc);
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
                accum(&self.sol, dt, &mut v_acc, &mut led_acc, &mut dt_acc);
            }
        } else {
            accum(&self.sol, t_end - self.t, &mut v_acc, &mut led_acc, &mut dt_acc);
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
