//! Đặc tính vật lý theo họ IC (74LS, 74HC, CMOS, Analog) và mô hình hành vi cho IC chức năng / tương tự / công suất.
use crate::ic::Ic;
use crate::logic::Logic::{self, *};

/// Thông số điện của một họ IC.
#[derive(Debug, Clone, Copy)]
pub struct FamilySpec {
    pub vcc_min: f64,
    pub vil_frac: Option<f64>, // None = cố định theo TTL (0.8 V / 2.0 V)
    pub vih_frac: Option<f64>,
    pub vt_neg_frac: f64,      // dùng khi schmitt = true
    pub vt_pos_frac: f64,      // dùng khi schmitt = true
    pub voh_drop: f64,         // VOH = (VCC - voh_drop) nếu rail_to_rail, else fixed_voh
    pub fixed_voh: Option<f64>,
    pub r_high: f64,
    pub vol: f64,
    pub r_low: f64,
    pub r_oc: f64,
    pub sink_limit: f64,
    pub oc_sink_limit: f64,
    pub source_limit: f64,
}

impl FamilySpec {
    pub fn of(family: &str, schmitt: bool) -> Self {
        match family {
            "HC" => Self {
                vcc_min: 2.0,
                vil_frac: Some(0.30),
                vih_frac: Some(0.70),
                vt_neg_frac: if schmitt { 0.38 } else { 0.30 },
                vt_pos_frac: if schmitt { 0.58 } else { 0.70 },
                voh_drop: 0.0,
                fixed_voh: None,
                r_high: 45.0,
                vol: 0.0,
                r_low: 45.0,
                r_oc: 30.0,
                sink_limit: 0.025,
                oc_sink_limit: 0.025,
                source_limit: 0.025,
            },
            "CMOS" => Self {
                vcc_min: 3.0,
                vil_frac: Some(0.30),
                vih_frac: Some(0.70),
                vt_neg_frac: 0.30,
                vt_pos_frac: 0.70,
                voh_drop: 0.6, // CD4511 BJT emitter-follower
                fixed_voh: None,
                r_high: 80.0,
                vol: 0.0,
                r_low: 60.0,
                r_oc: 40.0,
                sink_limit: 0.025,
                oc_sink_limit: 0.025,
                source_limit: 0.025,
            },
            "COMP" => Self {
                vcc_min: 2.0,
                vil_frac: Some(0.30),
                vih_frac: Some(0.70),
                vt_neg_frac: 0.30,
                vt_pos_frac: 0.70,
                voh_drop: 0.0,
                fixed_voh: None,
                r_high: 45.0,
                vol: 0.0,
                r_low: 30.0,
                r_oc: 30.0,
                sink_limit: 0.016,
                oc_sink_limit: 0.016,
                source_limit: 0.016,
            },
            "TIMER" => Self {
                vcc_min: 4.5,
                vil_frac: None,
                vih_frac: None,
                vt_neg_frac: 0.33,
                vt_pos_frac: 0.67,
                voh_drop: 1.3,
                fixed_voh: None,
                r_high: 50.0,
                vol: 0.1,
                r_low: 15.0,
                r_oc: 15.0,
                sink_limit: 0.200,
                oc_sink_limit: 0.200,
                source_limit: 0.200,
            },
            _ => Self {
                // "LS" (74LS TTL mặc định)
                vcc_min: 4.5,
                vil_frac: None,
                vih_frac: None,
                vt_neg_frac: 0.16,
                vt_pos_frac: 0.40,
                voh_drop: 0.0,
                fixed_voh: Some(3.6),
                r_high: 500.0,
                vol: 0.0,
                r_low: 44.0,
                r_oc: 15.0,
                sink_limit: 0.008,
                oc_sink_limit: 0.024,
                source_limit: 0.020,
            },
        }
    }

    pub fn out_high(&self, vcc: f64, gnd: f64) -> (f64, f64) {
        let vh = match self.fixed_voh {
            Some(v) => gnd + v,
            None => (vcc - self.voh_drop).max(gnd),
        };
        (vh, self.r_high)
    }

    pub fn out_low(&self, gnd: f64) -> (f64, f64) {
        (gnd + self.vol, self.r_low)
    }

    pub fn oc_low(&self, gnd: f64) -> (f64, f64) {
        (gnd, self.r_oc)
    }

    pub fn eval_input(&self, v: f64, vcc: f64, gnd: f64, schmitt: bool, prev: Logic) -> Logic {
        let dv = (v - gnd).max(0.0);
        let sup = (vcc - gnd).max(0.1);
        if schmitt {
            let vp = self.vt_pos_frac * sup;
            let vn = self.vt_neg_frac * sup;
            if dv >= vp {
                L1
            } else if dv <= vn {
                L0
            } else if prev.is_known() {
                prev
            } else {
                X
            }
        } else {
            let (vil, vih) = match (self.vil_frac, self.vih_frac) {
                (Some(a), Some(b)) => (a * sup, b * sup),
                _ => (0.8, 2.0),
            };
            if dv <= vil {
                L0
            } else if dv >= vih {
                L1
            } else {
                X
            }
        }
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum I2cPhase {
    Idle,
    Addr { bit: u8, byte: u8 },
    AckAddr { is_read: bool, acked: bool },
    RxData { bit: u8, byte: u8 },
    AckRx { acked: bool },
    TxData { bit: u8, byte: u8 },
    AckTx,
}

#[derive(Debug, Clone)]
pub struct BehavState {
    pub schmitt_in: Vec<Logic>,
    pub jk: [(Logic, Logic); 2],       // (q, prev_clk)
    pub latch4: [Logic; 4],            // 74HC75
    pub cnt93: ([bool; 4], Logic, Logic), // (q0..3, prev_cp0, prev_cp1)
    pub s595: (u8, u8, Logic, Logic),  // (shift, latch, prev_shcp, prev_stcp)
    pub j4017: (u8, Logic, Logic),     // (count 0..10, prev_cp0, prev_cp1)
    pub bcd4511: u8,                   // latched BCD 0..16
    pub timer: [bool; 2],              // 555/556 SR flip-flop Q
    pub opamp_v: f64,                  // 741 last output estimate
    pub comp_low: [bool; 4],           // LM393/LM339 hysteresis
    // PCF8574
    pub pcf_out: u8,
    pub pcf_prev_pins: u8,
    pub pcf_int: bool,
    pub pcf_prev_scl: Logic,
    pub pcf_prev_sda: Logic,
    pub pcf_phase: I2cPhase,
}

impl Default for BehavState {
    fn default() -> Self {
        Self {
            schmitt_in: Vec::new(),
            jk: [(L0, X); 2],
            latch4: [X; 4],
            cnt93: ([false; 4], X, X),
            s595: (0, 0, X, X),
            j4017: (0, X, X),
            bcd4511: 0,
            timer: [false; 2],
            opamp_v: 0.0,
            comp_low: [false; 4],
            pcf_out: 0xFF,
            pcf_prev_pins: 0xFF,
            pcf_int: false,
            pcf_prev_scl: L1,
            pcf_prev_sda: L1,
            pcf_phase: I2cPhase::Idle,
        }
    }
}

fn pin_idx(ic: &Ic, name: &str) -> Option<usize> {
    ic.def.pins.iter().position(|p| p.name == name)
}

/// Tính ngõ ra hiện tại từ trạng thái nhớ (trước khi cập nhật cạnh xung).
pub fn eval_outputs(ic: &Ic, st: &BehavState, pin_lv: &[Logic]) -> Vec<(usize, Logic, bool)> {
    let mut out = Vec::new();
    let Some(beh) = ic.def.behavior.as_deref() else { return out };
    let get = |name: &str| pin_idx(ic, name).map_or(X, |i| pin_lv[i]);
    let push = |out: &mut Vec<(usize, Logic, bool)>, name: &str, val: Logic, drive: bool| {
        if let Some(i) = pin_idx(ic, name) {
            out.push((i, val, drive));
        }
    };

    match beh {
        "jk_ff" => {
            for (u, (q_name, qn_name)) in [("1Q", "1QN"), ("2Q", "2QN")].iter().enumerate() {
                let q = st.jk[u].0;
                push(&mut out, q_name, q, true);
                push(&mut out, qn_name, q.not(), true);
            }
        }
        "latch_4" => {
            for (u, (qn_name, q_name, d_name, le_name)) in [
                ("1QN", "1Q", "1D", "LE12"),
                ("2QN", "2Q", "2D", "LE12"),
                ("3QN", "3Q", "3D", "LE34"),
                ("4QN", "4Q", "4D", "LE34"),
            ]
            .iter()
            .enumerate()
            {
                let q = if get(le_name) == L1 { get(d_name) } else { st.latch4[u] };
                push(&mut out, q_name, q, true);
                push(&mut out, qn_name, q.not(), true);
            }
        }
        "counter_93" => {
            for (i, name) in ["Q0", "Q1", "Q2", "Q3"].iter().enumerate() {
                push(&mut out, name, if st.cnt93.0[i] { L1 } else { L0 }, true);
            }
        }
        "shift_595" => {
            let (shift, latch, _, _) = st.s595;
            let oe = get("OE") == L0;
            for b in 0..8 {
                let name = format!("Q{b}");
                let val = if (latch >> b) & 1 == 1 { L1 } else { L0 };
                push(&mut out, &name, if oe { val } else { Z }, oe);
            }
            let q7s = if (shift >> 7) & 1 == 1 { L1 } else { L0 };
            push(&mut out, "Q7S", q7s, true);
        }
        "johnson_4017" => {
            let c = st.j4017.0;
            for k in 0..10 {
                let name = format!("Q{k}");
                push(&mut out, &name, if c == k as u8 { L1 } else { L0 }, true);
            }
            push(&mut out, "CO", if c < 5 { L1 } else { L0 }, true);
        }
        "bcd_4511" => {
            let lt = get("LT");
            let bi = get("BI");
            let le = get("LE");
            let code = if le == L0 {
                let b0 = (get("A") == L1) as u8;
                let b1 = (get("B") == L1) as u8;
                let b2 = (get("C") == L1) as u8;
                let b3 = (get("D") == L1) as u8;
                b0 | (b1 << 1) | (b2 << 2) | (b3 << 3)
            } else {
                st.bcd4511
            };
            // CD4511: active-HIGH outputs (a..g)
            // bit order: 0=a, 1=b, 2=c, 3=d, 4=e, 5=f, 6=g
            const SEG_TBL: [u8; 16] = [
                0b0111111, // 0
                0b0000110, // 1
                0b1011011, // 2
                0b1001111, // 3
                0b1100110, // 4
                0b1101101, // 5
                0b1111101, // 6
                0b0000111, // 7
                0b1111111, // 8
                0b1101111, // 9
                0, 0, 0, 0, 0, 0,
            ];
            let mask = if lt == L0 {
                0b1111111
            } else if bi == L0 {
                0
            } else {
                SEG_TBL[(code as usize).min(15)]
            };
            for (bit, name) in ["a", "b", "c", "d", "e", "f", "g"].iter().enumerate() {
                push(&mut out, name, if (mask >> bit) & 1 == 1 { L1 } else { L0 }, true);
            }
        }
        "pcf8574" => {
            for b in 0..8 {
                let name = format!("P{b}");
                if (st.pcf_out >> b) & 1 == 0 {
                    push(&mut out, &name, L0, true);
                } else {
                    // Quasi-bidirectional: mức 1 thả (kéo lên yếu), cho phép nút nhấn kéo xuống 0
                    push(&mut out, &name, L1, true);
                }
            }
            // INT open-collector active low
            push(&mut out, "INT", if st.pcf_int { L0 } else { L1 }, true);
            // SDA open-collector ACK or read data bit
            let sda_low = match st.pcf_phase {
                I2cPhase::AckAddr { .. } | I2cPhase::AckRx { .. } => true,
                I2cPhase::TxData { bit, byte } => ((byte >> (7 - bit.min(7))) & 1) == 0,
                _ => false,
            };
            if sda_low {
                push(&mut out, "SDA", L0, true);
            }
        }
        _ => {}
    }
    out
}

/// Cập nhật trạng thái tuần tự khi mạch đã ổn định ở bước hiện tại. Trả về `true` nếu có thay đổi.
pub fn step_seq(ic: &Ic, st: &mut BehavState, pin_lv: &[Logic]) -> bool {
    let Some(beh) = ic.def.behavior.as_deref() else { return false };
    let get = |name: &str| pin_idx(ic, name).map_or(X, |i| pin_lv[i]);
    let mut changed = false;

    match beh {
        "jk_ff" => {
            let units = [("1CLK", "1CLR", "1J", "1K"), ("2CLK", "2CLR", "2J", "2K")];
            for (u, (clk_n, clr_n, j_n, k_n)) in units.iter().enumerate() {
                let (clk, clr, j, k) = (get(clk_n), get(clr_n), get(j_n), get(k_n));
                let old_q = st.jk[u].0;
                let prev_clk = st.jk[u].1;
                let mut new_q = old_q;
                if clr == L0 {
                    new_q = L0;
                } else if clr == L1 && prev_clk == L1 && clk == L0 {
                    // 74HC73: falling-edge triggered
                    new_q = match (j, k) {
                        (L0, L0) => old_q,
                        (L0, L1) => L0,
                        (L1, L0) => L1,
                        (L1, L1) => old_q.not(),
                        _ => X,
                    };
                }
                if new_q != old_q {
                    changed = true;
                }
                st.jk[u] = (new_q, clk);
            }
        }
        "latch_4" => {
            for (u, (d_n, le_n)) in [("1D", "LE12"), ("2D", "LE12"), ("3D", "LE34"), ("4D", "LE34")].iter().enumerate() {
                if get(le_n) == L1 {
                    let d = get(d_n);
                    if st.latch4[u] != d {
                        st.latch4[u] = d;
                        changed = true;
                    }
                }
            }
        }
        "counter_93" => {
            let (cp0, cp1, mr1, mr2) = (get("CP0"), get("CP1"), get("MR1"), get("MR2"));
            let old_q = st.cnt93.0;
            let (prev_cp0, prev_cp1) = (st.cnt93.1, st.cnt93.2);
            let mut q = old_q;
            if mr1 == L1 && mr2 == L1 {
                q = [false; 4];
            } else {
                if prev_cp0 == L1 && cp0 == L0 {
                    q[0] = !q[0];
                }
                if prev_cp1 == L1 && cp1 == L0 {
                    let mut val = (q[1] as u8) | ((q[2] as u8) << 1) | ((q[3] as u8) << 2);
                    val = (val + 1) & 7;
                    q[1] = (val & 1) != 0;
                    q[2] = (val & 2) != 0;
                    q[3] = (val & 4) != 0;
                }
            }
            if q != old_q {
                changed = true;
            }
            st.cnt93 = (q, cp0, cp1);
        }
        "shift_595" => {
            let (ds, shcp, stcp, mr) = (get("DS"), get("SHCP"), get("STCP"), get("MR"));
            let (mut shift, mut latch, prev_shcp, prev_stcp) = st.s595;
            let (old_s, old_l) = (shift, latch);
            if mr == L0 {
                shift = 0;
            } else if prev_shcp == L0 && shcp == L1 {
                shift = (shift << 1) | ((ds == L1) as u8);
            }
            if prev_stcp == L0 && stcp == L1 {
                latch = shift;
            }
            if shift != old_s || latch != old_l {
                changed = true;
            }
            st.s595 = (shift, latch, shcp, stcp);
        }
        "johnson_4017" => {
            let (cp0, cp1, mr) = (get("CP0"), get("CP1"), get("MR"));
            let (mut c, prev_cp0, prev_cp1) = st.j4017;
            let old_c = c;
            if mr == L1 {
                c = 0;
            } else {
                let rise0 = prev_cp0 == L0 && cp0 == L1 && cp1 == L0;
                let fall1 = prev_cp1 == L1 && cp1 == L0 && cp0 == L1;
                if rise0 || fall1 {
                    c = (c + 1) % 10;
                }
            }
            if c != old_c {
                changed = true;
            }
            st.j4017 = (c, cp0, cp1);
        }
        "bcd_4511" => {
            if get("LE") == L0 {
                let b0 = (get("A") == L1) as u8;
                let b1 = (get("B") == L1) as u8;
                let b2 = (get("C") == L1) as u8;
                let b3 = (get("D") == L1) as u8;
                let code = b0 | (b1 << 1) | (b2 << 2) | (b3 << 3);
                if st.bcd4511 != code {
                    st.bcd4511 = code;
                    changed = true;
                }
            }
        }
        "pcf8574" => {
            let scl = get("SCL");
            let sda = get("SDA");
            let my_addr = 0x20
                | ((get("A0") == L1) as u8)
                | (((get("A1") == L1) as u8) << 1)
                | (((get("A2") == L1) as u8) << 2);
            let mut pins_now = 0u8;
            for b in 0..8 {
                if get(&format!("P{b}")) == L1 {
                    pins_now |= 1 << b;
                }
            }
            if pins_now != st.pcf_prev_pins {
                st.pcf_int = true;
                st.pcf_prev_pins = pins_now;
                changed = true;
            }

            // I2C START / STOP detection (when SCL == L1)
            if scl == L1 && st.pcf_prev_scl == L1 {
                if st.pcf_prev_sda == L1 && sda == L0 {
                    // START
                    st.pcf_phase = I2cPhase::Addr { bit: 0, byte: 0 };
                    changed = true;
                } else if st.pcf_prev_sda == L0 && sda == L1 {
                    // STOP
                    st.pcf_phase = I2cPhase::Idle;
                    changed = true;
                }
            } else if st.pcf_prev_scl == L0 && scl == L1 {
                // SCL rising edge: sample SDA
                match st.pcf_phase {
                    I2cPhase::Addr { bit, byte } => {
                        let nb = (byte << 1) | ((sda == L1) as u8);
                        if bit == 7 {
                            let addr = nb >> 1;
                            let is_read = (nb & 1) == 1;
                            if addr == my_addr {
                                st.pcf_phase = I2cPhase::AckAddr { is_read, acked: false };
                                st.pcf_int = false;
                            } else {
                                st.pcf_phase = I2cPhase::Idle;
                            }
                            changed = true;
                        } else {
                            st.pcf_phase = I2cPhase::Addr { bit: bit + 1, byte: nb };
                        }
                    }
                    I2cPhase::AckAddr { is_read, acked: false } => {
                        st.pcf_phase = I2cPhase::AckAddr { is_read, acked: true };
                    }
                    I2cPhase::RxData { bit, byte } => {
                        let nb = (byte << 1) | ((sda == L1) as u8);
                        if bit == 7 {
                            st.pcf_out = nb;
                            st.pcf_phase = I2cPhase::AckRx { acked: false };
                            changed = true;
                        } else {
                            st.pcf_phase = I2cPhase::RxData { bit: bit + 1, byte: nb };
                        }
                    }
                    I2cPhase::AckRx { acked: false } => {
                        st.pcf_phase = I2cPhase::AckRx { acked: true };
                    }
                    I2cPhase::AckTx => {
                        if sda == L0 {
                            st.pcf_phase = I2cPhase::TxData { bit: 0, byte: pins_now };
                        } else {
                            st.pcf_phase = I2cPhase::Idle;
                        }
                        changed = true;
                    }
                    _ => {}
                }
            } else if st.pcf_prev_scl == L1 && scl == L0 {
                // SCL falling edge: transition output phases
                match st.pcf_phase {
                    I2cPhase::AckAddr { is_read, acked: true } => {
                        st.pcf_phase = if is_read {
                            I2cPhase::TxData { bit: 0, byte: pins_now }
                        } else {
                            I2cPhase::RxData { bit: 0, byte: 0 }
                        };
                        changed = true;
                    }
                    I2cPhase::AckRx { acked: true } => {
                        st.pcf_phase = I2cPhase::RxData { bit: 0, byte: 0 };
                        changed = true;
                    }
                    I2cPhase::TxData { bit, byte } => {
                        if bit == 7 {
                            st.pcf_phase = I2cPhase::AckTx;
                        } else {
                            st.pcf_phase = I2cPhase::TxData { bit: bit + 1, byte };
                        }
                        changed = true;
                    }
                    _ => {}
                }
            }
            st.pcf_prev_scl = scl;
            st.pcf_prev_sda = sda;
        }
        _ => {}
    }

    changed
}

#[cfg(test)]
mod tests {
    use crate::circuit::{Circuit, Part, State};
    use crate::ic::IcLib;
    use crate::logic::Logic::*;

    #[test]
    fn loads_all_ics_including_new_ones() {
        let lib = IcLib::load_default().expect("IcLib::load_default");
        for name in [
            "555", "556", "741", "LM339", "LM393", "4N35", "LM7805", "AMS1117-3.3", "AMS1117-5.0", "L293D",
            "74HC00", "74HC02", "74HC04", "74HC08", "74HC10", "74HC11", "74HC14", "74HC20",
            "74HC21", "74HC27", "74HC32", "74HC86", "74HC132",
            "74HC73", "74HC74", "74HC75", "74HC93", "74HC283", "74HC595", "74HC4017",
            "CD4511", "PCF8574",
        ] {
            assert!(lib.get(name).is_some(), "Missing IC: {name}");
        }
    }

    #[test]
    fn hc_family_3v3_rail_to_rail_and_schmitt_hysteresis() {
        let lib = IcLib::load_default().unwrap();
        let hc14 = lib.get("74HC14").unwrap();
        // nets: 0=GND, 1=VCC, 2=IN(1A), 3=OUT(1Y), 4..=unused
        let mut c = Circuit { n_nets: 15, parts: vec![] };
        c.parts.push(Part::Supply { plus: 1, minus: 0, volts: 5.0, on: true });
        c.parts.push(Part::Supply { plus: 2, minus: 0, volts: 0.0, on: true });
        let mut pins = vec![4; 14];
        for p in [2, 4, 8, 10, 12] {
            pins[p] = 0; // tie unused inputs to GND
        }
        pins[6] = 0; // GND
        pins[13] = 1; // VCC
        pins[0] = 2; // 1A
        pins[1] = 3; // 1Y
        c.parts.push(Part::Ic { ic: hc14, pins, label: "U1".into() });
        let mut st = State::default();

        // 0V -> 1Y = ~5V (rail-to-rail)
        let s0 = c.solve(&mut st);
        assert!(s0.v[3] > 4.9, "74HC14 out high = {}", s0.v[3]);

        // Raise to 2.5V (in hysteresis band between 1.9V and 2.9V): should stay L0 -> 1Y = ~5V!
        c.parts[1] = Part::Supply { plus: 2, minus: 0, volts: 2.5, on: true };
        let s1 = c.solve(&mut st);
        assert!(s1.v[3] > 4.9, "Schmitt should hold L0 at 2.5V, got {}", s1.v[3]);

        // Raise to 3.2V (> VT+ = 2.9V): flips to L1 -> 1Y = ~0V
        c.parts[1] = Part::Supply { plus: 2, minus: 0, volts: 3.2, on: true };
        let s2 = c.solve(&mut st);
        assert!(s2.v[3] < 0.1, "Schmitt should flip at 3.2V, got {}", s2.v[3]);

        // Drop back to 2.5V (still > VT- = 1.9V): holds L1 -> 1Y = ~0V
        c.parts[1] = Part::Supply { plus: 2, minus: 0, volts: 2.5, on: true };
        let s3 = c.solve(&mut st);
        assert!(s3.v[3] < 0.1, "Schmitt should hold L1 at 2.5V, got {}", s3.v[3]);
    }

    #[test]
    fn regulators_7805_and_ams1117_33_and_50() {
        let lib = IcLib::load_default().unwrap();
        let ic7805 = lib.get("LM7805").unwrap();
        let ic1117_33 = lib.get("AMS1117-3.3").unwrap();
        let ic1117_50 = lib.get("AMS1117-5.0").unwrap();
        assert_eq!(ic7805.def.package, "TO220");
        // 0=GND, 1=VIN(12V), 2=7805_OUT(5V), 3=1117_33_OUT(3.3V), 4=1117_50_OUT(5V)
        let mut c = Circuit { n_nets: 5, parts: vec![] };
        c.parts.push(Part::Supply { plus: 1, minus: 0, volts: 12.0, on: true });
        c.parts.push(Part::Ic { ic: ic7805, pins: vec![1, 0, 2], label: "U1".into() });
        c.parts.push(Part::Ic { ic: ic1117_33, pins: vec![0, 3, 2], label: "U2".into() });
        c.parts.push(Part::Ic { ic: ic1117_50, pins: vec![0, 4, 1], label: "U3".into() });
        c.parts.push(Part::Resistor { a: 3, b: 0, ohms: 1000.0 });
        c.parts.push(Part::Resistor { a: 4, b: 0, ohms: 1000.0 });
        let mut st = State::default();
        let s = c.solve(&mut st);
        assert!((s.v[2] - 5.0).abs() < 0.05, "7805 out = {}", s.v[2]);
        assert!((s.v[3] - 3.3).abs() < 0.05, "AMS1117-3.3 out = {}", s.v[3]);
        assert!((s.v[4] - 5.0).abs() < 0.05, "AMS1117-5.0 out = {}", s.v[4]);

        // Test dropout: 6V into 7805 -> ~4.0V, 6V into AMS1117-5.0 -> ~4.9V
        c.parts[0] = Part::Supply { plus: 1, minus: 0, volts: 6.0, on: true };
        let s2 = c.solve(&mut st);
        assert!((s2.v[2] - 4.0).abs() < 0.05, "7805 dropout out = {}", s2.v[2]);
        assert!((s2.v[4] - 4.9).abs() < 0.05, "AMS1117-5.0 dropout out = {}", s2.v[4]);
    }

    #[test]
    fn opamp_741_inverting_and_comparator_lm393() {
        let lib = IcLib::load_default().unwrap();
        let ic741 = lib.get("741").unwrap();
        // Non-inverting gain = 2: V+ = 10V, V- = 0V, IN+ = 1.5V -> OUT = 3.0V
        // 0=GND, 1=VCC(10V), 2=IN+(1.5V), 3=IN-, 4=OUT, 5=OS
        let mut c = Circuit { n_nets: 6, parts: vec![] };
        c.parts.push(Part::Supply { plus: 1, minus: 0, volts: 10.0, on: true });
        c.parts.push(Part::Supply { plus: 2, minus: 0, volts: 1.5, on: true });
        c.parts.push(Part::Resistor { a: 4, b: 3, ohms: 10_000.0 });
        c.parts.push(Part::Resistor { a: 3, b: 0, ohms: 10_000.0 });
        c.parts.push(Part::Ic { ic: ic741, pins: vec![5, 3, 2, 0, 5, 4, 1, 5], label: "U1".into() });
        let mut st = State::default();
        let s = c.solve(&mut st);
        assert!((s.v[4] - 3.0).abs() < 0.05, "741 non-inv gain=2 expected 3.0V, got {}", s.v[4]);

        // LM393 comparator with pull-up
        let lm393 = lib.get("LM393").unwrap();
        let mut c2 = Circuit { n_nets: 6, parts: vec![] };
        c2.parts.push(Part::Supply { plus: 1, minus: 0, volts: 5.0, on: true });
        c2.parts.push(Part::Supply { plus: 2, minus: 0, volts: 2.0, on: true }); // IN-
        c2.parts.push(Part::Supply { plus: 3, minus: 0, volts: 1.0, on: true }); // IN+
        c2.parts.push(Part::Resistor { a: 1, b: 4, ohms: 1000.0 }); // pull-up on 1OUT
        c2.parts.push(Part::Ic { ic: lm393, pins: vec![4, 2, 3, 0, 0, 0, 5, 1], label: "U2".into() });
        let mut st2 = State::default();
        let sc1 = c2.solve(&mut st2);
        assert!(sc1.v[4] < 0.2, "LM393 IN+ < IN- should pull low, got {}", sc1.v[4]);
        c2.parts[2] = Part::Supply { plus: 3, minus: 0, volts: 3.0, on: true };
        let sc2 = c2.solve(&mut st2);
        assert!(sc2.v[4] > 4.9, "LM393 IN+ > IN- should release OC high, got {}", sc2.v[4]);
    }

    #[test]
    fn opto_4n35_isolation_and_transfer() {
        let lib = IcLib::load_default().unwrap();
        let opto = lib.get("4N35").unwrap();
        // Side 1: 0=GND1, 1=VCC1(5V) -> 330R -> A -> K -> GND1
        // Side 2: 4=GND2, 5=VCC2(12V) -> 1kR -> C -> E -> GND2
        let mut c = Circuit { n_nets: 8, parts: vec![] };
        c.parts.push(Part::Supply { plus: 1, minus: 0, volts: 5.0, on: true });
        c.parts.push(Part::Resistor { a: 1, b: 2, ohms: 330.0 });
        c.parts.push(Part::Supply { plus: 5, minus: 4, volts: 12.0, on: true });
        c.parts.push(Part::Resistor { a: 5, b: 6, ohms: 1000.0 });
        c.parts.push(Part::Ic { ic: opto, pins: vec![2, 0, 7, 4, 6, 7], label: "OP1".into() });
        let mut st = State::default();
        let s = c.solve(&mut st);
        assert!(s.v[6] < 1.0, "4N35 collector should pull low when LED on, got {}", s.v[6]);
    }

    #[test]
    fn shift_595_and_johnson_4017_and_pcf8574_i2c() {
        let lib = IcLib::load_default().unwrap();
        // Test 74HC4017
        let ic4017 = lib.get("74HC4017").unwrap();
        // nets: 0=GND, 1=VCC, 2=CP0, 3=CP1, 4=MR, 5..=outputs
        let mut c = Circuit { n_nets: 16, parts: vec![] };
        c.parts.push(Part::Supply { plus: 1, minus: 0, volts: 5.0, on: true });
        c.parts.push(Part::Drive { net: 2, level: L0 }); // CP0
        c.parts.push(Part::Drive { net: 3, level: L0 }); // CP1=0
        c.parts.push(Part::Drive { net: 4, level: L0 }); // MR=0
        // pin map: 1:Q5, 2:Q1, 3:Q0, 4:Q2, 5:Q6, 6:Q7, 7:Q3, 8:GND, 9:Q8, 10:Q4, 11:Q9, 12:CO, 13:CP1, 14:CP0, 15:MR, 16:VCC
        let pins = vec![10, 6, 5, 7, 11, 12, 8, 0, 13, 9, 14, 15, 3, 2, 4, 1];
        c.parts.push(Part::Ic { ic: ic4017, pins, label: "U1".into() });
        let mut st = State::default();
        let s0 = c.solve(&mut st);
        assert!(s0.v[5] > 4.5 && s0.v[6] < 0.5, "Initial Q0=1, Q1=0");
        c.parts[1] = Part::Drive { net: 2, level: L1 }; // rising edge CP0
        let s1 = c.solve(&mut st);
        assert!(s1.v[6] > 4.5 && s1.v[5] < 0.5, "After 1 pulse Q1=1, Q0=0");

        // Test PCF8574 I2C write 0xA5 to address 0x20
        let pcf = lib.get("PCF8574").unwrap();
        // 0=GND, 1=VCC, 2=SCL, 3=SDA, 4..11=P0..P7, 12=INT
        let mut c2 = Circuit { n_nets: 13, parts: vec![] };
        c2.parts.push(Part::Supply { plus: 1, minus: 0, volts: 5.0, on: true });
        c2.parts.push(Part::Drive { net: 2, level: L1 }); // SCL
        c2.parts.push(Part::Drive { net: 3, level: L1 }); // SDA
        let pins2 = vec![0, 0, 0, 4, 5, 6, 7, 0, 8, 9, 10, 11, 12, 2, 3, 1];
        c2.parts.push(Part::Ic { ic: pcf, pins: pins2, label: "U2".into() });
        let mut st2 = State::default();
        c2.solve(&mut st2);
        // START: SDA->0 while SCL=1
        c2.parts[2] = Part::Drive { net: 3, level: L0 };
        c2.solve(&mut st2);
        let send_byte = |c2: &mut Circuit, st2: &mut State, byte: u8| {
            for b in (0..8).rev() {
                c2.parts[1] = Part::Drive { net: 2, level: L0 };
                c2.solve(st2);
                c2.parts[2] = Part::Drive { net: 3, level: if (byte >> b) & 1 == 1 { L1 } else { L0 } };
                c2.solve(st2);
                c2.parts[1] = Part::Drive { net: 2, level: L1 };
                c2.solve(st2);
            }
            // ACK clock
            c2.parts[1] = Part::Drive { net: 2, level: L0 };
            c2.solve(st2);
            c2.parts[2] = Part::Drive { net: 3, level: X }; // release SDA
            c2.solve(st2);
            c2.parts[1] = Part::Drive { net: 2, level: L1 };
            c2.solve(st2);
        };
        send_byte(&mut c2, &mut st2, 0x40); // addr 0x20 + W(0)
        send_byte(&mut c2, &mut st2, 0xA5); // data 0b10100101
        let sp = c2.solve(&mut st2);
        assert!(sp.v[4] > 4.5, "P0=1");
        assert!(sp.v[5] < 0.5, "P1=0");
        assert!(sp.v[6] > 4.5, "P2=1");
        assert!(sp.v[11] > 4.5, "P7=1");
    }

    #[test]
    fn jk_74hc73_toggle_and_clr() {
        let lib = IcLib::load_default().unwrap();
        let hc73 = lib.get("74HC73").unwrap();
        // nets: 0=GND, 1=VCC, 2=1CLK, 3=1CLR, 4=1J, 5=1K, 6=1Q, 7=1QN, 8=unused
        // pins: 1:1CLK(2), 2:1CLR(3), 3:1K(5), 4:VCC(1), 5:2CLK(0), 6:2CLR(0), 7:2J(0),
        //       8:2QN(8), 9:2Q(8), 10:2K(0), 11:GND(0), 12:1Q(6), 13:1QN(7), 14:1J(4)
        let mut c = Circuit { n_nets: 9, parts: vec![] };
        c.parts.push(Part::Supply { plus: 1, minus: 0, volts: 5.0, on: true });
        c.parts.push(Part::Drive { net: 2, level: L1 }); // 1CLK starts HIGH
        c.parts.push(Part::Drive { net: 3, level: L1 }); // 1CLR = HIGH (inactive)
        c.parts.push(Part::Drive { net: 4, level: L1 }); // 1J = HIGH
        c.parts.push(Part::Drive { net: 5, level: L1 }); // 1K = HIGH (toggle mode)
        let pins = vec![2, 3, 5, 1, 0, 0, 0, 8, 8, 0, 0, 6, 7, 4];
        c.parts.push(Part::Ic { ic: hc73, pins, label: "U1".into() });
        let mut st = State::default();

        // Power-on: 1Q=0, 1QN=1 (even without pulsing CLR)
        let s0 = c.solve(&mut st);
        assert!(s0.v[6] < 0.5 && s0.v[7] > 4.5, "Initial 1Q=0, 1QN=1");

        // Falling edge 1CLK: 1 -> 0 => toggles 1Q to 1, 1QN to 0
        c.parts[1] = Part::Drive { net: 2, level: L0 };
        let s1 = c.solve(&mut st);
        assert!(s1.v[6] > 4.5 && s1.v[7] < 0.5, "After 1st falling edge 1Q=1, 1QN=0");

        // Rising edge 1CLK: 0 -> 1 => holds state
        c.parts[1] = Part::Drive { net: 2, level: L1 };
        let s2 = c.solve(&mut st);
        assert!(s2.v[6] > 4.5 && s2.v[7] < 0.5, "Rising edge should hold 1Q=1");

        // 2nd falling edge 1CLK: 1 -> 0 => toggles 1Q back to 0
        c.parts[1] = Part::Drive { net: 2, level: L0 };
        let s3 = c.solve(&mut st);
        assert!(s3.v[6] < 0.5 && s3.v[7] > 4.5, "After 2nd falling edge 1Q=0, 1QN=1");

        // Toggle back to 1, then test async CLR=0
        c.parts[1] = Part::Drive { net: 2, level: L1 };
        c.solve(&mut st);
        c.parts[1] = Part::Drive { net: 2, level: L0 };
        let s4 = c.solve(&mut st);
        assert!(s4.v[6] > 4.5, "1Q=1 before CLR");

        c.parts[2] = Part::Drive { net: 3, level: L0 }; // 1CLR = LOW
        let s5 = c.solve(&mut st);
        assert!(s5.v[6] < 0.5 && s5.v[7] > 4.5, "Async CLR=0 resets 1Q=0, 1QN=1");
    }
}
