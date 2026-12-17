//! Rút gọn hàm logic (Quine–McCluskey, tối đa 6 biến) để vẽ sơ đồ mạch logic của hàm cho theo bảng minterm.
use std::collections::BTreeSet;

/// Một tích: với mỗi biến (MSB trước) `Some(true)` = biến, `Some(false)` = biến đảo, `None` = không có mặt.
pub type Product = Vec<Option<bool>>;

#[derive(Clone, PartialEq, Eq, PartialOrd, Ord, Debug)]
struct Imp {
    bits: u32,
    mask: u32, // bit 1 = đã gộp (không quan tâm)
}

fn covers(i: &Imp, m: u32) -> bool {
    (m & !i.mask) == (i.bits & !i.mask)
}

/// Tổng các tích tối giản (chọn phủ tham lam sau khi lấy các số hạng cốt yếu).
pub fn minimize(n: usize, minterms: &[u32]) -> Vec<Product> {
    // n ngoài 1..=6 hoặc minterm ngoài miền: bỏ qua (tránh tràn dịch bit và kết quả sai nghĩa)
    if n == 0 || n > 6 {
        return vec![];
    }
    let minterms: Vec<u32> = minterms.iter().copied().filter(|m| (*m as u64) < (1u64 << n)).collect();
    let minterms = &minterms[..];
    if minterms.is_empty() {
        return vec![];
    }
    let mut cur: BTreeSet<Imp> = minterms.iter().map(|&m| Imp { bits: m, mask: 0 }).collect();
    let mut primes: BTreeSet<Imp> = BTreeSet::new();
    while !cur.is_empty() {
        let list: Vec<Imp> = cur.iter().cloned().collect();
        let mut next = BTreeSet::new();
        let mut used = vec![false; list.len()];
        for i in 0..list.len() {
            for j in i + 1..list.len() {
                if list[i].mask == list[j].mask {
                    let d = list[i].bits ^ list[j].bits;
                    if d.count_ones() == 1 {
                        used[i] = true;
                        used[j] = true;
                        next.insert(Imp { bits: list[i].bits & !d, mask: list[i].mask | d });
                    }
                }
            }
        }
        for (k, im) in list.iter().enumerate() {
            if !used[k] {
                primes.insert(im.clone());
            }
        }
        cur = next;
    }
    let primes: Vec<Imp> = primes.into_iter().collect();
    let mut left: BTreeSet<u32> = minterms.iter().copied().collect();
    let mut chosen: Vec<Imp> = vec![];
    // số hạng cốt yếu
    for &m in minterms {
        let c: Vec<&Imp> = primes.iter().filter(|p| covers(p, m)).collect();
        if c.len() == 1 && !chosen.contains(c[0]) {
            chosen.push(c[0].clone());
        }
    }
    for c in &chosen {
        left.retain(|m| !covers(c, *m));
    }
    while !left.is_empty() {
        let best = primes.iter().max_by_key(|p| left.iter().filter(|m| covers(p, **m)).count()).unwrap().clone();
        left.retain(|m| !covers(&best, *m));
        chosen.push(best);
    }
    chosen
        .iter()
        .map(|im| {
            (0..n)
                .map(|k| {
                    let bit = 1u32 << (n - 1 - k);
                    if im.mask & bit != 0 {
                        None
                    } else {
                        Some(im.bits & bit != 0)
                    }
                })
                .collect()
        })
        .collect()
}

/// Giá trị của tổng tích tại tổ hợp `m` (để kiểm tra).
pub fn eval(prods: &[Product], n: usize, m: u32) -> bool {
    prods.iter().any(|p| p.iter().take(n).enumerate().all(|(k, lit)| lit.map(|v| (m >> (n - 1 - k) & 1 == 1) == v).unwrap_or(true)))
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn minimized_sop_equals_function_for_all_inputs() {
        let cases: [(usize, Vec<u32>); 5] = [
            (3, vec![3, 5, 6, 7]),
            (3, vec![0, 1, 3, 4, 7]),
            (3, vec![4, 5]),
            (4, vec![2, 5, 7, 9, 12, 13]),
            (4, vec![1, 3, 5, 7, 10, 12, 14]),
        ];
        for (n, mins) in cases {
            let p = minimize(n, &mins);
            for m in 0..(1u32 << n) {
                assert_eq!(eval(&p, n, m), mins.contains(&m), "n={n} {mins:?} m={m}");
            }
        }
    }

    #[test]
    fn known_simplifications() {
        // Σ(4,5) = x·ȳ (một tích hai biến)
        let p = minimize(3, &[4, 5]);
        assert_eq!(p, vec![vec![Some(true), Some(false), None]]);
        // Σ(3,5,6,7) = xy + xz + yz (3 tích)
        assert_eq!(minimize(3, &[3, 5, 6, 7]).len(), 3);
        assert!(minimize(3, &[]).is_empty());
    }
}
