//! 同じ準備計算で得た区間応答の表示専用の比較。
use sepika_core::ids::ElemId;
use sepika_job::segment_analysis::{self, SegmentAnalysis};
use std::collections::BTreeMap;

type Forces = [f64; 6];
type Samples = Vec<(f64, Forces)>;

#[derive(Debug)]
pub struct LinearPreview {
    pub single: segment_analysis::LinearPreview,
    pub envelope: Option<Envelope>,
}

impl LinearPreview {
    pub(crate) fn new(single: segment_analysis::LinearPreview) -> Self {
        Self {
            single,
            envelope: None,
        }
    }

    pub(crate) fn select(&mut self, index: Option<usize>) -> Result<(), String> {
        if let Some(i) = index {
            self.single.select(i).map_err(|e| e.to_string())?;
            self.envelope = None;
        } else if self.envelope.is_none() {
            let cases = self.single.short_responses().map_err(|e| e.to_string())?;
            self.envelope = Some(Envelope::build(cases)?);
        }
        Ok(())
    }

    pub fn gravity_trace(&self) -> Option<&crate::analysis::GravityTrace> {
        if self.envelope.is_some() {
            return None;
        }
        self.single.sources[self.single.active].gravity.as_deref()
    }

    /// 区間内の材軸比と局所断面力 [N, N·mm]。包絡時は最大、最小の順。
    pub fn traces(&self, member: ElemId, part: usize) -> &[Samples] {
        match &self.envelope {
            Some(env) => &env.traces[&member][part],
            None => std::slice::from_ref(&self.single.response.members[&member][part].samples),
        }
    }
}

#[derive(Debug)]
pub struct Envelope {
    cases: Vec<SegmentAnalysis>,
    traces: BTreeMap<ElemId, Vec<[Samples; 2]>>,
}

/// 丸め前の値 [N, N·mm] と、それを与える全組合せの表示名。
pub struct Extreme<'a> {
    pub value: f64,
    pub names: Vec<&'a str>,
}

pub struct EnvelopeCut<'a> {
    pub i: [Extreme<'a>; 2],
    pub j: Option<[Extreme<'a>; 2]>,
}

struct Cuts {
    left: Vec<Forces>,
    right: Vec<Forces>,
    jump: bool,
}

impl Cuts {
    fn at(cases: &[SegmentAnalysis], member: ElemId, mm: f64) -> Result<Self, String> {
        let mut cuts = Self {
            left: Vec::with_capacity(cases.len()),
            right: Vec::with_capacity(cases.len()),
            jump: false,
        };
        for case in cases {
            let cut = case.member_cut_mm(member, mm)?;
            cuts.left.push(cut.forces);
            cuts.right.push(cut.j_side.unwrap_or(cut.forces));
            cuts.jump |= cut.j_side.is_some();
        }
        Ok(cuts)
    }
}

fn limits(values: &[Forces]) -> [Forces; 2] {
    let mut bounds = [values[0]; 2];
    for v in &values[1..] {
        for (k, &x) in v.iter().enumerate() {
            bounds[0][k] = bounds[0][k].max(x);
            bounds[1][k] = bounds[1][k].min(x);
        }
    }
    bounds
}

fn append(lines: &mut [Samples; 2], xi: f64, values: &[Forces]) {
    for (line, f) in lines.iter_mut().zip(limits(values)) {
        line.push((xi, f));
    }
}

impl Envelope {
    fn build(cases: Vec<SegmentAnalysis>) -> Result<Self, String> {
        let mut traces = BTreeMap::new();
        for (&id, rows) in &cases[0].members {
            let mut parts = Vec::with_capacity(rows.len());
            for (part, row) in rows.iter().enumerate() {
                let [lo, hi] = row.segment.range_mm;
                let mut stations = Vec::new();
                for case in &cases {
                    let r = case
                        .members
                        .get(&id)
                        .and_then(|r| r.get(part))
                        .filter(|r| r.segment.range_mm == [lo, hi] && r.element == row.element)
                        .ok_or("荷重組合せ間で解析区間が一致しません")?;
                    stations.extend(r.samples_mm().map(|(mm, _)| mm));
                }
                stations.sort_by(f64::total_cmp);
                stations.dedup();
                let mut lines = [Vec::new(), Vec::new()];
                let mut previous: Option<(f64, Vec<Forces>)> = None;
                for mm in stations {
                    let cuts = Cuts::at(&cases, id, mm)?;
                    if let Some((a, ref values)) = previous {
                        // 折れ線同士の交点を追加の描画位置に限って使い、値は各応答から取り直す。
                        for x in crossings(a, mm, values, &cuts.left) {
                            append(
                                &mut lines,
                                (x - lo) / (hi - lo),
                                &Cuts::at(&cases, id, x)?.left,
                            );
                        }
                    }
                    let xi = (mm - lo) / (hi - lo);
                    if mm != lo {
                        append(&mut lines, xi, &cuts.left);
                    }
                    if mm == lo || (mm != hi && cuts.jump) {
                        append(&mut lines, xi, &cuts.right);
                    }
                    previous = Some((mm, cuts.right));
                }
                parts.push(lines);
            }
            traces.insert(id, parts);
        }
        Ok(Self { cases, traces })
    }

    /// 元材 i 端からの距離 \[mm\]。各成分の最大・最小の順。分割点・集中荷重点は両側を返す。
    pub fn cut_mm(&self, member: ElemId, mm: f64) -> Result<[EnvelopeCut<'_>; 6], String> {
        let cuts = Cuts::at(&self.cases, member, mm)?;
        let read = |side: &[Forces]| {
            let bounds = limits(side);
            std::array::from_fn::<_, 6, _>(|k| {
                bounds.map(|f| Extreme {
                    value: f[k],
                    names: side
                        .iter()
                        .zip(&self.cases)
                        .filter(|(v, _)| v[k] == f[k])
                        .map(|(_, c)| c.loads.name.as_str())
                        .collect(),
                })
            })
        };
        let mut right = cuts.jump.then(|| read(&cuts.right).into_iter());
        Ok(read(&cuts.left).map(|i| EnvelopeCut {
            i,
            j: right.as_mut().and_then(Iterator::next),
        }))
    }
}

fn crossings(lo: f64, hi: f64, left: &[Forces], right: &[Forces]) -> Vec<f64> {
    let mut points = Vec::new();
    for i in 0..left.len() {
        for j in 0..i {
            for k in 0..6 {
                let a = left[i][k] - left[j][k];
                let b = right[i][k] - right[j][k];
                if (a < 0. && b > 0.) || (a > 0. && b < 0.) {
                    let mm = lo + (hi - lo) * (a / (a - b));
                    if lo < mm && mm < hi {
                        points.push(mm);
                    }
                }
            }
        }
    }
    points.sort_by(f64::total_cmp);
    points.dedup();
    points
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn 正だけの軸力と負だけの曲げを符号付きのまま別々に比較する() {
        let a = [1., 8., 0., 0., 0., -2.];
        let b = [2., -3., 0., 0., 0., -7.];
        let [max, min] = limits(&[a, b]);
        assert_eq!(max, [2., 8., 0., 0., 0., -2.]);
        assert_eq!(min, [1., -3., 0., 0., 0., -7.]);
    }

    #[test]
    fn 区間の途中で最大が切り替わる位置を成分間でまとめて距離順にする() {
        let left = [[0.; 6], [3., 1., 0., 0., 0., -1.]];
        let right = [[0.; 6], [-1., -3., 0., 0., 0., 3.]];
        assert_eq!(crossings(2000., 6000., &left, &right), vec![3000., 5000.]);
    }
}
