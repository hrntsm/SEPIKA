use super::*;
use connections::Binding;

#[derive(Clone, Debug, serde::Serialize, serde::Deserialize)]
pub struct Marks {
    pub vertical: String,
    pub horizontal: String,
}

impl Default for Marks {
    fn default() -> Self {
        Self {
            vertical: "BR".into(),
            horizontal: "HBR".into(),
        }
    }
}

impl Marks {
    pub fn parse(input: &str) -> Result<Self> {
        let parts = input.split_whitespace().collect::<Vec<_>>();
        let ["marks", vertical, horizontal] = parts[..] else {
            bail!("marks 鉛直の符号 水平の符号　例 marks BR HBR")
        };
        ensure!(
            vertical != horizontal
                && [vertical, horizontal].iter().all(|s| s
                    .chars()
                    .all(|c| c.is_alphanumeric() || c == '-' || c == '_')
                    && !s.ends_with(|c: char| c.is_ascii_digit())),
            "鉛直・水平で異なる接頭辞を指定してください。末尾の番号は不要です"
        );
        Ok(Self {
            vertical: vertical.into(),
            horizontal: horizontal.into(),
        })
    }

    fn prefix(&self, view: View) -> &str {
        if view == View::Plan {
            &self.horizontal
        } else {
            &self.vertical
        }
    }

    pub fn matches(&self, view: View, name: &str) -> bool {
        name.strip_prefix(self.prefix(view))
            .is_some_and(|s| s.bytes().all(|c| c.is_ascii_digit()))
    }

    pub fn next(&self, s: &State) -> String {
        (1..)
            .map(|n| format!("{}{n}", self.prefix(s.view)))
            .find(|name| {
                !s.project
                    .model()
                    .sections
                    .iter()
                    .any(|sec| &sec.name == name)
            })
            .unwrap()
    }
}

pub type End = (Snap, Option<Binding>);

pub const SHAPES: [BraceShape; 4] = [
    BraceShape::V,
    BraceShape::InvertedV,
    BraceShape::KLeft,
    BraceShape::KRight,
];

pub fn cross(
    p: &Project,
    [a, b]: [End; 2],
    section: Option<SectionId>,
    flags: [bool; 4],
) -> Result<Draft> {
    let (mut u, mut v) = (a.0.mm, b.0.mm);
    let axis = if (u[2] - v[2]).abs() < 1e-6 { 1 } else { 2 };
    std::mem::swap(&mut u[axis], &mut v[axis]);
    let c = point_at(p.model(), u)?;
    let d = point_at(p.model(), v)?;
    pair(p, [[a, b], [(c, None), (d, None)]], section, None, flags)
}

pub fn converging(
    p: &Project,
    [a, b, q]: [End; 3],
    section: Option<SectionId>,
    shape: BraceShape,
) -> Result<Draft> {
    use BraceShape::*;
    let [x, y, z] = [a.0.mm, b.0.mm, q.0.mm];
    let horizontal = |a: Coord, b: Coord| (a[0] - b[0]).hypot(a[1] - b[1]);
    let right = if (z[0] - x[0]).abs() > 1e-6 {
        z[0] > x[0]
    } else {
        z[1] > x[1]
    };
    let ok = match shape {
        V | InvertedV if (x[2] - z[2]).abs() < 1e-6 && (y[2] - z[2]).abs() < 1e-6 => true,
        V => z[2] < x[2].min(y[2]),
        InvertedV => z[2] > x[2].max(y[2]),
        KLeft | KRight => {
            (shape == KRight) == right
                && horizontal(x, y) < 1e-6
                && z[2] > x[2].min(y[2])
                && z[2] < x[2].max(y[2])
        }
    };
    ensure!(ok, "{} の両端と取付位置を確認してください", shape.label());
    let mut lengths = [dist(x, y), dist(x, z), dist(y, z)];
    lengths.sort_by(f64::total_cmp);
    ensure!(
        lengths[0] > 1. && lengths[0] + lengths[1] - lengths[2] > 1e-6,
        "異なる2端と材軸外の取付位置を指定してください"
    );
    pair(
        p,
        [[a, q.clone()], [b, q]],
        section,
        Some(shape),
        [false; 4],
    )
}

fn pair(
    p: &Project,
    [[(a, ab), (b, bb)], [(c, cb), (mut d, db)]]: [[End; 2]; 2],
    section: Option<SectionId>,
    shape: Option<BraceShape>,
    flags: [bool; 4],
) -> Result<Draft> {
    let mut draft = line_at(p, Tool::Brace, a, b, section, [ab, bb])?;
    validate_span(p, Tool::Brace, c, d)?;
    let mut trial = p.model().clone();
    let applied = draft.ops.len();
    for op in &draft.ops {
        if let Some(reason) = op.apply_candidate(&mut trial).rejection() {
            bail!("{reason}")
        }
    }
    if shape.is_some() {
        d.point = SnapPoint::Node(trial.elements.last().unwrap().nodes[1]);
    }
    append_line(&trial, Tool::Brace, [c, d], section, [cb, db], &mut draft)?;
    for op in &draft.ops[applied..] {
        if let Some(reason) = op.apply_candidate(&mut trial).rejection() {
            bail!("{reason}")
        }
    }
    draft.lines.push(vec![c.mm, d.mm]);
    let start = p.model().elements.len() as u32;
    let members = [ElemId(start), ElemId(start + 1)];
    draft.text = format!(
        "#{}・#{}　{} ／ {:.1} mm",
        start,
        start + 1,
        draft.text,
        dist(c.mm, d.mm)
    );
    if let Some(shape) = shape {
        trial
            .frame_connections
            .push(FrameConnection::BracePair { members, shape });
        trial
            .validate_frame_connections()
            .map_err(anyhow::Error::msg)?;
        draft
            .ops
            .push(Box::new(SetFrameConnections(trial.frame_connections)));
        draft.text.push_str(&format!("　{}", shape.label()));
    } else {
        connections::register_x(trial, &mut draft, members, flags)?;
    }
    Ok(draft)
}
