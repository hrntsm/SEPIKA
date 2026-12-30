//! 計算書の図と根拠を構成する。作図座標の単位は mm。
use super::{
    display,
    document::{Block, Chapter, ReportLoad},
    Model, Report,
};
use serde::Serialize;

mod checks;
mod floor;
mod frames;
mod holding;
mod loads;
mod overview;
mod response;
mod sections;
mod stories;

pub(super) type Point = [f64; 2];

#[derive(Clone, Copy, Serialize)]
pub(super) enum Ink {
    Member,
    Skeleton,
    MomentMinus,
    MomentPlus,
    Good,
    Caution,
    Excess,
    Unrated,
    Slab,
    Positive,
    Negative,
    Displaced,
    Axis,
    Brace,
    Wall,
    Node,
    Support,
    Panel,
    Column,
    Opening,
    OpeningPlan,
    Steel,
    Concrete,
    Rebar,
    Hoop,
    Pass,
    Fail,
    Unknown,
    Reference,
    Excluded,
    FloorLoad(usize),
    Story(usize),
}

#[derive(Serialize)]
pub(super) struct Item {
    pub label: String,
    pub detail: String,
    pub target: Option<String>,
    pub ink: Ink,
    pub point_mm: Option<Point>,
    #[serde(skip)]
    pub caption: Option<Caption>,
}

#[derive(Clone, Copy, Serialize)]
#[serde(untagged)]
pub(super) enum HorizontalAxis {
    Number(&'static str),
    Drift(&'static str),
    StoryDrift(&'static str),
    Force(&'static str),
}

impl HorizontalAxis {
    pub fn format(self, value: f64, number: fn(f64) -> String) -> String {
        match self {
            Self::Drift(_) | Self::StoryDrift(_) => display::drift(value),
            Self::Number(_) | Self::Force(_) => number(value),
        }
    }

    pub fn label(self) -> &'static str {
        match self {
            Self::Number(label)
            | Self::Drift(label)
            | Self::StoryDrift(label)
            | Self::Force(label) => label,
        }
    }
}

#[derive(Serialize)]
pub(super) struct Plot {
    pub x: HorizontalAxis,
    pub y: &'static str,
    pub samples: Vec<Sample>,
    pub levels: Vec<f64>,
    #[serde(skip_serializing_if = "Vec::is_empty")]
    pub curves: Vec<StoryCurve>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub absolute_response: Option<AbsoluteResponse>,
}

#[derive(Serialize)]
pub(super) struct AbsoluteResponse {
    pub qun: Vec<RequiredShear>,
}

#[derive(Serialize)]
pub(super) struct RequiredShear {
    pub layer: usize,
    pub name: String,
    pub qun_kn: f64,
}

#[derive(Serialize)]
pub(super) struct StoryCurve {
    pub layer: usize,
    pub name: String,
    pub run_id: String,
    pub start: usize,
    pub count: usize,
    pub ds_index: Option<usize>,
    pub qu_index: Option<usize>,
}

#[derive(Serialize)]
pub(super) struct Sample {
    pub xy: Option<Point>,
    pub join: bool,
    pub marked: bool,
}

#[derive(Serialize)]
pub(super) struct Evaluation {
    pub run_id: String,
    pub purpose: sepika_solver::nonlinear::pushover::story_response::EvaluationPurpose,
    pub step: u32,
}

#[derive(Serialize)]
pub(super) struct Figure {
    #[serde(skip)]
    pub expanded: bool,
    pub id: String,
    pub file: String,
    pub title: String,
    #[serde(skip)]
    pub load_label: String,
    pub chapter: &'static str,
    pub snapshot: String,
    pub sources: Vec<String>,
    #[serde(skip_serializing_if = "Vec::is_empty")]
    pub evaluations: Vec<Evaluation>,
    pub legend: &'static str,
    pub items: Vec<Item>,
    pub gaps: Vec<String>,
    #[serde(skip)]
    pub shapes: Vec<Shape>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub plot: Option<Plot>,
}

pub(super) struct Caption {
    pub offset: Point,
    pub lines: Vec<String>,
}

pub(super) enum Shape {
    Path(Vec<Point>, Ink, Option<usize>),
    Circle(Point, f64, Ink),
    Ordinate(Point, Point, Ink),
    Grid(usize, f64, String),
    Dimension(usize, f64, f64),
}

fn member_offset([a, b]: [Point; 2], xi: f64) -> Point {
    let [dx, dy] = [b[0] - a[0], b[1] - a[1]];
    let inward = if xi < 0.25 {
        1.
    } else if xi > 0.75 {
        -1.
    } else {
        0.
    };
    if dx.abs() >= dy.abs() {
        [dx.signum() * inward * 45., -34.]
    } else {
        [48., -dy.signum() * inward * 41.]
    }
}

impl Figure {
    fn new(
        kind: &str,
        number: usize,
        chapter: &Chapter,
        title: String,
        snapshot: &str,
        legend: &'static str,
    ) -> Self {
        let id = format!("{kind}-{number:03}");
        Self {
            expanded: false,
            id: id.clone(),
            file: format!("figures/{kind}/{id}.svg"),
            title,
            load_label: String::new(),
            chapter: chapter.html,
            snapshot: snapshot.into(),
            sources: Vec::new(),
            evaluations: Vec::new(),
            legend,
            shapes: Vec::new(),
            plot: None,
            items: Vec::new(),
            gaps: Vec::new(),
        }
    }

    pub(super) fn drawing_items(&self) -> impl Iterator<Item = &Item> {
        self.items
            .iter()
            .enumerate()
            .filter(|(i, _)| {
                self.plot
                    .as_ref()
                    .is_none_or(|plot| plot.curves.is_empty() || plot.samples[*i].marked)
            })
            .map(|(_, item)| item)
    }

    fn axes(&mut self, x: HorizontalAxis, y: &'static str) {
        self.plot = Some(Plot {
            x,
            y,
            samples: Vec::new(),
            levels: Vec::new(),
            curves: Vec::new(),
            absolute_response: None,
        });
    }

    fn level(&mut self, y: f64) {
        self.plot.as_mut().unwrap().levels.push(y);
    }

    fn sample(
        &mut self,
        xy: Option<Point>,
        join: bool,
        marked: bool,
        ink: Ink,
        text: (String, String),
        target: &str,
    ) {
        self.plot
            .as_mut()
            .unwrap()
            .samples
            .push(Sample { xy, join, marked });
        self.item(None, ink, text.0, text.1, Some(target.into()));
    }

    fn item(
        &mut self,
        p: Option<Point>,
        ink: Ink,
        label: String,
        detail: String,
        target: Option<String>,
    ) {
        self.items.push(Item {
            label,
            detail,
            target,
            point_mm: p,
            caption: None,
            ink,
        });
    }

    fn caption(&mut self, offset: Point, lines: Vec<String>) {
        self.items.last_mut().unwrap().caption = Some(Caption { offset, lines });
    }

    fn path(&mut self, points: Vec<Point>, ink: Ink) {
        self.shapes.push(Shape::Path(points, ink, None));
    }
    fn rect(&mut self, [x, y]: Point, w: f64, h: f64, ink: Ink) {
        self.path(
            vec![[x, y], [x + w, y], [x + w, y + h], [x, y + h], [x, y]],
            ink,
        );
    }
    fn grid(&mut self, axis: usize, mut ticks: Vec<(f64, String)>) {
        ticks.retain(|(x, _)| x.is_finite());
        ticks.sort_by(|a, b| a.0.total_cmp(&b.0));
        for pair in ticks.windows(2) {
            if pair[0].0 != pair[1].0 {
                self.shapes
                    .push(Shape::Dimension(axis, pair[0].0, pair[1].0));
            }
        }
        for (v, name) in ticks {
            self.shapes.push(Shape::Grid(axis, v, name));
        }
    }
}

impl Chapter {
    fn add_figure(&mut self, fig: Figure) {
        self.blocks.push(Block::Figure(Box::new(fig)));
    }
    pub(super) fn figures(&self) -> impl Iterator<Item = &Figure> {
        self.blocks.iter().filter_map(|b| {
            if let Block::Figure(f) = b {
                Some(f.as_ref())
            } else {
                None
            }
        })
    }
}

fn drawing_chapter() -> Chapter {
    Chapter {
        title: "構造図",
        html: "index.html",
        markdown: "",
        data: "",
        blocks: vec![],
        listings: vec![],
    }
}

pub(super) fn model_sheets(model: &Model) -> Chapter {
    let mut c = drawing_chapter();
    let (views, gaps) = frames::frames(model, &model.axes);
    frames::model_drawings(&mut c, model, &views, gaps);
    sections::draw(&mut c, model, &[], None);
    c
}

impl Report<'_> {
    pub(super) fn result_sheets(&self) -> Chapter {
        let mut c = drawing_chapter();
        let mut number = 0;
        for (i, a) in self.analysis.iter().enumerate() {
            let model = &self.inputs[&a.snapshot_id].model;
            a.moment_view(&mut c, model, i + 1);
            a.draw(&mut c, model, &mut number, self.load_direction(&a.key));
        }
        if let Some(run) = &self.checks.source_id {
            self.check_drawings(&mut c);
            self.floor_drawings(&mut c);
            sections::draw(&mut c, self.model, self.checks.bars, Some(run));
        }
        c
    }

    pub(super) fn input_drawings(
        &self,
        c: &mut Chapter,
        loads: &mut Chapter,
        cases: &[ReportLoad<'_>],
    ) {
        let (views, gaps) = frames::frames(self.model, &self.model.axes);
        frames::model_drawings(c, self.model, &views, gaps);
        self.load_drawings(loads, cases, &views);
        sections::draw(
            c,
            self.model,
            self.checks.bars,
            self.checks.source_id.as_deref(),
        );
    }
    pub(super) fn check_drawings(&self, c: &mut Chapter) {
        if let Some(source) = self
            .sources
            .iter()
            .find(|s| Some(&s.id) == self.checks.source_id.as_ref())
        {
            checks::draw(c, &source.snapshot_id, self.model, self);
        } else {
            c.note("このモデルに対応する検定記録がないため断面検定比図はありません。");
        }
    }
}
