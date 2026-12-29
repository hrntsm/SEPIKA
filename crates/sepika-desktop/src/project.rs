use anyhow::{Result, bail};
use sepika_app::{
    app::App,
    geometry::{Frame, FrameSpec, FrameTarget, build_frame, frame_model, vec3::dist},
    ids::{SectionId, SlabId, StoryId, WallPlateId},
    model::{ElementKind, MemberPosition, Model, Section, SupportMemberId},
};
use std::path::PathBuf;

pub type Coord = [f64; 3];

pub struct Member {
    pub key: String,
    pub kind: &'static str,
    pub story: Option<StoryId>,
    pub sections: [Option<SectionId>; 3],
    pub reference: Vec<Coord>,
    pub actual: Vec<Coord>,
    pub element: Option<usize>,
    pub support: Option<SupportMemberId>,
    pub slab: Option<SlabId>,
    pub wall: Option<WallPlateId>,
    pub edge: Option<usize>,
}
impl Member {
    pub fn is_source(&self, source: sepika_app::analysis::GravitySource) -> bool {
        use sepika_app::analysis::GravitySource::*;
        match source {
            Slab(id, _) => self.slab == Some(id),
            Edge(i, _) => self.edge == Some(i),
            Wall(id) => self.wall == Some(id),
            Post(id) => self.support == Some(SupportMemberId::Secondary(id)),
            FramePost(id) => self.support == Some(SupportMemberId::Primary(id)),
        }
    }
    pub fn length(&self) -> String {
        match self.actual.as_slice() {
            [a, b] => format!("{:.0}", dist(*a, *b)),
            _ => "—".into(),
        }
    }
    pub fn plate(&self) -> bool {
        self.actual.len() > 2
    }
}

pub struct Axis {
    pub name: String,
    group: usize,
    index: usize,
    pub line: Option<([f64; 2], f64)>,
}
impl Axis {
    pub fn contains(&self, p: Coord) -> bool {
        self.line
            .is_some_and(|([x, y], d)| (x * p[0] + y * p[1] - d).abs() <= 1.)
    }
}
#[derive(Default)]
pub struct Output {
    pub drawings: bool,
    pub options: sepika_app::app::ReportOptions,
    pub format: sepika_app::app::ReportFormat,
    pub print: sepika_app::app::PrintOptions,
    pub ready: Option<Result<std::sync::Arc<sepika_app::app::ReportOutput>, String>>,
}

pub struct Project {
    pub output: Output,
    pub path: Option<PathBuf>,
    pub title: String,
    pub session: Box<App>,
    pub created: bool,
    pub members: Vec<Member>,
    pub axes: Vec<Axis>,
    pub warnings: Vec<String>,
    pub edges: Vec<sepika_app::model::EdgeShape>,
    pub walls: Vec<sepika_app::wall_input::WallPreview>,
    pub splice_mm: std::collections::BTreeMap<sepika_app::ids::ElemId, Result<Vec<f64>, String>>,
    pub review: Option<sepika_app::app::frame_review::FrameReview>,
    pub topology: sepika_app::model::FrameTopology,
    pub profiles: std::collections::BTreeMap<
        sepika_app::ids::ElemId,
        [Option<sepika_app::model::ResolvedGirderEnd>; 2],
    >,
    pub analysis_stop: Option<String>,
    pub linear: Option<sepika_app::analysis::LinearPreview>,
    pub floor_checks: std::cell::OnceCell<Result<sepika_app::check_view::FloorChecks, String>>,
    pub ratios: Option<Result<sepika_app::app::ratio_preview::RatioPreview, String>>,
}

impl Project {
    pub fn member_label(&self, m: &Member) -> &'static str {
        if m.kind == "大梁"
            && m.element
                .and_then(|i| self.model().elements.get(i))
                .is_some_and(|e| self.model().is_foundation_girder(e))
        {
            "基礎梁"
        } else {
            m.kind
        }
    }

    pub fn example() -> Self {
        let mut model = Self::frame_input(
            FrameSpec {
                x_spans: vec![6000., 9000., 6000.],
                y_spans: vec![6000., 6000.],
                story_heights: vec![3600.; 3],
                story_names: ["1階", "2階", "3階", "R階"].map(String::from).to_vec(),
                with_slabs: false,
                ..Default::default()
            },
            0,
        )
        .expect("表示例の架構");
        for r in &mut model.floor_assignment_regions.regions {
            r.assignment = sepika_app::model::PlateAssignment::NoPlate;
        }
        for r in &mut model.wall_assignment_regions.regions {
            r.assignment = sepika_app::model::PlateAssignment::NoPlate;
        }
        let mut p = Self::from_frame(model).expect("表示例の鉄骨架構");
        p.title = "青葉事務所（床・壁なし）".into();
        p.created = false;
        p
    }
    pub fn create(spec: FrameSpec, mode: usize) -> Result<Self> {
        Self::from_frame(Self::frame_input(spec, mode)?)
    }
    fn frame_input(spec: FrameSpec, mode: usize) -> Result<Model> {
        use sepika_app::{
            ids::MaterialId,
            model::{FrameSectionUse, SectionShape, material_presets},
        };

        use sepika_app::model::{StandardRebar, WallBar, WallBars};
        let mut model = frame_model(&spec).map_err(anyhow::Error::msg)?;
        if mode >= 2 {
            model.elements.clear();
        }
        if mode == 3 {
            model.nodes.clear();
            for axis in model.axes.iter_mut().flat_map(|g| &mut g.axes) {
                axis.nodes.clear();
            }
        }

        let presets = material_presets();
        for (id, grade, mark, usage, shape) in [
            (
                0,
                "SN490",
                "G1",
                FrameSectionUse::Girder,
                SectionShape::SteelH {
                    height: 500.,
                    width: 200.,
                    web_thick: 10.,
                    flange_thick: 16.,
                    root_r: Some(13.),
                },
            ),
            (
                1,
                "BCR295",
                "C1",
                FrameSectionUse::Column,
                SectionShape::SteelBox {
                    height: 400.,
                    width: 400.,
                    thick: 16.,
                    horizontal_thick: 16.,
                    corner_r: Some(40.),
                },
            ),
            (
                2,
                "SN400",
                "B1",
                FrameSectionUse::Beam,
                SectionShape::SteelH {
                    height: 300.,
                    width: 150.,
                    web_thick: 6.5,
                    flange_thick: 9.,
                    root_r: Some(13.),
                },
            ),
            (
                3,
                "STKR400",
                "P1",
                FrameSectionUse::Post,
                SectionShape::SteelBox {
                    height: 200.,
                    width: 200.,
                    thick: 9.,
                    horizontal_thick: 9.,
                    corner_r: Some(22.5),
                },
            ),
            (
                4,
                "SS400",
                "BR1",
                FrameSectionUse::Brace,
                SectionShape::SteelH {
                    height: 200.,
                    width: 100.,
                    web_thick: 5.5,
                    flange_thick: 8.,
                    root_r: Some(11.),
                },
            ),
            (
                5,
                "Fc21",
                "S1",
                FrameSectionUse::Slab,
                SectionShape::RcSlab { thickness: 150. },
            ),
            (
                6,
                "Fc21",
                "EW1",
                FrameSectionUse::Wall,
                SectionShape::rc_wall(
                    180.,
                    WallBars::both(WallBar::single(StandardRebar::D10, 200.)),
                ),
            ),
            (
                7,
                "Fc21",
                "W1",
                FrameSectionUse::Wall,
                SectionShape::rc_wall(
                    150.,
                    WallBars::both(WallBar::single(StandardRebar::D10, 200.)),
                ),
            ),
        ] {
            let mut register = |grade: &str| -> Result<MaterialId> {
                if let Some(m) = model.materials.iter().find(|m| m.name == grade) {
                    return Ok(m.id);
                }
                let id = MaterialId(model.materials.len() as u32);
                let preset = presets
                    .iter()
                    .find(|p| p.name == grade)
                    .ok_or_else(|| anyhow::anyhow!("標準材料 {grade} が見つかりません"))?;
                model
                    .materials
                    .push(crate::editing::materials::standard(preset, id));
                Ok(id)
            };
            let mut section = shape
                .input_section(SectionId(id), mark.into())
                .map_err(anyhow::Error::msg)?;
            section.material = Some(register(grade)?);
            if usage == FrameSectionUse::Wall {
                let bar = register("SD295")?;
                section.rebar_material = Some(bar);
                section.shear_rebar_material = Some(bar);
            }
            section.frame_use = Some(usage);
            model.sections.push(section);
        }
        let mut horizontal = model.sections[4].clone();
        horizontal.id = SectionId(model.sections.len() as u32);
        horizontal.name = "HBR1".into();
        model.sections.push(horizontal);
        for e in &mut model.elements {
            let z = |i: usize| model.nodes[e.nodes[i].index()].coord[2];
            e.section = Some(SectionId(u32::from(z(0) != z(1))));
        }
        model
            .rebuild_assignment_regions()
            .map_err(anyhow::Error::msg)?;
        Ok(model)
    }
    fn from_frame(model: Model) -> Result<Self> {
        let mut app = Box::<App>::default();
        if !app.load_model(model) {
            bail!(
                "{}",
                app.state()
                    .scoped
                    .last_error
                    .as_deref()
                    .unwrap_or("架構を作成できません")
            )
        }
        let mut p = Self::from_session(app, None);
        p.created = true;
        Ok(p)
    }
    pub fn open(path: PathBuf) -> Result<Self> {
        let mut app = Box::<App>::default();
        app.open_project_from(path.clone());
        let state = app.state();
        if let Some(e) = &state.scoped.last_error {
            bail!("{e}");
        }
        let notice = state.scoped.last_notice.clone();
        let mut p = Self::from_session(app, Some(path));
        p.warnings.extend(notice);
        Ok(p)
    }
    pub fn model(&self) -> &Model {
        &self.session.state().model
    }
    pub fn unsaved(&self) -> bool {
        self.created || self.session.state().scoped.staleness.unsaved_changes
    }
    pub fn save(&mut self, path: PathBuf) -> Result<()> {
        self.session.save_project_to_opts(path.clone(), Some(true));
        if let Some(e) = &self.session.state().scoped.last_error {
            bail!("{e}")
        }
        self.created = false;
        self.title = path
            .file_name()
            .unwrap_or_default()
            .to_string_lossy()
            .into_owned();
        self.path = Some(path);
        Ok(())
    }
    fn from_session(session: Box<App>, path: Option<PathBuf>) -> Self {
        let title = path
            .as_ref()
            .and_then(|p| p.file_name())
            .map(|n| n.to_string_lossy().into_owned())
            .unwrap_or_else(|| "新規物件".into());
        let mut p = Self {
            output: Default::default(),
            path,
            title,
            session,
            created: false,
            members: vec![],
            axes: vec![],
            warnings: vec![],
            review: None,
            topology: Default::default(),
            profiles: Default::default(),
            edges: vec![],
            walls: vec![],
            splice_mm: Default::default(),
            analysis_stop: None,
            linear: None,
            ratios: None,
            floor_checks: Default::default(),
        };
        p.refresh();
        p
    }
    pub fn seismic_floor(
        &self,
        level: usize,
    ) -> Option<&sepika_app::app::frame_review::SeismicFloor> {
        let data = self.review.as_ref()?.seismic.as_ref()?.as_ref().ok()?;
        data.floors.iter().find(|f| f.top.index() == level)
    }
    pub fn prepared(&self) -> Option<&sepika_app::app::frame_review::PreparedFrame> {
        self.review.as_ref()?.prepared.as_ref()?.as_ref().ok()
    }
    pub fn segments(&self, m: &Member) -> &[sepika_app::model::FrameSegment] {
        m.element
            .and_then(|i| {
                self.topology
                    .segments
                    .get(&sepika_app::ids::ElemId(i as u32))
            })
            .map(Vec::as_slice)
            .unwrap_or_default()
    }
    pub fn segment_line(&self, m: &Member, index: usize, actual: bool) -> Option<[Coord; 2]> {
        let part = self.segments(m).get(index)?;
        let mm = part.nodes.map(|n| self.topology.nodes_mm[n.index()]);
        if actual && let ([a, b], [u, v]) = (m.reference.as_slice(), m.actual.as_slice()) {
            let length = dist(*a, *b);
            return Some(
                part.range_mm
                    .map(|s| std::array::from_fn(|k| u[k] + (v[k] - u[k]) * s / length)),
            );
        }
        Some(mm)
    }
    pub fn clear_analysis_views(&mut self) {
        self.linear = None;
        self.review = None;
        self.ratios = None;
        self.floor_checks.take();
        self.output.ready = None;
    }
    pub fn refresh(&mut self) {
        self.clear_analysis_views();
        let model = self.model();
        let mut members = vec![];
        let mut warnings = vec![];
        let stories = model.node_stories();
        let spans = model.story_spans();
        let top = |points: &[Coord]| {
            points
                .iter()
                .map(|p| p[2])
                .max_by(f64::total_cmp)
                .and_then(|z| model.story_at(&spans, z))
        };
        for (i, e) in model.elements.iter().enumerate() {
            let key = format!("#{}", e.id.0);
            let reference: Vec<_> = e
                .nodes
                .iter()
                .filter_map(|&id| model.node(id).map(|n| n.coord))
                .collect();
            if reference.is_empty() || reference.len() != e.nodes.len() {
                warnings.push(format!("{key} の節点を取得できません"));
                continue;
            }
            let story = model.input_member_story(e, &stories);
            let kind = match e.kind {
                ElementKind::Beam => model
                    .element_section(e)
                    .and_then(|s| s.frame_use)
                    .map_or("柱・梁", |u| u.label()),
                ElementKind::Brace => "ブレース",
                ElementKind::Wall => "壁",
                ElementKind::PanelZone => "仕口パネル",
                ElementKind::NodalSpring => "節点ばね",
                ElementKind::Damper => "ダンパー",
            };
            let actual = if reference.len() == 2 {
                model
                    .member_axis_coords(e)
                    .map(|a| a.to_vec())
                    .unwrap_or_else(|err| {
                        warnings.push(format!("{key} は節点間で表示　{err}"));
                        reference.clone()
                    })
            } else {
                reference.clone()
            };
            let end = |j| {
                model
                    .member_section_at(e, MemberPosition::end(j))
                    .map(|s| s.id)
            };
            members.push(Member {
                key,
                kind,
                story,
                sections: [end(0), e.section, end(1)],
                reference,
                actual,
                element: Some(i),
                slab: None,
                wall: None,
                support: Some(SupportMemberId::Primary(e.id)),
                edge: None,
            });
        }
        // SL 未入力でも境界節点に明示された所属階は有効。入力モデルに階を補記しない。
        let boundary_story = |nodes: &[sepika_app::ids::NodeId]| {
            nodes
                .iter()
                .filter_map(|&id| model.node(id))
                .max_by(|a, b| a.coord[2].total_cmp(&b.coord[2]))
                .and_then(|n| stories[n.id.index()])
        };
        let mut secondary_stories = std::collections::HashMap::new();
        let mut slab_stories = std::collections::HashMap::new();
        let mut wall_stories = std::collections::HashMap::new();
        for r in &model.floor_regions {
            if let Some(story) = boundary_story(&r.boundary) {
                secondary_stories.extend(r.secondary_beams.iter().map(|m| (m.id, story)));
                slab_stories.extend(r.slab_ids.iter().map(|&id| (id, story)));
            }
        }
        for r in &model.wall_regions {
            if let Some(story) = boundary_story(&r.boundary) {
                secondary_stories.extend(r.posts.iter().map(|m| (m.id, story)));
                wall_stories.extend(r.wall_plate_ids.iter().map(|&id| (id, story)));
            }
        }
        for (m, kind, prefix) in model
            .beams()
            .map(|m| (m, "小梁", "B"))
            .chain(model.posts().map(|m| (m, "間柱", "P")))
        {
            let key = format!("{prefix}{}", m.id.0);
            let Some((a, b)) = model.secondary_member_end_points(m) else {
                warnings.push(format!("{key} の端点を取得できません"));
                continue;
            };
            let reference = vec![a, b];
            let actual = match model.beam_placement(SupportMemberId::Secondary(m.id)) {
                Ok(p) => p.actual_ends.to_vec(),
                Err(e) => {
                    if m.end_offsets_mm != [[0.; 3]; 2] {
                        warnings.push(format!("{key} は基準線で表示　{e}"))
                    }
                    reference.clone()
                }
            };
            members.push(Member {
                key,
                kind,
                story: secondary_stories
                    .get(&m.id)
                    .copied()
                    .or_else(|| top(&reference)),
                sections: [m.section; 3],
                reference,
                actual,
                element: None,
                slab: None,
                wall: None,
                support: Some(SupportMemberId::Secondary(m.id)),
                edge: None,
            });
        }
        let mut plate = |key: String,
                         kind,
                         points: Option<Vec<Coord>>,
                         section,
                         story: Option<StoryId>,
                         slab,
                         wall| {
            if let Some(reference) = points.filter(|p| p.len() >= 3) {
                members.push(Member {
                    key,
                    kind,
                    story: story.or_else(|| top(&reference)),
                    sections: [section; 3],
                    actual: reference.clone(),
                    reference,
                    element: None,
                    support: None,
                    slab,
                    wall,
                    edge: None,
                });
            } else {
                warnings.push(format!("{key} の外周を取得できません"))
            }
        };
        for slab in &model.slabs {
            plate(
                format!("S{}", slab.id.0),
                "床板",
                slab.surface_coords(model)
                    .or_else(|| slab.boundary_coords(model)),
                slab.plate.section,
                slab.reference_story
                    .or_else(|| slab_stories.get(&slab.id).copied())
                    .or_else(|| boundary_story(&slab.boundary_nodes(model)?)),
                Some(slab.id),
                None,
            );
        }
        for wall in &model.wall_plates {
            plate(
                format!("壁版 #{}", wall.id.0),
                "壁版",
                wall.boundary_coords(model),
                wall.section,
                wall_stories
                    .get(&wall.id)
                    .copied()
                    .or_else(|| boundary_story(&wall.boundary_nodes(model)?)),
                None,
                Some(wall.id),
            );
        }
        let walls = sepika_app::wall_input::preview(model);
        for member in &mut members {
            if let Some(id) = member.wall {
                let info = &walls[id.index()];
                if info.mismatch() {
                    warnings.push(format!(
                        "壁版 #{}　{} の設計意図と自動判定が異なります。自動判定は{}です",
                        id.0,
                        self.mark(member),
                        if info.seismic == Some(true) {
                            "耐震壁"
                        } else {
                            "雑壁等"
                        }
                    ));
                }
                if let Some(g) = &info.diagram {
                    for pt in &mut member.actual {
                        for (x, n) in pt.iter_mut().zip(g.normal) {
                            *x += g.offset_mm * n;
                        }
                    }
                }
            }
        }
        let inspection = model.inspect_frame();
        let mut stop = inspection.linear_input().err();
        let edges = model.resolve_edge_slabs().unwrap_or_else(|reason| {
            stop = Some(reason);
            vec![]
        });
        for (index, (slab, shape)) in model.edge_slabs.iter().zip(&edges).enumerate() {
            warnings.extend(shape.supports.iter().flat_map(|s| s.warnings()));
            members.push(Member {
                key: format!("CS{}", index + 1),
                kind: slab.name(),
                story: model.input_member_story(&model.elements[slab.beam.index()], &stories),
                sections: [Some(slab.section); 3],
                actual: shape.outline.clone(),
                reference: shape.outline.clone(),
                element: None,
                support: None,
                slab: None,
                wall: None,
                edge: Some(index),
            });
        }
        let mut axes = vec![];
        for (group, g) in model.axes.iter().enumerate() {
            for (index, a) in g.axes.iter().enumerate() {
                let line = g.kind.offset_dir().zip(
                    a.distance
                        .zip(g.kind.distance_of(0., 0.))
                        .map(|(d, o)| d - o),
                );
                axes.push(Axis {
                    name: a.name.clone(),
                    group,
                    index,
                    line,
                });
            }
        }
        let topology = inspection.topology.unwrap_or_default();
        let splice_mm = model.splice_distances_mm(&model.member_splices);
        for (id, result) in &splice_mm {
            if let Err(message) = result {
                warnings.push(format!("継手 #{}　{message}", id.0));
            }
        }
        self.profiles = inspection.profiles;
        self.splice_mm = splice_mm;
        self.edges = edges;
        self.walls = walls;
        self.topology = topology;
        self.analysis_stop = stop;
        self.members = members;
        self.axes = axes;
        self.warnings = warnings;
    }
    pub fn plan(&self, index: usize) -> Option<Frame> {
        build_frame(
            self.model(),
            FrameTarget::Story(self.model().stories.get(index)?.id),
        )
    }
    pub fn elevation(&self, index: usize) -> Option<Frame> {
        let a = self.axes.get(index)?;
        build_frame(
            self.model(),
            FrameTarget::Axis {
                group: a.group,
                axis: a.index,
            },
        )
    }
    pub fn level(&self, index: usize) -> &str {
        self.model()
            .stories
            .get(index)
            .map_or("全体投影", |s| &s.name)
    }
    pub fn axis(&self, index: usize) -> &str {
        self.axes.get(index).map_or("全体投影", |a| &a.name)
    }
    pub fn story(&self, m: &Member) -> &str {
        self.model()
            .stories
            .iter()
            .find(|s| Some(s.id) == m.story)
            .map_or("—", |s| &s.name)
    }
    pub fn section(&self, m: &Member, pos: usize) -> Option<&Section> {
        self.model().section(m.sections[pos]?)
    }
    pub fn mark(&self, m: &Member) -> &str {
        self.section(m, 1).map_or("—", |s| &s.name)
    }
    pub fn material(&self, m: &Member) -> &str {
        self.section(m, 1)
            .and_then(|s| s.material)
            .and_then(|id| self.model().materials.get(id.index()))
            .map_or("—", |m| &m.name)
    }
    pub fn profile_member<'a>(&'a self, m: &'a Member, j: usize) -> &'a Member {
        let run = m
            .element
            .and_then(|i| self.model().girder_run(self.model().elements[i].id));
        run.filter(|_| j != 1)
            .and_then(|r| {
                let id = if j == 0 {
                    r.members.first()?
                } else {
                    r.members.last()?
                };
                self.members.iter().find(|v| v.element == Some(id.index()))
            })
            .unwrap_or(m)
    }

    pub fn profile_ends(&self, m: &Member) -> crate::editing::profile::Ends {
        match m.support {
            Some(SupportMemberId::Primary(id)) => {
                self.profiles.get(&id).copied().unwrap_or_default()
            }
            _ => [None; 2],
        }
    }
    pub fn size(&self, m: &Member, pos: usize) -> String {
        if pos != 1
            && let Some(end) = self.profile_ends(m)[pos / 2]
            && let Some(shape) = &self.model().girder_profiles[end.rule].shape
        {
            return shape.dimension_label();
        }
        let Some(s) = self.section(m, pos) else {
            return "—".into();
        };
        if let Some(shape) = &s.shape {
            shape.dimension_label()
        } else if let Some(t) = s.thickness {
            format!("t={t}")
        } else if s.depth > 0. && s.width > 0. {
            format!("{}×{}", s.depth, s.width)
        } else {
            "—".into()
        }
    }
    pub fn section_summary(&self, m: &Member) -> String {
        let mut text = format!("{}　{}", self.story(m), self.material(m));
        for (i, label) in ["i端", "中央", "j端"].into_iter().enumerate() {
            if i != 1 && m.plate() {
                continue;
            }
            if let Some(sec) = self.section(m, i) {
                text.push_str(&format!(
                    "\n{label}　{}　{}",
                    sec.display_name(),
                    self.size(m, i)
                ));
            }
        }
        if let Some(sh) = self.section(m, 1).and_then(|s| s.shape.as_ref())
            && let Some((main, shear)) = sh.rebar_sizes()
        {
            text.push_str(&format!("\n主筋 {main}　せん断補強筋 {shear}"));
        }
        text
    }
    pub fn on_axis(&self, m: &Member, a: &Axis) -> bool {
        let listed = &self.model().axes[a.group].axes[a.index].nodes;
        m.reference.iter().enumerate().all(|(j, &p)| {
            a.contains(p)
                || m.element
                    .is_some_and(|i| listed.contains(&self.model().elements[i].nodes[j]))
        })
    }
    pub fn grid(&self, m: &Member) -> String {
        self.axes
            .iter()
            .filter(|a| self.on_axis(m, a))
            .map(|a| a.name.as_str())
            .collect::<Vec<_>>()
            .join("・")
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn 既存物件を開いて架構と床板を取得する() {
        let p = Project::open(
            PathBuf::from(env!("CARGO_MANIFEST_DIR"))
                .join("../sepika-app/tests/fixtures/full_model.ovika"),
        )
        .unwrap();
        assert_eq!(p.members.iter().filter(|m| m.kind == "小梁").count(), 56);
        assert_eq!(p.members.iter().filter(|m| m.kind == "床板").count(), 82);
        assert!(p.members.iter().all(|m| m.story.is_some()));
        assert_eq!(
            p.story(p.members.iter().find(|m| m.key == "S79").unwrap()),
            "PHRFL"
        );
        assert_eq!(
            (p.model().stories.len(), p.axes.len(), p.members.len()),
            (5, 16, 253)
        );
        let beam = p.members.iter().find(|m| m.key == "#58").unwrap();
        assert_eq!(
            (p.story(beam), p.mark(beam), p.material(beam)),
            ("2FL", "GY1", "SN400B")
        );
        assert_eq!(p.grid(beam), "Y3");
        assert_eq!(
            beam.actual,
            [[1000., 13800., 4450.], [5000., 13800., 4450.]]
        );
        assert_eq!(beam.length(), "4000");
        assert!(p.warnings.is_empty());
    }
    #[test]
    fn 存在しない物件はエラーになる() {
        assert!(Project::open("missing.ovika".into()).is_err())
    }
}
