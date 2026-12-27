use anyhow::{Result, bail};
use sepika_app::{
    app::App,
    geometry::{Frame, FrameSpec, FrameTarget, build_frame, frame_model, vec3::dist},
    ids::{SectionId, StoryId},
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
}
impl Member {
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
pub struct Project {
    pub path: Option<PathBuf>,
    pub title: String,
    pub model: Model,
    pub members: Vec<Member>,
    pub axes: Vec<Axis>,
    pub warnings: Vec<String>,
}

impl Project {
    pub fn example() -> Self {
        use sepika_app::{
            ids::MaterialId,
            model::{FrameSectionUse, Material, SectionShape, material_presets},
        };
        let mut model = frame_model(&FrameSpec {
            x_spans: vec![6000., 9000., 6000.],
            y_spans: vec![6000., 6000.],
            story_heights: vec![3600.; 3],
            story_names: ["1階", "2階", "3階", "R階"].map(String::from).to_vec(),
            with_slabs: false,
            ..Default::default()
        })
        .expect("表示例の架構");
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
        ] {
            let preset = presets
                .iter()
                .find(|p| p.name == grade)
                .expect("表示例の鋼材");
            model.materials.push(Material {
                id: MaterialId(id),
                name: grade.into(),
                category: preset.category,
                young: preset.young,
                poisson: preset.poisson,
                density: preset.density,
                shear: None,
                fc: preset.fc,
                fy: preset.fy,
                concrete_class: Default::default(),
                strength_factor: None,
            });
            let mut section = shape
                .input_section(SectionId(id), mark.into())
                .expect("表示例の断面");
            section.material = Some(MaterialId(id));
            section.frame_use = Some(usage);
            model.sections.push(section);
        }
        for e in &mut model.elements {
            let z = |i: usize| model.nodes[e.nodes[i].index()].coord[2];
            e.section = Some(SectionId(u32::from(z(0) != z(1))));
        }
        Self::from_model(model, None)
    }
    pub fn open(path: PathBuf) -> Result<Self> {
        let mut app = Box::<App>::default();
        app.open_project_from(path.clone());
        let state = app.state();
        if let Some(e) = &state.scoped.last_error {
            bail!("{e}");
        }
        let mut project = Self::from_model(state.model.clone(), Some(path));
        if let Some(notice) = &state.scoped.last_notice {
            project.warnings.push(notice.clone())
        }
        Ok(project)
    }
    fn from_model(model: Model, path: Option<PathBuf>) -> Self {
        let title = path
            .as_ref()
            .and_then(|p| p.file_name())
            .map(|n| n.to_string_lossy().into_owned())
            .unwrap_or_else(|| "青葉事務所 新築工事".into());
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
            let story = e
                .nodes
                .iter()
                .zip(&reference)
                .max_by(|(_, a), (_, b)| a[2].total_cmp(&b[2]))
                .and_then(|(id, _)| stories[id.index()]);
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
                support: Some(SupportMemberId::Primary(e.id)),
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
                support: Some(SupportMemberId::Secondary(m.id)),
            });
        }
        let mut plate =
            |key: String, kind, points: Option<Vec<Coord>>, section, story: Option<StoryId>| {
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
                    });
                } else {
                    warnings.push(format!("{key} の外周を取得できません"))
                }
            };
        for slab in &model.slabs {
            plate(
                format!("S{}", slab.id.0),
                "床板",
                slab.boundary_coords(&model),
                slab.plate.section,
                slab.reference_story
                    .or_else(|| slab_stories.get(&slab.id).copied())
                    .or_else(|| boundary_story(&slab.boundary_nodes(&model)?)),
            );
        }
        for wall in &model.wall_plates {
            plate(
                format!("W{}", wall.id.0),
                "壁板",
                wall.boundary_coords(&model),
                wall.section,
                wall_stories
                    .get(&wall.id)
                    .copied()
                    .or_else(|| boundary_story(&wall.boundary_nodes(&model)?)),
            );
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
        Self {
            path,
            title,
            model,
            members,
            axes,
            warnings,
        }
    }
    pub fn plan(&self, index: usize) -> Option<Frame> {
        build_frame(
            &self.model,
            FrameTarget::Story(self.model.stories.get(index)?.id),
        )
    }
    pub fn elevation(&self, index: usize) -> Option<Frame> {
        let a = self.axes.get(index)?;
        build_frame(
            &self.model,
            FrameTarget::Axis {
                group: a.group,
                axis: a.index,
            },
        )
    }
    pub fn level(&self, index: usize) -> &str {
        self.model
            .stories
            .get(index)
            .map_or("全体投影", |s| &s.name)
    }
    pub fn axis(&self, index: usize) -> &str {
        self.axes.get(index).map_or("全体投影", |a| &a.name)
    }
    pub fn story(&self, m: &Member) -> &str {
        self.model
            .stories
            .iter()
            .find(|s| Some(s.id) == m.story)
            .map_or("—", |s| &s.name)
    }
    pub fn section(&self, m: &Member, pos: usize) -> Option<&Section> {
        self.model.section(m.sections[pos]?)
    }
    pub fn mark(&self, m: &Member) -> &str {
        self.section(m, 1).map_or("—", |s| &s.name)
    }
    pub fn material(&self, m: &Member) -> &str {
        self.section(m, 1)
            .and_then(|s| s.material)
            .and_then(|id| self.model.materials.get(id.index()))
            .map_or("—", |m| &m.name)
    }
    pub fn size(&self, m: &Member, pos: usize) -> String {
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
    pub fn on_axis(&self, m: &Member, a: &Axis) -> bool {
        let listed = &self.model.axes[a.group].axes[a.index].nodes;
        m.reference.iter().enumerate().all(|(j, &p)| {
            a.contains(p)
                || m.element
                    .is_some_and(|i| listed.contains(&self.model.elements[i].nodes[j]))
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
            (p.model.stories.len(), p.axes.len(), p.members.len()),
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
