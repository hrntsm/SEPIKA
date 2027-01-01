use sepika_core::model::{
    rc_wall_opening_unresolved_reason, wall_is_seismic, Model, WallDiagram, WallPlate,
};
use sepika_core::wall_expand::expand_wall_elements_owned;
use sepika_core::wall_region_rebuild::rebuild_wall_regions;

#[derive(Debug)]
pub struct WallPreview {
    pub diagram: Option<WallDiagram>,
    /// 層指標で認識した開口間の方立壁幅 \[mm\]。
    pub pier_widths_mm: Vec<f64>,
    pub intended: Option<bool>,
    pub seismic: Option<bool>,
    pub support: Result<Vec<f64>, String>,
    pub issue: Option<String>,
}

impl WallPreview {
    pub fn mismatch(&self) -> bool {
        matches!((self.intended,self.seismic),(Some(a),Some(b)) if a!=b)
    }
}

pub fn support_ratios(model: &Model, plate: &WallPlate) -> Result<Vec<f64>, String> {
    sepika_job::wall_support_ratios(model, plate).map_err(|err| err.to_string())
}

/// 未準備の入力では壁領域の所属を復元し、同一層に加算する開口間の区間数を返す。
pub fn check_pier_settings(
    model: &Model,
    story: sepika_core::ids::StoryId,
    settings: &sepika_core::model::IrregularitySettings,
) -> Result<usize, String> {
    let mut work = model.clone();
    work.stress_cfg.irregularity = settings.clone();
    if work.generated_wall_origins.is_empty() {
        rebuild_wall_regions(&mut work);
    }
    let expanded = sepika_core::wall_expand::with_wall_elements(&work);
    sepika_design_jp::secondary::story_metrics::validate_additional_walls(&expanded)?;
    Ok(
        sepika_design_jp::secondary::story_metrics::opening_piers(&expanded)
            .iter()
            .filter(|p| p.story == story)
            .count(),
    )
}

/// 壁版 ID 順。未解決の開口や未対応の解析条件には耐震判定を付けない。
pub fn preview(model: &Model) -> Vec<WallPreview> {
    if model.wall_plates.is_empty() {
        return vec![];
    }
    let mut work = model.clone();
    let work = if work.generated_wall_origins.is_empty() {
        rebuild_wall_regions(&mut work);
        expand_wall_elements_owned(work).0
    } else {
        work
    };
    let mut widths = vec![Vec::new(); model.wall_plates.len()];
    for pier in sepika_design_jp::secondary::story_metrics::opening_piers(&work) {
        let [x, y] = pier.start_mm;
        widths[pier.plate.index()].push((pier.end_mm[0] - x).hypot(pier.end_mm[1] - y));
    }
    let mut sources = vec![None; model.wall_plates.len()];
    for (&e, &id) in &work.generated_wall_origins {
        if let Some(v) = sources.get_mut(id.index()) {
            *v = work.element(e);
        }
    }
    model
        .wall_plates
        .iter()
        .map(|plate| {
            let intended = model.wall_plate_section(plate).and_then(|s| {
                if s.name.starts_with("EW") {
                    Some(true)
                } else if s.name.starts_with('W') {
                    Some(false)
                } else {
                    None
                }
            });
            let diagram = model.wall_diagram(plate);
            let detail = model.wall_layout(plate.id);
            let mut issue = detail.and_then(|_| diagram.as_ref().err().cloned());
            let seismic = if issue.is_some() || plate.section.is_none() {
                None
            } else if let Some(e) = sources[plate.id.index()] {
                issue = rc_wall_opening_unresolved_reason(e, &work);
                issue.is_none().then(|| wall_is_seismic(e, &work))
            } else {
                Some(false)
            };
            let support = support_ratios(model, plate);
            WallPreview {
                intended,
                seismic,
                diagram: diagram.ok(),
                pier_widths_mm: std::mem::take(&mut widths[plate.id.index()]),
                issue,
                support,
            }
        })
        .collect()
}
