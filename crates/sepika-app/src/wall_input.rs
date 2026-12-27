use sepika_core::model::{
    rc_wall_opening_unresolved_reason, wall_is_seismic, Model, WallDiagram, WallPlate,
};
use sepika_core::wall_expand::expand_wall_elements_owned;
use sepika_core::wall_region_rebuild::rebuild_wall_regions;

#[derive(Debug)]
pub struct WallPreview {
    pub diagram: Option<WallDiagram>,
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
            let divided = detail.is_some_and(|d| d.divided());
            let mut issue = detail.and_then(|row| match &diagram {
                Ok(g) => row.check_analysis(g).err(),
                Err(reason) => Some(reason.clone()),
            });
            let seismic = if issue.is_some() || plate.section.is_none() {
                None
            } else if let Some(e) = sources[plate.id.index()] {
                issue = rc_wall_opening_unresolved_reason(e, &work);
                issue.is_none().then(|| wall_is_seismic(e, &work))
            } else {
                Some(false)
            };
            let support = if divided {
                Err("各部分の接続先を確認してください".into())
            } else {
                support_ratios(model, plate)
            };
            WallPreview {
                intended,
                seismic,
                diagram: diagram.ok(),
                issue,
                support,
            }
        })
        .collect()
}
