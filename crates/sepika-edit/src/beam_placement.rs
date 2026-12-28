use crate::{EditCommand, Noop, RejectedEdit};
use sepika_core::geom::vec3::{add, dist};
use sepika_core::model::{
    ElementData, ElementKind, FrameSectionUse, LoadSource, MemberLoad, MemberLoadExtent,
    MemberLoadKind, Model, SupportMemberId,
};

/// 大梁・柱・ブレースの解析偏心、小梁・間柱の端別偏心を全体XYZ `[mm]`、i端・j端の順で設定する。
pub struct SetMemberEndOffsets {
    pub member: SupportMemberId,
    pub value: [[f64; 3]; 2],
}

impl SetMemberEndOffsets {
    /// 主架構の端別偏心を入力できる部材か。
    pub fn supports_primary(model: &Model, e: &ElementData) -> bool {
        (e.kind.is_primary_frame_support() || matches!(e.kind, ElementKind::Brace))
            && model.element_section(e).is_some_and(|s| {
                matches!(
                    s.frame_use,
                    Some(
                        FrameSectionUse::Girder | FrameSectionUse::Column | FrameSectionUse::Brace
                    )
                )
            })
    }
}

impl EditCommand for SetMemberEndOffsets {
    fn affects_calculation(&self, _model: &sepika_core::model::Model) -> bool {
        match self.member {
            SupportMemberId::Primary(_) => true,
            SupportMemberId::Secondary(id) => _model.secondary_member(id).is_some_and(|sm| {
                sm.kind == sepika_core::model::SecondaryMemberKind::Beam
                    && sm.end_offsets_mm.map(|p| p[2]) != self.value.map(|p| p[2])
            }),
        }
    }
    fn apply(&self, model: &mut Model) -> Box<dyn EditCommand> {
        let reject = |reason: String| -> Box<dyn EditCommand> {
            Box::new(RejectedEdit(format!(
                "部材 {:?} のXYZ偏心: {reason}",
                self.member
            )))
        };
        if !self.value.iter().flatten().all(|v| v.is_finite()) {
            return reject("各成分に有限値が必要です".into());
        }
        let (actual_ends, old) = match self.member {
            SupportMemberId::Primary(id) => {
                let Some(e) = model.element(id) else {
                    return reject("部材がありません".into());
                };
                if !Self::supports_primary(model, e) {
                    return reject("大梁・柱・ブレースではありません".into());
                }
                let mut candidate = e.clone();
                candidate.end_offsets_mm = self.value;
                let actual_ends = match model.primary_frame_axis_ends(&candidate) {
                    Ok(Some(ends)) => ends,
                    Ok(None) => {
                        let [i, j] = e.nodes.as_slice() else {
                            return reject("基準節点が不正です".into());
                        };
                        let Some((i, j)) = model.node(*i).zip(model.node(*j)) else {
                            return reject("基準節点が不正です".into());
                        };
                        [i.coord, j.coord]
                    }
                    Err(reason) => return reject(reason),
                };
                (actual_ends, e.end_offsets_mm)
            }
            SupportMemberId::Secondary(id) => {
                let Some(sm) = model.secondary_member(id) else {
                    return reject("小梁がありません".into());
                };
                let Some((a, b)) = model.secondary_member_end_points(sm) else {
                    return reject("支持アンカーを解決できません".into());
                };
                (
                    [add(a, self.value[0]), add(b, self.value[1])],
                    sm.end_offsets_mm,
                )
            }
        };
        if old == self.value {
            return Box::new(Noop);
        }
        let length_mm = dist(actual_ends[0], actual_ends[1]);
        if !length_mm.is_finite() || length_mm <= 0.0 {
            return reject("実材軸長は有限な正値でなければなりません".into());
        }
        let mut loads = Vec::new();
        if let SupportMemberId::Primary(id) = self.member {
            for (case_index, case) in model.load_cases.iter().enumerate() {
                for (load_index, load) in case.member.iter().enumerate() {
                    if load.elem != id || load.source != LoadSource::Manual {
                        continue;
                    }
                    if matches!(load.extent, MemberLoadExtent::Following { .. }) {
                        continue;
                    }
                    let mut next = load.clone();
                    if next.extent == MemberLoadExtent::FullLengthUniform {
                        if let MemberLoadKind::Distributed { a, b, .. } = &mut next.kind {
                            *a = 0.0;
                            *b = length_mm;
                        }
                    }
                    if let Err(reason) = next.validate_extent(length_mm) {
                        return reject(format!(
                            "荷重ケース {} member[{}] 荷重「{}」: {reason}",
                            case.id.0, load_index, load.name
                        ));
                    }
                    loads.push((case_index, load_index, next));
                }
            }
        }
        match self.member {
            SupportMemberId::Primary(id) => model.elements[id.index()].end_offsets_mm = self.value,
            SupportMemberId::Secondary(id) => {
                crate::secondary::find_secondary_mut(model, id)
                    .unwrap()
                    .end_offsets_mm = self.value
            }
        }
        let saved = loads
            .into_iter()
            .map(|(case, index, load)| {
                let old = std::mem::replace(&mut model.load_cases[case].member[index], load);
                (case, index, old)
            })
            .collect();
        Box::new(RestoreMemberEndOffsets {
            command: Self {
                member: self.member,
                value: old,
            },
            loads: saved,
        })
    }
    fn label(&self) -> &str {
        "部材の端別XYZ偏心変更"
    }
}

struct RestoreMemberEndOffsets {
    command: SetMemberEndOffsets,
    loads: Vec<(usize, usize, MemberLoad)>,
}

impl EditCommand for RestoreMemberEndOffsets {
    fn affects_calculation(&self, _model: &sepika_core::model::Model) -> bool {
        self.command.affects_calculation(_model)
    }
    fn apply(&self, model: &mut Model) -> Box<dyn EditCommand> {
        let inverse = self.command.apply(model);
        if inverse.rejection().is_some() || inverse.is_noop() {
            return inverse;
        }
        for (case, index, load) in &self.loads {
            model.load_cases[*case].member[*index] = load.clone();
        }
        inverse
    }
    fn label(&self) -> &str {
        self.command.label()
    }
}
