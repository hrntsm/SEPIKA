use super::*;
use std::collections::BTreeMap;

/// 部材種別・符号は入力材の中央断面で照合する。階の指定では用途を絞ることができる。
#[derive(Clone, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub enum WeightScope {
    Story(StoryId, Option<FrameSectionUse>),
    Kind(FrameSectionUse),
    Mark(FrameSectionUse, String),
    Member(SupportMemberId),
    Node(NodeId),
}

#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub enum WeightValue {
    SteelFactor(f64),
    Coating {
        kind: FireproofKind,
        area_n_mm2: f64,
    },
    Finish {
        area_n_mm2: f64,
    },
    Area {
        area_n_mm2: f64,
        width_mm: f64,
    },
    Line {
        line_n_mm: f64,
    },
    Point {
        weight_n: f64,
    },
}

impl WeightValue {
    pub fn validate(self) -> Result<(), String> {
        let valid = match self {
            Self::SteelFactor(v) => v.is_finite() && v > 0.,
            Self::Coating { area_n_mm2, kind } => {
                area_n_mm2.is_finite()
                    && area_n_mm2 >= 0.
                    && (kind != FireproofKind::None || area_n_mm2 == 0.)
            }
            Self::Finish { area_n_mm2 } => area_n_mm2.is_finite() && area_n_mm2 >= 0.,
            Self::Area {
                area_n_mm2,
                width_mm,
            } => area_n_mm2 > 0. && width_mm > 0. && (area_n_mm2 * width_mm).is_finite(),
            Self::Line { line_n_mm } => line_n_mm.is_finite() && line_n_mm > 0.,
            Self::Point { weight_n } => weight_n.is_finite() && weight_n > 0.,
        };
        if valid {
            Ok(())
        } else {
            Err("重量・負担幅・倍率を確認してください。0 を指定できるのは被覆と仕上げです".into())
        }
    }

    pub fn line_n_mm(self) -> Option<f64> {
        match self {
            Self::Area {
                area_n_mm2,
                width_mm,
            } => Some(area_n_mm2 * width_mm),
            Self::Line { line_n_mm } => Some(line_n_mm),
            _ => None,
        }
    }
}

#[derive(Clone, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct WeightAssignment {
    pub scope: WeightScope,
    pub name: String,
    pub value: WeightValue,
}

#[derive(Clone, Debug, Default, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct WeightSettings {
    pub specs: BTreeMap<String, WeightValue>,
    pub assignments: Vec<WeightAssignment>,
}

impl Model {
    pub fn weight_assignment(
        &self,
        id: SupportMemberId,
        kind: WeightComponent,
    ) -> Result<Option<&WeightAssignment>, String> {
        if self.weight_settings.assignments.is_empty() {
            return Ok(None);
        }
        let mut found = None;
        let mut story = None;
        let usage = self.weight_usage(id);
        for a in &self.weight_settings.assignments {
            if a.value.component() != Some(kind) {
                continue;
            }
            let applies = match &a.scope {
                WeightScope::Member(target) => *target == id,
                WeightScope::Mark(u, name) => {
                    Some(*u) == usage
                        && self.weight_section(id).is_some_and(|sec| sec.name == *name)
                }
                WeightScope::Kind(u) => Some(*u) == usage,
                WeightScope::Story(level, u) if u.is_none() || *u == usage => {
                    let resolved = match story {
                        Some(v) => v,
                        None => self
                            .weight_story(id)
                            .ok_or_else(|| format!("{id:?} の自重条件の所属階を解決できません"))?,
                    };
                    story = Some(resolved);
                    *level == resolved
                }
                _ => false,
            };
            if !applies {
                continue;
            }
            if found.is_some() {
                return Err(format!(
                    "{id:?} の{}が複数指定されています。適用範囲を確認してください",
                    kind.label()
                ));
            }
            found = Some(a);
        }
        Ok(found)
    }

    /// 鋼材の躯体に用いる倍率。個別の重量指定は入力材の中央断面で判定する。
    pub fn member_steel_factor(&self, id: SupportMemberId) -> Result<f64, String> {
        if let Some(WeightAssignment {
            value: WeightValue::SteelFactor(f),
            ..
        }) = self.weight_assignment(id, WeightComponent::Factor)?
        {
            if !f.is_finite() || *f <= 0. {
                return Err("鉄骨重量割増率は正の有限値が必要です".into());
            }
            return Ok(*f);
        }
        let Some(cfg) = &self.load_cfg else {
            return Ok(1.);
        };
        if cfg.steel_weight_factor.is_nan() {
            return Err(format!("{id:?} の鉄骨重量割増率が非有限（NaN）です"));
        }
        Ok(cfg.effective_steel_factor())
    }

    pub fn member_finish_n_mm2(
        &self,
        id: SupportMemberId,
        base: Option<f64>,
    ) -> Result<f64, String> {
        if let Some(WeightAssignment {
            value: WeightValue::Finish { area_n_mm2 },
            ..
        }) = self.weight_assignment(id, WeightComponent::Finish)?
        {
            if base.is_some_and(|x| x != 0.) {
                return Err(format!("{id:?} の仕上げ面重量が既存条件と重複しています"));
            }
            return Ok(*area_n_mm2);
        }
        Ok(base.unwrap_or(0.))
    }
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub enum WeightComponent {
    Factor,
    Coating,
    Finish,
}

impl WeightComponent {
    pub fn label(self) -> &'static str {
        match self {
            Self::Factor => "鉄骨重量割増率",
            Self::Coating => "耐火被覆",
            Self::Finish => "仕上げ",
        }
    }
}

impl WeightValue {
    pub fn component(self) -> Option<WeightComponent> {
        match self {
            Self::SteelFactor(_) => Some(WeightComponent::Factor),
            Self::Finish { .. } => Some(WeightComponent::Finish),
            Self::Coating { .. } => Some(WeightComponent::Coating),
            _ => None,
        }
    }
}
impl WeightSettings {
    pub fn is_empty(&self) -> bool {
        self.specs.is_empty() && self.assignments.is_empty()
    }
}

impl WeightScope {
    pub fn target(&self) -> Option<SupportMemberId> {
        match self {
            Self::Member(id) => Some(*id),
            _ => None,
        }
    }
}

impl Model {
    /// 主架構は高い側の節点、小梁・二次部材の間柱は支持軸の上端の標高を用いる。
    pub fn weight_story(&self, id: SupportMemberId) -> Option<StoryId> {
        let z_mm = match id {
            SupportMemberId::Primary(e) => self
                .element(e)?
                .nodes
                .iter()
                .map(|&n| self.node(n).map(|n| n.coord[2]))
                .collect::<Option<Vec<_>>>()?
                .into_iter()
                .reduce(f64::max)?,
            SupportMemberId::Secondary(i) => {
                let (a, b, _) = self.secondary_member_axis(self.secondary_member(i)?)?;
                a[2].max(b[2])
            }
        };
        self.story_at(&self.story_spans(), z_mm)
    }

    pub fn weight_section(&self, id: SupportMemberId) -> Option<&Section> {
        match id {
            SupportMemberId::Primary(e) => self.element_section(self.element(e)?),
            SupportMemberId::Secondary(i) => self.section(self.secondary_member(i)?.section?),
        }
    }

    pub fn weight_is_steel(&self, id: SupportMemberId) -> bool {
        self.weight_section(id)
            .and_then(|sec| self.materials.get(sec.material?.index()))
            .is_some_and(|mat| mat.fc.is_none())
    }

    pub fn weight_usage(&self, id: SupportMemberId) -> Option<FrameSectionUse> {
        match id {
            SupportMemberId::Primary(_) => self.weight_section(id)?.frame_use,
            SupportMemberId::Secondary(i) => Some(self.secondary_member(i)?.kind.section_use()),
        }
    }
}

impl WeightSettings {
    pub fn extra_line_n_mm(&self, id: SupportMemberId) -> Result<f64, String> {
        let w: f64 = self
            .assignments
            .iter()
            .filter(|a| a.scope == WeightScope::Member(id))
            .filter_map(|a| a.value.line_n_mm())
            .sum();
        if w.is_finite() && w >= 0. {
            Ok(w)
        } else {
            Err("付加線重量の合計が不正です".into())
        }
    }

    pub fn validate(&self, model: &Model) -> Result<(), String> {
        use WeightScope::*;
        for (name, value) in &self.specs {
            if name.trim().is_empty() {
                return Err("重量仕様には符号が必要です".into());
            }
            value.validate()?;
        }
        for a in &self.assignments {
            a.value.validate()?;
            if let Mark(usage, ref name) = a.scope {
                if !model
                    .sections
                    .iter()
                    .any(|s| s.name == *name && s.frame_use == Some(usage))
                {
                    return Err(format!(
                        "重量指定の符号 {name} が存在しません。指定を先に解除してください"
                    ));
                }
                if matches!(
                    a.value,
                    WeightValue::Coating { .. } | WeightValue::SteelFactor(_)
                ) && !model.sections.iter().any(|s| {
                    s.name == *name
                        && s.frame_use == Some(usage)
                        && s.material
                            .and_then(|id| model.materials.get(id.index()))
                            .is_some_and(|m| m.fc.is_none())
                }) {
                    return Err(format!("符号 {name} に対象となる鋼材がありません"));
                }
            }
            if matches!(a.value, WeightValue::Coating { .. })
                && matches!(
                    a.scope,
                    Mark(FrameSectionUse::Post | FrameSectionUse::Brace, _)
                        | Story(_, Some(FrameSectionUse::Post | FrameSectionUse::Brace))
                )
            {
                return Err("耐火被覆はS柱・S大梁・S小梁に指定してください".into());
            }
            if let Some(target) = a.scope.target() {
                if model.weight_section(target).is_none() {
                    return Err(format!(
                        "重量「{}」の対象部材または断面がありません",
                        a.name
                    ));
                }
                if let SupportMemberId::Secondary(id) = target {
                    if model.secondary_member(id).is_some_and(|v| v.is_detached()) {
                        return Err(format!(
                            "二次部材 #{} の重量を伝達する支持先がありません",
                            id.0
                        ));
                    }
                }
                if matches!(
                    a.value,
                    WeightValue::Coating { .. } | WeightValue::SteelFactor(_)
                ) && !model.weight_is_steel(target)
                {
                    return Err("耐火被覆と鉄骨重量割増率の個別指定には鋼材を選んでください".into());
                }
                if matches!(a.value, WeightValue::Coating { .. })
                    && !matches!(
                        model.weight_usage(target),
                        Some(
                            FrameSectionUse::Column
                                | FrameSectionUse::Girder
                                | FrameSectionUse::Beam
                        )
                    )
                {
                    return Err("耐火被覆はS柱・S大梁・S小梁に指定してください".into());
                }
                if let SupportMemberId::Primary(e) = target {
                    if model
                        .load_cfg
                        .as_ref()
                        .is_some_and(|c| c.dampers.iter().any(|d| d.elem == e))
                    {
                        return Err(format!("部材 #{} はダンパー総重量で指定済みです", e.0));
                    }
                    if !model.element(e).is_some_and(|v| v.is_member_load_target()) {
                        return Err(format!("部材 #{} は線材ではありません", e.0));
                    }
                }
            }
            let point = matches!(a.value, WeightValue::Point { .. });
            if point != matches!(a.scope, Node(_)) {
                return Err("集中重量の取付先を確認してください".into());
            }
            if a.value.line_n_mm().is_some() && !matches!(a.scope, Member(_)) {
                return Err("付加線重量は個別の部材に指定してください".into());
            }
            match &a.scope {
                Node(n) if model.node(*n).is_none() => {
                    return Err(format!("集中重量の節点 N{} がありません", n.0))
                }
                Node(n) if model.generated_masters.contains(n) => {
                    return Err(format!("集中重量「{}」の取付先 N{} は自動生成した剛床代表節点です。所属する構造節点を指定してください。", a.name, n.0))
                }
                Story(id, _) if !model.stories.iter().any(|v| v.id == *id) => {
                    return Err("自重条件の対象階がありません".into())
                }
                _ => {}
            }
        }
        Ok(())
    }
}
