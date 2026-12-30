use super::{stiffness, values};
use sepika_app::{
    app::frame_review::{PreparedFrame, PreparedSegment},
    model::{EndCondition, Model, ZoneSource},
};

fn rotation(condition: Option<EndCondition>) -> String {
    match condition {
        None => "剛性なし".into(),
        Some(EndCondition::Fixed) => "剛接".into(),
        Some(EndCondition::Pinned) => "解放".into(),
        Some(EndCondition::SemiRigid { k_theta }) => {
            format!("ばね {} N·mm/rad", stiffness(k_theta))
        }
    }
}

pub(in crate::ui) fn details(
    frame: &PreparedFrame,
    part: &PreparedSegment,
    model: &Model,
) -> Vec<String> {
    let Some(beam) = &part.beam else {
        return vec!["軸力のみ".into()];
    };
    let zone = beam.zone;
    let mut lines = vec!["局所変位　i / j 端（mm）".into()];
    if beam.arms_mm != [[0.; 2]; 2] {
        lines.push("図の採用アーム　青 y ／ 桃 z".into());
    }
    if !frame.consider_rigid_zones {
        lines.push("剛域を考慮しない（仕口偏心は有効）".into());
    }
    for (axis, (name, lengths)) in [
        ("y", [zone.length_i, zone.length_j]),
        ("z", zone.local_z_lengths_mm()),
    ]
    .into_iter()
    .enumerate()
    {
        let pair = [0, 1].map(|side| {
            if !part.segment.original_ends[side] {
                return "分割点".into();
            }
            let source = match zone.sources()[axis][side] {
                ZoneSource::Auto => "自動",
                ZoneSource::Manual => "手動",
                ZoneSource::RequiresManual => return "要指定".into(),
            };
            format!("{source} {:.1}", lengths[side])
        });
        lines.push(format!("剛域 {name}　{}", pair.join(" / ")));
        lines.push(format!(
            "採用アーム {name}　{}",
            values(beam.arms_mm[axis], 1)
        ));
        lines.push(format!("可撓長 {name}　{:.1}", beam.flexible_mm[axis]));
    }
    let faces = [0, 1].map(|side| {
        if !part.segment.original_ends[side] {
            return "—".into();
        }
        [zone.face_i, zone.face_j][side].map_or_else(|| "未算定".into(), |x| format!("{x:.1}"))
    });
    lines.push(format!("検定フェース　{}", faces.join(" / ")));
    lines.push(format!(
        "仕口偏心　{}",
        values([zone.panel_offset_i, zone.panel_offset_j], 1)
    ));
    if let Some(yz) = beam.wall_release_yz {
        lines.push("壁側柱は下記に加えて面内両端ピン".into());
        lines.push(format!("解放回転軸 y / z　{}", values(yz, 4)));
    }
    for (side, name) in ["i", "j"].into_iter().enumerate() {
        let node = part.segment.nodes[side];
        if !part.segment.original_ends[side] {
            lines.push(format!("{name}端　分割点・連続"));
        } else {
            let base = if beam.column_base_end == Some(side) {
                "（柱脚ばね）"
            } else {
                ""
            };
            lines.push(format!("{name}端　局所軸回り{base}"));
            for (k, (axis, condition)) in ["x ねじり", "y 曲げ", "z 曲げ"]
                .into_iter()
                .zip(beam.rotations[side])
                .enumerate()
            {
                let auto = if k == 0 && side == 0 && beam.automatic_torsion_release {
                    "（自動）"
                } else {
                    ""
                };
                lines.push(format!("{axis}　{}{auto}", rotation(condition)));
            }
            if let Some(ends) = beam.post_translations {
                let released: Vec<_> = ["x", "y", "z"]
                    .into_iter()
                    .zip(ends[side])
                    .filter_map(|(a, fixed)| (!fixed).then_some(a))
                    .collect();
                if !released.is_empty() {
                    lines.push(format!("並進解放　{}", released.join(" ")));
                }
            }
        }
        let mode = if model.panel_mode(node).is_enabled() {
            "生成指定"
        } else {
            "生成しない"
        };
        let actual = frame
            .panels
            .get(&node)
            .map_or_else(|| "なし".into(), |id| format!("要素 #{}", id.0));
        lines.push(format!("{name}端 仕口パネル　{mode} → {actual}"));
    }
    lines
}

#[cfg(test)]
mod tests {
    use super::*;
    use sepika_app::model::{ElasticMember, PanelZoneMode};

    #[test]
    fn 柱下端だけ仕口パネルを停止し曲げばねを局所軸と単位付きで示す() {
        let mut project = crate::project::Project::example();
        let mut model = project.model().clone();
        let column = model
            .elements
            .iter()
            .find(|e| {
                e.nodes.len() == 2
                    && model.nodes[e.nodes[0].index()].coord == [0.; 3]
                    && model.nodes[e.nodes[1].index()].coord == [0., 0., 3600.]
            })
            .unwrap();
        let id = column.id;
        let top = column.nodes[1];
        model.panel_zone = PanelZoneMode::Model;
        model.panel_overrides = vec![(column.nodes[0], PanelZoneMode::None)];
        let mut elastic = ElasticMember::new(id);
        elastic.rotations[0][1] = Some(EndCondition::SemiRigid { k_theta: 1.2e9 });
        model.elastic_members.push(elastic);
        assert!(project.session.load_model(model));
        let frame = project.session.frame_review_task(None, 1., true)()
            .prepared
            .unwrap()
            .unwrap();
        let lines = details(&frame, &frame.segments(id).unwrap()[0], project.model());
        assert!(lines.iter().any(|v| v == "y 曲げ　ばね 1.2e9 N·mm/rad"));
        assert!(
            lines
                .iter()
                .any(|v| v == "i端 仕口パネル　生成しない → なし")
        );
        let panel = frame.panels[&top];
        assert!(lines.contains(&format!("j端 仕口パネル　生成指定 → 要素 #{}", panel.0)));
    }
}
