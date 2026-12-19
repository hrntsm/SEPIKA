//! Building Editor 5.15 S例題「梁の設計(S)」。一般大梁30本。片持梁6本は対象外。
use super::{steel_example, Model, NodeId, SectionShape, POSITIONS};
use sepika_design_jp::{
    secondary::{
        holding_capacity::MemberRank,
        width_thickness::{s_member_rank_by_kihon, SteelMemberUse},
    },
    steel::{SteelBeamMomentDiagram, SteelDesign},
    CheckKind, CheckOutcome, DesignCheck, DesignCtx, LoadTerm, MemberForcesAt, MemberKind,
    SectionComparison,
};

struct Beam {
    name: &'static str,
    nodes: [u32; 2],
    length_mm: f64,
    braces: u8,
    lb_mm: [f64; 3],
    ml_knm: [f64; 3],
    ql_kn: [f64; 2],
    me_knm: [f64; 2],
    qe_kn: f64,
    fb_mpa: [f64; 3],
    long_m: [f64; 3],
    short_m: [f64; 2],
    long_q: [f64; 2],
    short_q: [f64; 2],
}

#[rustfmt::skip]
const BEAMS:[Beam;30]=[
    Beam { name:"2G1:Y1/2F/X1", nodes:[9,11], length_mm:4900., braces:2, lb_mm:[1630.0, 1630.0, 1630.0],
           ml_knm:[28.0, 15.0, 23.0], ql_kn:[28.0, 26.0], me_knm:[46.0, 41.0], qe_kn:18., fb_mpa:[153.0, 140.0, 153.0],
           long_m:[0.38, 0.22, 0.31], short_m:[0.68, 0.58], long_q:[0.17, 0.16], short_q:[0.18, 0.18] },
    Beam { name:"3G1:Y1/3F/X1", nodes:[18,20], length_mm:4900., braces:2, lb_mm:[1630.0, 1630.0, 1630.0],
           ml_knm:[29.0, 15.0, 23.0], ql_kn:[28.0, 26.0], me_knm:[37.0, 34.0], qe_kn:15., fb_mpa:[153.0, 140.0, 153.0],
           long_m:[0.39, 0.22, 0.31], short_m:[0.6, 0.52], long_q:[0.17, 0.16], short_q:[0.17, 0.16] },
    Beam { name:"RG1:Y1/RF/X1", nodes:[27,29], length_mm:4900., braces:2, lb_mm:[1630.0, 1630.0, 1630.0],
           ml_knm:[29.0, 15.0, 21.0], ql_kn:[28.0, 25.0], me_knm:[16.0, 14.0], qe_kn:6., fb_mpa:[152.0, 134.0, 151.0],
           long_m:[0.6, 0.35, 0.44], short_m:[0.63, 0.49], long_q:[0.22, 0.2], short_q:[0.18, 0.16] },
    Beam { name:"2G1:Y1/2F/X2", nodes:[11,13], length_mm:2900., braces:0, lb_mm:[2900.0, 2900.0, 2900.0],
           ml_knm:[6.0, -3.0, 1.0], ql_kn:[2.0, 1.0], me_knm:[55.0, 55.0], qe_kn:38., fb_mpa:[139.0, 111.0, 139.0],
           long_m:[0.09, 0.06, 0.01], short_m:[0.57, 0.53], long_q:[0.01, 0.01], short_q:[0.16, 0.16] },
    Beam { name:"3G1:Y1/3F/X2", nodes:[20,22], length_mm:2900., braces:0, lb_mm:[2900.0, 2900.0, 2900.0],
           ml_knm:[6.0, -2.0, -1.0], ql_kn:[3.0, 2.0], me_knm:[46.0, 46.0], qe_kn:32., fb_mpa:[145.0, 111.0, 145.0],
           long_m:[0.09, 0.04, 0.01], short_m:[0.49, 0.42], long_q:[0.02, 0.01], short_q:[0.14, 0.14] },
    Beam { name:"RG1:Y1/RF/X2", nodes:[29,31], length_mm:2900., braces:0, lb_mm:[2900.0, 2900.0, 2900.0],
           ml_knm:[8.0, -3.0, 4.0], ql_kn:[5.0, 3.0], me_knm:[19.0, 19.0], qe_kn:13., fb_mpa:[118.0, 103.0, 118.0],
           long_m:[0.21, 0.09, 0.11], short_m:[0.39, 0.33], long_q:[0.04, 0.02], short_q:[0.1, 0.08] },
    Beam { name:"2G1:Y1/2F/X3", nodes:[13,15], length_mm:4900., braces:2, lb_mm:[1500.0, 1500.0, 1900.0],
           ml_knm:[24.0, 15.0, 22.0], ql_kn:[24.0, 25.0], me_knm:[41.0, 46.0], qe_kn:18., fb_mpa:[153.0, 143.0, 152.0],
           long_m:[0.33, 0.22, 0.3], short_m:[0.6, 0.62], long_q:[0.14, 0.15], short_q:[0.17, 0.17] },
    Beam { name:"3G1:Y1/3F/X3", nodes:[22,24], length_mm:4900., braces:2, lb_mm:[1500.0, 1500.0, 1900.0],
           ml_knm:[26.0, 16.0, 23.0], ql_kn:[25.0, 27.0], me_knm:[34.0, 37.0], qe_kn:15., fb_mpa:[153.0, 143.0, 152.0],
           long_m:[0.36, 0.23, 0.31], short_m:[0.55, 0.55], long_q:[0.15, 0.16], short_q:[0.16, 0.17] },
    Beam { name:"RG1:Y1/RF/X3", nodes:[31,33], length_mm:4900., braces:2, lb_mm:[1500.0, 1500.0, 1900.0],
           ml_knm:[25.0, 17.0, 21.0], ql_kn:[26.0, 26.0], me_knm:[14.0, 16.0], qe_kn:6., fb_mpa:[152.0, 138.0, 150.0],
           long_m:[0.52, 0.39, 0.43], short_m:[0.55, 0.51], long_q:[0.21, 0.21], short_q:[0.17, 0.17] },
    Beam { name:"2G1:Y2/2F/X1", nodes:[10,12], length_mm:4900., braces:2, lb_mm:[1630.0, 1630.0, 1630.0],
           ml_knm:[28.0, 15.0, 24.0], ql_kn:[28.0, 26.0], me_knm:[46.0, 41.0], qe_kn:18., fb_mpa:[153.0, 140.0, 153.0],
           long_m:[0.38, 0.22, 0.33], short_m:[0.68, 0.59], long_q:[0.17, 0.16], short_q:[0.18, 0.18] },
    Beam { name:"3G1:Y2/3F/X1", nodes:[19,21], length_mm:4900., braces:2, lb_mm:[1630.0, 1630.0, 1630.0],
           ml_knm:[29.0, 14.0, 23.0], ql_kn:[28.0, 26.0], me_knm:[38.0, 34.0], qe_kn:15., fb_mpa:[153.0, 140.0, 152.0],
           long_m:[0.39, 0.21, 0.31], short_m:[0.61, 0.52], long_q:[0.17, 0.16], short_q:[0.17, 0.16] },
    Beam { name:"RG1:Y2/RF/X1", nodes:[28,30], length_mm:4900., braces:2, lb_mm:[1630.0, 1630.0, 1630.0],
           ml_knm:[28.0, 14.0, 21.0], ql_kn:[28.0, 25.0], me_knm:[17.0, 15.0], qe_kn:6., fb_mpa:[152.0, 134.0, 151.0],
           long_m:[0.58, 0.33, 0.44], short_m:[0.63, 0.5], long_q:[0.22, 0.2], short_q:[0.18, 0.16] },
    Beam { name:"2G1:Y2/2F/X2", nodes:[12,14], length_mm:2900., braces:1, lb_mm:[1450.0, 1450.0, 1450.0],
           ml_knm:[10.0, 1.0, 6.0], ql_kn:[10.0, 8.0], me_knm:[55.0, 55.0], qe_kn:38., fb_mpa:[153.0, 145.0, 153.0],
           long_m:[0.14, 0.01, 0.08], short_m:[0.59, 0.55], long_q:[0.06, 0.05], short_q:[0.19, 0.18] },
    Beam { name:"3G1:Y2/3F/X2", nodes:[21,23], length_mm:2900., braces:1, lb_mm:[1450.0, 1450.0, 1450.0],
           ml_knm:[11.0, 2.0, 3.0], ql_kn:[11.0, 6.0], me_knm:[47.0, 47.0], qe_kn:32., fb_mpa:[153.0, 145.0, 153.0],
           long_m:[0.15, 0.03, 0.04], short_m:[0.53, 0.45], long_q:[0.07, 0.04], short_q:[0.17, 0.15] },
    Beam { name:"RG1:Y2/RF/X2", nodes:[30,32], length_mm:2900., braces:1, lb_mm:[1450.0, 1450.0, 1450.0],
           ml_knm:[11.0, 1.0, 7.0], ql_kn:[11.0, 8.0], me_knm:[19.0, 19.0], qe_kn:13., fb_mpa:[152.0, 139.0, 152.0],
           long_m:[0.23, 0.02, 0.14], short_m:[0.41, 0.36], long_q:[0.09, 0.06], short_q:[0.13, 0.11] },
    Beam { name:"2G1:Y2/2F/X3", nodes:[14,16], length_mm:4900., braces:2, lb_mm:[1500.0, 1500.0, 1900.0],
           ml_knm:[25.0, 15.0, 22.0], ql_kn:[28.0, 26.0], me_knm:[41.0, 46.0], qe_kn:18., fb_mpa:[153.0, 143.0, 152.0],
           long_m:[0.34, 0.22, 0.3], short_m:[0.61, 0.62], long_q:[0.17, 0.16], short_q:[0.18, 0.18] },
    Beam { name:"3G1:Y2/3F/X3", nodes:[23,25], length_mm:4900., braces:2, lb_mm:[1500.0, 1500.0, 1900.0],
           ml_knm:[27.0, 14.0, 22.0], ql_kn:[28.0, 25.0], me_knm:[34.0, 38.0], qe_kn:15., fb_mpa:[153.0, 143.0, 152.0],
           long_m:[0.37, 0.2, 0.3], short_m:[0.56, 0.55], long_q:[0.17, 0.15], short_q:[0.17, 0.16] },
    Beam { name:"RG1:Y2/RF/X3", nodes:[32,34], length_mm:4900., braces:2, lb_mm:[1500.0, 1500.0, 1900.0],
           ml_knm:[26.0, 17.0, 21.0], ql_kn:[26.0, 26.0], me_knm:[15.0, 17.0], qe_kn:6., fb_mpa:[152.0, 138.0, 150.0],
           long_m:[0.54, 0.39, 0.43], short_m:[0.57, 0.53], long_q:[0.21, 0.21], short_q:[0.17, 0.17] },
    Beam { name:"2G2:X1/2F/Y1", nodes:[9,10], length_mm:4900., braces:1, lb_mm:[2450.0, 2450.0, 2450.0],
           ml_knm:[17.0, 11.0, 18.0], ql_kn:[23.0, 24.0], me_knm:[71.0, 71.0], qe_kn:29., fb_mpa:[149.0, 121.0, 149.0],
           long_m:[0.24, 0.19, 0.25], short_m:[0.82, 0.83], long_q:[0.14, 0.14], short_q:[0.21, 0.21] },
    Beam { name:"3G2:X1/3F/Y1", nodes:[18,19], length_mm:4900., braces:1, lb_mm:[2450.0, 2450.0, 2450.0],
           ml_knm:[18.0, 11.0, 18.0], ql_kn:[23.0, 23.0], me_knm:[64.0, 64.0], qe_kn:26., fb_mpa:[149.0, 121.0, 149.0],
           long_m:[0.25, 0.19, 0.25], short_m:[0.77, 0.77], long_q:[0.14, 0.14], short_q:[0.2, 0.2] },
    Beam { name:"RG2:X1/RF/Y1", nodes:[27,28], length_mm:4900., braces:1, lb_mm:[2450.0, 2450.0, 2450.0],
           ml_knm:[13.0, 10.0, 13.0], ql_kn:[19.0, 19.0], me_knm:[29.0, 29.0], qe_kn:12., fb_mpa:[147.0, 114.0, 147.0],
           long_m:[0.28, 0.28, 0.28], short_m:[0.6, 0.6], long_q:[0.15, 0.15], short_q:[0.16, 0.16] },
    Beam { name:"2G2:X2/2F/Y1", nodes:[11,12], length_mm:4900., braces:1, lb_mm:[2450.0, 2450.0, 2450.0],
           ml_knm:[17.0, 14.0, 18.0], ql_kn:[21.0, 22.0], me_knm:[66.0, 66.0], qe_kn:27., fb_mpa:[149.0, 121.0, 149.0],
           long_m:[0.24, 0.24, 0.25], short_m:[0.78, 0.79], long_q:[0.13, 0.13], short_q:[0.19, 0.2] },
    Beam { name:"3G2:X2/3F/Y1", nodes:[20,21], length_mm:4900., braces:1, lb_mm:[2450.0, 2450.0, 2450.0],
           ml_knm:[18.0, 13.0, 18.0], ql_kn:[20.0, 22.0], me_knm:[59.0, 59.0], qe_kn:24., fb_mpa:[149.0, 121.0, 149.0],
           long_m:[0.25, 0.22, 0.25], short_m:[0.72, 0.72], long_q:[0.12, 0.13], short_q:[0.18, 0.18] },
    Beam { name:"RG2:X2/RF/Y1", nodes:[29,30], length_mm:4900., braces:1, lb_mm:[2450.0, 2450.0, 2450.0],
           ml_knm:[16.0, 13.0, 16.0], ql_kn:[20.0, 20.0], me_knm:[27.0, 27.0], qe_kn:11., fb_mpa:[147.0, 114.0, 147.0],
           long_m:[0.34, 0.36, 0.34], short_m:[0.62, 0.62], long_q:[0.16, 0.16], short_q:[0.16, 0.16] },
    Beam { name:"2G2:X3/2F/Y1", nodes:[13,14], length_mm:4900., braces:2, lb_mm:[2450.0, 2450.0, 2000.0],
           ml_knm:[17.0, 13.0, 15.0], ql_kn:[21.0, 16.0], me_knm:[63.0, 63.0], qe_kn:26., fb_mpa:[149.0, 121.0, 151.0],
           long_m:[0.23, 0.22, 0.21], short_m:[0.74, 0.73], long_q:[0.13, 0.1], short_q:[0.19, 0.17] },
    Beam { name:"3G2:X3/3F/Y1", nodes:[22,23], length_mm:4900., braces:2, lb_mm:[2450.0, 2450.0, 2000.0],
           ml_knm:[17.0, 12.0, 15.0], ql_kn:[21.0, 16.0], me_knm:[56.0, 56.0], qe_kn:23., fb_mpa:[149.0, 121.0, 151.0],
           long_m:[0.23, 0.21, 0.21], short_m:[0.67, 0.66], long_q:[0.13, 0.1], short_q:[0.18, 0.16] },
    Beam { name:"RG2:X3/RF/Y1", nodes:[31,32], length_mm:4900., braces:1, lb_mm:[2450.0, 2450.0, 2450.0],
           ml_knm:[16.0, 14.0, 16.0], ql_kn:[21.0, 21.0], me_knm:[25.0, 25.0], qe_kn:10., fb_mpa:[147.0, 114.0, 147.0],
           long_m:[0.34, 0.39, 0.34], short_m:[0.59, 0.59], long_q:[0.17, 0.17], short_q:[0.16, 0.16] },
    Beam { name:"2G2:X4/2F/Y1", nodes:[15,16], length_mm:4900., braces:1, lb_mm:[2450.0, 2450.0, 2450.0],
           ml_knm:[10.0, 6.0, 10.0], ql_kn:[13.0, 14.0], me_knm:[57.0, 57.0], qe_kn:23., fb_mpa:[149.0, 121.0, 149.0],
           long_m:[0.14, 0.1, 0.14], short_m:[0.63, 0.63], long_q:[0.08, 0.08], short_q:[0.14, 0.15] },
    Beam { name:"3G2:X4/3F/Y1", nodes:[24,25], length_mm:4900., braces:1, lb_mm:[2450.0, 2450.0, 2450.0],
           ml_knm:[12.0, 8.0, 13.0], ql_kn:[16.0, 17.0], me_knm:[52.0, 52.0], qe_kn:21., fb_mpa:[149.0, 121.0, 149.0],
           long_m:[0.17, 0.14, 0.18], short_m:[0.6, 0.61], long_q:[0.1, 0.1], short_q:[0.15, 0.15] },
    Beam { name:"RG2:X4/RF/Y1", nodes:[33,34], length_mm:4900., braces:1, lb_mm:[2450.0, 2450.0, 2450.0],
           ml_knm:[12.0, 9.0, 12.0], ql_kn:[17.0, 17.0], me_knm:[23.0, 23.0], qe_kn:10., fb_mpa:[147.0, 114.0, 147.0],
           long_m:[0.26, 0.25, 0.26], short_m:[0.5, 0.5], long_q:[0.14, 0.14], short_q:[0.14, 0.14] },
];

fn gap(reference: f64, [a, b]: [f64; 2]) -> f64 {
    (reference - a.max(b)).max(a.min(b) - reference).max(0.)
}

fn compare(model: &Model, beam: &Beam) -> [f64; 5] {
    let member = model
        .elements
        .iter()
        .find(|e| e.nodes.as_slice() == beam.nodes.map(NodeId))
        .unwrap();
    let [i, j] = beam.nodes.map(|id| model.nodes[id as usize].coord);
    assert_eq!(sepika_core::geom::vec3::dist(i, j), beam.length_mm);
    let mut diff = [0.0_f64; 5];
    for (k, position) in POSITIONS.into_iter().enumerate() {
        let section = model.member_section_at(member, position).unwrap();
        let material = &model.materials[section.material.unwrap().index()];
        let shape = section.shape.as_ref().unwrap();
        let expected = if beam.name.starts_with('R') {
            SectionShape::SteelH {
                height: 250.,
                width: 125.,
                web_thick: 6.,
                flange_thick: 9.,
                root_r: Some(8.),
            }
        } else {
            SectionShape::SteelH {
                height: 300.,
                width: 150.,
                web_thick: 6.5,
                flange_thick: 9.,
                root_r: Some(13.),
            }
        };
        assert_eq!(shape, &expected);
        assert_eq!(material.name, "SS400");
        assert_eq!(
            s_member_rank_by_kihon(shape, SteelMemberUse::Beam, &material.name),
            Some(MemberRank::FA)
        );
        let lb_mm = beam.lb_mm[k];
        for term in [LoadTerm::Long, LoadTerm::Short] {
            // 中央は長期曲げのみ。短期は左右それぞれで長期と地震の正負包絡を採る。
            let short = term == LoadTerm::Short;
            if k == 1 && short {
                continue;
            }
            let end = k / 2;
            let m_knm = beam.ml_knm[k].abs() + if short { beam.me_knm[end].abs() } else { 0. };
            let q_kn = if k == 1 {
                0.
            } else {
                beam.ql_kn[end].abs() + if short { beam.qe_kn.abs() } else { 0. }
            };
            let forces = MemberForcesAt::from_local(
                k as f64 / 2.,
                [0., q_kn * 1e3, 0., 0., 0., m_knm * 1e6],
            )
            .unwrap();
            // 画面に補剛区間の両端曲げはない。区間内部最大と複曲率の端部比+1で許容値の範囲を確認する。
            let results = [
                SteelBeamMomentDiagram::InteriorMaximum,
                SteelBeamMomentDiagram::Monotonic([m_knm * 1e6, -m_knm * 1e6]),
            ]
            .map(|diagram| {
                let ctx = DesignCtx {
                    term,
                    kind: MemberKind::Girder,
                    length: beam.length_mm,
                    lb: Some(lb_mm),
                    steel_beam_moment_diagram: diagram,
                    ..Default::default()
                };
                let outcome = SteelDesign.check(&forces, section, material, &ctx);
                let CheckOutcome::Checked(check) = outcome else {
                    panic!("{} {position:?} {term:?} {outcome:?}", beam.name)
                };
                let component = |kind| check.components.iter().find(|c| c.kind == kind).unwrap();
                let bending = component(CheckKind::Bending);
                let SectionComparison::SteelInteraction {
                    strong_limit_mpa: Some(fb),
                    ..
                } = &bending.section.as_ref().unwrap().comparison
                else {
                    panic!("鋼梁の許容曲げ応力度がありません")
                };
                // QL・QS は合成応力度比ではなく、ウェブのせん断応力度と許容値の比。
                let shear = component(CheckKind::Shear);
                let q_ratio = match &shear.section.as_ref().unwrap().comparison {
                    SectionComparison::SteelCombinedShear {
                        shear_mpa,
                        shear_limit_mpa,
                        ..
                    } => shear_mpa / shear_limit_mpa,
                    SectionComparison::SteelStress {
                        demand_mpa,
                        allowable_mpa,
                    } => demand_mpa / allowable_mpa,
                    _ => panic!("鋼梁のせん断応力度がありません"),
                };
                [bending.ratio, q_ratio, *fb]
            });
            let idx = usize::from(short);
            let reference = if short {
                beam.short_m[end]
            } else {
                beam.long_m[k]
            };
            let bending = results.map(|r| r[0]);
            diff[idx] = diff[idx].max(gap(reference, bending));
            if k != 1 {
                let shear_reference = if short {
                    beam.short_q[end]
                } else {
                    beam.long_q[end]
                };
                diff[idx + 2] = diff[idx + 2].max((results[0][1] - shear_reference).abs());
            }
            if !short {
                diff[4] = diff[4].max(gap(beam.fb_mpa[k], results.map(|r| r[2])));
            }
            if short && beam.ml_knm[k] < 0. {
                // 唯一、長期の右端曲げが負の3G1。符号付きの和を採った場合の差も切り分ける。
                let same_sign = (beam.ml_knm[k] + beam.me_knm[end]).abs();
                let plus = bending.map(|ratio| ratio * same_sign / m_knm);
                eprintln!(
                    "{} {position:?} 短期 正負包絡 {bending:?} 符号付き和 {plus:?} BE {reference}",
                    beam.name
                );
            }
            if beam.name == "2G1:Y1/2F/X1" {
                eprintln!("{} {position:?} {term:?} [曲げ比,せん断比,fb] {results:?} BE曲げ比 {reference}",beam.name);
            }
        }
    }
    diff
}

#[test]
fn s例題の一般大梁の表示応力から曲げ検定比の範囲とせん断検定比を照合する() {
    let (model, _) = steel_example();
    let first = &BEAMS[0];
    assert_eq!((first.name, first.braces), ("2G1:Y1/2F/X1", 2));
    let mut max = [0.0_f64; 5];
    for beam in &BEAMS {
        let [left, mid, right] = beam.lb_mm;
        match beam.braces {
            0 => assert_eq!(beam.lb_mm, [beam.length_mm; 3]),
            1 => assert_eq!(left + right, beam.length_mm),
            2 => assert!(left + right <= beam.length_mm && mid < beam.length_mm),
            _ => panic!("{} の補剛数が例題と異なります", beam.name),
        }
        let diff = compare(&model, beam);
        for (value, d) in max.iter_mut().zip(diff) {
            *value = value.max(d);
        }
        eprintln!(
            "{} [曲げ範囲外長期・短期、せん断差長期・短期、fb範囲外] {diff:?}",
            beam.name
        );
    }
    eprintln!("S一般大梁30本の最大差 {max:?}");
    assert!(
        max[0] < 0.015 && max[1] < 0.025 && max[2] < 0.012 && max[3] < 0.012 && max[4] < 1.,
        "{max:?}"
    );
}
