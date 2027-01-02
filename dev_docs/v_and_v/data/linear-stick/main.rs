use sepika_core::{
    dof::{Dof, Dof6Mask},
    ids::*,
    model::*,
    units::GRAVITY_MM_S2,
};
use sepika_job::compute::*;
use sepika_solver::dynamic::timehistory::GroundMotion;
use std::f64::consts::PI;
const M: f64 = 40.;
fn building(nf: usize, column: f64, beam: f64) -> Model {
    let mut m = Model {
        mass_method: MassMethod::LumpedOnly,
        girder_torsion: GirderTorsionMode::Keep,
        ..Default::default()
    };
    m.materials.push(Material {
        id: MaterialId(0),
        name: "鋼".into(),
        category: MaterialCategory::Steel,
        young: 205000.,
        poisson: 0.3,
        density: 0.,
        shear: None,
        fc: None,
        fy: None,
        approved_rebar: Default::default(),
        strength_factor: None,
        concrete_class: Default::default(),
    });
    for (i, b, kind) in [
        (0, column, FrameSectionUse::Column),
        (1, beam, FrameSectionUse::Girder),
    ] {
        let mut s = Section::zero(SectionId(i), format!("□{b}×16"));
        s.frame_use = Some(kind);
        s.material = Some(MaterialId(0));
        s.width = b;
        s.depth = b;
        s.area = b * b - (b - 32.).powi(2);
        s.iy = (b.powi(4) - (b - 32.).powi(4)) / 12.;
        s.iz = s.iy;
        s.as_y = s.area / 2.;
        s.as_z = s.area / 2.;
        s.j = (b - 16.).powi(3) * 16.;
        m.sections.push(s);
    }
    for l in 0..=nf as u32 {
        let z = 3000. * l as f64;
        let sid = StoryId(l);
        let mut s = Story::new(sid, format!("L{l}"), Some(z), Some(0.));
        let master = NodeId(l * 5 + 4);
        let j = M * 3000. * 3000.;
        if l > 0 {
            s.seismic_weight = Some(M * GRAVITY_MM_S2);
            s.dynamic_mass = Some(StoryDynamicMass {
                mass_equiv_weight_n: M * GRAVITY_MM_S2,
                center_xy_mm: [0.; 2],
                inertia_t_mm2: 2. * j,
                horizontal_inertia_t_mm2: [j, j, 0.],
                lumped_mass: None,
            });
        }
        for (i, [x, y]) in [
            [-3000., -3000.],
            [3000., -3000.],
            [3000., 3000.],
            [-3000., 3000.],
            [0., 0.],
        ]
        .into_iter()
        .enumerate()
        {
            let id = NodeId(l * 5 + i as u32);
            let mut r = if l == 0 {
                Dof6Mask::FIXED
            } else {
                Dof6Mask::FREE
            };
            if id == master {
                for d in [Dof::Uz, Dof::Rx, Dof::Ry] {
                    r.set_fixed(d);
                }
            }
            let mass = if l > 0 && id == master {
                Some([M, M, 0., 0., 0., 2. * j])
            } else if l > 0 {
                Some([0., 0., M / 4., 0., 0., 0.])
            } else {
                None
            };
            m.nodes.push(Node {
                id,
                coord: [x, y, z],
                restraint: r,
                mass,
                story: Some(sid),
                support_spring: None,
            });
            s.node_ids.push(id);
        }
        m.constraints.push(Constraint::rigid_diaphragm(
            sid,
            master,
            s.node_ids[..4].to_vec(),
        ));
        m.stories.push(s);
        if l > 0 {
            for k in 0..4 {
                let n = 5 * l + k;
                for (a, b, sec, axis) in [
                    (n - 5, n, 0, [0., 1., 0.]),
                    (n, 5 * l + (k + 1) % 4, 1, [0., 0., 1.]),
                ] {
                    m.elements.push(ElementData {
                        id: ElemId(m.elements.len() as u32),
                        kind: ElementKind::Beam,
                        nodes: [NodeId(a), NodeId(b)].into_iter().collect(),
                        section: Some(SectionId(sec)),
                        local_axis: LocalAxis { ref_vector: axis },
                        end_cond: [EndCondition::Fixed; 2],
                        force_regime: Default::default(),
                        rigid_zone: Default::default(),
                        end_offsets_mm: [[0.; 3]; 2],
                        plastic_zone: None,
                        spring: None,
                    });
                }
            }
        }
    }
    m
}
fn wave(t: f64) -> f64 {
    if t >= 6. {
        return 0.;
    }
    (PI * t / 6.).sin().powi(2)
        * (800. * (2. * PI * (0.5 * t + 0.55 * t * t)).sin() + 200. * (2. * PI * 8. * t).sin())
}
use sepika_core::dof::DofMap;
use sepika_element::behavior::MassOption;
use sepika_solver::common::{
    assemble::{assemble_global_k, assemble_global_m},
    constraint::Reducer,
};
type D = Vec<Vec<f64>>;
fn create(n: usize, m: usize, fun: impl Fn(usize, usize) -> f64) -> D {
    (0..n)
        .map(|i| (0..m).map(|j| fun(i, j)).collect())
        .collect()
}
fn eye(i: usize, j: usize) -> f64 {
    if i == j {
        1.
    } else {
        0.
    }
}
fn tr(x: &D) -> D {
    create(x[0].len(), x.len(), |i, j| x[j][i])
}
fn mul(a: &D, b: &D) -> D {
    assert_eq!(a[0].len(), b.len());
    create(a.len(), b[0].len(), |i, j| {
        (0..b.len()).map(|l| a[i][l] * b[l][j]).sum()
    })
}
fn project(k: &D, t: &D) -> D {
    mul(&tr(t), &mul(k, t))
}
fn maxabs(a: &D) -> f64 {
    a.iter().flatten().map(|v| v.abs()).fold(0., f64::max)
}
fn difference(a: &D, b: &D) -> f64 {
    maxabs(&create(a.len(), a[0].len(), |i, j| a[i][j] - b[i][j]))
}
fn lower(a: &D) -> D {
    let n = a.len();
    let mut l = vec![vec![0.; n]; n];
    for i in 0..n {
        for j in 0..=i {
            let s = a[i][j] - (0..j).map(|p| l[i][p] * l[j][p]).sum::<f64>();
            if i == j {
                assert!(s > 0.);
                l[i][j] = s.sqrt();
            } else {
                l[i][j] = s / l[j][j];
            }
        }
    }
    l
}
fn forward(l: &D, b: &mut [f64]) {
    for i in 0..b.len() {
        b[i] = (b[i] - (0..i).map(|j| l[i][j] * b[j]).sum::<f64>()) / l[i][i];
    }
}
fn chol_solve(l: &D, b: &mut [f64]) {
    forward(l, b);
    for i in (0..b.len()).rev() {
        b[i] = (b[i] - (i + 1..b.len()).map(|j| l[j][i] * b[j]).sum::<f64>()) / l[i][i];
    }
}
fn periods(k: &D, m: &D) -> Vec<f64> {
    let n = k.len();
    let l = lower(m);
    let mut lt_inv = create(n, n, eye);
    for b in &mut lt_inv {
        forward(&l, b);
    }
    let a = project(k, &lt_inv);
    let dense = faer::Mat::<f64>::from_fn(n, n, |i, j| a[i][j]);
    let eig = dense.self_adjoint_eigen(faer::Side::Lower).unwrap();
    (0..n).map(|i| 2. * PI / eig.S()[i].sqrt()).collect()
}
struct System {
    label: &'static str,
    k: D,
    m: D,
    b: Vec<f64>,
}
fn system(label: &'static str, k: D, m: D, b: Vec<f64>) -> System {
    assert!(difference(&k, &tr(&k)) < 1e-10 * maxabs(&k));
    assert!(difference(&m, &tr(&m)) < 1e-10 * maxabs(&m));
    System { label, k, m, b }
}
fn reduced(model: &Model, nf: usize) -> System {
    let dm = DofMap::build(model);
    let red = Reducer::build(model, &dm);
    let stiffness = red.reduce_k(&assemble_global_k(model, &dm)).to_dense();
    let mass = red
        .reduce_k(&assemble_global_m(model, &dm, MassOption::Consistent).unwrap())
        .to_dense();
    let n = red.n_indep;

    use faer::prelude::Solve;
    let keep: Vec<_> = (0..n)
        .filter(|&r| dm.global(red.free_dof_of(r).unwrap() as u32) % 30 == 24)
        .collect();
    assert_eq!(keep.len(), nf);
    for (i, &r) in keep.iter().enumerate() {
        assert_eq!(
            dm.global(red.free_dof_of(r).unwrap() as u32),
            30 * (i + 1) + 24
        );
        assert_eq!(mass[(r, r)], M);
    }
    let rest: Vec<_> = (0..n).filter(|r| !keep.contains(r)).collect();
    for i in 0..n {
        for j in 0..n {
            if i != j {
                assert_eq!(mass[(i, j)], 0.);
            }
        }
    }
    let nr = rest.len();
    let krr = faer::Mat::from_fn(nr, nr, |i, j| stiffness[(rest[i], rest[j])]);
    let neg = faer::Mat::from_fn(nr, nf, |i, j| -stiffness[(rest[i], keep[j])]);
    let r = krr.llt(faer::Side::Lower).unwrap().solve(&neg);
    let mr = faer::Mat::from_fn(nr, nf, |i, j| mass[(rest[i], rest[i])] * r[(i, j)]);
    let dk = neg.transpose() * &r;
    let dm = r.transpose() * mr;
    let k = create(nf, nf, |i, j| stiffness[(keep[i], keep[j])] - dk[(i, j)]);
    let m = create(nf, nf, |i, j| mass[(keep[i], keep[j])] + dm[(i, j)]);
    system("Guyan", k, m, vec![M; nf])
}
struct History {
    rows: Vec<Vec<f64>>,
    u: Vec<Vec<f64>>,
}
fn integrate(s: &System, period: f64, dt: f64, h: f64, ag: &[f64]) -> History {
    let n = s.k.len();
    let half = dt / 2.;
    let c = h * period / PI;
    let effective = create(n, n, |i, j| s.m[i][j] + half * (half + c) * s.k[i][j]);
    let l = lower(&effective);
    let mut u = vec![0.; n];
    let mut v = vec![0.; n];
    let mut a = vec![0.; n];
    let mut rows = Vec::new();
    let mut disp = Vec::new();
    assert_eq!(ag[0], 0.);
    for &g in ag {
        let pred: Vec<_> = (0..n)
            .map(|i| u[i] + (dt + c) * v[i] + half * (half + c) * a[i])
            .collect();
        let mut rhs: Vec<_> = (0..n)
            .map(|i| -s.b[i] * g - (0..n).map(|j| s.k[i][j] * pred[j]).sum::<f64>())
            .collect();
        chol_solve(&l, &mut rhs);
        let mut sample = vec![0.; 2 * n];
        let mut shear = 0.;
        for i in (0..n).rev() {
            let vn = v[i] + half * (a[i] + rhs[i]);
            u[i] += half * (v[i] + vn);
            v[i] = vn;
            a[i] = rhs[i];
            {
                let aa = a[i] + g;
                shear -= M * aa;
                sample[i] = shear / 1000.;
                sample[i + n] = aa / 10.;
            }
        }
        assert!(sample.iter().all(|x| x.is_finite()));
        rows.push(sample);
        disp.push(u.clone());
    }
    History { rows, u: disp }
}

use sepika_solver::{
    dynamic::{
        damping::{Damping, StiffnessDamping, StiffnessKind},
        lumped_mass::{lumped_mass_response_with_modes, LumpedMassType::*},
        timehistory::{integration_accel, NewmarkMethod},
    },
    statics::analysis::{Analysis, SeismicCfg},
};
use std::{io::Write, time::Instant};
const NAMES: [&str; 6] = [
    "せん断型",
    "曲げせん断型",
    "水平5",
    "Guyan",
    "連成10",
    "立体架構",
];
const DT: f64 = 0.00125;
const H: f64 = 0.02;
type Peaks = [Vec<f64>; 3];
fn execute(
    nf: usize,
    c: f64,
    b: f64,
    k: usize,
    ag: &GroundMotion,
    record: usize,
) -> (Peaks, f64, f64, f64) {
    let t = Instant::now();
    let model = building(nf, c, b);
    let mut peak: Peaks = std::array::from_fn(|_| vec![0.; nf]);
    let gen_ms;
    let period;
    let elapsed = || t.elapsed().as_secs_f64() * 1000.;
    match k {
        0 | 1 => {
            #[cfg(feature = "baseline")]
            let lm = {
                use sepika_job::{build_lumped_mass, AnalysisSettings, LumpedMassBuildInput};
                use sepika_solver::statics::analysis::SeismicDir;
                let cfg = AnalysisSettings::default();
                let ex = compute_seismic(model.clone(), SeismicCfg::default(), 0.09 * nf as f64)
                    .unwrap();
                build_lumped_mass(LumpedMassBuildInput {
                    model_type: if k == 0 {
                        EquivalentShear
                    } else {
                        EquivalentBendingShear
                    },
                    model: &model,
                    dim: cfg.lumped_dim,
                    source: cfg.lumped_stiffness_source(),
                    dir: SeismicDir::X,
                    nonlinear: false,
                    secant_ratio: cfg.lumped_secant_ratio,
                    target_drift_angle: cfg.lumped_target_drift_angle,
                    res_x: Some(&ex),
                    res_y: None,
                    po_x: None,
                    po_y: None,
                })
                .unwrap()
            };
            #[cfg(not(feature = "baseline"))]
            let lm = build_linear_planar_lumped_mass(
                model,
                if k == 0 {
                    EquivalentShear
                } else {
                    EquivalentBendingShear
                },
                SeismicCfg::default(),
                0.09 * nf as f64,
            )
            .unwrap();
            gen_ms = elapsed();
            let data = integration_accel(&ag.accel_x, ag.dt, DT).unwrap();
            let (modal, resp) = lumped_mass_response_with_modes(
                &lm,
                nf,
                &data,
                DT,
                NewmarkMethod::Average,
                StiffnessDamping {
                    h: H,
                    basis: StiffnessKind::Initial,
                },
            )
            .unwrap();
            period = modal.period[0];
            assert_eq!(resp.time.len(), 6401);
            assert_eq!(resp.non_converged_steps, 0);
            for i in 0..nf {
                let d = &resp.directional[0][i];
                peak[0][i] = d.inertia_shear_n.magnitude / 1000.;
                peak[1][i] = d.drift_angle_rad.magnitude;
                peak[2][i] = d.absolute_accel_mm_s2.magnitude / 10.;
            }
        }
        3 => {
            let s = reduced(&model, nf);
            assert_eq!(s.label, NAMES[k]);
            gen_ms = elapsed();
            period = periods(&s.k, &s.m)[0];
            let data = integration_accel(&ag.accel_x, ag.dt, DT).unwrap();
            let hist = integrate(&s, period, DT, H, &data);
            assert_eq!(hist.rows.len(), 6401);
            for (r, u) in hist.rows.iter().zip(&hist.u) {
                let mut lower = 0.;
                for i in 0..nf {
                    peak[0][i] = peak[0][i].max(r[i].abs());
                    peak[1][i] = peak[1][i].max((u[i] - lower).abs() / 3000.);
                    peak[2][i] = peak[2][i].max(r[i + nf].abs());
                    lower = u[i];
                }
            }
        }
        5 => {
            let a = Analysis::prepare(&model).unwrap();
            gen_ms = elapsed();
            let eig = a.eigen(1).unwrap();
            period = eig.period[0];
            let d = Damping::StiffnessProportional {
                h: H,
                omega: eig.omega2[0].sqrt(),
                basis: StiffnessKind::Initial,
            };
            let mut method = NewmarkMethod::Average.config();
            method.dt = DT;
            let result = a.time_history(ag, method, d, Some(record)).unwrap();
            assert_eq!(result.time.len(), 6401);
            assert_eq!(result.non_converged_steps, 0);
            let rec = result.recording.unwrap();
            for i in 0..nf {
                peak[0][i] = rec.story_x.peak_story_shear[i] / 1000.;
                peak[1][i] = result.story_drift_angle[i];
                peak[2][i] = rec.story_x.peak_floor_accel[i] / 10.;
                if record == 1 {
                    let manual = rec
                        .node_disp
                        .iter()
                        .map(|v| (v[5 * i + 9][0] - v[5 * i + 4][0]).abs() / 3000.)
                        .fold(0., f64::max);
                    assert!((manual - peak[1][i]).abs() < 1e-10);
                }
            }
        }
        _ => unreachable!(),
    }
    assert!(peak.iter().flatten().all(|x| x.is_finite() && *x > 0.));
    (peak, period, gen_ms, elapsed())
}

fn main() {
    let w = GroundMotion {
        dt: 0.005,
        accel_y: None,
        accel_x: (0..=1600).map(|i| wave(0.005 * i as f64)).collect(),
    };
    let args: Vec<_> = std::env::args().collect();
    let mut file = std::fs::File::create(&args[1]).unwrap();
    writeln!(
        file,
        "repeat,stories,kind,T1_s,gen_ms,solve_ms,total_ms,Q_kN,R_rad,A_Gal"
    )
    .unwrap();
    let kinds: Vec<usize> = args[3].split(',').map(|s| s.parse().unwrap()).collect();
    for ix in 0..args[2].parse().unwrap() {
        for nf in [5, 10, 20, 40, 60] {
            for j in 0..kinds.len() {
                let k = kinds[(j + ix) % kinds.len()];
                let (pk, t, g, ms) = execute(nf, 400., 450., k, &w, 6400);
                println!("{ix} {nf} {} {t:.6} s {g:.3}/{ms:.3} ms", NAMES[k]);
                write!(file, "{ix},{nf},{k},{t},{g},{},{}", ms - g, ms).unwrap();
                for row in pk {
                    write!(
                        file,
                        ",{}",
                        row.iter()
                            .map(|x| x.to_string())
                            .collect::<Vec<_>>()
                            .join("|")
                    )
                    .unwrap();
                }
                writeln!(file).unwrap();
            }
        }
    }
}
