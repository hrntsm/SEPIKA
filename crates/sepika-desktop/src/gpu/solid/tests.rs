use super::*;
use crate::{
    scene::{
        Key,
        solid::{self, Part},
    },
    state::{Layer, MemberStyle, State, View},
};
use sepika_app::geometry::vec3::{add, scale};
use std::time::{Duration, Instant};

struct TestFrame {
    device: w::Device,
    queue: w::Queue,
    view: w::TextureView,
    renderer: Solids,
}
const SIZE: Point = [1280., 720.];
impl TestFrame {
    fn new() -> Self {
        let mut desc = w::InstanceDescriptor::new_without_display_handle();
        desc.backends = w::Backends::DX12;
        let instance = w::Instance::new(desc);
        let adapter = pollster::block_on(instance.request_adapter(&Default::default())).unwrap();
        println!("DX12 {:?}", adapter.get_info().name);
        let (device, queue) =
            pollster::block_on(adapter.request_device(&Default::default())).unwrap();
        let format = w::TextureFormat::Bgra8Unorm;
        let view = device
            .create_texture(&w::TextureDescriptor {
                label: None,
                size: w::Extent3d {
                    width: SIZE[0] as u32,
                    height: SIZE[1] as u32,
                    depth_or_array_layers: 1,
                },
                mip_level_count: 1,
                sample_count: 1,
                dimension: w::TextureDimension::D2,
                format,
                usage: w::TextureUsages::RENDER_ATTACHMENT,
                view_formats: &[],
                texture_binding_view_dimension: None,
            })
            .create_view(&Default::default());
        let renderer = Solids::new(&device, format);
        Self {
            device,
            queue,
            view,
            renderer,
        }
    }
    fn draw(&mut self, s: &State, sh: &mut Sheet) {
        sh.highlight(s);
        let mut encoder = self.device.create_command_encoder(&Default::default());
        self.renderer.draw(
            Frame {
                device: &self.device,
                queue: &self.queue,
                encoder: &mut encoder,
                view: &self.view,
                size: SIZE,
                scale: 1.,
            },
            sh,
        );
        self.queue.submit([encoder.finish()]);
        self.device.poll(w::PollType::wait_indefinitely()).unwrap();
    }
}
fn sheet(s: &State) -> Sheet {
    Sheet::new(
        s,
        Key::new(
            s,
            View::Orbit,
            Rect {
                x: 20.,
                y: 30.,
                w: 1220.,
                h: 650.,
            },
            0x428870,
        ),
        0x428870,
    )
}
fn example() -> State {
    let mut s = State::default();
    s.styles[1] = MemberStyle::Solid;
    s.layer = Layer::Building;
    s.cameras[1].perspective = true;
    s.labels = false;
    s.selection.clear();
    s
}

#[test]
#[ignore = "Windows の DX12 アダプターを使用"]
fn 重なる実断面で手前と貫通を分け窓の向きを守る() {
    let mut frame = TestFrame::new();
    let s = example();
    let mut sh = sheet(&s);
    let center = [10500., 6000., 5400.];
    let [right, down, depth] = sepika_app::diagram_view::orbit_axes(0., 0.);
    let make = |dist: f64| Part {
        mesh: 0,
        origin: add(
            add(center, scale(depth, dist)),
            add(scale(right, -900.), scale(down, -600.)),
        ),
        axes: [scale(depth, 200.), scale(right, 1800.), scale(down, 1200.)],
    };
    let mut g = solid::Geometry::build(&s.project);
    g.parts = vec![vec![make(1000.)], vec![make(-1000.)]];
    g.incomplete = false;
    g.update_bounds(&s.project);
    sh.solid = Some(Arc::new(g));
    frame.draw(&s, &mut sh);
    let [x, y] = sh.map(center);
    let p = [x + 3., y];
    assert_eq!(sh.pick(p, None, false), BTreeSet::from([0]));
    assert_eq!(sh.pick(p, None, true), BTreeSet::from([0, 1]));
    for through in [true, false] {
        let expected = if through {
            BTreeSet::from([0, 1])
        } else {
            BTreeSet::from([0])
        };
        assert_eq!(
            sh.pick([x + 2., y + 2.], Some([x - 2., y - 2.]), through),
            expected
        );
        assert!(
            sh.pick([x - 2., y - 2.], Some([x + 2., y + 2.]), through)
                .is_empty()
        );
        assert_eq!(
            sh.pick([x - 100., y - 100.], Some([x + 100., y + 100.]), through),
            expected
        );
    }
}

#[test]
#[ignore = "10万部材を DX12 で画面外描画"]
fn 十万部材の描画と選択() {
    let mut frame = TestFrame::new();
    let mut s = example();
    let mut g = solid::Geometry::build(&s.project);
    let sample: Vec<_> = s
        .project
        .members
        .iter()
        .enumerate()
        .filter(|(i, _)| !g.parts[*i].is_empty())
        .collect();
    let beam = sample.iter().find(|(_, m)| m.kind == "大梁").unwrap().0;
    let column = sample.iter().find(|(_, m)| m.kind == "柱").unwrap().0;
    let mut parts = Vec::new();
    let mut kinds = vec![];
    for i in 0..100_000 {
        let index = if i % 3 == 0 { column } else { beam };
        let mut part = g.parts[index][0];
        let m = i / 3;
        part.origin = [
            (m % 50) as f64 * 400.,
            (m / 50 % 30) as f64 * 400.,
            (m / 1500) as f64 * 240.,
        ];
        part.axes = part.axes.map(|v| scale(v, 1. / 15.));
        if i % 3 == 2 {
            part.axes = part.axes.map(|[x, y, z]| [-y, x, z]);
        }
        parts.push(vec![part]);
        kinds.push(g.kinds[index]);
    }
    g.parts = parts;
    g.kinds = kinds;
    g.incomplete = false;
    g.update_bounds(&s.project);
    s.project.solids.take();
    s.project.solids.get_or_init(|| Arc::new(g));
    let mut times = Vec::new();
    let mut sh = sheet(&s);
    frame.draw(&s, &mut sh);
    for i in 0..65 {
        s.cameras[1].turn = i as f32 * 0.015;
        let start = Instant::now();
        let mut key = Key::new(&s, View::Orbit, sh.rect, 0x428870);
        key.moving = true;
        sh = Sheet::new(&s, key, 0x428870);
        frame.draw(&s, &mut sh);
        if i >= 5 {
            times.push(start.elapsed());
        }
    }
    sh = sheet(&s);
    frame.draw(&s, &mut sh);
    times.sort();
    let ms = |t: Duration| t.as_secs_f64() * 1000.;
    println!(
        "回転 60フレーム 平均 {:.2} ms p95 {:.2} ms 最大 {:.2} ms",
        ms(times.iter().sum::<Duration>()) / 60.,
        ms(times[56]),
        ms(times[59])
    );
    let p = [621., 359.];
    let start = Instant::now();
    let hit = sh.pick(p, None, false);
    println!("初回ID読出し {:.3} ms {:?}", ms(start.elapsed()), hit);
    let start = Instant::now();
    for i in 0..1000 {
        std::hint::black_box(sh.pick([i as f32 + 100., 350.], None, false));
    }
    println!("再利用時の一点選択 {:.3} μs", ms(start.elapsed()));
    for through in [false, true] {
        let start = Instant::now();
        let hits = sh.pick([800., 410.], Some([400., 280.]), through);
        println!(
            "交差 貫通{through} {}件 {:.2} ms",
            hits.len(),
            ms(start.elapsed())
        );
        assert!(!hits.is_empty());
    }
}

#[test]
#[ignore = "Windows の DirectComposition と DX12 アダプターを使用"]
fn 合成面の初回描画とサイズ変更後に実断面を選べる() -> anyhow::Result<()> {
    use windows::Win32::{
        Foundation::HWND,
        UI::WindowsAndMessaging::{CreateWindowExW, DestroyWindow, WS_OVERLAPPEDWINDOW},
    };
    use windows::core::w;
    struct Window(HWND);
    impl Drop for Window {
        fn drop(&mut self) {
            unsafe {
                let _ = DestroyWindow(self.0);
            }
        }
    }
    let window = Window(unsafe {
        CreateWindowExW(
            Default::default(),
            w!("STATIC"),
            w!("SEPIKA"),
            WS_OVERLAPPEDWINDOW,
            0,
            0,
            1280,
            720,
            None,
            None,
            None,
            None,
        )?
    });
    let mut layer = crate::gpu::Layer::from_hwnd(window.0)?;
    let state = example();
    let mut drawing = sheet(&state);
    drawing.solid = Some(Arc::new(solid::Geometry::build(&state.project)));
    drawing.highlight(&state);
    for size in [SIZE, [1440., 900.]] {
        assert!(layer.draw(std::slice::from_mut(&mut drawing), size, 1.)?);
        let hits = drawing.gpu.visible_ids([0., 0.], Some(size));
        assert!(!hits.is_empty());
        assert!(hits.iter().all(|&id| id < state.project.members.len()));
    }
    Ok(())
}
