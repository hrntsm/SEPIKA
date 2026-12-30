use crate::scene::Sheet;
use anyhow::{Context, Result, bail};
use gpui::Window;
use raw_window_handle::{HasWindowHandle, RawWindowHandle};
use wgpu::{self as w, util::DeviceExt};
use windows::{
    Win32::{Foundation::HWND, Graphics::DirectComposition::*},
    core::Interface,
};

mod solid;
#[derive(Default)]
pub struct SheetCache {
    lines: Option<(crate::scene::Point, w::Buffer)>,
    ids: Option<solid::IdMap>,
}
impl SheetCache {
    pub fn visible_ids(
        &self,
        a: crate::scene::Point,
        b: Option<crate::scene::Point>,
    ) -> std::collections::BTreeSet<usize> {
        self.ids
            .as_ref()
            .map(|ids| ids.hits(a, b))
            .unwrap_or_default()
    }
}

pub struct Renderer {
    solids: solid::Solids,
    // Surface が参照する Visual と合成先は、Surface より後で破棄する。
    surface: w::Surface<'static>,
    _visual: IDCompositionVisual,
    _target: IDCompositionTarget,
    composition: IDCompositionDevice,
    device: w::Device,
    queue: w::Queue,
    config: w::SurfaceConfiguration,
    pipeline: w::RenderPipeline,
    configured: bool,
}

impl Renderer {
    pub fn new(window: &Window) -> Result<Self> {
        let RawWindowHandle::Win32(handle) = HasWindowHandle::window_handle(window)?.as_raw()
        else {
            bail!("Windowsのウィンドウが必要です")
        };
        let hwnd = HWND(handle.hwnd.get() as _);
        // GPUI が下層を使用する。同じ HWND の上層には図面以外を透明にした面を置く。
        let (composition, target, visual) = unsafe {
            let device: IDCompositionDevice = DCompositionCreateDevice2(None)?;
            let target = device.CreateTargetForHwnd(hwnd, true)?;
            let visual = device.CreateVisual()?;
            target.SetRoot(&visual)?;
            (device, target, visual)
        };
        let mut desc = w::InstanceDescriptor::new_without_display_handle();
        desc.backends = w::Backends::DX12;
        let instance = w::Instance::new(desc);
        // 作成済みの COM オブジェクトは上のフィールド順で生存を保証する。
        let surface = unsafe {
            instance
                .create_surface_unsafe(w::SurfaceTargetUnsafe::CompositionVisual(visual.as_raw()))?
        };
        let adapter = pollster::block_on(instance.request_adapter(&w::RequestAdapterOptions {
            compatible_surface: Some(&surface),
            ..Default::default()
        }))?;
        let (device, queue) = pollster::block_on(adapter.request_device(&Default::default()))?;
        let mut config = surface
            .get_default_config(&adapter, 1, 1)
            .context("合成面を構成できません")?;
        let caps = surface.get_capabilities(&adapter);
        config.format = caps
            .formats
            .into_iter()
            .find(|f| !f.is_srgb())
            .context("図面の色形式が未対応です")?;
        config.alpha_mode = w::CompositeAlphaMode::PreMultiplied;
        anyhow::ensure!(
            caps.alpha_modes.contains(&config.alpha_mode),
            "透過合成に対応していません"
        );
        let shader = device.create_shader_module(w::include_wgsl!("sheet.wgsl"));
        let pipeline = device.create_render_pipeline(&w::RenderPipelineDescriptor {
            label: Some("図面"),
            layout: None,
            vertex: w::VertexState {
                module: &shader,
                entry_point: Some("vs"),
                compilation_options: Default::default(),
                buffers: &[w::VertexBufferLayout {
                    array_stride: 48,
                    step_mode: w::VertexStepMode::Instance,
                    attributes: &w::vertex_attr_array![0=>Float32x4,1=>Float32x4,2=>Float32x4],
                }],
            },
            fragment: Some(w::FragmentState {
                module: &shader,
                entry_point: Some("fs"),
                compilation_options: Default::default(),
                targets: &[Some(w::ColorTargetState {
                    format: config.format,
                    blend: Some(w::BlendState::PREMULTIPLIED_ALPHA_BLENDING),
                    write_mask: w::ColorWrites::ALL,
                })],
            }),
            primitive: Default::default(),
            depth_stencil: None,
            multisample: Default::default(),
            multiview_mask: None,
            cache: None,
        });
        Ok(Self {
            solids: solid::Solids::new(&device, config.format),
            surface,
            _visual: visual,
            _target: target,
            composition,
            device,
            queue,
            config,
            pipeline,
            configured: false,
        })
    }

    pub fn draw(&mut self, sheets: &mut [Sheet], size: [f32; 2], scale: f32) -> Result<bool> {
        let [w, h] = size.map(|v| (v * scale).round() as u32);
        if w == 0 || h == 0 {
            return Ok(false);
        }
        if !self.configured || (w, h) != (self.config.width, self.config.height) {
            self.config.width = w;
            self.config.height = h;
            self.surface.configure(&self.device, &self.config);
            // wgpu は Visual に swap chain を設定する。外部デバイスの Commit は呼出側の責務。
            unsafe { self.composition.Commit()? };
            self.configured = true;
        }
        let frame = match self.surface.get_current_texture() {
            w::CurrentSurfaceTexture::Success(f) | w::CurrentSurfaceTexture::Suboptimal(f) => f,
            w::CurrentSurfaceTexture::Outdated | w::CurrentSurfaceTexture::Lost => {
                self.configured = false;
                return Ok(false);
            }
            w::CurrentSurfaceTexture::Occluded | w::CurrentSurfaceTexture::Timeout => {
                return Ok(false);
            }
            other => bail!("描画面の取得失敗 {other:?}"),
        };
        let view = frame.texture.create_view(&Default::default());
        let mut encoder = self.device.create_command_encoder(&Default::default());
        let upload = |lines: &[crate::scene::Line]| {
            let bytes: Vec<_> = lines
                .iter()
                .flat_map(|l| l.vertices(size))
                .flat_map(f32::to_le_bytes)
                .collect();
            self.device
                .create_buffer_init(&w::util::BufferInitDescriptor {
                    label: None,
                    contents: &bytes,
                    usage: w::BufferUsages::VERTEX,
                })
        };
        for sheet in sheets.iter_mut() {
            if sheet.base > 0 && sheet.gpu.lines.as_ref().is_none_or(|(s, _)| *s != size) {
                sheet.gpu.lines = Some((size, upload(&sheet.lines[..sheet.base])));
            }
        }
        let has_solid = sheets.iter().any(|s| s.solid.is_some());
        for overlay in [false, true] {
            if overlay {
                for sheet in sheets.iter_mut().filter(|s| s.solid.is_some()) {
                    self.solids.draw(
                        solid::Frame {
                            device: &self.device,
                            queue: &self.queue,
                            encoder: &mut encoder,
                            view: &view,
                            size,
                            scale,
                        },
                        sheet,
                    );
                }
            }
            let mut pass = encoder.begin_render_pass(&w::RenderPassDescriptor {
                color_attachments: &[Some(w::RenderPassColorAttachment {
                    view: &view,
                    resolve_target: None,
                    depth_slice: None,
                    ops: w::Operations {
                        load: if overlay {
                            w::LoadOp::Load
                        } else {
                            w::LoadOp::Clear(w::Color::TRANSPARENT)
                        },
                        store: w::StoreOp::Store,
                    },
                })],
                ..Default::default()
            });
            pass.set_pipeline(&self.pipeline);
            for sheet in sheets.iter() {
                if overlay && sheet.solid.is_none() {
                    continue;
                }
                let r = sheet.rect;
                let [x, y, right, bottom] =
                    [r.x, r.y, r.x + r.w, r.y + r.h].map(|v| (v * scale).round() as u32);
                if x >= right || y >= bottom || right > w || bottom > h || sheet.lines.is_empty() {
                    continue;
                }
                pass.set_scissor_rect(x, y, right - x, bottom - y);
                let range = if overlay {
                    sheet.background..sheet.base
                } else if sheet.solid.is_some() {
                    0..sheet.background
                } else {
                    0..sheet.base
                };
                if !range.is_empty()
                    && let Some((_, buffer)) = &sheet.gpu.lines
                {
                    pass.set_vertex_buffer(0, buffer.slice(..));
                    pass.draw(0..6, range.start as u32..range.end as u32);
                }
                if (overlay || sheet.solid.is_none()) && sheet.lines.len() > sheet.base {
                    let lines = &sheet.lines[sheet.base..];
                    let buffer = upload(lines);
                    pass.set_vertex_buffer(0, buffer.slice(..));
                    pass.draw(0..6, 0..lines.len() as u32);
                }
            }
            if !has_solid {
                break;
            }
        }
        self.queue.submit([encoder.finish()]);
        frame.present();
        Ok(true)
    }
}
