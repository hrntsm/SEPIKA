use crate::scene::Sheet;
use anyhow::{Context, Result, bail};
use wgpu::{self as w, util::DeviceExt};

#[cfg(windows)]
mod composition;
#[cfg(windows)]
pub use Layer as Renderer;
#[cfg(target_arch = "wasm32")]
mod canvas;
#[cfg(target_arch = "wasm32")]
pub use canvas::Renderer;
mod solid;
#[derive(Default)]
pub struct SheetCache {
    lines: Option<(crate::scene::Point, w::Buffer)>,
    ids: Option<solid::IdMap>,
}
impl SheetCache {
    #[cfg(target_arch = "wasm32")]
    pub fn pending(&self) -> Option<u64> {
        self.ids
            .as_ref()
            .filter(|id| id.pending())
            .map(|id| id.tag())
    }
    #[cfg(target_arch = "wasm32")]
    pub fn generation(&self) -> Option<u64> {
        self.ids.as_ref().map(|id| id.tag())
    }
    #[cfg(target_arch = "wasm32")]
    pub fn error(&self) -> Option<&str> {
        self.ids.as_ref()?.error()
    }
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

pub struct Layer {
    solids: solid::Solids,
    // 合成先は Surface より後で破棄する。
    surface: w::Surface<'static>,
    #[cfg(windows)]
    composition: composition::Composition,
    device: w::Device,
    queue: w::Queue,
    config: w::SurfaceConfiguration,
    pipeline: w::RenderPipeline,
    configured: bool,
}

impl Layer {
    async fn initialize(
        instance: w::Instance,
        surface: w::Surface<'static>,
        #[cfg(windows)] composition: composition::Composition,
    ) -> Result<Self> {
        let adapter = instance
            .request_adapter(&w::RequestAdapterOptions {
                compatible_surface: Some(&surface),
                ..Default::default()
            })
            .await?;
        let (device, queue) = adapter.request_device(&Default::default()).await?;
        let mut config = surface
            .get_default_config(&adapter, 1, 1)
            .context("合成面を構成できません")?;
        config.alpha_mode = w::CompositeAlphaMode::PreMultiplied;
        #[cfg(windows)]
        {
            let caps = surface.get_capabilities(&adapter);
            config.format = caps
                .formats
                .into_iter()
                .find(|f| !f.has_srgb_suffix())
                .context("図面の色形式が未対応です")?;
            anyhow::ensure!(
                caps.alpha_modes.contains(&config.alpha_mode),
                "透過合成に対応していません"
            );
        }

        let shader = device.create_shader_module(w::include_wgsl!("sheet.wgsl"));
        let layouts = [w::VertexBufferLayout {
            array_stride: 48,
            step_mode: w::VertexStepMode::Instance,
            attributes: &w::vertex_attr_array![0=>Float32x4,1=>Float32x4,2=>Float32x4],
        }];
        let layouts = layouts.map(Some);
        let pipeline = device.create_render_pipeline(&w::RenderPipelineDescriptor {
            label: Some("図面"),
            layout: None,
            vertex: w::VertexState {
                module: &shader,
                entry_point: Some("vs"),
                compilation_options: Default::default(),
                buffers: &layouts,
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
            #[cfg(windows)]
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
            #[cfg(windows)]
            self.composition.commit()?;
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
        self.queue.present(frame);
        Ok(true)
    }
}
