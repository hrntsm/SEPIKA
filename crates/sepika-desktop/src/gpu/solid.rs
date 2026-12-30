use crate::{
    scene::{FaceHighlight, Point, Sheet, solid::Geometry},
    state::Rect,
};
use std::{cell::OnceCell, collections::BTreeSet, ops::Range, sync::Arc};
use wgpu::{self as w, util::DeviceExt};

fn decode_ids(bytes: &[u8]) -> Vec<u32> {
    bytes
        .as_chunks::<4>()
        .0
        .iter()
        .map(|&v| u32::from_le_bytes(v))
        .collect()
}

pub(super) struct IdMap {
    #[cfg(windows)]
    device: w::Device,
    #[cfg(windows)]
    buffer: w::Buffer,
    #[cfg(target_arch = "wasm32")]
    generation: u64,
    scale: f32,
    offset: [u32; 2],
    size: [u32; 2],
    stride: u32,
    #[cfg(windows)]
    data: OnceCell<Vec<u32>>,
    #[cfg(target_arch = "wasm32")]
    data: std::rc::Rc<OnceCell<Result<Vec<u32>, String>>>,
}

impl IdMap {
    fn copy(
        device: &w::Device,
        encoder: &mut w::CommandEncoder,
        ids: &w::Texture,
        scale: f32,
        [x, y, width, height]: [u32; 4],
    ) -> Self {
        let stride = (width * 4).next_multiple_of(w::COPY_BYTES_PER_ROW_ALIGNMENT);
        let buffer = device.create_buffer(&w::BufferDescriptor {
            label: Some("選択IDの読出し"),
            size: u64::from(stride) * u64::from(height),
            usage: w::BufferUsages::COPY_DST | w::BufferUsages::MAP_READ,
            mapped_at_creation: false,
        });
        encoder.copy_texture_to_buffer(
            w::TexelCopyTextureInfo {
                texture: ids,
                mip_level: 0,
                origin: w::Origin3d { x, y, z: 0 },
                aspect: w::TextureAspect::All,
            },
            w::TexelCopyBufferInfo {
                buffer: &buffer,
                layout: w::TexelCopyBufferLayout {
                    offset: 0,
                    bytes_per_row: Some(stride),
                    rows_per_image: None,
                },
            },
            w::Extent3d {
                width,
                height,
                depth_or_array_layers: 1,
            },
        );
        #[cfg(target_arch = "wasm32")]
        let data = {
            use std::rc::Rc;
            let data = Rc::new(OnceCell::new());
            let target = Rc::downgrade(&data);
            let mapped = buffer.clone();
            encoder.map_buffer_on_submit(&buffer, w::MapMode::Read, .., move |status| {
                let Some(out) = target.upgrade() else {
                    if status.is_ok() {
                        mapped.unmap();
                    }
                    return;
                };
                let pixels = status.map_err(|e| e.to_string()).and_then(|()| {
                    let view = mapped
                        .slice(..)
                        .get_mapped_range()
                        .map_err(|e| e.to_string())?;
                    Ok(decode_ids(&view))
                });
                mapped.unmap();
                let _ = out.set(pixels);
            });

            data
        };
        Self {
            #[cfg(windows)]
            device: device.clone(),
            #[cfg(windows)]
            buffer,
            #[cfg(target_arch = "wasm32")]
            generation: {
                thread_local! { static GENERATION: std::cell::Cell<u64> = const { std::cell::Cell::new(0) }; }
                GENERATION.with(|g| {
                    g.set(g.get().wrapping_add(1));
                    g.get()
                })
            },
            #[cfg(target_arch = "wasm32")]
            data,
            scale,
            offset: [x, y],
            size: [width, height],
            stride: stride / 4,
            #[cfg(windows)]
            data: OnceCell::new(),
        }
    }
    #[cfg(windows)]
    fn pixels(&self) -> &[u32] {
        self.data.get_or_init(|| {
            let (tx, rx) = std::sync::mpsc::channel();
            self.buffer
                .slice(..)
                .map_async(w::MapMode::Read, move |status| {
                    let _ = tx.send(status);
                });
            if self.device.poll(w::PollType::wait_indefinitely()).is_err()
                || !matches!(rx.recv(), Ok(Ok(())))
            {
                return vec![];
            }
            let pixels = self
                .buffer
                .slice(..)
                .get_mapped_range()
                .map(|v| decode_ids(&v))
                .unwrap_or_default();
            self.buffer.unmap();
            pixels
        })
    }
}
#[cfg(target_arch = "wasm32")]
impl IdMap {
    pub(crate) fn pending(&self) -> bool {
        self.data.get().is_none()
    }
    pub(crate) fn error(&self) -> Option<&str> {
        self.data.get()?.as_ref().err().map(String::as_str)
    }
    pub(crate) fn tag(&self) -> u64 {
        self.generation
    }
    fn pixels(&self) -> &[u32] {
        self.data
            .get()
            .and_then(|v| v.as_deref().ok())
            .unwrap_or_default()
    }
}
impl IdMap {
    pub(super) fn hits(&self, a: Point, b: Option<Point>) -> BTreeSet<usize> {
        let mut hits = BTreeSet::new();
        let pixels = self.pixels();
        if pixels.is_empty() {
            return hits;
        }
        let pixel = |p: Point| -> [u32; 2] {
            std::array::from_fn(|i| {
                ((p[i] * self.scale) as u32)
                    .saturating_sub(self.offset[i])
                    .min(self.size[i] - 1)
            })
        };
        let [x, y] = pixel(a);
        let [u, v] = pixel(b.unwrap_or(a));
        for j in y.min(v)..=y.max(v) {
            for &id in &pixels
                [(self.stride * j + x.min(u)) as usize..=(self.stride * j + x.max(u)) as usize]
            {
                if id != 0 {
                    hits.insert((id - 1) as usize);
                }
            }
        }
        hits
    }
}

struct Batch {
    source: Arc<Geometry>,
    vertices: w::Buffer,
    indices: w::Buffer,
    instances: w::Buffer,
    draws: Vec<(Range<u32>, Range<u32>)>,
    flags: w::Buffer,
    bindings: w::BindGroup,
    anchor: [f64; 3],
}
fn buffer(device: &w::Device, usage: w::BufferUsages, data: &[u8]) -> w::Buffer {
    device.create_buffer_init(&w::util::BufferInitDescriptor {
        label: None,
        contents: if data.is_empty() { &[0; 4] } else { data },
        usage,
    })
}
impl Batch {
    fn new(
        device: &w::Device,
        pipeline: &w::RenderPipeline,
        camera: &w::Buffer,
        source: Arc<Geometry>,
    ) -> Self {
        let mut groups = vec![vec![]; source.meshes.len()];
        let anchor = source
            .parts
            .iter()
            .flatten()
            .next()
            .map_or([0.; 3], |p| p.origin);
        for (id, parts) in source.parts.iter().enumerate() {
            for part in parts {
                groups[part.mesh].push((id, part));
            }
        }
        let mut vertices = vec![];
        let mut indices = vec![];
        let mut instances = vec![];
        let mut draws = vec![];
        for (mesh, group) in source.meshes.iter().zip(groups) {
            if group.is_empty() {
                continue;
            }
            let base = (vertices.len() / 12) as u32;
            let start = (indices.len() / 4) as u32;
            let first = (instances.len() / 56) as u32;
            vertices.extend(
                mesh.vertices
                    .iter()
                    .flatten()
                    .flat_map(|&v| (v as f32).to_le_bytes()),
            );
            indices.extend(
                mesh.triangles
                    .iter()
                    .flatten()
                    .flat_map(|&v| (v as u32 + base).to_le_bytes()),
            );
            for (id, part) in group {
                let origin = sepika_app::geometry::vec3::sub(part.origin, anchor);
                instances.extend(
                    origin
                        .into_iter()
                        .chain(part.axes.into_iter().flatten())
                        .flat_map(|v| (v as f32).to_le_bytes()),
                );
                instances.extend((id as u32).to_le_bytes());
                instances.extend(source.kinds[id].to_le_bytes());
            }
            draws.push((
                start..(indices.len() / 4) as u32,
                first..(instances.len() / 56) as u32,
            ));
        }
        let flags = device.create_buffer(&w::BufferDescriptor {
            label: Some("選択と候補"),
            size: 4 * source.parts.len().max(1) as u64,
            usage: w::BufferUsages::STORAGE | w::BufferUsages::COPY_DST,
            mapped_at_creation: false,
        });
        let bindings = device.create_bind_group(&w::BindGroupDescriptor {
            label: None,
            layout: &pipeline.get_bind_group_layout(0),
            entries: &[
                w::BindGroupEntry {
                    binding: 0,
                    resource: camera.as_entire_binding(),
                },
                w::BindGroupEntry {
                    binding: 1,
                    resource: flags.as_entire_binding(),
                },
            ],
        });
        Self {
            source,
            vertices: buffer(device, w::BufferUsages::VERTEX, &vertices),
            indices: buffer(device, w::BufferUsages::INDEX, &indices),
            instances: buffer(device, w::BufferUsages::VERTEX, &instances),
            draws,
            flags,
            bindings,
            anchor,
        }
    }
}
struct Targets {
    ids: w::Texture,
    depth: w::TextureView,
}
pub(super) struct Solids {
    pipeline: w::RenderPipeline,
    camera: w::Buffer,
    batch: Option<Batch>,
    targets: Option<Targets>,
}

impl Solids {
    pub fn new(device: &w::Device, format: w::TextureFormat) -> Self {
        let shader = device.create_shader_module(w::include_wgsl!("solid.wgsl"));
        let vertex_attributes = w::vertex_attr_array![0 => Float32x3];
        let instance_attributes = w::vertex_attr_array![
            1 => Float32x3, 2 => Float32x3, 3 => Float32x3,
            4 => Float32x3, 5 => Uint32, 6 => Uint32
        ];
        let layouts = [
            w::VertexBufferLayout {
                array_stride: 12,
                step_mode: w::VertexStepMode::Vertex,
                attributes: &vertex_attributes,
            },
            w::VertexBufferLayout {
                array_stride: 56,
                step_mode: w::VertexStepMode::Instance,
                attributes: &instance_attributes,
            },
        ];
        let layouts = layouts.map(Some);
        let pipeline = device.create_render_pipeline(&w::RenderPipelineDescriptor {
            label: Some("実断面と部材ID"),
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
                targets: &[Some(format.into()), Some(w::TextureFormat::R32Uint.into())],
            }),
            primitive: Default::default(),
            depth_stencil: Some(w::DepthStencilState {
                format: w::TextureFormat::Depth32Float,
                depth_write_enabled: Some(true),
                depth_compare: Some(w::CompareFunction::Less),
                stencil: Default::default(),
                bias: Default::default(),
            }),
            multisample: Default::default(),
            multiview_mask: None,
            cache: None,
        });
        let camera = device.create_buffer(&w::BufferDescriptor {
            label: None,
            size: 80,
            usage: w::BufferUsages::UNIFORM | w::BufferUsages::COPY_DST,
            mapped_at_creation: false,
        });
        Self {
            pipeline,
            camera,
            batch: None,
            targets: None,
        }
    }

    pub fn draw(&mut self, frame: Frame<'_>, sheet: &mut Sheet) {
        let Frame {
            device,
            queue,
            encoder,
            view,
            size,
            scale,
        } = frame;
        let Some(source) = &sheet.solid else { return };
        let [w, h] = size.map(|v| (v * scale).round() as u32);
        let Rect {
            x,
            y,
            w: width,
            h: height,
        } = sheet.rect;
        let [x, y, x1, y1] = [x, y, x + width, y + height].map(|v| (v * scale).round() as u32);
        if x >= x1 || y >= y1 || x1 > w || y1 > h {
            return;
        }
        if !self
            .batch
            .as_ref()
            .is_some_and(|b| Arc::ptr_eq(&b.source, source))
        {
            self.batch = Some(Batch::new(
                device,
                &self.pipeline,
                &self.camera,
                source.clone(),
            ));
        }
        let batch = self.batch.as_ref().unwrap();
        if self
            .targets
            .as_ref()
            .is_none_or(|t| t.ids.width() != w || t.ids.height() != h)
        {
            let texture = |format, usage| {
                device.create_texture(&w::TextureDescriptor {
                    label: None,
                    size: w::Extent3d {
                        width: w,
                        height: h,
                        depth_or_array_layers: 1,
                    },
                    mip_level_count: 1,
                    sample_count: 1,
                    dimension: w::TextureDimension::D2,
                    format,
                    usage: w::TextureUsages::RENDER_ATTACHMENT | usage,
                    view_formats: &[],
                    texture_binding_view_dimension: None,
                })
            };
            self.targets = Some(Targets {
                ids: texture(w::TextureFormat::R32Uint, w::TextureUsages::COPY_SRC),
                depth: texture(w::TextureFormat::Depth32Float, w::TextureUsages::empty())
                    .create_view(&Default::default()),
            });
        }
        let targets = self.targets.as_ref().unwrap();
        let camera: Vec<u8> = sheet
            .camera_vectors(size, batch.anchor)
            .into_iter()
            .flatten()
            .flat_map(f32::to_le_bytes)
            .collect();
        queue.write_buffer(&self.camera, 0, &camera);
        let mut flags = vec![0; source.parts.len().max(1) * 4];
        for &(id, highlight) in &sheet.face_highlights {
            if let Some(value) = flags.get_mut(4 * id) {
                *value = match highlight {
                    FaceHighlight::Hover => 1,
                    FaceHighlight::Selected => 2,
                };
            }
        }
        queue.write_buffer(&batch.flags, 0, &flags);
        let id_view = targets.ids.create_view(&Default::default());
        {
            let attachment = |load| w::Operations {
                load,
                store: w::StoreOp::Store,
            };
            let mut pass = encoder.begin_render_pass(&w::RenderPassDescriptor {
                label: Some("立体図"),
                color_attachments: &[
                    Some(w::RenderPassColorAttachment {
                        view,
                        depth_slice: None,
                        resolve_target: None,
                        ops: attachment(w::LoadOp::Load),
                    }),
                    Some(w::RenderPassColorAttachment {
                        view: &id_view,
                        depth_slice: None,
                        resolve_target: None,
                        ops: attachment(w::LoadOp::Clear(w::Color::TRANSPARENT)),
                    }),
                ],
                depth_stencil_attachment: Some(w::RenderPassDepthStencilAttachment {
                    view: &targets.depth,
                    depth_ops: Some(w::Operations {
                        load: w::LoadOp::Clear(1.),
                        store: w::StoreOp::Discard,
                    }),
                    stencil_ops: None,
                }),
                ..Default::default()
            });
            pass.set_pipeline(&self.pipeline);
            pass.set_scissor_rect(x, y, x1 - x, y1 - y);
            pass.set_bind_group(0, &batch.bindings, &[]);
            pass.set_vertex_buffer(0, batch.vertices.slice(..));
            pass.set_vertex_buffer(1, batch.instances.slice(..));
            pass.set_index_buffer(batch.indices.slice(..), w::IndexFormat::Uint32);
            for (indices, instances) in &batch.draws {
                pass.draw_indexed(indices.clone(), 0, instances.clone())
            }
        }
        if !sheet.key.moving
            && sheet.gpu.ids.as_ref().is_none_or(|v| {
                v.scale != scale || v.size != [x1 - x, y1 - y] || v.offset != [x, y]
            })
        {
            sheet.gpu.ids = Some(IdMap::copy(
                device,
                encoder,
                &targets.ids,
                scale,
                [x, y, x1 - x, y1 - y],
            ));
        }
    }
}
pub(super) struct Frame<'a> {
    pub device: &'a w::Device,
    pub queue: &'a w::Queue,
    pub encoder: &'a mut w::CommandEncoder,
    pub view: &'a w::TextureView,
    pub size: Point,
    pub scale: f32,
}

#[cfg(test)]
mod tests;
