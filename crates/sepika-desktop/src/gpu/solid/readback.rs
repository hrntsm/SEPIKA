use super::{decode_ids, w};
use std::cell::OnceCell;
#[cfg(windows)]
pub(super) struct Readback {
    device: w::Device,
    buffer: w::Buffer,
    data: OnceCell<Vec<u32>>,
}
#[cfg(windows)]
impl Readback {
    pub(super) fn new(device: &w::Device, _: &mut w::CommandEncoder, buffer: w::Buffer) -> Self {
        Self {
            device: device.clone(),
            buffer,
            data: OnceCell::new(),
        }
    }
    pub(super) fn pixels(&self) -> &[u32] {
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
pub(super) struct Readback {
    data: std::rc::Rc<OnceCell<Result<Vec<u32>, String>>>,
    generation: u64,
}
#[cfg(target_arch = "wasm32")]
impl Readback {
    pub(super) fn new(_: &w::Device, encoder: &mut w::CommandEncoder, buffer: w::Buffer) -> Self {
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
            data,
            generation: {
                thread_local! { static GENERATION: std::cell::Cell<u64> = const { std::cell::Cell::new(0) }; }
                GENERATION.with(|g| {
                    g.set(g.get().wrapping_add(1));
                    g.get()
                })
            },
        }
    }
    pub(crate) fn pending(&self) -> bool {
        self.data.get().is_none()
    }
    pub(crate) fn error(&self) -> Option<&str> {
        self.data.get()?.as_ref().err().map(String::as_str)
    }
    pub(crate) fn tag(&self) -> u64 {
        self.generation
    }
    pub(super) fn pixels(&self) -> &[u32] {
        self.data
            .get()
            .and_then(|v| v.as_deref().ok())
            .unwrap_or_default()
    }
}
