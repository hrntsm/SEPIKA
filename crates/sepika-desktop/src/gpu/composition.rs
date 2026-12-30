use super::{Layer, w};
use anyhow::{Result, bail};
use gpui::Window;
use raw_window_handle::{HasWindowHandle, RawWindowHandle};
use windows::{
    Win32::{Foundation::HWND, Graphics::DirectComposition::*},
    core::Interface,
};

pub(super) struct Composition {
    _visual: IDCompositionVisual,
    _target: IDCompositionTarget,
    device: IDCompositionDevice,
}

impl Composition {
    pub(super) fn commit(&self) -> Result<()> {
        // wgpu は Visual に swap chain を設定し、外部デバイスの Commit は呼出側で行う。
        unsafe { self.device.Commit()? };
        Ok(())
    }
}

impl Layer {
    pub fn new(window: &Window) -> Result<Self> {
        let RawWindowHandle::Win32(handle) = HasWindowHandle::window_handle(window)?.as_raw()
        else {
            bail!("Windowsのウィンドウが必要です")
        };
        Self::from_hwnd(HWND(handle.hwnd.get() as _))
    }
    pub(super) fn from_hwnd(hwnd: HWND) -> Result<Self> {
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

        pollster::block_on(Self::initialize(
            instance,
            surface,
            Composition {
                _visual: visual,
                _target: target,
                device: composition,
            },
        ))
    }
}
