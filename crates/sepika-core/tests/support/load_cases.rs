use sepika_core::ids::LoadCaseId;
use sepika_core::model::{LoadCase, LoadCaseKind as K};

pub(crate) fn cases() -> Vec<LoadCase> {
    [
        K::Dead,
        K::Live,
        K::Snow,
        K::Seismic,
        K::Wind,
        K::LiveSeismic,
        K::Other,
    ]
    .into_iter()
    .enumerate()
    .map(|(i, kind)| LoadCase {
        origin: Default::default(),
        id: LoadCaseId(i as u32),
        name: "任意名称".into(),
        nodal: vec![],
        member: vec![],
        kind,
    })
    .collect()
}
