pub(super) fn connection(count: u32) -> SecondaryBeamBoltConnection {
    SecondaryBeamBoltConnection {
        bolt: HighStrengthBolt::F8TGalvanized,
        diameter_mm: 20,
        friction_surfaces: 2,
        count,
        ..Default::default()
    }
}
