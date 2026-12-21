pub(super) fn connection(count: u32) -> SecondaryBeamBoltConnection {
    SecondaryBeamBoltConnection {
        bolt: HighStrengthBolt::F8TGalvanized,
        diameter_mm: 20,
        friction_surfaces: 2,
        count,
        concentric_shear_only_confirmed: true,
            ..Default::default()
    }
}
