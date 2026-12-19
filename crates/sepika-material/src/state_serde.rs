//! 一軸材料の状態の複製と保存・復元。

/// 対象型には `Clone` と serde による直列化・復元が必要。
/// 保存に失敗するとパニックし、復元に失敗すると元の状態を保って
/// [`crate::MaterialStateError`] を返す。
macro_rules! impl_material_serde {
    () => {
        fn clone_box(&self) -> Box<dyn $crate::UniaxialMaterial> {
            Box::new(self.clone())
        }

        fn serialize_state(&self) -> Vec<u8> {
            ::bincode::serialize(self).expect("material serialize")
        }

        fn deserialize_state(&mut self, data: &[u8]) -> Result<(), $crate::MaterialStateError> {
            *self =
                ::bincode::deserialize::<Self>(data).map_err($crate::MaterialStateError::decode)?;
            Ok(())
        }
    };
}

pub(crate) use impl_material_serde;
