use crate::{EditCommand, Noop, RejectedEdit};
use sepika_core::model::{ColumnBaseSpec, MemberBase, Model, SectionBase};

#[derive(Clone, PartialEq)]
pub struct SetColumnBases {
    pub specs: Vec<ColumnBaseSpec>,
    pub standards: Vec<SectionBase>,
    pub members: Vec<MemberBase>,
}
impl From<&Model> for SetColumnBases {
    fn from(m: &Model) -> Self {
        Self {
            specs: m.column_bases.clone(),
            standards: m.section_bases.clone(),
            members: m.member_bases.clone(),
        }
    }
}
impl SetColumnBases {
    fn replace(mut self, m: &mut Model) -> Self {
        std::mem::swap(&mut m.column_bases, &mut self.specs);
        std::mem::swap(&mut m.section_bases, &mut self.standards);
        std::mem::swap(&mut m.member_bases, &mut self.members);
        self
    }
}
impl EditCommand for SetColumnBases {
    fn apply(&self, m: &mut Model) -> Box<dyn EditCommand> {
        let old = self.clone().replace(m);
        if old == *self {
            return Box::new(Noop);
        }
        if let Err(reason) = m.validate_column_bases() {
            old.replace(m);
            return Box::new(RejectedEdit(reason));
        }
        Box::new(old)
    }
    fn label(&self) -> &str {
        "柱脚リストと割当"
    }
}
