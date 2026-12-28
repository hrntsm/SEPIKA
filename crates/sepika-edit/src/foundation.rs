use crate::{AddNode, DeleteNode, EditCommand, SetNodeRestraint, SetNodeSupportSpring};
use sepika_core::{
    dof::Dof6Mask,
    ids::NodeId,
    model::{Foundations, Model, SupportSpec},
};

pub struct SetFoundations(pub Foundations);
impl SetFoundations {
    /// 支点符号の割当と専用節点の追加・削除を一回の編集にまとめる。解除時は柱芯の拘束も外す。
    pub fn commands(self, model: &Model) -> Result<Vec<Box<dyn EditCommand>>, String> {
        let mut ops: Vec<Box<dyn EditCommand>> = Vec::new();
        let mut next = model.nodes.len();
        let mut remove = Vec::new();
        let free = SupportSpec {
            restraint: Dof6Mask::FREE,
            spring: None,
        };
        let change = |node: NodeId, spec: SupportSpec, ops: &mut Vec<Box<dyn EditCommand>>| {
            let old = model.node(node);
            if old.map_or(Dof6Mask::FREE, |n| n.restraint) != spec.restraint {
                ops.push(Box::new(SetNodeRestraint {
                    node,
                    restraint: spec.restraint,
                }));
            }
            if old.and_then(|n| n.support_spring) != spec.spring {
                ops.push(Box::new(SetNodeSupportSpring {
                    node,
                    spring: spec.spring,
                }));
            }
        };
        for f in &model.foundations.sites {
            let replacement = self.0.at(f.center);
            if f.rigid() && replacement.is_none_or(|r| r.support != f.support) {
                remove.push(f.support);
            }
            if replacement.is_none() {
                change(f.center, free, &mut ops);
            }
        }
        for f in &self.0.sites {
            let spec = *self.0.specs.get(&f.mark).ok_or("支点符号が未登録です")?;
            spec.validate()?;
            let c = model.node(f.center).ok_or("柱芯節点がありません")?;
            if f.rigid() {
                if f.support.index() == next {
                    ops.push(Box::new(AddNode {
                        coord: f.position_mm(c.coord),
                        restraint: Dof6Mask::FREE,
                    }));
                    next += 1;
                } else if model
                    .foundations
                    .at(f.center)
                    .is_none_or(|r| r.support != f.support)
                {
                    return Err("専用の支点節点を作成できません".into());
                }
                change(f.center, free, &mut ops);
            }
            change(f.support, spec, &mut ops);
        }
        ops.push(Box::new(self));
        remove.sort_unstable();
        for id in remove.into_iter().rev() {
            ops.push(Box::new(DeleteNode { id }));
        }
        Ok(ops)
    }
}
impl EditCommand for SetFoundations {
    fn apply(&self, model: &mut Model) -> Box<dyn EditCommand> {
        let old = std::mem::replace(&mut model.foundations, self.0.clone());
        model.constraints.retain(|c|!matches!(c,sepika_core::model::Constraint::RigidLink{master,..} if old.at(*master).is_some_and(|f|f.rigid() && f.support==*master)));
        model
            .constraints
            .extend(self.0.sites.iter().filter(|f| f.rigid()).map(|f| f.link()));
        Box::new(Self(old))
    }
    fn label(&self) -> &str {
        "基礎・支点条件"
    }
}
