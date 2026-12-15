use super::*;

impl App {
    /// フレーム先頭で保留中の階編集を一件だけ適用する。
    pub(crate) fn apply_pending_story_command(&mut self) {
        if let Some(cmd) = self.ui.scoped.pending_story_cmds.pop_front() {
            if !self.apply_model_edit(cmd) {
                if let Some(reason) = self
                    .session
                    .core
                    .scoped
                    .undo
                    .last_error()
                    .map(str::to_owned)
                {
                    self.report_error(reason);
                }
            }
        }
    }

    pub(crate) fn remap_model_focus(&mut self) {
        if self
            .ui
            .scoped
            .selection
            .active_secondary_member()
            .is_some_and(|id| self.session.core.model.secondary_member(id).is_none())
        {
            self.clear_geometry_selection();
        }

        for change in self.session.core.scoped.undo.id_changes() {
            match *change {
                sepika_edit::IdChange::MaterialRemoved(id) => {
                    self.ui.scoped.material_id_revision = self.session.core.scoped.undo.revision();
                    self.ui.scoped.nav.focus_material = self
                        .ui
                        .scoped
                        .nav
                        .focus_material
                        .filter(|focus| *focus != id)
                        .map(|focus| MaterialId(focus.0 - u32::from(focus.0 > id.0)));
                }
                sepika_edit::IdChange::MaterialInserted(id) => {
                    self.ui.scoped.material_id_revision = self.session.core.scoped.undo.revision();
                    self.ui.scoped.nav.focus_material = self
                        .ui
                        .scoped
                        .nav
                        .focus_material
                        .map(|focus| MaterialId(focus.0 + u32::from(focus.0 >= id.0)));
                }
                sepika_edit::IdChange::SectionRemoved(id) => {
                    self.ui.scoped.nav.focus_section = self
                        .ui
                        .scoped
                        .nav
                        .focus_section
                        .filter(|focus| *focus != id)
                        .map(|focus| SectionId(focus.0 - u32::from(focus.0 > id.0)));
                }
                sepika_edit::IdChange::SectionInserted(id) => {
                    self.ui.scoped.nav.focus_section = self
                        .ui
                        .scoped
                        .nav
                        .focus_section
                        .map(|focus| SectionId(focus.0 + u32::from(focus.0 >= id.0)));
                }
            }
        }
    }

    pub(crate) fn clear_log_action(&mut self) {
        self.session.core.log.entries.clear();
    }

    pub(crate) fn select_diagnostic_target(&mut self, target: DiagTarget) {
        match target {
            DiagTarget::Member(id) => self.select_member(id),
            DiagTarget::Node(id) => self.select_node(id),
        }
    }

    pub(crate) fn select_node(&mut self, id: NodeId) {
        self.select_nodes(vec![id], Some(id));
    }

    pub(crate) fn select_member(&mut self, id: ElemId) {
        self.select_members(vec![id], Some(id));
    }

    pub(crate) fn select_secondary_member(&mut self, id: sepika_core::ids::SecondaryMemberId) {
        if self.session.core.model.secondary_member(id).is_some() {
            self.ui.scoped.selection = GeometrySelection::SecondaryMember { id };
        }
    }

    pub(crate) fn select_nodes(&mut self, ids: Vec<NodeId>, active: Option<NodeId>) {
        self.ui.scoped.selection.select_nodes(ids, active);
    }

    pub(crate) fn select_members(&mut self, ids: Vec<ElemId>, active: Option<ElemId>) {
        self.ui.scoped.selection.select_members(ids, active);
    }

    pub(crate) fn clear_geometry_selection(&mut self) {
        self.ui.scoped.selection = GeometrySelection::None;
    }

    pub(crate) fn clear_generated_member_selection(&mut self) {
        if self
            .ui
            .scoped
            .selection
            .members()
            .iter()
            .any(|id| self.session.core.model.element(*id).is_none())
        {
            self.clear_geometry_selection();
        }
    }
}
