use super::diagnostics::Ledger;
use anyhow::{bail, Context};
use std::path::Path;
use syn::{
    visit::{self, Visit},
    Expr, Item, ReturnType, Type, Visibility,
};

pub(super) fn check(crates: &Path, ledger: &Ledger) -> anyhow::Result<()> {
    for entry in std::fs::read_dir(crates)? {
        let dir = entry?.path();
        if let Some(layer) = dir
            .file_name()
            .and_then(|n| n.to_str())
            .and_then(|n| n.strip_prefix("sepika-"))
        {
            let layer = if layer == "desktop" { "gui" } else { layer };
            scan(layer, &dir.join("src"), ledger)?;
        }
    }
    Ok(())
}

fn scan(layer: &str, dir: &Path, ledger: &Ledger) -> anyhow::Result<()> {
    for entry in std::fs::read_dir(dir)? {
        let entry = entry?;
        let path = entry.path();
        if entry.file_type()?.is_dir() {
            scan(layer, &path, ledger)?;
        } else if path.extension().is_some_and(|e| e == "rs") {
            let source = std::fs::read_to_string(&path)?;
            ledger
                .check_source(&source)
                .with_context(|| path.display().to_string())?;
            inspect_source(layer, &source, ledger)
                .with_context(|| format!("責務の検査に失敗しました: {}", path.display()))?;
        }
    }
    Ok(())
}

#[cfg(test)]
fn inspect(layer: &str, source: &str) -> anyhow::Result<()> {
    let ledger = serde_json::from_str(include_str!("../../../dev_docs/diagnostics.json"))?;
    inspect_source(layer, source, &ledger)
}

fn inspect_source(layer: &str, source: &str, ledger: &Ledger) -> anyhow::Result<()> {
    let mut audit = Audit {
        layer,
        ledger,
        clicked: false,
        results_bundle: false,
        review_key: false,
        errors: vec![],
    };
    audit.visit_file(&syn::parse_file(source)?);
    if !audit.errors.is_empty() {
        bail!("{}", audit.errors.join("\n"));
    }
    Ok(())
}

struct Audit<'a> {
    layer: &'a str,
    ledger: &'a Ledger,
    clicked: bool,
    results_bundle: bool,
    review_key: bool,
    errors: Vec<String>,
}

fn test_only(attrs: &[syn::Attribute]) -> bool {
    attrs.iter().any(|a| {
        a.path().is_ident("test")
            || a.path().is_ident("cfg") && a.parse_args::<syn::Ident>().is_ok_and(|id| id == "test")
    })
}

impl Audit<'_> {
    fn function(&mut self, sig: &syn::Signature, block: &syn::Block) {
        let outer_key = self.review_key;
        self.review_key = self.layer == "app" && sig.ident == "review_settings";
        self.visit_block(block);
        self.review_key = outer_key;
        if self.layer == "gui" {
            return;
        }
        let mut facts = Facts::default();
        facts.visit_block(block);
        let name = sig.ident.to_string();
        let reason = match self.layer {
            "app" if facts.bond_records && facts.append_bond && !facts.invalidate_bond => {
                "付着記録の更新時は評価点に対応する診断と採用元を失効させます"
            }
            "app" | "job" if facts.bond_result && facts.bond_selection && facts.branch => {
                "複数の照査結果からの付着採否は design-jp で統合します"
            }
            "job" | "app" if facts.skip_capacity && facts.branch => {
                "層別の比較対象と継続の判断は design-jp で行います"
            }
            "element" if facts.reference_test && facts.contains => {
                "RC梁の実験範囲の注意は design-jp で行います"
            }
            "solver"
                if facts.steel_kind && (facts.ratio_test || facts.ratio && facts.finite)
                    || facts.span_warning && facts.short_span_status
                    || matches!(
                        name.as_str(),
                        "plate_width_thickness"
                            | "lateral_capacity_nmm"
                            | "coupled_width_ratio"
                            | "plastic_bracing_ratio"
                    ) && facts.arithmetic =>
            {
                "鋼部材の規準判定は design-jp で行います"
            }
            "core"
                if matches!(
                    name.as_str(),
                    "required_uniform_braces"
                        | "sway_factor"
                        | "steel_holding_material_issue"
                        | "steel_design_scope_issue"
                ) && (facts.arithmetic || facts.branch) =>
            {
                "補剛・座屈・保有耐力の設計判断は design-jp で行います"
            }
            "app" | "job" if facts.fd_decision || facts.design_decision => {
                "Ds・Quの採否は design-jp で行います"
            }
            _ => return,
        };
        self.errors.push(format!("{name}: {reason}"));
    }
}

impl<'ast> Visit<'ast> for Audit<'_> {
    fn visit_item(&mut self, item: &'ast Item) {
        match item {
            Item::Mod(m) if test_only(&m.attrs) => {}
            Item::Fn(f) if !test_only(&f.attrs) => self.function(&f.sig, &f.block),
            Item::Impl(i) if !test_only(&i.attrs) => {
                self.results_bundle = matches!(i.self_ty.as_ref(),Type::Path(p) if p.path.segments.last().is_some_and(|s|s.ident=="ResultsBundle"));
                visit::visit_item_impl(self, i);
                self.results_bundle = false;
            }
            Item::Struct(item) if self.layer == "app" && !test_only(&item.attrs) => {
                for field in &item.fields {
                    if matches!(field.vis, Visibility::Public(_)) && mutable_output(&field.ty) {
                        self.errors.push(format!(
                            "{}: 可変参照をフィールドから公開できません",
                            item.ident
                        ));
                    }
                }
            }
            Item::Mod(m) => visit::visit_item_mod(self, m),
            _ => {}
        }
    }

    fn visit_impl_item_fn(&mut self, m: &'ast syn::ImplItemFn) {
        if test_only(&m.attrs) {
            return;
        }
        if self.layer == "app"
            && !(self.results_bundle && m.sig.ident == "statics_mut")
            && matches!(m.vis, Visibility::Public(_))
            && matches!(&m.sig.output,ReturnType::Type(_,ty) if mutable_output(ty))
        {
            self.errors.push(format!(
                "{}: App から可変参照を公開せず変更を操作として受け付けます",
                m.sig.ident
            ));
        }
        self.function(&m.sig, &m.block);
    }
    fn visit_expr_if(&mut self, e: &'ast syn::ExprIf) {
        self.visit_expr(&e.cond);
        let old = self.clicked;
        self.clicked |= matches!(e.cond.as_ref(),Expr::MethodCall(m) if m.method=="clicked");
        self.visit_block(&e.then_branch);
        self.clicked = old;
        if let Some((_, other)) = &e.else_branch {
            self.visit_expr(other);
        }
    }

    fn visit_expr_call(&mut self, c: &'ast syn::ExprCall) {
        if let Expr::Path(p) = c.func.as_ref() {
            let mut path = p.path.segments.iter().rev();
            let constructor = path.next().is_some_and(|seg| {
                matches!(
                    seg.ident.to_string().as_str(),
                    "new" | "warning" | "error" | "info"
                )
            });
            if constructor && path.next().is_some_and(|seg| seg.ident == "Diagnostic") {
                if let Some(Expr::Lit(syn::ExprLit {
                    lit: syn::Lit::Str(code),
                    ..
                })) = c.args.first()
                {
                    if let Some(owner) = self.ledger.required_emitter(&code.value()) {
                        if owner != self.layer {
                            self.errors.push(format!(
                                "{} の発生条件は {owner} が判定します",
                                code.value()
                            ));
                        }
                    }
                }
            }
        }
        visit::visit_expr_call(self, c);
    }

    fn visit_expr_binary(&mut self, b: &'ast syn::ExprBinary) {
        if matches!(self.layer, "job" | "app" | "gui")
            && matches!(
                b.op,
                syn::BinOp::Lt(_) | syn::BinOp::Gt(_) | syn::BinOp::Ge(_) | syn::BinOp::Le(_)
            )
        {
            let sides = [capacity_term(&b.left), capacity_term(&b.right)];
            if sides.contains(&Some(true)) && sides.contains(&Some(false)) {
                self.errors
                    .push("QuとQunの比較は design-jp で行います".into());
            }
        }
        visit::visit_expr_binary(self, b);
    }

    fn visit_local(&mut self, l: &'ast syn::Local) {
        if matches!(self.layer, "job" | "app")
            && matches!(&l.pat,syn::Pat::Ident(p) if p.ident=="compression_fd" || p.ident=="brittle_confirmed")
            && l.init
                .as_ref()
                .is_some_and(|i| matches!(&*i.expr, Expr::Macro(_) | Expr::Binary(_)))
        {
            self.errors
                .push("圧縮・付着条件からのFD判定は design-jp で行います".into());
        }
        visit::visit_local(self, l);
    }

    fn visit_field_value(&mut self, field: &'ast syn::FieldValue) {
        if matches!(self.layer, "job" | "app")
            && matches!(&field.member, syn::Member::Named(id) if id == "circular_spiral_applicable")
            && matches!(field.expr, Expr::Binary(_) | Expr::If(_))
        {
            self.errors
                .push("円形柱のスパイラル筋の適用判定は design-jp で行います".into());
        }
        visit::visit_field_value(self, field);
    }

    fn visit_expr_assign(&mut self, a: &'ast syn::ExprAssign) {
        if matches!(self.layer, "job" | "app")
            && matches!(a.left.as_ref(),Expr::Field(f) if matches!(&f.member,syn::Member::Named(id) if id=="brittle_confirmed" || id=="detailed_bond_confirmed" || id=="status" && matches!(&*a.right,Expr::Path(p) if p.path.segments.iter().any(|seg|seg.ident=="RcColumnDsBondStatus"))))
        {
            self.errors
                .push("柱の脆性破壊・付着の採否は design-jp で行います".into());
        }
        visit::visit_expr_assign(self, a);
    }

    fn visit_arm(&mut self, arm: &'ast syn::Arm) {
        if self.review_key {
            if let syn::Pat::TupleStruct(pat) = &arm.pat {
                let scope = &pat.path.segments.last().unwrap().ident;
                if scope == "Holding" || scope == "Ultimate" {
                    let mut facts = Facts::default();
                    facts.visit_expr(&arm.body);
                    if !facts.bond_settings
                        || (scope == "Holding" && !facts.scoped_records)
                        || (scope == "Ultimate" && !facts.beam_inputs)
                    {
                        self.errors.push(format!(
                            "{scope}: 方向・符号ごとに付着記録の共有条件を照合します"
                        ));
                    }
                    self.review_key = false;
                    visit::visit_arm(self, arm);
                    self.review_key = true;
                    return;
                }
            }
        }
        visit::visit_arm(self, arm);
    }

    fn visit_expr_tuple(&mut self, t: &'ast syn::ExprTuple) {
        if self.review_key {
            let mut holding = false;
            let mut ultimate = false;
            for e in &t.elems {
                if let Expr::Field(f) = e {
                    if let syn::Member::Named(id) = &f.member {
                        holding |= id == "design_rank"
                            || id == "design_frame"
                            || id == "design_rank_auto"
                            || id == "wall_structure";
                        ultimate |= id.to_string().starts_with("ultimate_");
                    }
                }
            }
            if holding && ultimate {
                self.errors
                    .push("終局検定と保有水平耐力の入力条件を一括照合しないでください".into());
            }
        }
        visit::visit_expr_tuple(self, t);
    }

    fn visit_expr_method_call(&mut self, m: &'ast syn::ExprMethodCall) {
        if self.layer == "gui" && m.method == "add" && m.args.iter().any(clamps_saved_input) {
            self.errors
                .push("評価点と倍率の保存値を描画時に範囲補正しないでください".into());
        }
        if self.layer == "gui"
            && !self.clicked
            && matches!(
                m.method.to_string().as_str(),
                "run_holding_review"
                    | "run_ultimate_review"
                    | "review_holding_with_diagnostics"
                    | "review_ultimate_with_diagnostics"
                    | "compute_holding_capacity"
                    | "compute_holding_capacity_with_wall_failure"
                    | "compute_ultimate_checks"
                    | "record_review"
            )
        {
            self.errors.push(format!(
                "描画時に {} で診断を確定せず、実行操作を分けてください",
                m.method
            ));
        }
        if self.layer == "gui"
            && ["design_", "ultimate_", "wall_structure"]
                .iter()
                .any(|p| m.method.to_string().starts_with(p))
            && m.method.to_string().ends_with("_mut")
        {
            self.errors.push(format!(
                "{}: 設計設定の変更は app の操作を使います",
                m.method
            ));
        }
        visit::visit_expr_method_call(self, m);
    }
}

fn clamps_saved_input(mut expr: &Expr) -> bool {
    let mut range = false;
    while let Expr::MethodCall(call) = expr {
        range |= call.method == "range";
        if call.method == "clamp_existing_to_range"
            && matches!(call.args.first(),Some(Expr::Lit(syn::ExprLit{lit:syn::Lit::Bool(v),..})) if !v.value)
        {
            return false;
        }
        expr = &call.receiver;
    }
    let Expr::Call(call) = expr else { return false };
    if !range
        || !matches!(call.func.as_ref(), Expr::Path(p) if p.path.segments.iter().any(|s| s.ident=="DragValue"))
    {
        return false;
    }
    matches!(call.args.first(),Some(Expr::Reference(r)) if matches!(&*r.expr, Expr::Path(p) if p.path.is_ident("step") || p.path.is_ident("ultimate_upper_factor")))
}

fn mutable_output(ty: &Type) -> bool {
    #[derive(Default)]
    struct References(bool);
    impl<'ast> Visit<'ast> for References {
        fn visit_type_reference(&mut self, r: &'ast syn::TypeReference) {
            self.0 |= r.mutability.is_some();
            visit::visit_type_reference(self, r);
        }
    }
    let mut refs = References::default();
    refs.visit_type(ty);
    refs.0
}

fn capacity_term(e: &Expr) -> Option<bool> {
    let name = match e {
        Expr::Path(p) => &p.path.segments.last()?.ident,
        Expr::Field(f) => {
            let syn::Member::Named(id) = &f.member else {
                return None;
            };
            id
        }
        Expr::MethodCall(m) if m.method == "abs" => return capacity_term(&m.receiver),
        Expr::Paren(p) => return capacity_term(&p.expr),
        _ => return None,
    };
    match name.to_string().as_str() {
        "qu" | "qu_n" => Some(true),
        "qun" | "qun_n" => Some(false),
        _ => None,
    }
}

#[derive(Default)]
struct Facts {
    bond_records: bool,
    append_bond: bool,
    invalidate_bond: bool,
    bond_result: bool,
    bond_selection: bool,
    skip_capacity: bool,
    scoped_records: bool,
    beam_inputs: bool,
    bond_settings: bool,
    reference_test: bool,
    contains: bool,
    steel_kind: bool,
    ratio_test: bool,
    ratio: bool,
    finite: bool,
    span_warning: bool,
    short_span_status: bool,
    arithmetic: bool,
    branch: bool,
    fd_decision: bool,
    design_decision: bool,
    predicate: Option<Predicate>,
}

#[derive(Default)]
struct Predicate {
    rc_frame: bool,
    collapse: bool,
    hinges: bool,
    pending: bool,
    shear_absent: bool,
    passes: bool,
    brittle: bool,
}

impl Facts {
    fn note_item(&mut self, id: &syn::Ident) {
        match id.to_string().as_str() {
            "BeamWidthThickness"
            | "ColumnWidthThickness"
            | "BeamUniformBracing"
            | "BeamLateralBuckling" => self.steel_kind = true,
            "ShortShearSpanWarning" => self.span_warning = true,
            "RC_BEAM_TEST_PT" => self.reference_test = true,
            _ => {}
        }
    }
}
impl<'ast> Visit<'ast> for Facts {
    fn visit_pat_ident(&mut self, p: &'ast syn::PatIdent) {
        self.note_item(&p.ident);
        visit::visit_pat_ident(self, p);
    }
    fn visit_path(&mut self, p: &'ast syn::Path) {
        if let Some(last) = p.segments.last() {
            self.note_item(&last.ident);
        }
        visit::visit_path(self, p)
    }
    fn visit_macro(&mut self, m: &'ast syn::Macro) {
        if m.path.is_ident("matches") {
            use syn::parse::Parser;
            let first = |input: syn::parse::ParseStream<'_>| {
                let expr = input.parse::<Expr>()?;
                input.parse::<syn::Token![,]>()?;
                let pattern = syn::Pat::parse_multi_with_leading_vert(input)?;
                let _ = input.parse::<Option<syn::Token![,]>>()?;
                Ok((expr, pattern))
            };
            if let Ok((expr, pattern)) = first.parse2(m.tokens.clone()) {
                self.visit_pat(&pattern);
                self.visit_expr(&expr);
            }
        }
    }
    fn visit_expr(&mut self, e: &'ast Expr) {
        match e {
            Expr::If(_) | Expr::Match(_) => self.branch = true,
            Expr::Binary(b)
                if matches!(b.op, syn::BinOp::And(_) | syn::BinOp::Or(_))
                    && self.predicate.is_none() =>
            {
                self.predicate = Some(Predicate::default());
                visit::visit_expr_binary(self, b);
                let p = self.predicate.take().unwrap();
                self.design_decision |= p.rc_frame && p.collapse
                    || p.hinges && p.pending
                    || p.shear_absent && p.passes && p.brittle;
                return;
            }
            Expr::Binary(b) => match b.op {
                syn::BinOp::Gt(_) | syn::BinOp::Ge(_) | syn::BinOp::Le(_) | syn::BinOp::Lt(_) => {
                    self.ratio_test = true
                }
                syn::BinOp::Div(_) | syn::BinOp::Mul(_) => self.arithmetic = true,
                _ => {}
            },
            Expr::Field(f) => {
                if let syn::Member::Named(n) = &f.member {
                    self.bond_records |= n == "rc_bond_records";
                    self.skip_capacity |= n == "bond_pending";
                    self.short_span_status |= n == "short_span_warning";
                    self.ratio |= n == "ratio";
                    if let Some(p) = &mut self.predicate {
                        match n.to_string().as_str() {
                            "design_frame" => p.rc_frame = true,
                            "hinges" => p.hinges = true,
                            "shear_demand_absent" => p.shear_absent = true,
                            "brittle_confirmed" => p.brittle = true,
                            _ => {}
                        }
                    }
                }
            }
            Expr::Call(c) if matches!(c.func.as_ref(), Expr::Path(p) if p.path.segments.last().is_some_and(|s|s.ident=="Failed" || s.ident=="Confirmed")) =>
            {
                self.bond_selection = true;
            }
            Expr::Call(c) if matches!(c.func.as_ref(), Expr::Path(p) if p.path.is_ident("Some")) => {
                self.fd_decision |= c.args.iter().any(fd);
            }
            Expr::MethodCall(m) => {
                let method = m.method.to_string();
                match method.as_str() {
                    "insert" | "then_some" => self.fd_decision |= m.args.iter().any(fd),
                    "holding_input_changed" => self.invalidate_bond = true,
                    "has_bond_records" => self.scoped_records = true,
                    "has_beam_inputs" => self.beam_inputs = true,
                    "bond_settings" => self.bond_settings = true,
                    "beam_check" | "bond_adoption" => self.bond_result = true,
                    "push" if matches!(&*m.receiver, Expr::Field(f) if matches!(&f.member,syn::Member::Named(n) if n=="beams" || n=="elastic" || n=="external")) => {
                        self.append_bond = true
                    }
                    "is_empty" if matches!(&*m.receiver,Expr::Path(p) if p.path.is_ident("qu_holds")) => {
                        self.skip_capacity = true
                    }
                    "contains" => self.contains = true,
                    "is_finite" => self.finite = true,
                    _ => {}
                }
                if let Some(p) = &mut self.predicate {
                    match method.as_str() {
                        "passes" => p.passes = true,
                        "pending" => p.pending = true,
                        "has_brittle_break" | "rc_wall_shear_break" => p.collapse = true,
                        _ => {}
                    }
                }
            }
            _ => {}
        }
        visit::visit_expr(self, e);
    }
}

fn fd(expr: &Expr) -> bool {
    let Expr::Path(path) = expr else { return false };
    let mut segments = path.path.segments.iter().rev();
    segments.next().is_some_and(|s| s.ident == "FD")
        && segments.next().is_some_and(|s| s.ident == "MemberRank")
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn 閲覧時の記録と評価点の可変参照を拒否する() {
        for code in [
            "fn show() { session.review_holding_with_diagnostics(); }",
            "fn table() { let values = app.session.run_ultimate_review(); }",
            "fn show() { if !ui.button(label).clicked() { session.compute_holding_capacity(); } }",
        ] {
            assert!(inspect("gui", code).is_err(), "{code}");
        }
        for code in [
            "pub struct Draft<'a> {pub step: &'a mut u32}",
            "impl Draft {pub fn selection(&mut self)->Option<(&str, &mut u32, &mut String)> {todo!()} }",
            "impl Input {pub fn capacities(&mut self)->impl Iterator<Item=(ElemId,&mut f64)> {todo!()} }",
            "impl App {pub fn data(&mut self)->Result<&mut Run,Error> {todo!()} }",
        ] {
            assert!(inspect("app",code).is_err(),"{code}");
        }
        inspect(
            "app",
            "impl Draft { pub fn selection(&self) -> Option<(u32,&str)> {None} }",
        )
        .unwrap();
        inspect("gui",r#"fn table(){ if ui.button("実行").clicked(){ app.run_holding_review() } else { app.holding_review() }; }"#).unwrap();
    }

    #[test]
    fn 層耐力と圧縮と付着の採否を設計側に限定する() {
        for code in [
            "fn layer(){if qu_n < qun_n { emit(); }}",
            "fn layer(){let ok=story.qu.abs() >= story.qun;}",
            "fn column(){let input=Input{circular_spiral_applicable: through && anchored};}",
            "fn column(){let compression_fd = matches!(compression,Some(Err(_)));}",
            "fn column(){let brittle_confirmed=failed || bond_failed;}",
            "fn bond(){check.brittle_confirmed=true;}",
            "fn bond(){governing.status=RcColumnDsBondStatus::RequiresSeparateCheck;}",
        ] {
            for layer in ["app", "job"] {
                assert!(inspect(layer, code).is_err(), "{code}");
            }
            inspect("design-jp", code).unwrap();
        }
        inspect("job","fn layer(){let value=LayerCapacity::compare(qu_n,qud_n,ds,shape)?; output.extend(value.shortfall(i,step,dir,target));}").unwrap();
    }

    #[test]
    fn 診断の生成と参照を区別し対象外の検定設定を一括照合しない() {
        for (owner, other, code) in [
            ("solver", "app", "D06062"),
            ("solver", "job", "D06059"),
            ("solver", "app", "D06060"),
            ("solver", "app", "D06061"),
            ("solver", "app", "D06058"),
            ("element", "job", "D03006"),
            ("design-jp", "app", "D07042"),
            ("design-jp", "app", "D07038"),
            ("job", "app", "D08010"),
        ] {
            let source = format!(r#"fn check() {{ Diagnostic::warning("{code}",text); }}"#);
            assert!(inspect(other, &source).is_err(), "{code}");
            inspect(owner, &source).unwrap();
            inspect(
                other,
                &format!(r#"fn view(){{ if d.code=="{code}" {{show(d);}} }}"#),
            )
            .unwrap();
        }
        inspect(
            "app",
            "fn show(){render((cfg.design_frame,cfg.ultimate_include_bond));}",
        )
        .unwrap();
        assert!(inspect("app","fn review_settings(){rmp_serde::to_vec(&(cfg,self.core.design_frame,self.core.ultimate_include_bond));}").is_err());
        inspect("app","fn review_settings(){match scope {Holding=>key((cfg,self.core.design_frame)),Ultimate=>key((cfg,self.core.ultimate_include_bond))}}").unwrap();
    }

    #[test]
    fn 付着記録の変更と判定経路を検査する() {
        for field in ["beams", "elastic"] {
            let save = format!(
                "let e=app.rc_bond_records.entry(id).or_default(); e.{field}.push(record);"
            );
            assert!(inspect("app", &format!("fn save(){{ {save} dirty=true; }}")).is_err());
            inspect(
                "app",
                &format!("fn save(){{ {save} self.holding_input_changed(dir,sign,true); }}"),
            )
            .unwrap();
        }
        for src in [
            "fn member(){if let Some(Failed(reason))=self.beam_check(id){return Failed(reason)}}",
            "fn compare(){if stories[i].bond_pending {return;}}",
            "fn compare(){match ds {Err(e) if qu_holds.is_empty()=>return Err(e), _=>()}}",
        ] {
            assert!(inspect("app", src).is_err());
            assert!(inspect("job", src).is_err());
            inspect("design-jp", src).unwrap();
        }
        inspect(
            "app",
            "fn read(){RcBondAdoption::resolve(self.beam_check(id), args);}",
        )
        .unwrap();
    }

    #[test]
    fn 共有条件を照合し範囲外の保存値を表示だけでは変更しない() {
        for scope in ["Holding(d,s)", "Ultimate(d,s,_)"] {
            assert!(inspect(
                "app",
                &format!("fn review_settings(){{match scope{{ Scope::{scope}=>key(cfg) }} }}")
            )
            .is_err());
        }
        inspect("app","fn review_settings(){match scope {Scope::Holding(d,s)=>key((cfg,self.core.design_frame,self.has_bond_records(d,s).then(||self.bond_settings()), self.core.ultimate_include_bond)),Scope::Ultimate(d,s,_)=>key((self.has_beam_inputs(d,s),self.bond_settings()))}}").unwrap();
        for input in ["step", "ultimate_upper_factor"] {
            let value = format!("egui::DragValue::new(&mut {input}).range(bounds)");
            assert!(inspect("gui", &format!("fn draw(){{ui.add({value});}}")).is_err());
            inspect(
                "gui",
                &format!("fn draw(){{ui.add({value}.clamp_existing_to_range(false));}}"),
            )
            .unwrap();
        }
    }

    #[test]
    fn 設計判断と設定変更の再持ち込みを拒否する() {
        for (layer, code) in [
            ("core","fn sway_factor(k:f64)->f64 { k * 2. }"),
            ("element","fn notice(){ if !RC_BEAM_TEST_PT.contains(&ratios.pt_yield_ratio) { warn!() } }"),
            ("solver","impl Beam { fn check(&self){ if ratio > 1.0 { emit(SteelLimitKind::BeamWidthThickness); } } }"),
            ("solver","fn block(){ matches!(kind, BeamWidthThickness) && !self.ratio.is_finite() }"),
            ("solver","fn check(){ if status.short_span_warning { emit(SteelLimitKind::ShortShearSpanWarning); } }"),
            ("solver","fn coupled_width_ratio(){ let a = h.web / t; }"),
            ("job","fn rank(){ if failed { checks.insert(id, MemberRank::FD); } }"),
            ("job","fn rank(){ if compression_fd { Some(MemberRank::FD) } else { None } }"),
            ("job","fn qu(){ !input.brittle_confirmed && (result.shear_demand_absent || shear.passes()) }"),
            ("job","fn reviewed(){ !check.pending(braced) && check.hinges.contains_key(id) }"),
            ("app","impl App {fn first(&self){matches!(self.core.design_frame, FrameType::RcFrame | FrameType::RcWall) && run.has_brittle_break()}}"),
            ("app","impl App {pub fn design_rank_mut(&mut self)-> &mut MemberRank { &mut self.core.design_rank } }"),
            ("gui","fn show(){ ui.checkbox(app.ultimate_biaxial_shear_mut(), label); }")
        ] {
            let error=inspect(layer, code).unwrap_err();
            assert!(error.to_string().contains(":"),"{layer} {error}");
        }
    }

    #[test]
    fn 力学量の計算と照査結果の利用を許す() {
        for (layer, code) in [
            (
                "solver",
                "fn shear(){ if force / area > 1.0 { iterate(); } }",
            ),
            (
                "solver",
                "fn label(){match kind {SteelLimitKind::BeamWidthThickness => show(), _=>()}}",
            ),
            ("design-jp", "fn rank(){ Some(MemberRank::FD) }"),
            (
                "job",
                "fn record(){ table.insert(id, result.confirmed_rank(input,conditions)); }",
            ),
            (
                "app",
                "impl App { pub fn rank(&self)-> &MemberRank { &self.core.design_rank } }",
            ),
            ("gui", "fn show(){ app.set_design_frame(value); }"),
        ] {
            inspect(layer, code).unwrap();
        }
    }
}
