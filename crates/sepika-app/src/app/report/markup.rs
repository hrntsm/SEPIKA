pub(super) fn equation(terms: &[String], html: bool) -> String {
    let part = |s: &str| {
        if let Some((base, index)) = s
            .split_at_checked(1)
            .filter(|(b, i)| matches!(*b, "F" | "Q" | "D" | "u") && !i.is_empty())
        {
            if html {
                format!("<msub><mi>{base}</mi><mi>{}</mi></msub>", escape(index))
            } else {
                format!("{base}_{{{index}}}")
            }
        } else if html {
            let tag = if matches!(s, "=" | "×" | "−" | "|") {
                "mo"
            } else {
                "mi"
            };
            format!("<{tag}>{}</{tag}>", escape(s))
        } else {
            match s {
                "θ" => r"\theta",
                "δ" => r"\delta",
                "×" => r"\times",
                "max" => r"\max",
                "−" => "-",
                _ => s,
            }
            .to_owned()
        }
    };
    let body = terms
        .iter()
        .map(|t| {
            if let Some((num, den)) = t.split_once('/') {
                let top = num
                    .split_whitespace()
                    .map(part)
                    .collect::<Vec<_>>()
                    .join(" ");
                let bottom = part(den);
                if html {
                    format!("<mfrac><mrow>{top}</mrow>{bottom}</mfrac>")
                } else {
                    format!(r"\frac{{{top}}}{{{bottom}}}")
                }
            } else {
                part(t)
            }
        })
        .collect::<Vec<_>>()
        .join(" ");
    if html {
        format!(r#"<math display="block" xmlns="http://www.w3.org/1998/Math/MathML">{body}</math>"#)
    } else {
        format!("$$\n{body}\n$$")
    }
}

pub(super) fn escape(s: &str) -> String {
    let mut out = String::with_capacity(s.len());
    for ch in s.chars() {
        match ch {
            '&' => out.push_str("&amp;"),
            '"' => out.push_str("&quot;"),
            '\'' => out.push_str("&#39;"),
            '<' => out.push_str("&lt;"),
            '>' => out.push_str("&gt;"),
            '\n' | '\r' | '\t' => out.push(' '),
            c if !c.is_control() => out.push(c),
            _ => {}
        }
    }
    out
}
