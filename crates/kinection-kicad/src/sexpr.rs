//! Complete KiCad S-expression parser and deterministic formatter.

use crate::KicadError;
use std::fmt;

#[derive(Debug, Clone, PartialEq, Eq)]
pub enum Sexpr {
    Atom { value: String, quoted: bool },
    List(Vec<Sexpr>),
}

impl Sexpr {
    /// Create an unquoted symbol/number atom.
    pub fn sym(value: impl Into<String>) -> Self {
        Self::Atom {
            value: value.into(),
            quoted: false,
        }
    }

    /// Create a quoted string atom.
    pub fn str(value: impl Into<String>) -> Self {
        Self::Atom {
            value: value.into(),
            quoted: true,
        }
    }

    /// Create a cleanly formatted floating-point number atom (up to 6 decimal places, no trailing zeros).
    pub fn num(val: f64) -> Self {
        Self::Atom {
            value: fmt_f64(val),
            quoted: false,
        }
    }

    /// Create an integer atom.
    pub fn int(val: i64) -> Self {
        Self::Atom {
            value: val.to_string(),
            quoted: false,
        }
    }

    /// Create a list S-expression.
    pub fn list(items: Vec<Sexpr>) -> Self {
        Self::List(items)
    }

    pub fn as_atom(&self) -> Option<&str> {
        match self {
            Self::Atom { value, .. } => Some(value.as_str()),
            Self::List(_) => None,
        }
    }

    pub fn as_f64(&self) -> Option<f64> {
        self.as_atom()?.parse::<f64>().ok()
    }

    pub fn as_list(&self) -> Option<&[Sexpr]> {
        match self {
            Self::List(items) => Some(items.as_slice()),
            Self::Atom { .. } => None,
        }
    }

    pub fn as_list_mut(&mut self) -> Option<&mut Vec<Sexpr>> {
        match self {
            Self::List(items) => Some(items),
            Self::Atom { .. } => None,
        }
    }

    /// Returns the head symbol of a list if the first element is an atom.
    pub fn head(&self) -> Option<&str> {
        self.as_list()?.first()?.as_atom()
    }

    /// Returns true if this is a list whose head equals `tag`.
    pub fn is_tagged(&self, tag: &str) -> bool {
        self.head() == Some(tag)
    }

    /// Find the first direct child list with head `tag`.
    pub fn find_child(&self, tag: &str) -> Option<&Sexpr> {
        self.as_list()?.iter().find(|c| c.is_tagged(tag))
    }

    /// Find the first direct child list with head `tag` mutably.
    pub fn find_child_mut(&mut self, tag: &str) -> Option<&mut Sexpr> {
        self.as_list_mut()?.iter_mut().find(|c| c.is_tagged(tag))
    }

    /// Iterate all direct child lists with head `tag`.
    pub fn children_tagged<'a>(&'a self, tag: &'a str) -> impl Iterator<Item = &'a Sexpr> + 'a {
        self.as_list()
            .unwrap_or(&[])
            .iter()
            .filter(move |c| c.is_tagged(tag))
    }

    /// Return the string value of the first argument in `(tag <arg>)` if `self` has a child `(tag <arg>)`.
    pub fn child_str(&self, tag: &str) -> Option<&str> {
        let child = self.find_child(tag)?;
        child.as_list()?.get(1)?.as_atom()
    }

    /// Return the `f64` value of the first argument in `(tag <num>)`.
    pub fn child_f64(&self, tag: &str) -> Option<f64> {
        let child = self.find_child(tag)?;
        child.as_list()?.get(1)?.as_f64()
    }

    /// Return `(x, y)` from a child `(tag x y ...)`.
    pub fn child_xy(&self, tag: &str) -> Option<(f64, f64)> {
        let child = self.find_child(tag)?;
        let items = child.as_list()?;
        Some((items.get(1)?.as_f64()?, items.get(2)?.as_f64()?))
    }
}

impl fmt::Display for Sexpr {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.write_str(&format_sexpr(self))
    }
}

/// Format an `f64` cleanly for KiCad S-expressions: rounded to 6 decimal places,
/// stripped of trailing zeros and `-0`.
pub fn fmt_f64(val: f64) -> String {
    if !val.is_finite() {
        return "0".to_string();
    }
    let rounded = (val * 1_000_000.0).round() / 1_000_000.0;
    if rounded.abs() < 1e-9 {
        return "0".to_string();
    }
    let s = format!("{rounded:.6}");
    let trimmed = s.trim_end_matches('0').trim_end_matches('.');
    if trimmed == "-0" || trimmed.is_empty() {
        "0".to_string()
    } else {
        trimmed.to_string()
    }
}

/// Parse a single root S-expression from `input`, rejecting trailing non-whitespace tokens.
pub fn parse_sexpr(input: &str) -> Result<Sexpr, KicadError> {
    let mut exprs = parse_sexprs(input)?;
    match exprs.len() {
        0 => Err(KicadError::Sexpr("empty S-expression input".to_string())),
        1 => Ok(exprs.remove(0)),
        n => Err(KicadError::Sexpr(format!(
            "expected a single root S-expression, found {n}"
        ))),
    }
}

/// Parse zero or more top-level S-expressions from `input`.
pub fn parse_sexprs(input: &str) -> Result<Vec<Sexpr>, KicadError> {
    // Strip UTF-8 BOM if present.
    let src = input.strip_prefix('\u{feff}').unwrap_or(input);
    let bytes = src.as_bytes();
    let len = bytes.len();
    let mut idx = 0usize;
    let mut line = 1usize;
    let mut col = 1usize;

    let mut stack: Vec<(Vec<Sexpr>, usize, usize)> = Vec::new();
    let mut roots: Vec<Sexpr> = Vec::new();

    let push_node =
        |node: Sexpr, stack: &mut Vec<(Vec<Sexpr>, usize, usize)>, roots: &mut Vec<Sexpr>| {
            if let Some((top, _, _)) = stack.last_mut() {
                top.push(node);
            } else {
                roots.push(node);
            }
        };

    while idx < len {
        let b = bytes[idx];
        // Whitespace
        if b.is_ascii_whitespace() {
            if b == b'\n' {
                line += 1;
                col = 1;
            } else {
                col += 1;
            }
            idx += 1;
            continue;
        }

        // Lisp line comment `; ...` outside strings
        if b == b';' {
            while idx < len && bytes[idx] != b'\n' {
                idx += 1;
            }
            continue;
        }

        if b == b'(' {
            stack.push((Vec::new(), line, col));
            idx += 1;
            col += 1;
            continue;
        }

        if b == b')' {
            let Some((items, _, _)) = stack.pop() else {
                return Err(KicadError::Sexpr(format!(
                    "unexpected ')' at line {line}, column {col}"
                )));
            };
            push_node(Sexpr::List(items), &mut stack, &mut roots);
            idx += 1;
            col += 1;
            continue;
        }

        if b == b'"' {
            let start_line = line;
            let start_col = col;
            idx += 1;
            col += 1;
            let mut val = String::new();
            let mut closed = false;
            while idx < len {
                let ch_start = idx;
                let ch = src[ch_start..].chars().next().unwrap();
                let ch_len = ch.len_utf8();
                idx += ch_len;
                if ch == '\n' {
                    line += 1;
                    col = 1;
                } else {
                    col += 1;
                }

                if ch == '"' {
                    closed = true;
                    break;
                } else if ch == '\\' {
                    if idx >= len {
                        return Err(KicadError::Sexpr(format!(
                            "unterminated escape sequence in string starting at line {start_line}, column {start_col}"
                        )));
                    }
                    let esc = src[idx..].chars().next().unwrap();
                    idx += esc.len_utf8();
                    if esc == '\n' {
                        line += 1;
                        col = 1;
                    } else {
                        col += 1;
                    }
                    match esc {
                        '"' => val.push('"'),
                        '\\' => val.push('\\'),
                        'n' => val.push('\n'),
                        'r' => val.push('\r'),
                        't' => val.push('\t'),
                        '0' => val.push('\0'),
                        other => {
                            val.push('\\');
                            val.push(other);
                        }
                    }
                } else {
                    val.push(ch);
                }
            }
            if !closed {
                return Err(KicadError::Sexpr(format!(
                    "unterminated quoted string starting at line {start_line}, column {start_col}"
                )));
            }
            push_node(
                Sexpr::Atom {
                    value: val,
                    quoted: true,
                },
                &mut stack,
                &mut roots,
            );
            continue;
        }

        // Unquoted symbol/number atom
        let start = idx;
        while idx < len {
            let c = bytes[idx];
            if c.is_ascii_whitespace() || c == b'(' || c == b')' || c == b'"' || c == b';' {
                break;
            }
            let ch = src[idx..].chars().next().unwrap();
            idx += ch.len_utf8();
            col += 1;
        }
        let token = &src[start..idx];
        push_node(
            Sexpr::Atom {
                value: token.to_string(),
                quoted: false,
            },
            &mut stack,
            &mut roots,
        );
    }

    if let Some((_, open_line, open_col)) = stack.pop() {
        return Err(KicadError::Sexpr(format!(
            "unclosed '(' starting at line {open_line}, column {open_col}"
        )));
    }

    Ok(roots)
}

fn needs_quoting(s: &str) -> bool {
    if s.is_empty() {
        return true;
    }
    s.chars()
        .any(|c| c.is_whitespace() || matches!(c, '(' | ')' | '"' | '\\' | ';') || c.is_control())
}

fn write_atom(out: &mut String, value: &str, quoted: bool) {
    if quoted || needs_quoting(value) {
        out.push('"');
        for ch in value.chars() {
            match ch {
                '"' => out.push_str("\\\""),
                '\\' => out.push_str("\\\\"),
                '\n' => out.push_str("\\n"),
                '\r' => out.push_str("\\r"),
                '\t' => out.push_str("\\t"),
                '\0' => out.push_str("\\0"),
                other => out.push(other),
            }
        }
        out.push('"');
    } else {
        out.push_str(value);
    }
}

/// Format an S-expression compactly on a single line.
pub fn format_sexpr_compact(expr: &Sexpr) -> String {
    let mut out = String::new();
    write_compact(&mut out, expr);
    out
}

fn write_compact(out: &mut String, expr: &Sexpr) {
    match expr {
        Sexpr::Atom { value, quoted } => write_atom(out, value, *quoted),
        Sexpr::List(items) => {
            out.push('(');
            for (i, item) in items.iter().enumerate() {
                if i > 0 {
                    out.push(' ');
                }
                write_compact(out, item);
            }
            out.push(')');
        }
    }
}

/// Returns true if a list can be rendered inline on one line in KiCad style.
fn is_inline_list(items: &[Sexpr]) -> bool {
    if items.is_empty() {
        return true;
    }
    let all_atoms = items.iter().all(|i| matches!(i, Sexpr::Atom { .. }));
    if all_atoms {
        let approx_len: usize = items
            .iter()
            .map(|i| match i {
                Sexpr::Atom { value, quoted } => value.len() + if *quoted { 3 } else { 1 },
                Sexpr::List(_) => 0,
            })
            .sum();
        return approx_len <= 96;
    }
    // Also allow compact leaf wrappers like `(stroke (width 0.1) (type solid))` or `(connect_pads (clearance 0.2))`
    if items.len() <= 3
        && matches!(items.first(), Some(Sexpr::Atom { value, .. }) if matches!(
            value.as_str(),
            "stroke" | "connect_pads" | "font" | "offset" | "scale" | "rotate"
        ))
        && items.iter().all(|child| match child {
            Sexpr::Atom { .. } => true,
            Sexpr::List(sub) => {
                sub.len() <= 4 && sub.iter().all(|x| matches!(x, Sexpr::Atom { .. }))
            }
        })
    {
        return true;
    }
    false
}

/// Format an S-expression deterministically in indented KiCad multi-line format.
pub fn format_sexpr(expr: &Sexpr) -> String {
    let mut out = String::new();
    write_pretty(&mut out, expr, 0);
    out
}

fn write_indent(out: &mut String, depth: usize) {
    for _ in 0..depth {
        out.push('\t');
    }
}

fn write_pretty(out: &mut String, expr: &Sexpr, depth: usize) {
    match expr {
        Sexpr::Atom { value, quoted } => write_atom(out, value, *quoted),
        Sexpr::List(items) => {
            if is_inline_list(items) {
                write_compact(out, expr);
                return;
            }
            out.push('(');
            // Special handling for `(pts (xy ...) (xy ...) ...)` to pack up to 4 points per line
            if items.first().and_then(Sexpr::as_atom) == Some("pts")
                && items[1..].iter().all(|c| c.is_tagged("xy"))
            {
                out.push_str("pts");
                for (idx, pt) in items[1..].iter().enumerate() {
                    if idx % 4 == 0 {
                        out.push('\n');
                        write_indent(out, depth + 1);
                    } else {
                        out.push(' ');
                    }
                    write_compact(out, pt);
                }
                out.push('\n');
                write_indent(out, depth);
                out.push(')');
                return;
            }

            // Keep leading atoms on the opening `(head arg1 arg2` line up to the first sublist
            let mut idx = 0usize;
            let mut line_len = 0usize;
            while idx < items.len() {
                if let Sexpr::Atom { value, quoted } = &items[idx] {
                    if idx == 0 || line_len + value.len() <= 72 {
                        if idx > 0 {
                            out.push(' ');
                            line_len += 1;
                        }
                        write_atom(out, value, *quoted);
                        line_len += value.len() + if *quoted { 2 } else { 0 };
                        idx += 1;
                        continue;
                    }
                }
                break;
            }

            for item in &items[idx..] {
                out.push('\n');
                write_indent(out, depth + 1);
                write_pretty(out, item, depth + 1);
            }
            out.push('\n');
            write_indent(out, depth);
            out.push(')');
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn test_sexpr_escaping_and_roundtrip() {
        let original = Sexpr::list(vec![
            Sexpr::sym("footprint"),
            Sexpr::str("Custom:Test \"Quote\" \\ Slash\nLine2\tTab"),
            Sexpr::list(vec![
                Sexpr::sym("property"),
                Sexpr::str("Description"),
                Sexpr::str("A\\B \"C\"\nD\rE"),
            ]),
            Sexpr::list(vec![
                Sexpr::sym("pad"),
                Sexpr::str(""),
                Sexpr::sym("np_thru_hole"),
            ]),
            Sexpr::list(vec![
                Sexpr::sym("at"),
                Sexpr::num(10.25),
                Sexpr::num(-0.0),
                Sexpr::num(90.0),
            ]),
        ]);

        let formatted = format_sexpr(&original);
        let reparsed = parse_sexpr(&formatted).expect("reparse formatted sexpr");
        assert_eq!(original, reparsed);
        assert_eq!(formatted, format_sexpr(&reparsed));
    }

    #[test]
    fn test_sexpr_hash_atoms_and_comments() {
        let src = r##"
        ; header comment
        (comp (ref "#PWR01")
          (value "GND;not_a_comment") ; inline comment
          (tstamps "abc-123")
        )
        "##;
        let parsed = parse_sexpr(src).expect("parse with comments and #PWR01");
        assert_eq!(parsed.head(), Some("comp"));
        assert_eq!(parsed.child_str("ref"), Some("#PWR01"));
        assert_eq!(parsed.child_str("value"), Some("GND;not_a_comment"));
    }

    #[test]
    fn test_sexpr_error_reporting() {
        assert!(parse_sexpr("(unclosed (a 1)").is_err());
        assert!(parse_sexpr("(extra))").is_err());
        assert!(parse_sexpr("(unterminated \"hello)").is_err());
        assert!(parse_sexpr("").is_err());
    }
}
