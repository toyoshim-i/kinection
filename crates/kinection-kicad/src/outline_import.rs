//! Import `Edge.Cuts` contours (`gr_line`, `gr_arc`, `gr_rect`, `gr_circle`) from a `.kicad_pcb`.

use crate::sexpr::{parse_sexpr, Sexpr};
use crate::KicadError;
use kinection_model::{round4, BoardFrame, BoardOutline, Contour, ContourPrimitive, Point2D};
use std::fs;
use std::path::Path;

fn node_xy(node: &Sexpr, key: &str) -> Option<(f64, f64)> {
    let child = node.find_child(key)?;
    let items = child.as_list()?;
    Some((items.get(1)?.as_f64()?, items.get(2)?.as_f64()?))
}

fn node_layer(node: &Sexpr) -> Option<&str> {
    node.find_child("layer")?.as_list()?.get(1)?.as_atom()
}

fn kicad_to_board(frame: &BoardFrame, x: f64, y: f64) -> Point2D {
    Point2D::new(round4(x - frame.origin_x), round4(frame.origin_y - y))
}

fn prim_start(p: &ContourPrimitive) -> Point2D {
    match p {
        ContourPrimitive::Line { start, .. } | ContourPrimitive::Arc { start, .. } => *start,
    }
}

fn prim_end(p: &ContourPrimitive) -> Point2D {
    match p {
        ContourPrimitive::Line { end, .. } | ContourPrimitive::Arc { end, .. } => *end,
    }
}

fn prim_reversed(p: &ContourPrimitive) -> ContourPrimitive {
    match *p {
        ContourPrimitive::Line { start, end } => ContourPrimitive::Line {
            start: end,
            end: start,
        },
        ContourPrimitive::Arc { start, mid, end } => ContourPrimitive::Arc {
            start: end,
            mid,
            end: start,
        },
    }
}

fn polygon_abs_area(pts: &[Point2D]) -> f64 {
    if pts.len() < 3 {
        return 0.0;
    }
    let mut sum = 0.0;
    for i in 0..pts.len() {
        let a = pts[i];
        let b = pts[(i + 1) % pts.len()];
        sum += a.u * b.v - b.u * a.v;
    }
    (0.5 * sum).abs()
}

/// Chain unordered `Line`/`Arc` primitives into closed `Contour` loops (tolerance `0.02 mm`).
fn chain_primitives_into_loops(primitives: Vec<ContourPrimitive>) -> Vec<Contour> {
    let tol = 0.02;
    let mut used = vec![false; primitives.len()];
    let mut loops = Vec::new();

    for start_idx in 0..primitives.len() {
        if used[start_idx] {
            continue;
        }
        used[start_idx] = true;
        let first = primitives[start_idx].clone();
        let loop_start = prim_start(&first);
        let mut cur_end = prim_end(&first);
        let mut chain = vec![first];

        loop {
            if !chain.is_empty() && cur_end.dist(loop_start) <= tol {
                break;
            }
            let mut next_found: Option<(usize, ContourPrimitive)> = None;
            let mut best_d = tol;
            for (idx, p) in primitives.iter().enumerate() {
                if used[idx] {
                    continue;
                }
                let ds = prim_start(p).dist(cur_end);
                if ds <= best_d {
                    best_d = ds;
                    next_found = Some((idx, p.clone()));
                }
                let de = prim_end(p).dist(cur_end);
                if de <= best_d {
                    best_d = de;
                    next_found = Some((idx, prim_reversed(p)));
                }
            }
            let Some((ni, np)) = next_found else {
                break;
            };
            used[ni] = true;
            cur_end = prim_end(&np);
            chain.push(np);
        }

        if chain.len() >= 2 && cur_end.dist(loop_start) <= tol {
            loops.push(Contour { primitives: chain });
        }
    }
    loops
}

/// Parse all `Edge.Cuts` contours from a `.kicad_pcb` file in `frame`'s Board Frame `(u, v)`.
/// Preserves exact `gr_line` and `gr_arc` (`start`/`mid`/`end`) primitives. The largest-area
/// closed loop becomes `outer`; remaining closed loops become `cutouts`.
pub fn import_outline_from_kicad_pcb(
    pcb_path: &Path,
    frame: &BoardFrame,
) -> Result<BoardOutline, KicadError> {
    let raw = fs::read_to_string(pcb_path)
        .map_err(|e| KicadError::io(pcb_path.display().to_string(), e))?;
    let ast = parse_sexpr(&raw)?;
    let Some(items) = ast.as_list() else {
        return Err(KicadError::Sexpr("invalid .kicad_pcb root".into()));
    };

    let mut open_prims: Vec<ContourPrimitive> = Vec::new();
    let mut closed_loops: Vec<Contour> = Vec::new();

    for item in items.iter().skip(1) {
        let Some(tag) = item.head() else {
            continue;
        };
        if node_layer(item) != Some("Edge.Cuts") {
            continue;
        }
        match tag {
            "gr_line" => {
                if let (Some((x0, y0)), Some((x1, y1))) =
                    (node_xy(item, "start"), node_xy(item, "end"))
                {
                    let start = kicad_to_board(frame, x0, y0);
                    let end = kicad_to_board(frame, x1, y1);
                    if start.dist(end) > 1e-6 {
                        open_prims.push(ContourPrimitive::Line { start, end });
                    }
                }
            }
            "gr_arc" => {
                if let (Some((x0, y0)), Some((xm, ym)), Some((x1, y1))) = (
                    node_xy(item, "start"),
                    node_xy(item, "mid"),
                    node_xy(item, "end"),
                ) {
                    let start = kicad_to_board(frame, x0, y0);
                    let mid = kicad_to_board(frame, xm, ym);
                    let end = kicad_to_board(frame, x1, y1);
                    open_prims.push(ContourPrimitive::Arc { start, mid, end });
                }
            }
            "gr_rect" => {
                if let (Some((x0, y0)), Some((x1, y1))) =
                    (node_xy(item, "start"), node_xy(item, "end"))
                {
                    let a = kicad_to_board(frame, x0, y0);
                    let b = kicad_to_board(frame, x1, y1);
                    closed_loops.push(Contour::rect(
                        a.u.min(b.u),
                        a.v.min(b.v),
                        a.u.max(b.u),
                        a.v.max(b.v),
                    ));
                }
            }
            "gr_circle" => {
                if let (Some((cx, cy)), Some((ex, ey))) =
                    (node_xy(item, "center"), node_xy(item, "end"))
                {
                    let c = kicad_to_board(frame, cx, cy);
                    let e = kicad_to_board(frame, ex, ey);
                    let r = c.dist(e);
                    if r > 1e-4 {
                        closed_loops.push(Contour::circle(c, r));
                    }
                }
            }
            _ => {}
        }
    }

    closed_loops.extend(chain_primitives_into_loops(open_prims));
    if closed_loops.is_empty() {
        return Err(KicadError::InvalidValue(format!(
            "No closed Edge.Cuts contour found in '{}'",
            pcb_path.display()
        )));
    }

    closed_loops.sort_by(|a, b| {
        let aa = polygon_abs_area(&a.discretize(0.1));
        let ab = polygon_abs_area(&b.discretize(0.1));
        ab.total_cmp(&aa)
    });
    let outer = closed_loops.remove(0);
    Ok(BoardOutline {
        outer,
        cutouts: closed_loops,
    })
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::export::export_kicad_pcb;
    use kinection_model::{BoardState, DesignRules, LayerStackup};

    #[test]
    fn test_import_outline_roundtrip_preserves_lines_arcs_and_cutouts() {
        let mut board = BoardState::new(
            "outline_rt",
            LayerStackup::two_layer(1.6),
            DesignRules::jlcpcb_2layer(),
        );
        board.outline.outer = Contour::rounded_rect(0.0, 0.0, 40.0, 30.0, 2.5);
        board
            .outline
            .cutouts
            .push(Contour::circle(Point2D::new(10.0, 15.0), 2.0));

        let pcb = export_kicad_pcb(&board).expect("export");
        let tmp = std::env::temp_dir().join(format!(
            "kinection-outline-rt-{}.kicad_pcb",
            uuid::Uuid::new_v4()
        ));
        fs::write(&tmp, pcb).expect("write tmp");
        let imported = import_outline_from_kicad_pcb(&tmp, &board.frame).expect("import");
        let _ = fs::remove_file(&tmp);

        assert!(
            imported
                .outer
                .primitives
                .iter()
                .any(|p| matches!(p, ContourPrimitive::Arc { .. })),
            "expected preserved Arc primitives in imported outer contour"
        );
        let bb = imported.outer.bbox().expect("bbox");
        assert!((bb.u0 - 0.0).abs() < 0.05 && (bb.u1 - 40.0).abs() < 0.05);
        assert!((bb.v0 - 0.0).abs() < 0.05 && (bb.v1 - 30.0).abs() < 0.05);
        assert_eq!(imported.cutouts.len(), 1);
    }
}
