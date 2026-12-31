pub mod board;
pub mod cdt;
pub mod codes;
pub mod diag;
pub mod geom;
pub mod rng;
pub mod snapshot;
pub mod spatial;

pub use board::*;
pub use diag::{Diagnostic, Severity};
pub use geom::{
    is_octilinear, mst_edges, normalize_angle_deg, round4, BoardFrame, Contour, ContourPrimitive,
    CornerStyle, Point2D, Rect2D,
};
pub use rng::DeterministicRng;
pub use snapshot::{
    compare_states, list_snapshots, load_snapshot, save_snapshot, summarize_metrics, BoardMetrics,
    ComponentDelta, SnapshotComparison,
};

#[cfg(test)]
mod tests {
    use super::*;
    use crate::geom::{polygons_overlap, Contour};
    use std::collections::BTreeMap;

    #[test]
    fn test_board_frame_and_footprint_rotation_match_kicad() {
        let frame = BoardFrame {
            origin_x: 100.0,
            origin_y: 170.0,
        };
        let p = Point2D::new(36.0, 36.0);
        assert_eq!(frame.to_kicad(p), (136.0, 134.0));
        assert_eq!(frame.from_kicad(136.0, 134.0), p);

        // Local pad at (0, -2) [2 mm North of origin at rot 0].
        // Rotated 90 deg CCW -> 2 mm West of origin: (u - 2, v).
        let pl = Placement::new(36.0, 36.0, 90.0, ComponentSide::Front);
        let wp = pl.local_to_board(0.0, -2.0);
        assert!((wp.u - 34.0).abs() < 1e-6);
        assert!((wp.v - 36.0).abs() < 1e-6);
        let (lx, ly) = pl.board_to_local(wp);
        assert!(lx.abs() < 1e-6 && (ly + 2.0).abs() < 1e-6);

        // Back side mirrors local Y before rotating.
        let pl_back = Placement::new(10.0, 20.0, 0.0, ComponentSide::Back);
        let wp_back = pl_back.local_to_board(1.5, -2.0);
        assert!((wp_back.u - 11.5).abs() < 1e-6);
        assert!((wp_back.v - 18.0).abs() < 1e-6);
        assert_eq!(pl_back.map_layer("F.Cu"), "B.Cu");
        assert_eq!(pl_back.map_layer("*.Cu"), "*.Cu");
    }

    #[test]
    fn test_net_selection_bus_ranges_and_wildcards() {
        let mut board =
            BoardState::new("test", LayerStackup::two_layer(1.6), DesignRules::default());
        for name in [
            "GND",
            "CHR[0]",
            "CHR[1]",
            "CHR[2]",
            "CHR[10]",
            "MCU.QSPI_SD0",
            "MCU.QSPI_SCLK",
        ] {
            board.nets.push(NetDef {
                name: name.into(),
                width_mm: None,
                clearance_mm: None,
                current: None,
                netclass: None,
                diffpair: None,
                role: NetRole::Signal,
                pads: Vec::new(),
                zone_connect: None,
            });
        }
        assert_eq!(
            board.select_nets(&["CHR[*]".into()]),
            vec!["CHR[0]", "CHR[1]", "CHR[2]", "CHR[10]"]
        );
        assert_eq!(
            board.select_nets(&["CHR[2..0]".into()]),
            vec!["CHR[2]", "CHR[1]", "CHR[0]"]
        );
        assert_eq!(
            board.select_nets(&["MCU.*".into()]),
            vec!["MCU.QSPI_SD0", "MCU.QSPI_SCLK"]
        );
    }

    #[test]
    fn test_net_connectivity_and_via_length() {
        let mut board =
            BoardState::new("test", LayerStackup::two_layer(1.2), DesignRules::default());
        board.footprints.insert(
            "Test:R0402".into(),
            FootprintDef {
                footprint_id: "Test:R0402".into(),
                pads: vec![
                    PadDef {
                        number: "1".into(),
                        kind: PadKind::Smd,
                        shape: PadShape::Rect,
                        local_x: -0.5,
                        local_y: 0.0,
                        local_angle_deg: 0.0,
                        size_w: 0.5,
                        size_h: 0.5,
                        drill_mm: None,
                        layers: vec!["F.Cu".into()],
                    },
                    PadDef {
                        number: "2".into(),
                        kind: PadKind::Smd,
                        shape: PadShape::Rect,
                        local_x: 0.5,
                        local_y: 0.0,
                        local_angle_deg: 0.0,
                        size_w: 0.5,
                        size_h: 0.5,
                        drill_mm: None,
                        layers: vec!["F.Cu".into()],
                    },
                ],
                courtyards: Vec::new(),
                silk_lines: Vec::new(),
                fab_lines: Vec::new(),
                raw_kicad_mod: None,
                ..Default::default()
            },
        );
        for (idx, u) in [(1, 10.0), (2, 20.0)] {
            board.components.push(ComponentInstance {
                uuid: format!("u{idx}"),
                path: format!("R{idx}"),
                module_name: "R".into(),
                refdes: format!("R{idx}"),
                value: "1k".into(),
                footprint_id: "Test:R0402".into(),
                mpn: None,
                dnp: false,
                properties: BTreeMap::new(),
                pads: vec![ComponentPadBinding {
                    pad_number: "1".into(),
                    port_name: "A".into(),
                    etype: "passive".into(),
                    net: Some("SIG".into()),
                    zone_connect: None,
                }],
                placement: Some(Placement::new(u, 10.0, 0.0, ComponentSide::Front)),
                constraint: PlacementConstraint::Free,
                block_id: None,
                silk: None,
            });
        }
        board.nets.push(NetDef {
            name: "SIG".into(),
            width_mm: Some(0.2),
            clearance_mm: None,
            current: None,
            netclass: None,
            diffpair: None,
            role: NetRole::Signal,
            pads: vec![
                PadRef {
                    component_path: "R1".into(),
                    component_ref: "R1".into(),
                    pad_number: "1".into(),
                    port_name: "A".into(),
                    etype: "passive".into(),
                },
                PadRef {
                    component_path: "R2".into(),
                    component_ref: "R2".into(),
                    pad_number: "1".into(),
                    port_name: "A".into(),
                    etype: "passive".into(),
                },
            ],
            zone_connect: None,
        });

        assert!(!board.net_connectivity("SIG").is_fully_routed());

        // Connect R1.1 (9.5, 10) -> via (12, 10) -> B.Cu -> via (17, 10) -> R2.1 (19.5, 10)
        board.tracks.push(TrackSegment {
            id: "s1".into(),
            net: "SIG".into(),
            layer: "F.Cu".into(),
            width_mm: 0.2,
            start: Point2D::new(9.5, 10.0),
            end: Point2D::new(12.0, 10.0),
            provenance: Provenance::Manual,
            locked: true,
        });
        board.vias.push(Via {
            id: "v1".into(),
            net: "SIG".into(),
            at: Point2D::new(12.0, 10.0),
            diameter_mm: 0.6,
            drill_mm: 0.3,
            layers: ("F.Cu".into(), "B.Cu".into()),
            provenance: Provenance::Manual,
            locked: true,
        });
        board.tracks.push(TrackSegment {
            id: "s2".into(),
            net: "SIG".into(),
            layer: "B.Cu".into(),
            width_mm: 0.2,
            start: Point2D::new(12.0, 10.0),
            end: Point2D::new(17.0, 10.0),
            provenance: Provenance::Manual,
            locked: true,
        });
        board.vias.push(Via {
            id: "v2".into(),
            net: "SIG".into(),
            at: Point2D::new(17.0, 10.0),
            diameter_mm: 0.6,
            drill_mm: 0.3,
            layers: ("F.Cu".into(), "B.Cu".into()),
            provenance: Provenance::Manual,
            locked: true,
        });
        board.tracks.push(TrackSegment {
            id: "s3".into(),
            net: "SIG".into(),
            layer: "F.Cu".into(),
            width_mm: 0.2,
            start: Point2D::new(17.0, 10.0),
            end: Point2D::new(19.5, 10.0),
            provenance: Provenance::Manual,
            locked: true,
        });

        let conn = board.net_connectivity("SIG");
        assert!(conn.is_fully_routed());
        assert_eq!(conn.via_count, 2);
        assert!((conn.track_length_mm - 10.0).abs() < 1e-4);
        assert!((conn.total_routed_length_mm - 12.4).abs() < 1e-4);
        assert!(conn.dangling_segment_ids.is_empty());
    }

    #[test]
    fn test_rounded_rect_discretize_and_polygon_overlap() {
        let c = Contour::rounded_rect(0.0, 0.0, 50.0, 40.0, 2.0);
        let poly = c.discretize(0.05);
        assert!(poly.len() > 12);
        let r1 = Rect2D::new(5.0, 5.0, 10.0, 10.0).to_polygon();
        let r2 = Rect2D::new(9.0, 9.0, 14.0, 14.0).to_polygon();
        let r3 = Rect2D::new(10.0, 5.0, 15.0, 10.0).to_polygon(); // touching edge only
        assert!(polygons_overlap(&r1, &r2, 1e-3));
        assert!(!polygons_overlap(&r1, &r3, 1e-3));
    }
}
