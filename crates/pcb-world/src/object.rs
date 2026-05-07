use geo_types::Polygon;
use serde::{Deserialize, Serialize};

use crate::ids::{NetId, PadId, RefDes};

pub type Layer = String;
pub type LayerSet = Vec<Layer>;
pub type Point = (f64, f64);
pub type Polyline = Vec<Point>;

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub enum ReservationKind {
    PlaneAccess,
    EscapeCorridor,
    Cartouche,
    Mechanical,
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub enum KeepoutSource {
    UserConstraint,
    Mechanical,
    Cartouche,
    DensePackageGuard,
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub enum PadShape {
    Rect { w: f64, h: f64 },
    Round { d: f64 },
    Oval { w: f64, h: f64 },
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub enum WorldObject {
    Component {
        ref_des: RefDes,
        footprint_id: String,
        pos: Point,
        rotation_rad: f64,
        layer: Layer,
        courtyard: Polyline,
        pads: Vec<PadId>,
    },
    Pad {
        component: RefDes,
        name: String,
        net: Option<NetId>,
        layer_set: LayerSet,
        shape: PadShape,
        plane_drop_layer: Option<Layer>,
        offset: Point,  // Position relative to component's pos
    },
    Track {
        net: NetId,
        layer: Layer,
        polyline: Polyline,
        width: f64,
    },
    Via {
        net: NetId,
        span: (Layer, Layer),
        pos: Point,
        padstack_id: String,
        drilled_pad: Option<PadId>,
    },
    PlaneDrop {
        net: NetId,
        plane_layer: Layer,
        pad: PadId,
    },
    Reservation {
        owner_stage: crate::Stage,
        region: Polygon<f64>,
        layers: LayerSet,
        kind: ReservationKind,
        expires_at: crate::Stage,
    },
    Keepout {
        region: Polygon<f64>,
        layers: LayerSet,
        source: KeepoutSource,
    },
    BoardEdge {
        polygon: Polygon<f64>,
    },
}
