use serde::Deserialize;

#[derive(Debug, Clone, Deserialize)]
pub struct Routing {
    pub traces: Vec<Trace>,
    pub vias: Vec<Via>,
}

#[derive(Debug, Clone, Deserialize)]
pub struct Trace {
    pub net: String,
    pub layer: String,
    pub width: f64,
    pub points: Vec<(f64, f64)>,
}

#[derive(Debug, Clone, Deserialize)]
pub struct Via {
    pub net: String,
    pub x: f64,
    pub y: f64,
    pub diameter: f64,
    pub drill: f64,
    pub layers: (String, String),
}
