use serde::Deserialize;

#[derive(Debug, Clone, Deserialize)]
pub struct Net {
    pub name: String,
    pub pins: Vec<String>,
    pub port: Option<String>,
    pub class: Option<String>,
}

#[derive(Debug, Clone)]
pub struct ResolvedPinRef {
    pub component: String,
    pub pin: String,
}
