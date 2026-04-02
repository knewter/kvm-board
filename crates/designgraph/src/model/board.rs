use serde::Deserialize;

#[derive(Debug, Clone, Deserialize)]
pub struct Board {
    pub name: String,
    pub description: Option<String>,
    pub revision: Option<String>,
    pub width: f64,
    pub height: f64,
    pub layers: u8,
    pub stackup: Option<Vec<String>>,
}
