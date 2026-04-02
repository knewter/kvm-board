use serde::Deserialize;

#[derive(Debug, Clone, Deserialize)]
pub struct Violation {
    pub kind: String,
    pub message: String,
    pub refs: Vec<String>,
    pub severity: Option<String>,
}
