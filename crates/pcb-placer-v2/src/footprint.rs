use rustc_hash::FxHashMap;
use serde::{Deserialize, Serialize};
use std::cell::RefCell;
use std::path::{Path, PathBuf};

use crate::state::PadOffset;

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct FootprintInfo {
    pub pad_offsets: Vec<PadOffset>,
    pub courtyard: Vec<(f64, f64)>,
}

pub trait FootprintDatabase {
    fn lookup(&self, footprint_id: &str) -> Option<FootprintInfo>;
}

#[derive(Debug, Clone, Default)]
pub struct SyntheticFootprintDb {
    map: FxHashMap<String, FootprintInfo>,
}

impl SyntheticFootprintDb {
    pub fn new() -> Self {
        Self::default()
    }

    pub fn with_fixtures() -> Self {
        use pcb_world::object::PadShape;

        let mut db = Self::new();
        db.register(
            "test:QFN-4".to_string(),
            FootprintInfo {
                pad_offsets: vec![
                    PadOffset { name: "1".to_string(), dx: -1.0, dy: -1.0, shape: PadShape::Rect { w: 0.4, h: 0.4 } },
                    PadOffset { name: "2".to_string(), dx: 1.0, dy: -1.0, shape: PadShape::Rect { w: 0.4, h: 0.4 } },
                    PadOffset { name: "3".to_string(), dx: 1.0, dy: 1.0, shape: PadShape::Rect { w: 0.4, h: 0.4 } },
                    PadOffset { name: "4".to_string(), dx: -1.0, dy: 1.0, shape: PadShape::Rect { w: 0.4, h: 0.4 } },
                ],
                courtyard: vec![(-1.5, -1.5), (1.5, -1.5), (1.5, 1.5), (-1.5, 1.5)],
            },
        );
        db.register(
            "test:R0402".to_string(),
            FootprintInfo {
                pad_offsets: vec![
                    PadOffset { name: "1".to_string(), dx: -0.5, dy: 0.0, shape: PadShape::Rect { w: 0.5, h: 0.4 } },
                    PadOffset { name: "2".to_string(), dx: 0.5, dy: 0.0, shape: PadShape::Rect { w: 0.5, h: 0.4 } },
                ],
                courtyard: vec![(-0.6, -0.3), (0.6, -0.3), (0.6, 0.3), (-0.6, 0.3)],
            },
        );
        db
    }

    pub fn register(&mut self, id: String, info: FootprintInfo) {
        self.map.insert(id, info);
    }
}

impl FootprintDatabase for SyntheticFootprintDb {
    fn lookup(&self, footprint_id: &str) -> Option<FootprintInfo> {
        self.map.get(footprint_id).cloned()
    }
}

#[derive(Debug, thiserror::Error)]
pub enum FootprintLoadError {
    #[error("io error reading {path}: {source}")]
    Io {
        path: PathBuf,
        #[source]
        source: std::io::Error,
    },
    #[error("parse error in {path}: {message}")]
    Parse { path: PathBuf, message: String },
}

#[derive(Debug, Clone)]
pub struct KicadModFootprintDb {
    /// Search dirs (in priority order). Looked up lazily on lookup().
    search_dirs: Vec<PathBuf>,
    /// Eager-loaded entries from `from_pretty_dirs` (Phase 1 path).
    eager: FxHashMap<String, FootprintInfo>,
    /// Lazy lookup cache: maps "Lib:Name" → resolved info, OR None if previously not-found.
    cache: RefCell<FxHashMap<String, Option<FootprintInfo>>>,
}

impl Default for KicadModFootprintDb {
    fn default() -> Self {
        Self {
            search_dirs: Vec::new(),
            eager: FxHashMap::default(),
            cache: RefCell::new(FxHashMap::default()),
        }
    }
}

impl KicadModFootprintDb {
    pub fn from_pretty_dirs(dirs: &[impl AsRef<Path>]) -> Result<Self, FootprintLoadError> {
        let mut db = Self::default();
        for d in dirs {
            db.load_pretty_dir(d.as_ref())?;
        }
        Ok(db)
    }

    pub fn with_search_dirs(dirs: Vec<PathBuf>) -> Self {
        Self {
            search_dirs: dirs,
            eager: FxHashMap::default(),
            cache: RefCell::new(FxHashMap::default()),
        }
    }

    fn load_pretty_dir(&mut self, dir: &Path) -> Result<(), FootprintLoadError> {
        let lib_name = dir
            .file_name()
            .and_then(|n| n.to_str())
            .map(|s| s.trim_end_matches(".pretty").to_string())
            .unwrap_or_else(|| "lib".to_string());
        let entries = std::fs::read_dir(dir).map_err(|e| FootprintLoadError::Io {
            path: dir.to_path_buf(),
            source: e,
        })?;
        for entry in entries {
            let entry = entry.map_err(|e| FootprintLoadError::Io {
                path: dir.to_path_buf(),
                source: e,
            })?;
            let path = entry.path();
            if path.extension().and_then(|s| s.to_str()) != Some("kicad_mod") {
                continue;
            }
            let footprint_name = path
                .file_stem()
                .and_then(|s| s.to_str())
                .unwrap_or_default()
                .to_string();
            let id = format!("{}:{}", lib_name, footprint_name);
            let text = std::fs::read_to_string(&path).map_err(|e| FootprintLoadError::Io {
                path: path.clone(),
                source: e,
            })?;
            let info = parse_kicad_mod(&text).map_err(|m| FootprintLoadError::Parse {
                path: path.clone(),
                message: m,
            })?;
            self.eager.insert(id, info);
        }
        Ok(())
    }

    fn resolve_lazy(&self, footprint_id: &str) -> Option<FootprintInfo> {
        let (lib, name) = footprint_id.split_once(':')?;
        for dir in &self.search_dirs {
            let path = dir.join(format!("{lib}.pretty")).join(format!("{name}.kicad_mod"));
            if path.exists() {
                if let Ok(text) = std::fs::read_to_string(&path) {
                    if let Ok(info) = parse_kicad_mod(&text) {
                        return Some(info);
                    }
                }
            }
        }
        None
    }
}

impl FootprintDatabase for KicadModFootprintDb {
    fn lookup(&self, footprint_id: &str) -> Option<FootprintInfo> {
        // 1. Eager hit.
        if let Some(info) = self.eager.get(footprint_id) {
            return Some(info.clone());
        }
        // 2. Cache hit (incl. cached None).
        if let Some(cached) = self.cache.borrow().get(footprint_id) {
            return cached.clone();
        }
        // 3. Lazy resolve.
        let resolved = self.resolve_lazy(footprint_id);
        self.cache.borrow_mut().insert(footprint_id.to_string(), resolved.clone());
        resolved
    }
}

/// Minimal s-expression parser sufficient for extracting pads and CrtYd lines from a
/// .kicad_mod file. Not a full KiCad parser; rejects malformed input by returning
/// the partial result we managed to scrape, which is fine for Phase 1 — KiCad's own
/// libraries are well-formed by construction.
fn parse_kicad_mod(text: &str) -> Result<FootprintInfo, String> {
    let mut pad_offsets: Vec<PadOffset> = Vec::new();
    let mut courtyard_lines: Vec<((f64, f64), (f64, f64))> = Vec::new();

    let mut chars = text.chars().peekable();
    let mut depth: i32 = 0;
    let mut atom_buf = String::new();
    let mut atoms_this_block: Vec<String> = Vec::new();

    // Walk tokens, tracking parenthesis depth. At depth=2 (inside a top-level form like
    // `(pad ...)` or `(fp_line ...)`), accumulate atoms; on close-paren, dispatch.
    while let Some(c) = chars.next() {
        match c {
            '(' => {
                depth += 1;
                if depth == 2 {
                    atoms_this_block.clear();
                }
            }
            ')' => {
                if !atom_buf.is_empty() {
                    atoms_this_block.push(std::mem::take(&mut atom_buf));
                }
                if depth == 2 && !atoms_this_block.is_empty() {
                    let head = atoms_this_block[0].as_str();
                    if head == "pad" {
                        if let Some(p) = extract_pad_offset(&atoms_this_block) {
                            pad_offsets.push(p);
                        }
                    } else if head == "fp_line" {
                        if let Some(seg) = extract_fp_line_on_crtyd(&atoms_this_block) {
                            courtyard_lines.push(seg);
                        }
                    }
                }
                depth -= 1;
            }
            c if c.is_whitespace() => {
                if !atom_buf.is_empty() {
                    atoms_this_block.push(std::mem::take(&mut atom_buf));
                }
            }
            '"' => {
                // String token: take until matching quote.
                let mut s = String::new();
                while let Some(&n) = chars.peek() {
                    chars.next();
                    if n == '"' {
                        break;
                    }
                    s.push(n);
                }
                atoms_this_block.push(s);
            }
            _ => atom_buf.push(c),
        }
    }

    let courtyard = courtyard_polyline_from_lines(courtyard_lines);
    Ok(FootprintInfo {
        pad_offsets,
        courtyard,
    })
}

fn extract_pad_offset(atoms: &[String]) -> Option<PadOffset> {
    use pcb_world::object::PadShape;

    // atoms looks like ["pad", "<num>", "smd"|"thru_hole"|..., "rect"|"circle"|"oval"|...,
    //                   "at", "<x>", "<y>", maybe rot, "size", "<w>", "<h>", ...]
    let name = atoms.get(1)?.clone();

    // Extract shape (typically 4th element, but we search for it to be safe).
    let mut shape_type: Option<&str> = None;
    for i in 2..std::cmp::min(5, atoms.len()) {
        match atoms[i].as_str() {
            "rect" | "circle" | "oval" | "roundrect" => {
                shape_type = Some(atoms[i].as_str());
                break;
            }
            _ => {}
        }
    }

    // Extract size (size w h).
    let mut width = 0.25f64;
    let mut height = 0.25f64;
    let mut i = 0;
    while i + 2 < atoms.len() {
        if atoms[i] == "size" {
            if let (Ok(w), Ok(h)) = (atoms.get(i + 1)?.parse::<f64>(), atoms.get(i + 2)?.parse::<f64>()) {
                width = w;
                height = h;
            }
            break;
        }
        i += 1;
    }

    // Extract position (at x y).
    let mut dx = 0.0;
    let mut dy = 0.0;
    let mut i = 0;
    while i + 2 < atoms.len() {
        if atoms[i] == "at" {
            dx = atoms.get(i + 1)?.parse().ok()?;
            dy = atoms.get(i + 2)?.parse().ok()?;
            break;
        }
        i += 1;
    }

    // Map shape type to PadShape.
    let shape = match shape_type {
        Some("circle") => PadShape::Round { d: width },
        Some("rect") | Some("roundrect") => PadShape::Rect { w: width, h: height },
        Some("oval") => PadShape::Oval { w: width, h: height },
        _ => PadShape::Round { d: 0.25 }, // Default fallback
    };

    Some(PadOffset { name, dx, dy, shape })
}

fn extract_fp_line_on_crtyd(atoms: &[String]) -> Option<((f64, f64), (f64, f64))> {
    // Look for "(layer \"...CrtYd\")" — represented in our atom stream as adjacent
    // "layer" + a layer-name string.
    let mut on_crtyd = false;
    let mut start: Option<(f64, f64)> = None;
    let mut end: Option<(f64, f64)> = None;
    let mut i = 0;
    while i < atoms.len() {
        match atoms[i].as_str() {
            "layer" if i + 1 < atoms.len() => {
                if atoms[i + 1].ends_with(".CrtYd") {
                    on_crtyd = true;
                }
            }
            "start" if i + 2 < atoms.len() => {
                let x: f64 = atoms[i + 1].parse().ok()?;
                let y: f64 = atoms[i + 2].parse().ok()?;
                start = Some((x, y));
            }
            "end" if i + 2 < atoms.len() => {
                let x: f64 = atoms[i + 1].parse().ok()?;
                let y: f64 = atoms[i + 2].parse().ok()?;
                end = Some((x, y));
            }
            _ => {}
        }
        i += 1;
    }
    if on_crtyd {
        Some((start?, end?))
    } else {
        None
    }
}

/// Best-effort: chain segment endpoints into a closed polyline. Returns the chained
/// vertices in encounter order; if segments don't form a closed loop, returns whatever
/// vertices were collected (callers tolerate rough courtyards).
fn courtyard_polyline_from_lines(
    lines: Vec<((f64, f64), (f64, f64))>,
) -> Vec<(f64, f64)> {
    if lines.is_empty() {
        return Vec::new();
    }
    let mut out: Vec<(f64, f64)> = Vec::new();
    out.push(lines[0].0);
    out.push(lines[0].1);
    let mut remaining: Vec<((f64, f64), (f64, f64))> = lines.into_iter().skip(1).collect();
    while !remaining.is_empty() {
        let last = *out.last().unwrap();
        let pos = remaining.iter().position(|s| pts_close(s.0, last) || pts_close(s.1, last));
        let Some(p) = pos else { break };
        let seg = remaining.remove(p);
        let next = if pts_close(seg.0, last) { seg.1 } else { seg.0 };
        if !pts_close(next, *out.first().unwrap()) {
            out.push(next);
        }
    }
    out
}

fn pts_close(a: (f64, f64), b: (f64, f64)) -> bool {
    (a.0 - b.0).abs() < 1e-6 && (a.1 - b.1).abs() < 1e-6
}
