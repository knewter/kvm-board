//! PCB finalization: embed footprints, sync pad nets, add copper zones.
//!
//! Shells out to `scripts/kicad/pcb_finalize.py` which reuses existing Python
//! infrastructure for footprint embedding and net sync. This bridges the gap
//! between the Rust pipeline's placeholder footprints and what kicad-cli DRC
//! needs (real pads with net assignments).

use std::path::Path;
use std::process::Command;

/// Locate the pcb_finalize.py script relative to the workspace root.
///
/// Tries several strategies:
/// 1. Relative to the design TOML (../../scripts/kicad/pcb_finalize.py)
/// 2. Relative to the current executable
/// 3. Well-known workspace paths
fn find_finalize_script(design_path: &Path) -> Option<std::path::PathBuf> {
    // Strategy 1: relative to design TOML
    // design_path is typically: <workspace>/hardware/design/kehvm.toml
    // script is at: <workspace>/scripts/kicad/pcb_finalize.py
    if let Some(parent) = design_path.parent() {
        // Go up from hardware/design/ to workspace root
        let workspace = parent.parent().and_then(|p| p.parent());
        if let Some(ws) = workspace {
            let script = ws.join("scripts/kicad/pcb_finalize.py");
            if script.exists() {
                return Some(script);
            }
        }
    }

    // Strategy 2: relative to current dir
    let cwd_script = Path::new("scripts/kicad/pcb_finalize.py");
    if cwd_script.exists() {
        return Some(cwd_script.to_path_buf());
    }

    None
}

/// Run the PCB finalization script to embed footprints, sync nets, and add zones.
///
/// This is a no-op (with a warning) if:
/// - The script cannot be found
/// - Python (uv) is not available
/// - The script fails
pub fn finalize_pcb(pcb_path: &Path, design_path: &Path) {
    let script = match find_finalize_script(design_path) {
        Some(s) => s,
        None => {
            eprintln!("  warning: pcb_finalize.py not found, skipping finalization");
            return;
        }
    };

    // Try uv first, fall back to python3
    let (program, args) = if which_exists("uv") {
        ("uv", vec!["run", script.to_str().unwrap_or_default()])
    } else {
        ("python3", vec![script.to_str().unwrap_or_default()])
    };

    let mut cmd_args = args;
    cmd_args.push(pcb_path.to_str().unwrap_or_default());
    cmd_args.push(design_path.to_str().unwrap_or_default());

    let output = Command::new(program)
        .args(&cmd_args)
        .output();

    match output {
        Ok(o) => {
            let stdout = String::from_utf8_lossy(&o.stdout);
            let stderr = String::from_utf8_lossy(&o.stderr);
            if !stdout.is_empty() {
                for line in stdout.lines() {
                    eprintln!("  {}", line);
                }
            }
            if !o.status.success() {
                eprintln!("  warning: pcb_finalize.py failed (exit {})", o.status);
                if !stderr.is_empty() {
                    for line in stderr.lines() {
                        eprintln!("    {}", line);
                    }
                }
            }
        }
        Err(e) => {
            eprintln!("  warning: failed to run pcb_finalize.py: {e}");
        }
    }
}

fn which_exists(name: &str) -> bool {
    Command::new("which")
        .arg(name)
        .output()
        .map(|o| o.status.success())
        .unwrap_or(false)
}
