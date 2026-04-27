#!/usr/bin/env python3
# /// script
# requires-python = ">=3.12"
# dependencies = []
# ///
"""Rewrite (model "${KICAD9_3DMODEL_DIR}/X/Y.step" ...) lines to use
${KVM_LOCAL_3DMODEL_DIR} when a local copy exists in hardware/3dmodels/.

The pipeline copies model paths verbatim from KiCad footprints, which use
the system KICAD9_3DMODEL_DIR. Some parts (e.g. USB_C_Receptacle_HRO_TYPE-C-31-M-12)
ship with a .kicad_mod but no .step in the system distribution — we keep
local copies under hardware/3dmodels/ and need to point KiCad at them.

Idempotent. Safe to run on already-patched files.
"""
import re
import sys
from pathlib import Path

REPO = Path(__file__).resolve().parents[2]
LOCAL_3DMODELS = REPO / "hardware" / "3dmodels"


def main():
    if len(sys.argv) < 2:
        print("usage: patch_local_3d_models.py <pcb_path>", file=sys.stderr)
        sys.exit(2)

    pcb = Path(sys.argv[1])
    text = pcb.read_text()
    n = 0

    def replace(m: re.Match) -> str:
        nonlocal n
        path = m.group(1)
        local = LOCAL_3DMODELS / path
        if local.is_file():
            n += 1
            return f'(model "${{KVM_LOCAL_3DMODEL_DIR}}/{path}"'
        return m.group(0)

    new_text = re.sub(r'\(model\s+"\$\{KICAD9_3DMODEL_DIR\}/([^"]+)"', replace, text)
    if n:
        pcb.write_text(new_text)
    print(f"patch_local_3d_models: rewrote {n} model path(s) in {pcb}")


if __name__ == "__main__":
    main()
