#!/usr/bin/env python3
"""KiCad S-expression parser and symbol extractor.

Parses .kicad_sym library files and extracts exact symbol definitions
for embedding in .kicad_sch schematics. This ensures our generated
schematics match KiCad's library exactly (no lib_symbol_mismatch warnings).
"""
import os
import re


def parse_sexpr(text: str) -> list:
    """Parse an S-expression string into nested Python lists.

    Atoms are returned as strings. Quoted strings preserve their content.
    Numbers are kept as strings (KiCad uses them as-is).
    """
    tokens = _tokenize(text)
    result, _ = _parse_tokens(tokens, 0)
    return result


def _tokenize(text: str) -> list[str]:
    """Tokenize S-expression text into a list of tokens."""
    tokens = []
    i = 0
    n = len(text)
    while i < n:
        c = text[i]
        if c in " \t\n\r":
            i += 1
        elif c == "(":
            tokens.append("(")
            i += 1
        elif c == ")":
            tokens.append(")")
            i += 1
        elif c == '"':
            # Quoted string
            j = i + 1
            while j < n:
                if text[j] == "\\" and j + 1 < n:
                    j += 2
                elif text[j] == '"':
                    break
                else:
                    j += 1
            tokens.append(text[i:j + 1])
            i = j + 1
        else:
            # Unquoted atom
            j = i
            while j < n and text[j] not in " \t\n\r()\"":
                j += 1
            tokens.append(text[i:j])
            i = j
    return tokens


def _parse_tokens(tokens: list[str], pos: int) -> tuple:
    """Recursively parse tokens starting at pos. Returns (result, new_pos)."""
    if tokens[pos] == "(":
        lst = []
        pos += 1
        while pos < len(tokens) and tokens[pos] != ")":
            item, pos = _parse_tokens(tokens, pos)
            lst.append(item)
        return lst, pos + 1  # skip closing paren
    else:
        return tokens[pos], pos + 1


def sexpr_to_str(expr, indent=0) -> str:
    """Convert a parsed S-expression back to string format."""
    if isinstance(expr, str):
        return expr
    pad = "  " * indent
    if not expr:
        return f"{pad}()"

    # Check if this is a simple list (all atoms, fits on one line)
    if all(isinstance(x, str) for x in expr) and len(expr) <= 6:
        inner = " ".join(expr)
        if len(inner) < 80:
            return f"{pad}({inner})"

    # Multi-line format
    lines = [f"{pad}({expr[0]}"]
    for item in expr[1:]:
        if isinstance(item, str):
            lines[-1] += f" {item}"
        else:
            lines.append(sexpr_to_str(item, indent + 1))
    lines.append(f"{pad})")
    return "\n".join(lines)


# ── Symbol Extraction ──────────────────────────────────────────────

KICAD_SYM_DIR = None

def _find_sym_dir():
    """Find the KiCad symbol library directory."""
    global KICAD_SYM_DIR
    if KICAD_SYM_DIR:
        return KICAD_SYM_DIR

    # Check flatpak beta first, then stable
    for branch in ["beta", "stable"]:
        base = os.path.expanduser(
            f"~/.local/share/flatpak/runtime/org.kicad.KiCad.Library.Symbols/x86_64/{branch}"
        )
        if os.path.isdir(base):
            for d in os.listdir(base):
                sym_dir = os.path.join(base, d, "files", "symbols")
                if os.path.isdir(sym_dir):
                    KICAD_SYM_DIR = sym_dir
                    return sym_dir

    # Check system paths
    for path in ["/usr/share/kicad/symbols", "/usr/local/share/kicad/symbols"]:
        if os.path.isdir(path):
            KICAD_SYM_DIR = path
            return path

    raise FileNotFoundError("Cannot find KiCad symbol libraries")


def extract_symbol(lib_name: str, sym_name: str) -> str:
    """Extract a symbol definition from KiCad's library.

    Args:
        lib_name: Library name (e.g., "Device", "Regulator_Linear", "power")
        sym_name: Symbol name (e.g., "R", "AMS1117-3.3", "GND")

    Returns:
        The raw S-expression text for the symbol definition, ready to
        paste into a .kicad_sch lib_symbols section.
    """
    sym_dir = _find_sym_dir()
    lib_path = os.path.join(sym_dir, f"{lib_name}.kicad_sym")
    if not os.path.exists(lib_path):
        raise FileNotFoundError(f"Library not found: {lib_path}")

    with open(lib_path) as f:
        text = f.read()

    # Find the symbol definition by searching for (symbol "NAME"
    # We need to handle nested symbols (sub-units like R_0_1, R_1_1)
    full_name = f"{lib_name}:{sym_name}"
    target = f'(symbol "{sym_name}"'

    # Find the start of the symbol
    idx = text.find(target)
    if idx < 0:
        raise KeyError(f"Symbol '{sym_name}' not found in {lib_name}.kicad_sym")

    # Make sure this is a top-level symbol (not a sub-symbol like R_0_1)
    # by checking that the preceding non-whitespace is either the start
    # of lib_symbols or another closing paren at the right indent level
    while idx >= 0:
        # Check indent — top-level symbols are at 2-space indent
        line_start = text.rfind("\n", 0, idx)
        indent = idx - line_start - 1
        if indent <= 4:  # Top-level symbol
            break
        idx = text.find(target, idx + 1)

    if idx < 0:
        raise KeyError(f"Top-level symbol '{sym_name}' not found in {lib_name}.kicad_sym")

    # Now extract the complete S-expression by counting parens
    depth = 0
    i = idx
    while i < len(text):
        if text[i] == "(":
            depth += 1
        elif text[i] == ")":
            depth -= 1
            if depth == 0:
                raw = text[idx:i + 1]
                # Replace the symbol name with the full lib:name form
                raw = raw.replace(f'(symbol "{sym_name}"',
                                  f'(symbol "{full_name}"', 1)
                return "    " + raw.replace("\n", "\n    ")
        elif text[i] == '"':
            # Skip quoted strings
            i += 1
            while i < len(text) and text[i] != '"':
                if text[i] == "\\":
                    i += 1
                i += 1
        i += 1

    raise ValueError(f"Unbalanced parens extracting '{sym_name}' from {lib_name}")


def extract_symbols(*specs: tuple[str, str]) -> str:
    """Extract multiple symbols and return them as a lib_symbols block.

    Args:
        specs: Tuples of (lib_name, sym_name), e.g., ("Device", "R")

    Returns:
        Complete (lib_symbols ...) S-expression block.
    """
    parts = ["  (lib_symbols\n"]
    seen = set()
    for lib_name, sym_name in specs:
        key = f"{lib_name}:{sym_name}"
        if key in seen:
            continue
        seen.add(key)
        parts.append(extract_symbol(lib_name, sym_name))
        parts.append("\n")
    parts.append("  )\n")
    return "".join(parts)


if __name__ == "__main__":
    import sys
    if len(sys.argv) < 3:
        print("Usage: sexpr.py <library> <symbol>")
        print("Example: sexpr.py Device R")
        sys.exit(1)

    lib, sym = sys.argv[1], sys.argv[2]
    print(extract_symbol(lib, sym))
