#!/usr/bin/env python3
"""KiCad S-expression parser, symbol extractor, and editing API.

Originally written for symbol extraction (`extract_symbol` etc.). Now also
the typed parse/serialize entry point that replaces the regex-based
KiCad-file editing scattered across `pcb_editor.py`, `layout_board.py`,
and ~15 other scripts.

Public API for editing:
    Symbol(name)         — atom that's a bare identifier (not a quoted string)
    parse(text)          — text → tree of (Symbol | str | list)
    serialize(tree)      — tree → text, round-trippable through parse()

Unlike the legacy `parse_sexpr`/`sexpr_to_str` pair below, this API
distinguishes a quoted string from a bare symbol so serialization can
emit the right tokens without reparsing token boundaries.

Legacy functions (`parse_sexpr`, `_tokenize`, `_parse_tokens`,
`sexpr_to_str`, `extract_symbol`, `extract_symbols`) remain unchanged for
the symbol-extraction pipeline.
"""
import os
import re
from dataclasses import dataclass
from typing import Iterable, Union


# ---------------------------------------------------------------------------
# Typed parse / serialize API
# ---------------------------------------------------------------------------

@dataclass(frozen=True)
class Symbol:
    """A bare-symbol atom — distinct from a quoted string of the same text.

    `Symbol("foo")` serializes to `foo`; the bare string `"foo"` serializes
    to `"foo"` (with quotes). KiCad sexprs distinguish these (e.g. layer
    NAMES are quoted strings, while keywords like `gr_line`, `start`,
    `layer` are bare symbols), so the parser must preserve the difference.
    """
    name: str

    def __repr__(self) -> str:
        return f"Symbol({self.name!r})"


SExpr = Union[Symbol, str, list]  # the parsed tree node type


def parse(text: str) -> SExpr:
    """Parse a single s-expression. Returns a Symbol, str, or list."""
    tokens = _tokenize_typed(text)
    if not tokens:
        raise ValueError("empty input")
    result, pos = _parse_typed(tokens, 0)
    # Trailing tokens after the first complete sexpr are an error.
    if pos != len(tokens):
        raise ValueError(f"trailing tokens after position {pos}: {tokens[pos:]!r}")
    return result


def serialize(tree: SExpr) -> str:
    """Serialize a parsed tree back to text. Single-line canonical form.

    `parse(serialize(t)) == t` for any tree produced by `parse`.
    Whitespace formatting is canonical (single spaces between elements);
    the round-trip is structural, not textual.
    """
    if isinstance(tree, Symbol):
        return tree.name
    if isinstance(tree, str):
        # Re-quote, escaping embedded quotes and backslashes.
        escaped = tree.replace("\\", "\\\\").replace('"', '\\"')
        return f'"{escaped}"'
    if isinstance(tree, list):
        return "(" + " ".join(serialize(item) for item in tree) + ")"
    raise TypeError(f"cannot serialize {type(tree).__name__}: {tree!r}")


# Internal: tokenizer that distinguishes quoted strings from bare symbols.
# Returns a list of (kind, value) pairs where kind is one of:
#   "(", ")", "string", "symbol".
def _tokenize_typed(text: str) -> list[tuple[str, str]]:
    tokens: list[tuple[str, str]] = []
    i = 0
    n = len(text)
    while i < n:
        c = text[i]
        if c in " \t\n\r":
            i += 1
        elif c == "(":
            tokens.append(("(", "("))
            i += 1
        elif c == ")":
            tokens.append((")", ")"))
            i += 1
        elif c == '"':
            j = i + 1
            buf: list[str] = []
            while j < n:
                if text[j] == "\\" and j + 1 < n:
                    # Unescape \" and \\; keep other escapes literal.
                    buf.append(text[j + 1])
                    j += 2
                elif text[j] == '"':
                    break
                else:
                    buf.append(text[j])
                    j += 1
            if j >= n:
                raise ValueError(f"unterminated string starting at position {i}")
            tokens.append(("string", "".join(buf)))
            i = j + 1
        else:
            j = i
            while j < n and text[j] not in ' \t\n\r()"':
                j += 1
            tokens.append(("symbol", text[i:j]))
            i = j
    return tokens


def _parse_typed(tokens: list[tuple[str, str]], pos: int) -> tuple[SExpr, int]:
    if pos >= len(tokens):
        raise ValueError("unexpected end of input")
    kind, value = tokens[pos]
    if kind == "(":
        items: list[SExpr] = []
        pos += 1
        while pos < len(tokens) and tokens[pos][0] != ")":
            item, pos = _parse_typed(tokens, pos)
            items.append(item)
        if pos >= len(tokens):
            raise ValueError("unbalanced paren — list never closes")
        return items, pos + 1
    if kind == ")":
        raise ValueError(f"unexpected ')' at token {pos}")
    if kind == "string":
        return value, pos + 1
    if kind == "symbol":
        return Symbol(value), pos + 1
    raise ValueError(f"unknown token kind {kind!r}")


# ---------------------------------------------------------------------------
# Legacy (kept verbatim for gen_schematics symbol extraction)
# ---------------------------------------------------------------------------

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

    # Check system paths first (native install)
    for path in ["/usr/share/kicad/symbols", "/usr/share/kicad-nightly/symbols",
                 "/usr/local/share/kicad/symbols"]:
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
