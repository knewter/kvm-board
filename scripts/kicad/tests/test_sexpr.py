"""Tests for the KiCad s-expression parser.

This is the foundation for replacing the ~17 files that currently regex
KiCad sexprs (often incorrectly — see today's tab-vs-space `get_shapes()`
bug). Built bottom-up with TDD: each behavior added only after a failing
test exists for it.
"""
from __future__ import annotations

import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))

import pytest

from sexpr import Symbol, parse, serialize


# ---------------------------------------------------------------------------
# Atom parsing
# ---------------------------------------------------------------------------

def test_parse_bare_symbol():
    assert parse("foo") == Symbol("foo")


def test_parse_quoted_string_keeps_quotes_in_serialization():
    parsed = parse('"hello world"')
    assert parsed == "hello world"
    assert serialize(parsed) == '"hello world"'


def test_parse_negative_number_is_symbol():
    # Numbers in KiCad sexprs are bare tokens; we keep them as Symbol(text)
    # so the original textual form (e.g. "97.150000") round-trips intact.
    assert parse("-12.5") == Symbol("-12.5")


# ---------------------------------------------------------------------------
# List parsing
# ---------------------------------------------------------------------------

def test_parse_empty_list():
    assert parse("()") == []


def test_parse_flat_list():
    assert parse("(foo bar baz)") == [Symbol("foo"), Symbol("bar"), Symbol("baz")]


def test_parse_nested_list():
    assert parse("(foo (bar baz) qux)") == [
        Symbol("foo"),
        [Symbol("bar"), Symbol("baz")],
        Symbol("qux"),
    ]


def test_parse_list_with_string_atoms():
    assert parse('(layer "Edge.Cuts")') == [Symbol("layer"), "Edge.Cuts"]


# ---------------------------------------------------------------------------
# Whitespace tolerance
# ---------------------------------------------------------------------------

def test_parse_ignores_extra_whitespace():
    assert parse("  (  foo   bar  )  ") == [Symbol("foo"), Symbol("bar")]


def test_parse_handles_mixed_whitespace_between_atoms():
    # Real KiCad files mix tabs, spaces, and newlines for indentation.
    src = "(foo\n\tbar\n  baz)"
    assert parse(src) == [Symbol("foo"), Symbol("bar"), Symbol("baz")]


# ---------------------------------------------------------------------------
# Round-trip on real KiCad fragments (the whole point)
# ---------------------------------------------------------------------------

def test_round_trip_gr_line():
    src = '(gr_line (start 0.0000 0.0000) (end 102.7000 0.0000) (stroke (width 0.05) (type default)) (layer "Edge.Cuts"))'
    tree = parse(src)
    assert serialize(tree) == src


def test_round_trip_gr_rect_multiline():
    # Tabbed multi-line form that phase_1_board_outline writes today.
    src = (
        '(gr_rect\n'
        '\t(start 97.150000 49.300000)\n'
        '\t(end 199.850000 140.700000)\n'
        '\t(stroke (width 0.05) (type default))\n'
        '\t(fill none)\n'
        '\t(layer "Edge.Cuts")\n'
        '\t(uuid "5ffaaabc-13b7-4c10-9a57-47e1ce40293d")\n'
        ')'
    )
    tree = parse(src)
    # Re-parsed serialization must be semantically equal to the original.
    # We don't promise byte-for-byte whitespace identity; we promise the
    # tree structure round-trips through serialize() → parse() unchanged.
    assert parse(serialize(tree)) == tree


def test_parse_then_serialize_then_parse_is_identity():
    src = (
        '(kicad_pcb (version 20240108) '
        '(generator pcbnew) '
        '(gr_line (start 0 0) (end 100 0) (layer "Edge.Cuts")) '
        '(gr_rect (start 5 5) (end 10 10) (layer "Edge.Cuts")))'
    )
    tree1 = parse(src)
    tree2 = parse(serialize(tree1))
    assert tree1 == tree2


# ---------------------------------------------------------------------------
# Errors
# ---------------------------------------------------------------------------

def test_unbalanced_paren_raises():
    with pytest.raises(ValueError):
        parse("(foo (bar)")


def test_unterminated_string_raises():
    with pytest.raises(ValueError):
        parse('(foo "unterminated')
