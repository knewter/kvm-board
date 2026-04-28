"""TDD: sync_netlist's netlist parser must walk sexpr, not regex.

The .net file emitted by `kicad-cli sch export netlist` is a KiCad
sexpr blob with `(net (code "N") (name "...") (node (ref "...") (pin "..."))...)`.

Today sync_netlist parses it with `re.finditer(r'\\(net\\s+\\(code\\s+"[^"]+"\\)\\s+\\(name\\s+"([^"]+)"\\)', ...)`
which is brittle in a few specific ways:
  1. It requires `(code "N")` to come BEFORE `(name "...")` — KiCad's
     output happens to do that, but the sexpr semantics don't require
     a fixed child order.
  2. It uses a substring scan from `(nets` for the section start, but
     `find('(nets')` would also match `(nets_offset_x 0)` if such a
     thing appeared. Bounded to KiCad's actual output today, but
     structurally fragile.
  3. The depth-counting balanced-paren scan inside the function is
     hand-rolled and doesn't skip quoted strings (a `)` inside a
     quoted name would corrupt the depth count).
"""
from __future__ import annotations

import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))


# We test parse_netlist_export_text — a pure function (no kicad-cli
# subprocess) extracted from extract_netlist_via_kicad_cli. RED until it
# exists.

NETLIST_FIXTURE = """\
(export
  (version "E")
  (design (source "/path/to/foo.kicad_sch"))
  (components
    (comp (ref "R1") (value "10k") (footprint "Resistor_SMD:R_0402_1005Metric"))
    (comp (ref "C1") (value "100nF") (footprint "Capacitor_SMD:C_0402_1005Metric"))
  )
  (libparts)
  (libraries)
  (nets
    (net (code "1") (name "GND")
      (node (ref "R1") (pin "1") (pintype "passive"))
      (node (ref "C1") (pin "2") (pintype "passive")))
    (net (code "2") (name "+3V3")
      (node (ref "R1") (pin "2") (pintype "passive"))
      (node (ref "C1") (pin "1") (pintype "passive")))
    (net (code "3") (name "DDC_SDA")
      (node (ref "U5") (pin "B6") (pintype "bidirectional")))
  )
)
"""


def test_parse_netlist_export_text_basic():
    from sync_netlist import parse_netlist_export_text
    pin_to_net = parse_netlist_export_text(NETLIST_FIXTURE)
    assert pin_to_net[("R1", "1")] == "GND"
    assert pin_to_net[("C1", "2")] == "GND"
    assert pin_to_net[("R1", "2")] == "+3V3"
    assert pin_to_net[("C1", "1")] == "+3V3"
    assert pin_to_net[("U5", "B6")] == "DDC_SDA"


def test_parse_netlist_export_text_handles_inverted_child_order():
    """Sexpr children are unordered semantically — `(name ...)` before
    `(code ...)` must produce the same result.
    """
    from sync_netlist import parse_netlist_export_text
    body = """\
(export
  (nets
    (net (name "GND") (code "1")
      (node (pin "1") (ref "R1")))
  )
)
"""
    pin_to_net = parse_netlist_export_text(body)
    assert pin_to_net == {("R1", "1"): "GND"}


def test_parse_netlist_export_text_handles_paren_in_quoted_name():
    """Net names can legitimately contain `()` (e.g. `unconnected-(R1-Pad1)`).
    A naive depth-counting scan that doesn't skip quoted strings
    would mis-count the close paren and truncate the net block early.
    """
    from sync_netlist import parse_netlist_export_text
    body = """\
(export
  (nets
    (net (code "1") (name "unconnected-(R1-Pad1)")
      (node (ref "R1") (pin "1")))
    (net (code "2") (name "GND")
      (node (ref "C1") (pin "2")))
  )
)
"""
    pin_to_net = parse_netlist_export_text(body)
    assert pin_to_net[("R1", "1")] == "unconnected-(R1-Pad1)"
    # Critical: the second net must still be parsed too, not lost to
    # depth-count corruption from the parens in the first net's name.
    assert pin_to_net[("C1", "2")] == "GND"


def test_parse_netlist_export_text_returns_empty_when_no_nets_section():
    from sync_netlist import parse_netlist_export_text
    body = "(export (version \"E\") (components))"
    assert parse_netlist_export_text(body) == {}


def test_existing_caller_still_uses_extracted_helper():
    """extract_netlist_via_kicad_cli must call parse_netlist_export_text
    so behavior stays unified.
    """
    import inspect
    from sync_netlist import extract_netlist_via_kicad_cli
    src = inspect.getsource(extract_netlist_via_kicad_cli)
    assert "parse_netlist_export_text" in src
