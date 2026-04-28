"""TDD: gen_schematics._extract_pin_positions must use sexpr parsing.

The current regex `(pin \\w+ \\w+ (at X Y …` followed by a search for
the next `(name "...")` is fragile — it assumes the pin's `(name ...)`
appears before any other nested `(name ...)` (e.g. an `effects`-bearing
text style nested inside an attribute), which happens to be true for
KiCad's stock library but is structurally an "order-dependent regex"
trap of the same family that bit get_footprints' (at ...) extractor.

The function reads from extract_symbol() — a real KiCad library file
side-effect — so we test the helper that takes the symbol text directly.
"""
from __future__ import annotations

import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))


SYMBOL_FIXTURE = """\
(symbol "Device:R"
  (pin_numbers (hide yes))
  (pin_names (offset 0))
  (exclude_from_sim no)
  (in_bom yes)
  (on_board yes)
  (property "Reference" "R" (at 2.032 0 90))
  (property "Value" "R" (at 0 0 90))
  (symbol "R_0_1"
    (rectangle (start -1.016 -2.54) (end 1.016 2.54))
  )
  (symbol "R_1_1"
    (pin passive line (at 0 3.81 270)
      (length 1.27)
      (name "~" (effects (font (size 1.27 1.27))))
      (number "1" (effects (font (size 1.27 1.27))))
    )
    (pin passive line (at 0 -3.81 90)
      (length 1.27)
      (name "~" (effects (font (size 1.27 1.27))))
      (number "2" (effects (font (size 1.27 1.27))))
    )
  )
)
"""


def test_extract_pins_from_sexpr_basic():
    from gen_schematics import _extract_pins_from_symbol_text
    pins = _extract_pins_from_symbol_text(SYMBOL_FIXTURE)
    # Both pins are named "~", so the dedup logic (current behavior) stores
    # them as a list of (x, y) tuples.
    assert "~" in pins
    coords = pins["~"]
    assert isinstance(coords, list) and len(coords) == 2
    assert (0.0, 3.81) in coords
    assert (0.0, -3.81) in coords


def test_extract_pins_distinct_names():
    body = """\
(symbol "Foo:Bar"
  (symbol "Bar_1_1"
    (pin input line (at 1 2 0)
      (length 1)
      (name "VCC" (effects (font (size 1 1))))
      (number "1" (effects (font (size 1 1))))
    )
    (pin input line (at 3 4 0)
      (length 1)
      (name "GND" (effects (font (size 1 1))))
      (number "2" (effects (font (size 1 1))))
    )
  )
)
"""
    from gen_schematics import _extract_pins_from_symbol_text
    pins = _extract_pins_from_symbol_text(body)
    assert pins["VCC"] == (1.0, 2.0)
    assert pins["GND"] == (3.0, 4.0)


def test_extract_pin_positions_routes_through_helper():
    """_extract_pin_positions is the public entry point — must delegate
    to the sexpr-based helper so behavior stays unified.
    """
    import inspect
    from gen_schematics import _extract_pin_positions
    src = inspect.getsource(_extract_pin_positions)
    assert "_extract_pins_from_symbol_text" in src
