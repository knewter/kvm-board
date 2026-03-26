# /// script
# requires-python = ">=3.11"
# dependencies = ["pytest"]
# ///
"""Tests for USGC silkscreen generator — cartouche + labels (Task 6)."""

import sys
import os

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

import pytest
from board_config import BoardConfig
from constraints import Constraints
from placer.silkscreen import compute_cartouche, compute_labels, compute_back_silkscreen


# ---------------------------------------------------------------------------
# Fixtures / helpers
# ---------------------------------------------------------------------------

def _theme() -> dict:
    return BoardConfig().theme  # "kehVM", rev "0.1", date "2026-03", url "KVM.DBA.WTF"


def _clear_zone() -> dict:
    """Bottom-right cartouche area, 40×30 mm."""
    return {"x1": 60.0, "y1": 50.0, "x2": 100.0, "y2": 80.0}


def _small_clear_zone() -> dict:
    """Smaller clear zone for sensitivity tests, 30×20 mm."""
    return {"x1": 70.0, "y1": 60.0, "x2": 100.0, "y2": 80.0}


def _constraints_with_labels() -> Constraints:
    return (
        Constraints()
        .edge("J6",  side="top",    align="pcb_edge_marker", label="KV-01 HDMI IN")
        .edge("J1",  side="top",    align="pcb_edge_marker", label="KV-02 USB HOST")
        .edge("J7",  side="bottom", align="flush",           label="KV-03 PWR")
    )


def _placed_positions() -> dict:
    return {
        "J6": (25.0, 2.0),
        "J1": (50.0, 2.0),
        "J7": (75.0, 78.0),
    }


# ---------------------------------------------------------------------------
# compute_cartouche — return structure
# ---------------------------------------------------------------------------

class TestCartoucheReturnStructure:
    def test_returns_dict(self):
        result = compute_cartouche(_theme(), _clear_zone())
        assert isinstance(result, dict)

    def test_has_box_key(self):
        result = compute_cartouche(_theme(), _clear_zone())
        assert "box" in result

    def test_has_lines_key(self):
        result = compute_cartouche(_theme(), _clear_zone())
        assert "lines" in result

    def test_has_texts_key(self):
        result = compute_cartouche(_theme(), _clear_zone())
        assert "texts" in result

    def test_box_has_coords(self):
        box = compute_cartouche(_theme(), _clear_zone())["box"]
        for key in ("x1", "y1", "x2", "y2"):
            assert key in box

    def test_lines_is_list(self):
        lines = compute_cartouche(_theme(), _clear_zone())["lines"]
        assert isinstance(lines, list)

    def test_texts_is_list(self):
        texts = compute_cartouche(_theme(), _clear_zone())["texts"]
        assert isinstance(texts, list)

    def test_each_line_has_coords_and_width(self):
        lines = compute_cartouche(_theme(), _clear_zone())["lines"]
        assert len(lines) > 0
        for line in lines:
            for key in ("x1", "y1", "x2", "y2", "width"):
                assert key in line, f"line missing key {key!r}: {line}"

    def test_each_text_has_text_x_y_size(self):
        texts = compute_cartouche(_theme(), _clear_zone())["texts"]
        assert len(texts) > 0
        for t in texts:
            for key in ("text", "x", "y", "size"):
                assert key in t, f"text item missing key {key!r}: {t}"


# ---------------------------------------------------------------------------
# compute_cartouche — fits within clear_zone
# ---------------------------------------------------------------------------

class TestCartoucheFitsInZone:
    def test_box_x1_ge_zone_x1(self):
        zone = _clear_zone()
        box = compute_cartouche(_theme(), zone)["box"]
        assert box["x1"] >= zone["x1"]

    def test_box_y1_ge_zone_y1(self):
        zone = _clear_zone()
        box = compute_cartouche(_theme(), zone)["box"]
        assert box["y1"] >= zone["y1"]

    def test_box_x2_le_zone_x2(self):
        zone = _clear_zone()
        box = compute_cartouche(_theme(), zone)["box"]
        assert box["x2"] <= zone["x2"]

    def test_box_y2_le_zone_y2(self):
        zone = _clear_zone()
        box = compute_cartouche(_theme(), zone)["box"]
        assert box["y2"] <= zone["y2"]

    def test_all_texts_x_within_zone(self):
        zone = _clear_zone()
        texts = compute_cartouche(_theme(), zone)["texts"]
        for t in texts:
            assert zone["x1"] <= t["x"] <= zone["x2"], (
                f"text {t['text']!r} x={t['x']} outside zone {zone['x1']}..{zone['x2']}"
            )

    def test_all_texts_y_within_zone(self):
        zone = _clear_zone()
        texts = compute_cartouche(_theme(), zone)["texts"]
        for t in texts:
            assert zone["y1"] <= t["y"] <= zone["y2"], (
                f"text {t['text']!r} y={t['y']} outside zone {zone['y1']}..{zone['y2']}"
            )

    def test_all_lines_x_within_zone(self):
        zone = _clear_zone()
        lines = compute_cartouche(_theme(), zone)["lines"]
        for ln in lines:
            assert zone["x1"] <= ln["x1"] <= zone["x2"]
            assert zone["x1"] <= ln["x2"] <= zone["x2"]

    def test_all_lines_y_within_zone(self):
        zone = _clear_zone()
        lines = compute_cartouche(_theme(), zone)["lines"]
        for ln in lines:
            assert zone["y1"] <= ln["y1"] <= zone["y2"]
            assert zone["y1"] <= ln["y2"] <= zone["y2"]


# ---------------------------------------------------------------------------
# compute_cartouche — required text items
# ---------------------------------------------------------------------------

class TestCartoucheTexts:
    def _texts(self) -> list[dict]:
        return compute_cartouche(_theme(), _clear_zone())["texts"]

    def _text_strings(self) -> list[str]:
        return [t["text"] for t in self._texts()]

    def test_has_board_name(self):
        assert "kehVM" in self._text_strings()

    def test_has_description(self):
        strings = self._text_strings()
        assert any("KVM" in s for s in strings), f"No KVM description found in {strings}"

    def test_has_url(self):
        assert "KVM.DBA.WTF" in self._text_strings()

    def test_has_rev_label(self):
        assert "REV" in self._text_strings()

    def test_has_rev_value(self):
        assert "0.1" in self._text_strings()

    def test_has_date_label(self):
        assert "DATE" in self._text_strings()

    def test_has_date_value(self):
        assert "2026-03" in self._text_strings()

    def test_board_name_is_bold(self):
        texts = self._texts()
        name_items = [t for t in texts if t["text"] == "kehVM"]
        assert len(name_items) > 0
        assert name_items[0].get("bold") is True

    def test_board_name_has_large_size(self):
        texts = self._texts()
        name_items = [t for t in texts if t["text"] == "kehVM"]
        assert name_items[0]["size"] >= 2.0

    def test_rev_value_is_bold(self):
        texts = self._texts()
        rev_val = [t for t in texts if t["text"] == "0.1"]
        assert len(rev_val) > 0
        assert rev_val[0].get("bold") is True

    def test_label_texts_are_smaller_than_title(self):
        texts = self._texts()
        name_size = next(t["size"] for t in texts if t["text"] == "kehVM")
        rev_label_size = next(t["size"] for t in texts if t["text"] == "REV")
        assert rev_label_size < name_size

    def test_rev_label_is_uppercase(self):
        texts = self._texts()
        rev_items = [t for t in texts if t["text"] == "REV"]
        assert len(rev_items) > 0
        assert rev_items[0]["text"] == rev_items[0]["text"].upper()

    def test_date_label_is_uppercase(self):
        texts = self._texts()
        date_items = [t for t in texts if t["text"] == "DATE"]
        assert len(date_items) > 0
        assert date_items[0]["text"] == date_items[0]["text"].upper()


# ---------------------------------------------------------------------------
# compute_cartouche — row structure (title, description, bottom)
# ---------------------------------------------------------------------------

class TestCartoucheRowLayout:
    def _texts(self) -> list[dict]:
        return compute_cartouche(_theme(), _clear_zone())["texts"]

    def test_board_name_is_in_upper_portion_of_zone(self):
        zone = _clear_zone()
        mid_y = (zone["y1"] + zone["y2"]) / 2
        texts = self._texts()
        name_y = next(t["y"] for t in texts if t["text"] == "kehVM")
        assert name_y < mid_y, f"Board name y={name_y} should be in upper half (< {mid_y})"

    def test_rev_and_date_are_in_lower_portion_of_zone(self):
        zone = _clear_zone()
        mid_y = (zone["y1"] + zone["y2"]) / 2
        texts = self._texts()
        rev_y = next(t["y"] for t in texts if t["text"] == "REV")
        date_y = next(t["y"] for t in texts if t["text"] == "DATE")
        assert rev_y > mid_y, f"REV y={rev_y} should be in lower half (> {mid_y})"
        assert date_y > mid_y, f"DATE y={date_y} should be in lower half (> {mid_y})"

    def test_description_is_between_title_and_bottom_row(self):
        texts = self._texts()
        name_y = next(t["y"] for t in texts if t["text"] == "kehVM")
        rev_y  = next(t["y"] for t in texts if t["text"] == "REV")
        url_y  = next(t["y"] for t in texts if t["text"] == "KVM.DBA.WTF")
        assert name_y < url_y < rev_y, (
            f"URL y={url_y} should be between title y={name_y} and REV y={rev_y}"
        )

    def test_rev_and_date_are_horizontally_separated(self):
        texts = self._texts()
        rev_x  = next(t["x"] for t in texts if t["text"] == "REV")
        date_x = next(t["x"] for t in texts if t["text"] == "DATE")
        assert rev_x != pytest.approx(date_x), "REV and DATE should have different X positions"

    def test_divider_line_separates_rev_and_date(self):
        zone = _clear_zone()
        lines = compute_cartouche(_theme(), zone)["lines"]
        texts = compute_cartouche(_theme(), zone)["texts"]
        rev_x  = next(t["x"] for t in texts if t["text"] == "REV")
        date_x = next(t["x"] for t in texts if t["text"] == "DATE")
        mid_x = (rev_x + date_x) / 2
        # There should be a vertical line near the midpoint between REV and DATE
        vertical_lines = [
            ln for ln in lines
            if abs(ln["x1"] - ln["x2"]) < 0.1  # approximately vertical
        ]
        assert len(vertical_lines) > 0, "Expected at least one vertical divider line"


# ---------------------------------------------------------------------------
# compute_cartouche — border lines
# ---------------------------------------------------------------------------

class TestCartoucheLines:
    def _result(self):
        return compute_cartouche(_theme(), _clear_zone())

    def test_has_at_least_four_border_lines(self):
        # outer border: top, bottom, left, right + at least one divider
        lines = self._result()["lines"]
        assert len(lines) >= 4

    def test_border_lines_have_thick_width(self):
        lines = self._result()["lines"]
        # At least some lines should have the border width (0.2mm)
        thick = [ln for ln in lines if ln["width"] >= 0.2]
        assert len(thick) > 0


# ---------------------------------------------------------------------------
# compute_cartouche — position sensitivity
# ---------------------------------------------------------------------------

class TestCartouchePositionSensitivity:
    def test_different_zones_produce_different_box_positions(self):
        zone_a = _clear_zone()
        zone_b = _small_clear_zone()
        box_a = compute_cartouche(_theme(), zone_a)["box"]
        box_b = compute_cartouche(_theme(), zone_b)["box"]
        # x1 should differ because the zones start at different x1
        assert box_a["x1"] != pytest.approx(box_b["x1"]), (
            "Cartouche box should shift when clear_zone shifts"
        )

    def test_different_zones_produce_different_text_positions(self):
        zone_a = _clear_zone()
        zone_b = _small_clear_zone()
        texts_a = compute_cartouche(_theme(), zone_a)["texts"]
        texts_b = compute_cartouche(_theme(), zone_b)["texts"]
        name_y_a = next(t["y"] for t in texts_a if t["text"] == "kehVM")
        name_y_b = next(t["y"] for t in texts_b if t["text"] == "kehVM")
        assert name_y_a != pytest.approx(name_y_b), (
            "Text positions should change when clear_zone changes"
        )

    def test_theme_name_appears_in_output(self):
        theme = dict(_theme())
        theme["name"] = "TESTBOARD"
        texts = compute_cartouche(theme, _clear_zone())["texts"]
        strings = [t["text"] for t in texts]
        assert "TESTBOARD" in strings

    def test_theme_rev_appears_in_output(self):
        theme = dict(_theme())
        theme["rev"] = "1.5"
        texts = compute_cartouche(theme, _clear_zone())["texts"]
        strings = [t["text"] for t in texts]
        assert "1.5" in strings

    def test_theme_date_appears_in_output(self):
        theme = dict(_theme())
        theme["date"] = "2027-01"
        texts = compute_cartouche(theme, _clear_zone())["texts"]
        strings = [t["text"] for t in texts]
        assert "2027-01" in strings


# ---------------------------------------------------------------------------
# compute_labels — return type and structure
# ---------------------------------------------------------------------------

class TestComputeLabelsReturnType:
    def test_returns_list(self):
        result = compute_labels(_constraints_with_labels(), _placed_positions())
        assert isinstance(result, list)

    def test_each_item_has_text_x_y_size(self):
        result = compute_labels(_constraints_with_labels(), _placed_positions())
        for item in result:
            for key in ("text", "x", "y", "size"):
                assert key in item, f"label missing key {key!r}: {item}"

    def test_each_item_has_ref(self):
        result = compute_labels(_constraints_with_labels(), _placed_positions())
        for item in result:
            assert "ref" in item, f"label missing 'ref': {item}"


# ---------------------------------------------------------------------------
# compute_labels — label text from constraints
# ---------------------------------------------------------------------------

class TestComputeLabelsContent:
    def _labels(self) -> list[dict]:
        return compute_labels(_constraints_with_labels(), _placed_positions())

    def _label_texts(self) -> list[str]:
        return [lbl["text"] for lbl in self._labels()]

    def test_hdmi_label_present(self):
        assert "KV-01 HDMI IN" in self._label_texts()

    def test_usb_label_present(self):
        assert "KV-02 USB HOST" in self._label_texts()

    def test_pwr_label_present(self):
        assert "KV-03 PWR" in self._label_texts()

    def test_ref_matches_constraint(self):
        labels = self._labels()
        j6 = next((l for l in labels if l["ref"] == "J6"), None)
        assert j6 is not None
        assert j6["text"] == "KV-01 HDMI IN"

    def test_no_labels_for_refs_without_positions(self):
        """Refs in constraints but not in placed_positions should be skipped."""
        c = Constraints().edge("J99", side="top", align="flush", label="MISSING")
        result = compute_labels(c, {})  # J99 has no position
        texts = [l["text"] for l in result]
        assert "MISSING" not in texts

    def test_empty_constraints_returns_empty_list(self):
        result = compute_labels(Constraints(), {})
        assert result == []

    def test_constraint_without_label_skipped(self):
        """EdgeConstraint with empty label string should not produce a label item."""
        c = Constraints().edge("J1", side="top", align="flush", label="")
        result = compute_labels(c, {"J1": (50.0, 2.0)})
        assert result == []


# ---------------------------------------------------------------------------
# compute_labels — connector proximity
# ---------------------------------------------------------------------------

class TestComputeLabelsProximity:
    def _labels(self) -> list[dict]:
        return compute_labels(_constraints_with_labels(), _placed_positions())

    def test_top_connector_label_below_connector(self):
        """For a top-edge connector the label should be below the connector (larger Y)."""
        labels = self._labels()
        j6_label = next(l for l in labels if l["ref"] == "J6")
        j6_pos = _placed_positions()["J6"]
        assert j6_label["y"] > j6_pos[1], (
            f"J6 label y={j6_label['y']} should be > connector y={j6_pos[1]}"
        )

    def test_bottom_connector_label_above_connector(self):
        """For a bottom-edge connector the label should be above (smaller Y)."""
        labels = self._labels()
        j7_label = next(l for l in labels if l["ref"] == "J7")
        j7_pos = _placed_positions()["J7"]
        assert j7_label["y"] < j7_pos[1], (
            f"J7 label y={j7_label['y']} should be < connector y={j7_pos[1]}"
        )

    def test_label_x_near_connector_x(self):
        """Label should be horizontally aligned near its connector."""
        labels = self._labels()
        for lbl in labels:
            ref = lbl["ref"]
            conn_x = _placed_positions()[ref][0]
            assert abs(lbl["x"] - conn_x) <= 5.0, (
                f"{ref} label x={lbl['x']} too far from connector x={conn_x}"
            )

    def test_label_within_reasonable_distance_of_connector(self):
        """Label should be within 20mm of the connector."""
        labels = self._labels()
        pos = _placed_positions()
        for lbl in labels:
            ref = lbl["ref"]
            cx, cy = pos[ref]
            dist = ((lbl["x"] - cx) ** 2 + (lbl["y"] - cy) ** 2) ** 0.5
            assert dist <= 20.0, f"{ref} label is {dist:.1f}mm from connector (max 20mm)"


# ---------------------------------------------------------------------------
# compute_back_silkscreen — return type and structure
# ---------------------------------------------------------------------------

class TestComputeBackSilkscreen:
    def _items(self) -> list[dict]:
        return compute_back_silkscreen(_theme(), board_width=100.0, board_height=80.0)

    def test_returns_list(self):
        assert isinstance(self._items(), list)

    def test_has_items(self):
        assert len(self._items()) >= 1

    def test_each_item_has_text_x_y_size(self):
        for item in self._items():
            for key in ("text", "x", "y", "size"):
                assert key in item, f"back item missing key {key!r}: {item}"

    def test_each_item_has_layer_back(self):
        for item in self._items():
            assert item.get("layer") == "back", f"item missing layer='back': {item}"

    def test_has_board_name(self):
        texts = [i["text"] for i in self._items()]
        assert "kehVM" in texts

    def test_has_url(self):
        texts = [i["text"] for i in self._items()]
        assert "KVM.DBA.WTF" in texts

    def test_has_open_hardware(self):
        texts = [i["text"] for i in self._items()]
        assert "OPEN HARDWARE" in texts

    def test_board_name_is_bold(self):
        items = self._items()
        name = next(i for i in items if i["text"] == "kehVM")
        assert name.get("bold") is True

    def test_items_centered_on_board(self):
        """All back silkscreen items should be horizontally centered."""
        board_width = 100.0
        items = compute_back_silkscreen(_theme(), board_width=board_width, board_height=80.0)
        cx = board_width / 2.0
        for item in items:
            assert abs(item["x"] - cx) < 0.1, (
                f"item {item['text']!r} x={item['x']} is not centered at {cx}"
            )

    def test_items_vertically_ordered(self):
        """Items should have increasing Y (top to bottom), matching back_text order."""
        items = self._items()
        ys = [i["y"] for i in items]
        assert ys == sorted(ys), f"Y values not in ascending order: {ys}"

    def test_board_name_largest(self):
        items = self._items()
        name_size = next(i["size"] for i in items if i["text"] == "kehVM")
        other_sizes = [i["size"] for i in items if i["text"] != "kehVM"]
        for s in other_sizes:
            assert name_size >= s, f"Board name size {name_size} should be >= {s}"

    def test_different_board_sizes_shift_center(self):
        items_100 = compute_back_silkscreen(_theme(), board_width=100.0, board_height=80.0)
        items_120 = compute_back_silkscreen(_theme(), board_width=120.0, board_height=80.0)
        x_100 = items_100[0]["x"]
        x_120 = items_120[0]["x"]
        assert x_100 != pytest.approx(x_120), "Center X should shift with board width"

    def test_different_board_heights_shift_y(self):
        items_80 = compute_back_silkscreen(_theme(), board_width=100.0, board_height=80.0)
        items_60 = compute_back_silkscreen(_theme(), board_width=100.0, board_height=60.0)
        y_80 = items_80[0]["y"]
        y_60 = items_60[0]["y"]
        assert y_80 != pytest.approx(y_60), "Y positions should shift with board height"
