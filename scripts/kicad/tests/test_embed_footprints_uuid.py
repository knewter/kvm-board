from __future__ import annotations

import re
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))

from embed_footprints import _rewrite_instance_uuids  # noqa: E402


TEMPLATE = """\
(footprint "D_SMA"
    (property "Reference" "D?" (uuid "11111111-1111-1111-1111-111111111111"))
    (pad "1" smd rect (uuid "22222222-2222-2222-2222-222222222222"))
)
"""


def _uuids(text: str) -> list[str]:
    return re.findall(r'\(uuid "([^"]+)"\)', text)


def test_rewrite_instance_uuids_are_unique_per_reference():
    d1 = _rewrite_instance_uuids(TEMPLATE, "D1")
    d2 = _rewrite_instance_uuids(TEMPLATE, "D2")

    assert _uuids(d1)
    assert _uuids(d2)
    assert set(_uuids(d1)).isdisjoint(_uuids(d2))


def test_rewrite_instance_uuids_is_deterministic():
    assert _rewrite_instance_uuids(TEMPLATE, "D1") == _rewrite_instance_uuids(TEMPLATE, "D1")
