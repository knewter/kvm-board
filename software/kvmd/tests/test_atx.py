"""Tests for the ATX backend using MockATXBackend."""
import sys
import os

import pytest

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), ".."))
from kvmd.atx import MockATXBackend


@pytest.mark.asyncio
async def test_power_on():
    """power_short_press toggles power_led from False to True."""
    atx = MockATXBackend()
    assert atx.power_led is False
    await atx.power_short_press()
    assert atx.power_led is True
    assert atx.power_short_press_count == 1


@pytest.mark.asyncio
async def test_reset():
    """reset_press increments reset_press_count."""
    atx = MockATXBackend()
    await atx.reset_press()
    await atx.reset_press()
    assert atx.reset_press_count == 2


@pytest.mark.asyncio
async def test_power_led_state():
    """get_state returns correct power_led and hdd_led values."""
    atx = MockATXBackend()
    state = await atx.get_state()
    assert state == {"power_led": False, "hdd_led": False}

    await atx.power_short_press()
    state = await atx.get_state()
    assert state["power_led"] is True
    assert state["hdd_led"] is False


@pytest.mark.asyncio
async def test_force_off():
    """power_long_press sets power_led to False regardless of current state."""
    atx = MockATXBackend()
    # Turn on first
    await atx.power_short_press()
    assert atx.power_led is True

    # Force off
    await atx.power_long_press()
    assert atx.power_led is False
    assert atx.power_long_press_count == 1

    state = await atx.get_state()
    assert state["power_led"] is False
