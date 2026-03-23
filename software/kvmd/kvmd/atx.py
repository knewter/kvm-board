"""ATX power control backend: abstract base and concrete implementations."""
import abc
import logging
import os

log = logging.getLogger("kvmd.atx")


class ATXBackend(abc.ABC):
    """Abstract base class for ATX power control."""

    @abc.abstractmethod
    async def power_short_press(self) -> None:
        """Simulate a short press of the power button (toggle power)."""

    @abc.abstractmethod
    async def power_long_press(self, duration: float = 5.0) -> None:
        """Simulate a long press of the power button (force off)."""

    @abc.abstractmethod
    async def reset_press(self) -> None:
        """Simulate a press of the reset button."""

    @abc.abstractmethod
    async def get_state(self) -> dict:
        """Return current LED state as a dict with power_led and hdd_led keys."""


class MockATXBackend(ATXBackend):
    """In-memory ATX backend for simulation and testing."""

    def __init__(self) -> None:
        self.power_led: bool = False
        self.hdd_led: bool = False
        self.power_short_press_count: int = 0
        self.power_long_press_count: int = 0
        self.reset_press_count: int = 0

    async def power_short_press(self) -> None:
        """Toggle power_led and increment short-press counter."""
        self.power_led = not self.power_led
        self.power_short_press_count += 1

    async def power_long_press(self, duration: float = 5.0) -> None:
        """Force power_led off and increment long-press counter."""
        self.power_led = False
        self.power_long_press_count += 1

    async def reset_press(self) -> None:
        """Increment reset-press counter."""
        self.reset_press_count += 1

    async def get_state(self) -> dict:
        """Return current LED state."""
        return {"power_led": self.power_led, "hdd_led": self.hdd_led}


class QemuATXBackend(ATXBackend):
    """ATX backend that controls a QEMU VM via QMP."""

    def __init__(self, qmp):
        self._qmp = qmp
        self._power_on = True  # QEMU VM starts powered on

    async def _is_running(self) -> bool:
        resp = await self._qmp._execute({"execute": "query-status"})
        return resp.get("return", {}).get("running", False)

    async def power_short_press(self) -> None:
        if await self._is_running():
            log.info("ATX: system_powerdown (short press — VM running)")
            await self._qmp._execute({"execute": "system_powerdown"})
        else:
            log.info("ATX: cont (short press — VM stopped, powering on)")
            await self._qmp._execute({"execute": "cont"})

    async def power_long_press(self, duration: float = 5.0) -> None:
        log.info("ATX: stop (force off)")
        await self._qmp._execute({"execute": "stop"})

    async def reset_press(self) -> None:
        running = await self._is_running()
        if not running:
            log.info("ATX: cont + system_reset (VM was stopped)")
            await self._qmp._execute({"execute": "cont"})
        log.info("ATX: system_reset")
        await self._qmp._execute({"execute": "system_reset"})

    async def get_state(self) -> dict:
        resp = await self._qmp._execute({"execute": "query-status"})
        running = resp.get("return", {}).get("running", False)
        self._power_on = running
        return {"power_led": running, "hdd_led": running}


class GPIOATXBackend(ATXBackend):
    """Real hardware ATX backend using sysfs GPIO."""

    def __init__(
        self,
        power_btn_pin: int,
        reset_btn_pin: int,
        power_led_pin: int,
        hdd_led_pin: int,
    ) -> None:
        self.power_btn_pin = power_btn_pin
        self.reset_btn_pin = reset_btn_pin
        self.power_led_pin = power_led_pin
        self.hdd_led_pin = hdd_led_pin

    def _gpio_path(self, pin: int) -> str:
        return f"/sys/class/gpio/gpio{pin}/value"

    def _read_led(self, pin: int) -> bool:
        path = self._gpio_path(pin)
        with open(path, "r") as f:
            return f.read().strip() == "1"

    def _pulse_pin(self, pin: int, duration: float) -> None:
        """Write 1, sleep duration, write 0 to pulse a GPIO output pin."""
        import time

        path = self._gpio_path(pin)
        with open(path, "w") as f:
            f.write("1\n")
        time.sleep(duration)
        with open(path, "w") as f:
            f.write("0\n")

    async def power_short_press(self) -> None:
        self._pulse_pin(self.power_btn_pin, 0.2)

    async def power_long_press(self, duration: float = 5.0) -> None:
        self._pulse_pin(self.power_btn_pin, duration)

    async def reset_press(self) -> None:
        self._pulse_pin(self.reset_btn_pin, 0.2)

    async def get_state(self) -> dict:
        return {
            "power_led": self._read_led(self.power_led_pin),
            "hdd_led": self._read_led(self.hdd_led_pin),
        }
