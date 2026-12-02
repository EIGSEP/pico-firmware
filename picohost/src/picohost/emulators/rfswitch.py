import math
import time

from .base import PicoEmulator


class RFSwitchEmulator(PicoEmulator):
    """Emulates src/rfswitch.c firmware.

    ``sw_state`` is an EEPROM path address (0 to ``NUM_PATHS``-1)
    driven onto the RF switch PCB's A0..A4 select lines; the byte
    burned at that address drives the physical switches. Addresses at
    or above ``NUM_PATHS`` hold 0xFF on the EEPROMs (every switch
    input closed, noise diode on) and are rejected, mirroring the
    firmware guard.

    Mirrors the firmware's settle-timer behavior: after a commanded
    state change, ``sw_state`` is reported as
    :attr:`SW_STATE_UNKNOWN` (-1) until ``settle_ms`` has elapsed, at
    which point the new commanded state becomes the reported state.
    Boot also starts in a transition so the very first reported state
    is UNKNOWN until settle.

    Passing ``settle_ms=0`` disables the transition entirely (instant
    settle, no boot transition). Tests that do not care about the
    transition path use this to keep behavior as-if settled.

    Status also carries volt_therm0/1/2, the raw averaged ADC voltages
    of the three PCB thermistors (conversion to temperature happens
    host-side), and ``ext_ns``, the level of the external noise source
    control GPIO (0 = OFF, the boot/failsafe level; 1 = ON), set with
    ``{"ext_ns": 0|1}`` independently of ``sw_state``.
    """

    SW_STATE_UNKNOWN = -1
    # Mirrors RFSWITCH_NUM_PATHS in src/rfswitch.h.
    NUM_PATHS = 16
    # Mirrors RFSWITCH_NUM_THERM in src/rfswitch.h.
    NUM_THERM = 3
    DEFAULT_SETTLE_MS = 20
    # 2.5 V over the 5.0 V / 10k-pullup divider inverts to R = 10k = R0,
    # i.e. exactly 25 C at the emulator's default, so tests read a clean
    # midpoint. (Was 1.65, chosen for a 3.3 V midpoint before the 5 V rail
    # was confirmed.)
    DEFAULT_THERM_VOLTS = 2.5
    # Mirrors RFSWITCH_EXT_NS_OFF / RFSWITCH_EXT_NS_ON in src/rfswitch.h.
    EXT_NS_OFF = 0
    EXT_NS_ON = 1

    def __init__(self, app_id=5, settle_ms=None, **kwargs):
        self.settle_ms = (
            self.DEFAULT_SETTLE_MS if settle_ms is None else settle_ms
        )
        super().__init__(app_id=app_id, **kwargs)

    def init(self):
        self.volt_therm = [self.DEFAULT_THERM_VOLTS] * self.NUM_THERM
        self.commanded_state = 0
        self.reported_state = 0
        self.ext_ns = self.EXT_NS_OFF
        if self.settle_ms > 0:
            self.in_transition = True
            self._transition_end = time.monotonic() + self.settle_ms / 1000.0
        else:
            self.in_transition = False
            self._transition_end = time.monotonic()

    def server(self, cmd):
        # Mirrors rfswitch_server: the ext_ns key is handled on its own,
        # exact 0/1 numbers only (bools are cJSON_True/False, rejected).
        ext = cmd.get("ext_ns")
        if (
            not isinstance(ext, bool)
            and isinstance(ext, (int, float))
            and ext in (0, 1)
        ):
            self.ext_ns = int(ext)
        if "sw_state" not in cmd:
            return
        raw = cmd["sw_state"]
        # cJSON_IsNumber matches only real JSON numbers; bools parse as
        # cJSON_True/cJSON_False and must be rejected here too.
        if isinstance(raw, bool) or not isinstance(raw, (int, float)):
            return
        if not math.isfinite(raw) or raw != int(raw):
            return
        new_state = int(raw)
        if new_state < 0 or new_state >= self.NUM_PATHS:
            return
        if new_state != self.commanded_state:
            self.commanded_state = new_state
            if self.settle_ms > 0:
                self._transition_end = (
                    time.monotonic() + self.settle_ms / 1000.0
                )
                self.in_transition = True
            else:
                self.reported_state = new_state

    def op(self):
        if self.in_transition and time.monotonic() >= self._transition_end:
            self.reported_state = self.commanded_state
            self.in_transition = False

    def get_status(self):
        sw_state = (
            self.SW_STATE_UNKNOWN
            if self.in_transition
            else self.reported_state
        )
        return {
            "sensor_name": "rfswitch",
            "status": "update",
            "app_id": self.app_id,
            "sw_state": sw_state,
            "volt_therm0": float(self.volt_therm[0]),
            "volt_therm1": float(self.volt_therm[1]),
            "volt_therm2": float(self.volt_therm[2]),
            "ext_ns": self.ext_ns,
        }
