"""Virtual transmitter: drive the robot over the link with the GX12's 16 channels.

The robot treats link control as a second RC source, so every arming rule,
switch-low rearm, stand-up trigger, standing-drive mapping and failsafe is the
same as with the radio (docs/LINK_PROTOCOL.md, "Control over the link").

    with VirtualTransmitter(link) as tx:      # streams safe frames at 50 Hz
        tx.take_control()                     # LOW frames first, then RcTake
        tx.arm()                              # both groups
        tx.stand_up()                         # SD (posture) or CH7 + CH11 tap (legacy)
        tx.mark(); tx.drive(0.1, 0.0); time.sleep(1); tx.drive(0, 0)
        tx.lower()
        tx.macro("twirl")                     # posture firmware: SW1-SW6 on CH3
    # exit (even by exception): frames stop, RcRelease, Disarm

Two firmware control schemes (HelloRsp capability POSTURE tells them apart):

- Posture (docs/RADIO_CONTROLS.md): CH9 (SA) arms both groups, CH10 (SD) is
  the stand/lay intent the robot carries out itself (hop, quick laydown, self-
  right, retries), CH3 carries the six macro buttons. `arm()` raises
  `master_arm`; `stand_up()` / `lower()` move `stand`; `macro()` presses one
  button. CH6/CH7/CH11 no longer start or lower anything.
- Legacy (robots before posture): CH9/CH10 arm the arm/drive groups, CH7
  selects balance and a CH11 tap stands up or lowers.

Firmware facts the helpers respect (src/main.cpp control task):
- CH11 (execute) held 3 s while the arms are disarmed enters calibration, so
  execute/marker are only ever pulsed, and any HIGH longer than
  `MAX_PULSE_S` is forced LOW by the sender thread.
- With CH7 (balance select) high, a single CH11 tap requests tip-up about
  500 ms later; a second tap within 500 ms force-engages. Execute rising edges
  are therefore spaced at least `MIN_TAP_SPACING_S` apart unless overridden.
- When not balancing, CH11/CH12 edges are arm jump/move triggers, so `mark()`
  uses the link `Marker` message (refused unless balancing) by default.
"""
from __future__ import annotations

import atexit
import logging
import threading
import time
import weakref
from typing import Any

from . import protocol as P
from .client import RobotLink
from .errors import ControlDenied, ControlRevoked, LinkError, LinkTimeout

log = logging.getLogger(__name__)

SWITCHES = ("drive_arm", "arms_arm", "execute", "arm_move_marker", "balance_select", "fast_select",
            "master_arm", "stand")
AXES = ("steering", "throttle", "arm_speed", "arm_nudge", "standing_throttle", "standing_steering")
# Posture firmware aliases (same channels as the legacy arm switches) and the
# macro-button channel, fixed in firmware (src/macros.h).
ALIASES = {"master_arm": "arms_arm", "stand": "drive_arm"}
MACRO_CHANNEL = 2           # 0-based: physical CH3
MACRO_BUTTONS = {"jump": 1, "flip": 2, "twirl": 3, "wave": 4, "wiggle": 5, "push_ups": 6}
MACRO_PRESS_S = 0.25        # held this long (the robot needs two 50 Hz ticks)
MACRO_IDLE_S = 0.6          # idle level before a press (the robot needs 0.5 s)
PULSED = ("execute", "arm_move_marker")
SWITCH_LOW, SWITCH_MID, SWITCH_HIGH = P.CRSF_MIN, P.CRSF_MID, P.CRSF_MAX
MAX_PULSE_S = 0.5
MIN_TAP_SPACING_S = 0.6
DEFAULT_CHANNEL_MAP = dict(zip(P.CHANNEL_SLOTS, (0, 1, 9, 8, 10, 11, 6, 4, 3, 5, 1, 0)))  # firmware defaults


def axis_raw(value: float) -> int:
    """[-1, 1] -> CRSF 172..1811 (mid 992), clamped."""
    v = max(-1.0, min(1.0, float(value)))
    return round(P.CRSF_MID + v * ((P.CRSF_MAX - P.CRSF_MID) if v >= 0 else (P.CRSF_MID - P.CRSF_MIN)))


def switch_raw(value: Any) -> int:
    """True/'high' -> 1811, False/None/'low' -> 172, 'mid' -> 992."""
    if isinstance(value, str):
        try:
            return {"low": SWITCH_LOW, "mid": SWITCH_MID, "high": SWITCH_HIGH}[value.lower()]
        except KeyError:
            raise ValueError(f"switch position must be low/mid/high, not {value!r}") from None
    return SWITCH_HIGH if value else SWITCH_LOW


def is_high(raw: int) -> bool:
    return (raw - P.CRSF_MID) / (P.CRSF_MAX - P.CRSF_MID) > 0.5


def macro_raw(button: int = 0) -> int:
    """CH3 value the GX12 model sends: idle -90 %, button k adds 4 * 2^(k-1) %."""
    pct = -90.0 + (4.0 * (1 << (button - 1)) if 1 <= button <= 6 else 0.0)
    return max(P.CRSF_MIN, min(P.CRSF_MAX, round(P.CRSF_MID + pct * 8.192)))


class VirtualTransmitter:
    """Background 50 Hz `RcFrame` sender with named controls and safe helpers.

    Controls use the channel map from the robot's HelloRsp. Defaults: every
    axis mid, every switch LOW. Leaving the context manager, `stop()`, or
    interpreter exit stops the frames and sends RcRelease + Disarm.
    """

    def __init__(self, link: RobotLink, *, rate_hz: float = 50.0, channel_map: dict[str, int] | None = None,
                 posture: bool | None = None):
        if not 20.0 <= rate_hz <= 100.0:
            raise ValueError("rate_hz must be 20-100 (the robot needs >= 20 Hz)")
        self.link = link
        self.period = 1.0 / rate_hz
        if channel_map is None:
            channel_map = link.hello.channels() if link.hello else dict(DEFAULT_CHANNEL_MAP)
        bad = {k: v for k, v in channel_map.items() if k not in P.CHANNEL_SLOTS or not 0 <= v < 16}
        if bad:
            raise ValueError(f"invalid channel map entries {bad}")
        self.channel_map = dict(channel_map)
        for alias, slot in ALIASES.items():
            self.channel_map[alias] = self.channel_map[slot]
        if posture is None:
            posture = bool(link.hello and link.hello.capabilities & P.Capability.POSTURE)
        self.posture = posture
        self._last_macro = 0.0
        self._lock = threading.Lock()
        self._channels = [P.CRSF_MID] * 16
        self._high_since: dict[int, float] = {}
        self._apply_safe()
        self._stop = threading.Event()
        self._thread: threading.Thread | None = None
        self._frames = threading.Condition()
        self.frames_sent = 0
        self.forced_low = 0
        self.error: BaseException | None = None
        self.in_control = False
        self.last_state: P.RcState | None = None
        self.revoked: P.RcState | None = None
        self._last_tap = 0.0
        self._closed = False
        link.rc_states.add_callback(self._on_rc_state)
        link.add_session_listener(self._on_session)
        ref = weakref.ref(self)
        self._atexit = lambda: (lambda tx: tx and tx.stop())(ref())
        atexit.register(self._atexit)

    # ------------------------------------------------------------------
    # channel state
    # ------------------------------------------------------------------
    def _apply_safe(self) -> None:
        for name in AXES:
            self._channels[self.channel_map[name]] = P.CRSF_MID
        for name in SWITCHES:
            self._channels[self.channel_map[name]] = SWITCH_LOW
        if self.posture:
            self._channels[MACRO_CHANNEL] = macro_raw(0)
        self._high_since.clear()

    def safe(self) -> None:
        """All axes mid, all switches LOW (disarms if the robot is following us)."""
        with self._lock:
            self._apply_safe()

    def set(self, **controls: Any) -> None:
        """Sets named controls: axes take -1..1, switches take bool or 'low'/'mid'/'high'.

        Controls sharing a channel (e.g. throttle / standing_throttle) follow
        the last write. Execute/marker HIGH is limited to MAX_PULSE_S; use pulse().
        """
        updates = {}
        for name, value in controls.items():
            if name in AXES:
                updates[self.channel_map[name]] = axis_raw(value)
            elif name in SWITCHES:
                updates[self.channel_map[name]] = switch_raw(value)
            else:
                raise KeyError(f"unknown control {name!r}; axes {AXES}, switches {SWITCHES}")
        now = time.monotonic()
        with self._lock:
            for ch, raw in updates.items():
                if is_high(raw) and not is_high(self._channels[ch]):
                    self._high_since[ch] = now
                elif not is_high(raw):
                    self._high_since.pop(ch, None)
                self._channels[ch] = raw

    def set_raw(self, channel: int, raw: int) -> None:
        """Sets one 0-based channel to a raw CRSF value (172-1811). For experiments only."""
        if not 0 <= channel < 16 or not P.CRSF_MIN <= raw <= P.CRSF_MAX:
            raise ValueError("channel 0-15, value 172-1811")
        with self._lock:
            self._channels[channel] = int(raw)

    def channels(self) -> list[int]:
        with self._lock:
            return list(self._channels)

    def get(self, name: str) -> int:
        return self.channels()[self.channel_map[name]]

    # ------------------------------------------------------------------
    # sender thread
    # ------------------------------------------------------------------
    @property
    def running(self) -> bool:
        return self._thread is not None and self._thread.is_alive()

    def start(self) -> "VirtualTransmitter":
        if self._closed:
            raise LinkError("transmitter already stopped; create a new one")
        if not self.running:
            self._stop.clear()
            self._thread = threading.Thread(target=self._run, name="hoplink-rc", daemon=True)
            self._thread.start()
        return self

    def _frame(self) -> list[int]:
        now = time.monotonic()
        with self._lock:
            pulsed = {self.channel_map[n] for n in PULSED}
            for ch in pulsed:
                since = self._high_since.get(ch)
                if since is not None and now - since > MAX_PULSE_S:
                    self._channels[ch] = SWITCH_LOW       # never hold execute (calibration entry)
                    self._high_since.pop(ch, None)
                    self.forced_low += 1
                    log.warning("forced channel %d LOW after %.1f s HIGH", ch + 1, MAX_PULSE_S)
            return list(self._channels)

    def _run(self) -> None:
        counter = 0
        next_at = time.monotonic()
        try:
            while not self._stop.is_set():
                if self.link.authenticated and self.link.ble_connected is not False:
                    self.link.send_rc_frame(self._frame(), counter)
                    counter = (counter + 1) & 0xFF
                    with self._frames:
                        self.frames_sent += 1
                        self._frames.notify_all()
                next_at += self.period
                delay = next_at - time.monotonic()
                if delay < -5 * self.period:   # stalled (GC, sleep): resynchronise, don't burst
                    next_at = time.monotonic()
                    delay = 0
                self._stop.wait(max(0.0, delay))
        except BaseException as exc:
            self.error = exc
            log.warning("virtual transmitter stopped: %s", exc)
        finally:
            with self._frames:
                self._frames.notify_all()

    def wait_frames(self, count: int = 3, timeout: float = 1.0) -> None:
        """Blocks until `count` more frames have been sent (so the robot saw the current state)."""
        deadline = time.monotonic() + timeout
        with self._frames:
            target = self.frames_sent + count
            while self.frames_sent < target:
                if not self.running:
                    raise LinkError(f"transmitter not running ({self.error or 'stopped'})")
                remaining = deadline - time.monotonic()
                if remaining <= 0:
                    raise LinkTimeout("transmitter frames not going out (link unauthenticated or disconnected?)")
                self._frames.wait(remaining)

    def stop(self, release: bool = True) -> None:
        """Stops sending entirely, then (unless release=False) sends RcRelease and Disarm.

        `release=False` only stops the frames, simulating a lost heartbeat:
        the robot fails safe after 300 ms and revokes control after 1 s (a
        balancing robot first lays itself down; the revoke waits for idle).
        `start()` resumes the frames.
        """
        if self._closed:
            return
        try:
            self._stop.set()
            if self._thread is not None and self._thread is not threading.current_thread():
                self._thread.join(timeout=2)
        finally:
            if release:
                self._closed = True
                usable = not self.link.conn.closed and self.link.ble_connected is not False
                try:
                    if usable and self.link.authenticated:
                        self.link.rc_release(timeout=1.0)
                except LinkError as exc:
                    log.warning("RcRelease failed: %s", exc)
                finally:
                    self.in_control = False
                    self.safe()
                    if usable:
                        try:
                            self.link.disarm(timeout=1.0)
                        except LinkError as exc:
                            log.warning("Disarm after stop failed: %s", exc)
                    self._detach()

    def _detach(self) -> None:
        self.link.rc_states.remove_callback(self._on_rc_state)
        self.link.remove_session_listener(self._on_session)
        try:
            atexit.unregister(self._atexit)
        except Exception:
            pass

    def __enter__(self) -> "VirtualTransmitter":
        return self.start()

    def __exit__(self, *exc: object) -> None:
        self.stop()

    # ------------------------------------------------------------------
    # arbitration
    # ------------------------------------------------------------------
    def _lose_control(self, state: P.RcState) -> None:
        was = self.in_control
        self.in_control = False
        self.revoked = state
        with self._lock:
            self._apply_safe()     # a later take must start from LOW switches anyway
        if was:
            try:
                why = P.RcReason(state.reason).name.lower()
            except ValueError:
                why = str(state.reason)
            log.warning("link control lost: %s", why)

    def _on_rc_state(self, state: P.RcState) -> None:
        self.last_state = state
        if state.source == P.RcSource.LINK and state.reason == P.RcReason.GRANTED:
            self.in_control = True
            self.revoked = None
        elif state.source == P.RcSource.RADIO and self.in_control:
            if state.reason == P.RcReason.RELEASED:   # our own RcRelease
                self.in_control = False
            else:
                self._lose_control(state)

    def _on_session(self, kind: str, event: dict) -> None:
        if kind in ("disconnected", "_closed") and self.in_control:
            self._lose_control(P.RcState(P.RcSource.RADIO, P.RcReason.REVOKED_DISCONNECT))

    def take_control(self, timeout: float = 2.0, *, lower_switches: bool = True) -> P.RcState:
        """Streams LOW switches, sends RcTake and waits for the verdict.

        Raises ControlDenied (with `.reason_name`, e.g. 'denied_radio_armed')
        unless the robot grants control. `lower_switches=False` keeps the
        current channel state (only useful to test denial).
        """
        self.link.require_auth()
        if lower_switches:
            self.safe()
        self.start()
        self.wait_frames(3)
        state = self.link.rc_take(timeout)
        self.last_state = state
        if state.source == P.RcSource.LINK and state.reason == P.RcReason.GRANTED:
            self.in_control = True
            self.revoked = None
            return state
        raise ControlDenied(state.reason)

    def release(self, timeout: float = 2.0) -> P.RcState:
        """Switches LOW, then RcRelease (robot disarms and returns to the radio). Keeps streaming."""
        self.safe()
        if self.running:
            self.wait_frames(2)
        state = self.link.rc_release(timeout)
        self.in_control = False
        return state

    def require_control(self) -> None:
        if self.error is not None:
            raise LinkError(f"transmitter thread failed: {self.error}")
        if not self.in_control:
            if self.revoked is not None:
                raise ControlRevoked(self.revoked.reason)
            raise ControlDenied(P.RcReason.NONE, "take_control() first")

    # ------------------------------------------------------------------
    # high-level helpers
    # ------------------------------------------------------------------
    def pulse(self, control: str = "execute", seconds: float = 0.2, *, allow_double_tap: bool = False) -> None:
        """One HIGH pulse on execute or arm_move_marker (capped at MAX_PULSE_S)."""
        if control not in PULSED:
            raise ValueError(f"pulse() supports {PULSED}")
        self.require_control()
        seconds = max(2.5 * self.period, min(float(seconds), MAX_PULSE_S - 0.1))
        if control == "execute" and not allow_double_tap:
            wait = self._last_tap + MIN_TAP_SPACING_S - time.monotonic()
            if wait > 0:
                time.sleep(wait)
        try:
            self.set(**{control: True})
            if control == "execute":
                self._last_tap = time.monotonic()
            time.sleep(seconds)
        finally:
            self.set(**{control: False})
        self.wait_frames(2)

    def _wait(self, predicate, timeout: float, what: str) -> P.Status:
        deadline = time.monotonic() + timeout
        while True:
            self.require_control()
            status = self.link.status()
            if predicate(status):
                return status
            if time.monotonic() >= deadline:
                d = status.to_dict()
                raise LinkTimeout(f"timed out waiting for {what}: state={d['balance_state_name']} "
                                  f"flags={d['flag_names']} end_reason={status.end_reason!r}")
            time.sleep(0.05)

    def arm(self, drive: bool = True, arms: bool = True, timeout: float = 5.0) -> P.Status:
        """LOW (rearm), then HIGH on the requested arm switches; waits until armed.

        Posture firmware has one master switch: any request arms both groups
        (SD stays LOW, so nothing stands up).
        """
        self.require_control()
        self.set(drive_arm=False, arms_arm=False)
        self.wait_frames(3)
        if self.posture:
            if not (drive and arms):
                log.warning("posture firmware: SA (master) arms both groups")
            drive = arms = True
            self.set(master_arm=True)
        else:
            self.set(drive_arm=drive, arms_arm=arms)

        def armed(s: P.Status) -> bool:
            return ((not drive or s.has(P.StatusFlag.DRIVE_ARMED)) and (not arms or s.has(P.StatusFlag.ARM_ARMED))
                    and not s.has(P.StatusFlag.ARMING))
        return self._wait(armed, timeout, "arming")

    def disarm(self, timeout: float = 3.0) -> P.Status:
        """Arm switches LOW (control kept); falls back to the link Disarm if that does not work."""
        self.set(drive_arm=False, arms_arm=False, execute=False, arm_move_marker=False)
        disarmed = lambda s: not s.flags & (P.StatusFlag.DRIVE_ARMED | P.StatusFlag.ARM_ARMED | P.StatusFlag.ARMING)
        try:
            self.wait_frames(2)
            return self._wait(disarmed, timeout, "disarm")
        except LinkError:
            self.link.disarm()
            return self.link.wait_status(disarmed, timeout, what="disarm")

    def stand_up(self, fast: bool = False, timeout: float | None = None, *, retry: bool = False) -> P.Status:
        """Stands the robot up and waits for 'balancing'.

        Posture: SD (stand) HIGH; the robot hops (fast stand-up) by itself. With
        retry=False the first failed attempt lowers SD again (no automatic
        retries) and raises LinkError; retry=True lets the robot recover and try
        again (bounded on the robot). Legacy: balance select HIGH (+ fast
        select), one execute tap. Raises LinkError with the robot's end reason
        if the run ends instead.
        """
        self.require_control()
        if self.posture:
            return self._stand_posture(timeout or (30.0 if retry else 10.0), retry)
        timeout = timeout or 8.0
        status = self.link.status()
        if not (status.has(P.StatusFlag.DRIVE_ARMED) and status.has(P.StatusFlag.ARM_ARMED)):
            raise ControlDenied(P.RcReason.NONE, "arm both groups before stand_up()")
        if status.balance_state != 0:
            raise ControlDenied(P.RcReason.NONE, f"balance is already {status.state_name or status.balance_state}")
        self.set(balance_select=True, fast_select=fast)
        self.wait_frames(3)
        self.pulse("execute")
        seen_active = False

        def standing(s: P.Status) -> bool:
            nonlocal seen_active
            if s.balance_state or s.has(P.StatusFlag.BALANCE_ACTIVE):
                seen_active = True
            elif seen_active:
                raise LinkError(f"stand-up ended: {s.end_reason or 'unknown reason'}")
            return s.balance_state == 2
        return self._wait(standing, timeout, "balancing")

    def _stand_posture(self, timeout: float, retry: bool) -> P.Status:
        status = self.link.status()
        if not (status.has(P.StatusFlag.DRIVE_ARMED) and status.has(P.StatusFlag.ARM_ARMED)):
            raise ControlDenied(P.RcReason.NONE, "arm both groups before stand_up()")
        if status.balance_state == 2:
            return status
        self.drive(0.0, 0.0)
        self.set(stand=False)
        self.wait_frames(3)
        self.set(stand=True)
        seen_active = False

        def standing(s: P.Status) -> bool:
            nonlocal seen_active
            if s.balance_state or s.has(P.StatusFlag.BALANCE_ACTIVE):
                seen_active = True
            if s.posture_name == "gave_up":
                self.set(stand=False)
                raise LinkError(f"stand-up gave up: {s.end_reason or 'see the radio screen'}")
            if not retry and seen_active and not s.balance_state:
                self.set(stand=False)
                raise LinkError(f"stand-up ended: {s.end_reason or 'unknown reason'}")
            return s.balance_state == 2 and s.posture_name in ("balancing", "macro")
        try:
            return self._wait(standing, timeout, "balancing")
        except LinkTimeout:
            self.set(stand=False)
            raise

    def lower(self, timeout: float = 8.0) -> P.Status:
        """Supported stand-down (posture: SD LOW, always the quick laydown;
        legacy: one execute tap while balancing); waits for idle."""
        self.require_control()
        status = self.link.status()
        if status.balance_state != 2:
            raise ControlDenied(P.RcReason.NONE, "lower() needs the robot balancing")
        self.drive(0.0, 0.0)
        if self.posture:
            self.set(stand=False)
            return self._wait(lambda s: s.balance_state == 0 and not s.has(P.StatusFlag.BALANCE_ACTIVE)
                              and s.posture_name not in ("laying_down",), timeout, "lowered/idle")
        self.pulse("execute")
        result = self._wait(lambda s: s.balance_state == 0 and not s.has(P.StatusFlag.BALANCE_ACTIVE),
                            timeout, "lowered/idle")
        self.set(balance_select=False, fast_select=False)
        return result

    def macro(self, name: str, *, wait: bool = True, timeout: float = 60.0) -> P.Status:
        """Presses one GX12 macro button (posture firmware); optionally waits for it to finish.

        Names: jump, flip, twirl, wave, wiggle, push_ups (src/macros.h). The
        robot checks the preconditions (flat with SD off, or balancing) and
        refuses otherwise: raises ControlDenied if it never starts.
        """
        self.require_control()
        if not self.posture:
            raise ControlDenied(P.RcReason.NONE, "this robot firmware has no macro buttons")
        button = MACRO_BUTTONS.get(name.lower().replace("-", "_"))
        if button is None:
            raise ValueError(f"unknown macro {name!r}; one of {sorted(MACRO_BUTTONS)}")
        wait_idle = self._last_macro + MACRO_PRESS_S + MACRO_IDLE_S - time.monotonic()
        if wait_idle > 0:
            time.sleep(wait_idle)
        before = self.link.status()
        with self._lock:
            self._channels[MACRO_CHANNEL] = macro_raw(button)
        try:
            time.sleep(MACRO_PRESS_S)
        finally:
            with self._lock:
                self._channels[MACRO_CHANNEL] = macro_raw(0)
            self._last_macro = time.monotonic()
        self.wait_frames(2)
        if not wait:
            return self.link.status()
        busy = ("macro", "flipping", "self_righting")
        started = before.posture_name in busy

        def begun(s: P.Status) -> bool:
            return s.posture_name in busy or s.macro_name != "none"
        try:
            status = self._wait(begun, 0.6, f"macro {name}")
        except LinkTimeout:
            if not started:
                raise ControlDenied(P.RcReason.NONE, f"macro {name} refused by the robot "
                                    f"(posture {self.link.status().posture_name})") from None
            status = self.link.status()
        return self._wait(lambda s: s.posture_name not in busy + ("settling",), timeout, f"macro {name} to finish")

    def drive(self, throttle: float, steering: float = 0.0) -> None:
        """Sets throttle/steering (clamped to [-1, 1]) for ground and standing drive."""
        t, s = max(-1.0, min(1.0, float(throttle))), max(-1.0, min(1.0, float(steering)))
        self.set(throttle=t, steering=s, standing_throttle=t, standing_steering=s)

    def mark(self, method: str = "link") -> P.Result | None:
        """Numbered event marker while balancing.

        'link' sends the `Marker` message (refused unless balancing); 'channel'
        pulses CH12 like the radio, after checking the robot is balancing
        (CH12 moves the arms when not balancing).
        """
        self.require_control()
        if method == "link":
            return self.link.marker()
        if method != "channel":
            raise ValueError("method is 'link' or 'channel'")
        if self.link.status().balance_state == 0:
            raise ControlDenied(P.RcReason.NONE, "CH12 is an arm-move trigger unless balancing")
        self.pulse("arm_move_marker", 0.1)
        return None
