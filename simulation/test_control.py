"""Unit and regression tests for Hearthmate vent position control algorithms:
  - airvent.py: single-turn unambiguous decoding, multi-turn shortest-path wraparound & recovery
  - vent_mover.py: StepMover chunking, final-chunk overshoot, stall/jam abort
  - vent_closer.py: LinearVentFunction edge cases, Closing stall abort, Closed enter/resume/reopen
  - thermal_camera.py: hotspot_temperature top-K mean vs exact sort
  - temperature_target.py: NaN/range rejection, stale_fallback rebase, trim saturation/guard/probe,
    ignition back-off return phase, set_target bumplessness, adaptive mode behavior

    uv run --project ../marimo python test_control.py
"""
import math
import os
import sys
import types

sys.path.append(os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "firmware"))
import logging

logging.basicConfig(level=logging.WARNING, format="%(message)s")

from airvent import ENCODER_QUADRANT_SIZE, Vent
from state_machine import StateMachine
from temperature_target import (
    PHASE_COALS,
    PHASE_IGNITION,
    PHASE_RECOVERING,
    PHASE_REGULATE,
    PHASE_STALLED,
    TemperatureTargetFunction,
)
from vent_closer import LinearVentFunction, VentCloser
from vent_mover import MoveVentState, StepMover


class Clock:
    def __init__(self, t=0.0):
        self.t = float(t)

    def __call__(self):
        return self.t


class FakeHardware:
    def __init__(self, start_raw, jammed=False, backlash_steps=0.0):
        self.angle = float(start_raw)
        self.jammed = jammed
        self.backlash_steps = backlash_steps
        self.step_calls = []
        self.release_flags = []
        self.release_calls = 0
        self.motor = types.SimpleNamespace(release=self._release_motor)

    def _release_motor(self):
        self.release_calls += 1

    def read_raw_angle(self):
        return int(round(self.angle)) % 4096

    def close_vent(self, steps, delay=0.05, release=True):
        self.step_calls.append(("close", steps))
        self.release_flags.append(release)
        if not self.jammed:
            effective = max(0.0, steps - (self.backlash_steps if release else 0.0))
            self.angle += effective * (4096.0 / 200.0)
        if release:
            self._release_motor()

    def open_vent(self, steps, delay=0.05, release=True):
        self.step_calls.append(("open", steps))
        self.release_flags.append(release)
        if not self.jammed:
            effective = max(0.0, steps - (self.backlash_steps if release else 0.0))
            self.angle -= effective * (4096.0 / 200.0)
        if release:
            self._release_motor()

    def __getattr__(self, name):
        return lambda *a, **k: None


def test_airvent_single_turn_and_multiturn():
    assert ENCODER_QUADRANT_SIZE == 1024, f"Expected 1024, got {ENCODER_QUADRANT_SIZE}"
    # Default None construction must not raise
    v_none = Vent()
    assert v_none.open_position is None and v_none.closed_position is None

    # Single-turn stove calibration: travel = 2404 < 4096, crosses 0 at ~0.49
    v = Vent(open_position=2917, closed_position=1225, num_zero_crossings=1)
    v.update_from_hardware(2917)
    assert abs(v.get_position() - 0.0) < 1e-3

    # Instant jump across zero (400 -> 3500, which broke the old 45-deg window + dead sanity check)
    v.update_from_hardware(400)
    assert abs(v.get_position() - (400 + 4096 - 2917) / 2404.0) < 1e-3
    v.update_from_hardware(3500)
    assert v.current_revolution == 0
    assert abs(v.get_position() - (3500 - 2917) / 2404.0) < 1e-3

    # Instant jump open -> closed and back, plus slightly past stops
    v.update_from_hardware(1225)
    assert abs(v.get_position() - 1.0) < 1e-3
    v.update_from_hardware(1300)  # slightly past closed
    assert v.current_revolution == 1 and 1.02 < v.get_position() < 1.05
    v.update_from_hardware(2850)  # slightly past open
    assert v.current_revolution == 0 and -0.05 < v.get_position() < 0.0

    # Multi-turn (travel = 4996 >= 4096): 120-deg jump across zero in both directions
    vm = Vent(open_position=300, closed_position=1200, num_zero_crossings=1)
    vm.update_from_hardware(3500)
    assert vm.current_revolution == 0
    vm.update_from_hardware(500)  # +1096 counts across zero
    assert vm.current_revolution == 1
    vm.update_from_hardware(3500)  # -1096 counts back across zero
    assert vm.current_revolution == 0

    # Multi-turn sanity recovery when stuck in rev 1 with position > 1.05
    vm.current_revolution = 1
    vm.last_angle = 2000
    vm.update_from_hardware(1800)  # 1800 + 4096 - 300 = 5596 -> pos = 1.12 > 1.05 -> must drop to rev 0
    assert vm.current_revolution == 0


def test_step_mover_chunking_and_stall():
    vent = Vent(open_position=2917, closed_position=1225, num_zero_crossings=1)
    hw = FakeHardware(2917, backlash_steps=1.5)
    mover = StepMover(min_steps=2, overshoot=1, move_chunk=15, max_updates=3, max_stalls=2)
    done = False
    for _ in range(10):
        done = mover.step_toward(hw, vent, 0.5)  # ~59 steps
        if done:
            break
    assert done, "Move to 0.5 did not finish"
    assert abs(vent.get_position() - 0.5) < 0.025, f"Position off: {vent.get_position()}"
    # Intermediate chunks must be 15 with release=False (no overshoot/release tax per chunk),
    # and the final chunk must release
    assert hw.step_calls[0] == ("close", 15)
    assert hw.release_flags[0] is False
    assert hw.release_flags[-1] is True

    # Jammed motor with large remaining steps must abort after max_stalls chunks and release coils
    hw_jam = FakeHardware(2917, jammed=True)
    vent_jam = Vent(open_position=2917, closed_position=1225, num_zero_crossings=1)
    mover.reset()
    ticks = 0
    while not mover.step_toward(hw_jam, vent_jam, 0.8):
        ticks += 1
        assert ticks < 10, "StepMover looped indefinitely on jammed motor!"
    assert len(hw_jam.step_calls) == 2  # max_stalls = 2
    assert mover.stalled is True
    assert hw_jam.release_calls >= 1, "Stall abort must release stepper coils"


def test_vent_closer_and_closed_edge_cases():
    # LinearVentFunction started at 1.0 or 1.02 must not divide by zero
    clock = Clock(100.0)
    lf = LinearVentFunction(time_range=1800, time_func=clock)
    lf.start(1.0)
    assert lf.get_position() == 1.0
    lf.adjust(0.5)
    assert abs(lf.get_position() - 0.5) < 1e-6
    clock.t += 900
    assert abs(lf.get_position() - 1.0) < 1e-6

    # Starting at 0.5 closes at constant 1/time_range slope (reaches 1.0 in time_range/2)
    lf2 = LinearVentFunction(time_range=1800, time_func=clock)
    lf2.start(0.5)
    clock.t += 900
    assert abs(lf2.get_position() - 1.0) < 1e-6

    # Closed.enter() must NOT drive further closed when vent is already past 1.0
    vent = Vent(open_position=2917, closed_position=1225, num_zero_crossings=1)
    hw = FakeHardware(1225 + 60)  # ~1.025 (past closed stop)
    vent.update_from_hardware(hw.read_raw_angle())
    func = LinearVentFunction(time_range=1800, time_func=clock)
    closer = VentCloser(func, name="timed_close")
    machine = StateMachine()
    machine.data.update(hardware=hw, vent=vent, mqtt_client=None)
    machine.add_state(MoveVentState())
    machine.add_state(closer)
    machine.set_state("timed_close")
    closer.machine.set_state("closed")
    assert len(hw.step_calls) == 0, f"Closed.enter() stepped into stop: {hw.step_calls}"

    # Manual HA move from Closed must resume cleanly into monitoring without spurious override
    assert machine.handle_move_request(0.5)
    for _ in range(20):
        machine.update()
        if machine.current_state == "timed_close":
            break
    assert machine.current_state == "timed_close"
    assert closer.machine.current_state == "monitoring"
    assert closer.machine.data["vent_closed"] is False

    # Stall cooldown: after Closing aborts on a jammed motor, Monitoring must pause retries
    # until cooldown expires (or target shifts by >= 0.05) instead of hammering every tick
    vent_s = Vent(open_position=2917, closed_position=1225, num_zero_crossings=1)
    hw_s = FakeHardware(2917, jammed=True)
    vent_s.update_from_hardware(hw_s.read_raw_angle())
    clock_s = Clock(500.0)
    func_s = LinearVentFunction(time_range=1800, time_func=clock_s)
    closer_s = VentCloser(func_s, name="timed_close")
    machine_s = StateMachine()
    machine_s.data.update(hardware=hw_s, vent=vent_s, mqtt_client=None)
    machine_s.add_state(closer_s)
    machine_s.set_state("timed_close")
    clock_s.t += 360.0  # ideal_position = 0.20 (~23 steps)
    for _ in range(5):
        machine_s.update()
    assert closer_s.machine.current_state == "monitoring"
    calls_after_stall = len(hw_s.step_calls)
    assert calls_after_stall == 2
    assert hw_s.release_calls >= 1
    # Still within 60s cooldown: must NOT re-enter Closing
    clock_s.t += 30.0
    for _ in range(5):
        machine_s.update()
    assert closer_s.machine.current_state == "monitoring"
    assert len(hw_s.step_calls) == calls_after_stall
    # After cooldown expires: retries once and goes back into cooldown
    clock_s.t += 35.0
    machine_s.update()
    assert closer_s.machine.current_state == "closing"


def test_hotspot_temperature():
    # Import hotspot_temperature logic without needing CircuitPython board/ulab modules
    frame = [25.0] * 768
    frame[10] = 280.0
    frame[11] = 282.0
    frame[12] = 279.0
    frame[13] = 281.0
    frame[14] = 800.0  # single bad hot pixel
    # Recreate exact algorithm from ThermalCamera.hotspot_temperature
    top_k = 5
    top = [-1e9] * top_k
    floor = -1e9
    for val in frame:
        if val > floor:
            min_i = 0
            for j in range(1, top_k):
                if top[j] < top[min_i]:
                    min_i = j
            top[min_i] = val
            floor = min(top)
    got = sum(top) / top_k
    expected = sum(sorted(frame)[-5:]) / 5.0
    assert abs(got - expected) < 1e-9
    # And with 5 normal hotspot pixels vs 1 noisy spike:
    assert got < 400.0  # attenuated vs 800C raw max


def test_temperature_target_bugs_fixed():
    # 1. NaN and out-of-range rejected even on very first sample
    clock = Clock(0.0)
    ctl = TemperatureTargetFunction(target=300, time_range=2700, time_func=clock)
    ctl.start(0.0)
    assert not ctl.update_temperature(float("nan"))
    assert not ctl.update_temperature(750.0)
    assert not ctl.update_temperature(-50.0)
    assert ctl.filtered_temp is None
    assert ctl.update_temperature(150.0)
    assert ctl.filtered_temp == 150.0

    # 2. stale_fallback_time rebase in trim mode (no snap-back open when samples resume)
    clock = Clock(0.0)
    ctl = TemperatureTargetFunction(target=300, time_range=1800, time_func=clock, regulate="trim")
    ctl.start(0.0)
    for _ in range(30):
        ctl.update_temperature(150.0 + clock.t * 0.25)
        clock.t += 10
    assert ctl.phase == PHASE_REGULATE
    pos_before_outage = ctl.position
    # Simulate 600 s camera outage (past stale_fallback_time=300)
    for _ in range(60):
        clock.t += 10
        ctl.get_position()
    pos_after_fallback = ctl.position
    assert pos_after_fallback > pos_before_outage + 0.1
    # Samples resume: vent must NOT snap back to pre-outage baseline
    ctl.update_temperature(230.0)
    assert ctl.position >= pos_after_fallback - 0.12, (
        f"Snapped back open: {pos_after_fallback:.3f} -> {ctl.position:.3f}"
    )

    # 3. trim < 0 saturation bug: must still close all the way to 1.0 under overshoot
    clock = Clock(0.0)
    ctl = TemperatureTargetFunction(target=300, time_range=1800, time_func=clock, regulate="trim")
    ctl.start(0.0)
    ctl.phase = PHASE_REGULATE
    ctl.baseline = 1.0
    ctl.trim = -0.15
    ctl.position = 0.85
    for _ in range(30):
        ctl.update_temperature(340.0)
        clock.t += 10
    assert ctl.position > 0.99, f"Vent stayed stuck below 1.0 with negative trim: {ctl.position}"

    # 4. trim > 0 must NOT refresh big_close_time once effective position is already 1.0
    clock = Clock(0.0)
    ctl = TemperatureTargetFunction(target=300, time_range=1800, time_func=clock, regulate="trim")
    ctl.start(0.0)
    ctl.phase = PHASE_REGULATE
    ctl.baseline = 0.85
    ctl.trim = 0.15
    ctl.position = 1.0
    ctl.big_close_time = None
    for _ in range(10):
        ctl.update_temperature(330.0)
        clock.t += 10
    assert ctl.big_close_time is None, "Guard falsely set big_close_time on already-closed vent"

    # 5. Back-off during ignition returns to ignition (not regulate) when fire recovers below target
    clock = Clock(0.0)
    ctl = TemperatureTargetFunction(target=300, time_range=2700, time_func=clock)
    ctl.start(0.0)
    for _ in range(6):
        ctl.update_temperature(120.0)
        clock.t += 10
    ctl.adjust(0.4)  # manual close during ignition
    # Temperature sags -> triggers back-off
    for i in range(40):
        ctl.update_temperature(120.0 - i * 0.5)
        clock.t += 10
        if ctl.phase == PHASE_RECOVERING:
            break
    assert ctl.phase == PHASE_RECOVERING
    # Temperature starts rising again, still well below ignition_low + 40
    t_now = ctl.filtered_temp
    for i in range(25):
        ctl.update_temperature(t_now + i * 0.4)
        clock.t += 10
        if ctl.phase != PHASE_RECOVERING:
            break
    assert ctl.phase == PHASE_IGNITION, f"Expected return to ignition, got {ctl.phase}"

    # 6. set_target() avoids proportional kick in predict mode
    clock = Clock(0.0)
    ctl = TemperatureTargetFunction(target=300, time_range=2700, time_func=clock, regulate="predict")
    ctl.start(0.0)
    ctl.phase = PHASE_REGULATE
    ctl.position = 0.4
    ctl.pi_position = 0.4
    for _ in range(5):
        ctl.update_temperature(290.0)
        clock.t += 10
    assert ctl.last_error is not None
    ctl.set_target(250.0)
    assert ctl.last_error is None

    # 7. trim mode uses actual_position in probe_sum when provided
    clock = Clock(0.0)
    ctl = TemperatureTargetFunction(target=300, time_range=2700, time_func=clock, regulate="trim")
    ctl.start(0.0)
    ctl.phase = PHASE_REGULATE
    ctl.baseline = 0.3
    ctl.position = 0.3
    for _ in range(15):  # 150 s > probe_delay=60 s
        ctl.update_temperature(200.0 + clock.t * 0.05, actual_position=0.33)
        clock.t += 10
    assert ctl.probe_count > 0
    assert abs((ctl.probe_sum / ctl.probe_count) - 0.33) < 1e-6

    # 8. Adaptive cold-start burn-out below target does NOT back off after routine baseline creep
    clock = Clock(0.0)
    ctl = TemperatureTargetFunction(target=300, time_range=2400, time_func=clock, regulate="adaptive")
    ctl.start(0.0)
    # 0..20m climb 38 -> 150C, 20..38m climb 150 -> 238C, 38..60m cool 238 -> 205C
    def cold_trace(t_s):
        m = t_s / 60.0
        if m <= 20:
            return 38.0 + (150.0 - 38.0) * (m / 20.0)
        if m <= 38:
            return 150.0 + (238.0 - 150.0) * ((m - 20.0) / 18.0)
        return 238.0 - 1.5 * (m - 38.0)

    min_pos_after_peak = 1.0
    while clock.t <= 60 * 60:
        ctl.update_temperature(cold_trace(clock.t))
        if clock.t >= 38 * 60:
            min_pos_after_peak = min(min_pos_after_peak, ctl.get_position())
        clock.t += 10
    assert ctl.rescues == 0, f"Unexpected back-off on routine cold-start burn-out: {ctl.rescues}"
    assert ctl.phase == PHASE_STALLED, f"Expected stalled, got {ctl.phase}"
    assert min_pos_after_peak >= 0.45, f"Vent opened during burn-out: {min_pos_after_peak}"
    assert ctl.get_position() > 0.9, f"Vent did not finish closing: {ctl.get_position()}"

    # 9. Failed recovering bails out at recovery_time/2 when still actively falling and restores
    #    pre_backoff_position (persisted across save_state/restore_state)
    clock = Clock(0.0)
    ctl = TemperatureTargetFunction(target=300, time_range=2400, time_func=clock, regulate="adaptive")
    ctl.start(0.0)
    ctl.phase = PHASE_REGULATE
    ctl.position = 0.25
    ctl.pi_position = 0.25
    for i in range(40):  # warm up filter to ~235C
        ctl.update_temperature(235.0)
        clock.t += 10
    # Deliberate manual close to 0.65 followed by steady cooling -> triggers back-off to 0.40
    ctl.adjust(0.65)
    t_now = 235.0
    while ctl.phase != PHASE_RECOVERING and clock.t < 2000:
        t_now -= 0.35  # -2.1 C/min
        ctl.update_temperature(t_now)
        clock.t += 10
    assert ctl.phase == PHASE_RECOVERING
    assert abs(ctl.pre_backoff_position - 0.65) < 1e-3
    assert ctl.get_position() < 0.45
    # Verify save_state/restore_state preserves pre_backoff_position
    saved = ctl.save_state()
    assert abs(saved["pre_backoff_position"] - 0.65) < 1e-3
    ctl2 = TemperatureTargetFunction(target=300, time_range=2400, time_func=clock, regulate="adaptive")
    ctl2.restore_state(saved, 10.0)
    assert abs(ctl2.pre_backoff_position - 0.65) < 1e-3
    # Keep cooling steadily: must bail out shortly after recovery_time/2 (300s) and restore >= 0.65
    rescue_start = ctl2.rescue_time
    while ctl2.phase == PHASE_RECOVERING and clock.t - rescue_start < 700:
        t_now -= 0.35
        ctl2.update_temperature(t_now)
        clock.t += 10
    bail_time = clock.t - rescue_start
    assert ctl2.phase == PHASE_STALLED, f"Expected stalled after failed recovery, got {ctl2.phase}"
    assert bail_time < 360, f"Did not bail out early at recovery_time/2: waited {bail_time}s"
    assert ctl2.get_position() >= 0.65, f"Did not restore pre_backoff_position: {ctl2.get_position()}"
    assert ctl2.pre_backoff_position is None


def test_vent_param_tuning_and_persistence():
    from burn_state import BurnStateStore

    # 1. Default tuned values (empirical 5-8 step springback compensation)
    env_keys = (
        "VENT_OVERSHOOT",
        "VENT_CLOSED_EXTRA_STEPS",
        "VENT_MIN_STEPS",
        "VENT_CLOSING_MIN_STEPS",
        "VENT_STALL_COOLDOWN",
    )
    saved_env = {k: os.environ.pop(k, None) for k in env_keys}
    try:
        clock = Clock(0.0)
        mv = MoveVentState()
        vc = VentCloser(LinearVentFunction(time_range=1800, time_func=clock), name="timed_close")
        assert mv.mover.overshoot == 5
        assert vc.machine.states["monitoring"].min_steps == 8
        assert vc.machine.states["closing"].mover.min_steps == 5
        assert vc.machine.states["closing"].mover.overshoot == 5
        assert vc.machine.states["closing"].stall_cooldown == 60.0
        assert vc.machine.states["closed"].extra_steps == 7

        # 2. Environment variable overrides
        os.environ["VENT_OVERSHOOT"] = "6"
        os.environ["VENT_CLOSED_EXTRA_STEPS"] = "9"
        os.environ["VENT_MIN_STEPS"] = "10"
        os.environ["VENT_CLOSING_MIN_STEPS"] = "4"
        os.environ["VENT_STALL_COOLDOWN"] = "45"
        mv2 = MoveVentState()
        vc2 = VentCloser(LinearVentFunction(time_range=1800, time_func=clock), name="timed_close")
        assert mv2.mover.overshoot == 6
        assert vc2.machine.states["monitoring"].min_steps == 10
        assert vc2.machine.states["closing"].mover.min_steps == 4
        assert vc2.machine.states["closing"].mover.overshoot == 6
        assert vc2.machine.states["closing"].stall_cooldown == 45.0
        assert vc2.machine.states["closed"].extra_steps == 9
    finally:
        for k, v in saved_env.items():
            if v is None:
                os.environ.pop(k, None)
            else:
                os.environ[k] = v

    # 3. HomeAssistant MQTT setters, discovery entities, and BurnStateStore persistence
    import json

    stub_names = ("wifi", "adafruit_logging", "adafruit_minimqtt", "adafruit_minimqtt.adafruit_minimqtt")
    prev_mods = {n: sys.modules.get(n) for n in stub_names}
    cal_keys = ("OPEN_POSITION", "CLOSED_POSITION", "NUM_ZERO_CROSSINGS")
    prev_cal = {k: os.environ.get(k) for k in cal_keys}
    try:
        os.environ["OPEN_POSITION"] = "2917"
        os.environ["CLOSED_POSITION"] = "1225"
        os.environ["NUM_ZERO_CROSSINGS"] = "1"
        sys.modules["wifi"] = types.SimpleNamespace(radio=types.SimpleNamespace(ap_info=None))
        sys.modules["adafruit_logging"] = logging
        mmqtt_mod = types.SimpleNamespace(MMQTTStateError=RuntimeError)
        sys.modules["adafruit_minimqtt"] = types.SimpleNamespace(adafruit_minimqtt=mmqtt_mod)
        sys.modules["adafruit_minimqtt.adafruit_minimqtt"] = mmqtt_mod
        from homeassistant import HomeAssistant

        clock = Clock(100.0)
        vent = Vent(open_position=2917, closed_position=1225, num_zero_crossings=1)
        hw = FakeHardware(2917)
        hw.step_params = {"initial_delay": 0.1, "min_delay": 0.05, "final_delay": 0.1, "acceleration": 0.025, "deceleration": 0.025}
        vent.update_from_hardware(hw.read_raw_angle())
        lf = LinearVentFunction(time_range=2700, time_func=clock)
        tf = TemperatureTargetFunction(time_range=2700, time_func=clock)
        machine = StateMachine()
        machine.data.update(hardware=hw, vent=vent, mqtt_client=None)
        machine.add_state(MoveVentState())
        machine.add_state(VentCloser(lf, name="timed_close"))
        machine.add_state(VentCloser(tf, name="temp_control"))
        machine.set_state("temp_control")

        ha = HomeAssistant(machine, "burnie", "burnie")
        disc = json.loads(ha.mqtt_discovery()["message"])
        assert "vent_overshoot" in disc["cmps"]
        assert "closed_extra_steps" in disc["cmps"]
        handlers = ha.get_command_handlers()
        handlers["burnie/vent_params/overshoot/set"]("9")
        handlers["burnie/vent_params/closed_extra_steps/set"]("11")
        assert machine.states["move_vent"].mover.overshoot == 9
        assert machine.states["timed_close"].machine.states["closing"].mover.overshoot == 9
        assert machine.states["temp_control"].machine.states["closing"].mover.overshoot == 9
        assert machine.states["timed_close"].machine.states["closed"].extra_steps == 11
        assert machine.states["temp_control"].machine.states["closed"].extra_steps == 11
        # Clamp bounds
        handlers["burnie/vent_params/overshoot/set"]("99")
        handlers["burnie/vent_params/closed_extra_steps/set"]("-5")
        assert machine.states["temp_control"].machine.states["closing"].mover.overshoot == 15
        assert machine.states["temp_control"].machine.states["closed"].extra_steps == 0

        # BurnStateStore round-trip + backwards compatibility
        store = BurnStateStore(
            None, "burnie/controller/saved", {"timed_close": lf, "temp_control": tf}, hw, clock=clock
        )
        snap = store.snapshot(machine, 42)
        assert snap["settings"]["vent_overshoot"] == 15
        assert snap["settings"]["closed_extra_steps"] == 0

        # Restore into fresh machine with defaults
        machine2 = StateMachine()
        lf2 = LinearVentFunction(time_range=2700, time_func=clock)
        tf2 = TemperatureTargetFunction(time_range=2700, time_func=clock)
        machine2.data.update(hardware=hw, vent=vent, mqtt_client=None)
        machine2.add_state(MoveVentState())
        machine2.add_state(VentCloser(lf2, name="timed_close"))
        machine2.add_state(VentCloser(tf2, name="temp_control"))
        store2 = BurnStateStore(
            None, "burnie/controller/saved", {"timed_close": lf2, "temp_control": tf2}, hw, clock=clock
        )
        clock.t += 10.0
        store2.restore(machine2, snap)
        assert machine2.states["move_vent"].mover.overshoot == 15
        assert machine2.states["temp_control"].machine.states["closing"].mover.overshoot == 15
        assert machine2.states["temp_control"].machine.states["closed"].extra_steps == 0
    finally:
        for k, v in prev_cal.items():
            if v is None:
                os.environ.pop(k, None)
            else:
                os.environ[k] = v
        for n, m in prev_mods.items():
            if m is None:
                sys.modules.pop(n, None)
            else:
                sys.modules[n] = m


def test_hybrid_ignition_criteria():
    # 1. Cold-start fast path: catches around ~100-115C on brisk sustained climb, closes to
    #    early_position=0.25, holds at 0.25 until filtered_temp >= cold_hold_temp (140C), then closes
    clock = Clock(0.0)
    ctl = TemperatureTargetFunction(target=300, time_range=2700, time_func=clock, regulate="adaptive")
    ctl.start(0.0)
    catch_temp = None
    pos_at_125 = None
    for i in range(180):  # 30 min at +6 C/min from 30C
        ctl.update_temperature(30.0 + (clock.t / 60.0) * 6.0)
        if catch_temp is None and ctl.phase == PHASE_REGULATE:
            catch_temp = ctl.filtered_temp
            assert abs(ctl.position - 0.25) < 1e-6, f"Expected early_position 0.25, got {ctl.position}"
        if ctl.phase == PHASE_REGULATE and 124.0 <= ctl.filtered_temp <= 130.0:
            pos_at_125 = ctl.position
        if ctl.filtered_temp >= 160.0:
            break
        clock.t += 10
    assert catch_temp is not None and 100.0 <= catch_temp < 120.0, f"Unexpected cold fast catch: {catch_temp}"
    assert pos_at_125 is not None and abs(pos_at_125 - 0.25) < 1e-6, f"Should hold at 0.25 below 140C, got {pos_at_125}"
    assert ctl.position > 0.25, f"Should resume closing above 140C, got {ctl.position}"

    # 2. Cold-start kindling flash rejection: brief spike to 110C that rolls over before 60s
    #    sustained climb must NOT falsely enter regulate
    clock = Clock(0.0)
    ctl = TemperatureTargetFunction(target=300, time_range=2700, time_func=clock, regulate="adaptive")
    ctl.start(0.0)
    # 0..4 min: 30 -> 115C (sharp kindling flash), 4..9 min: cools back to 75C
    for _ in range(54):
        m = clock.t / 60.0
        temp = (30.0 + (115.0 - 30.0) * (m / 4.0)) if m <= 4.0 else (115.0 - (m - 4.0) * 8.0)
        ctl.update_temperature(temp)
        clock.t += 10
    assert ctl.phase == PHASE_IGNITION, f"Kindling flash falsely triggered {ctl.phase}"
    assert ctl.position == 0.0

    # 3. Cold-start slow/damp fallback: +1.0 C/min never hits fast slope, catches at cold_ignition_temp (140C)
    clock = Clock(0.0)
    ctl = TemperatureTargetFunction(target=300, time_range=2700, time_func=clock, regulate="adaptive")
    ctl.start(0.0)
    catch_temp = None
    for _ in range(800):  # up to 133 min at +1.0 C/min
        ctl.update_temperature(30.0 + (clock.t / 60.0) * 1.0)
        if ctl.phase == PHASE_REGULATE:
            catch_temp = ctl.filtered_temp
            break
        clock.t += 10
    assert catch_temp is not None and 140.0 <= catch_temp < 145.0, f"Unexpected slow fallback catch: {catch_temp}"

    # 4. Warm/hot reload fast path: catches around low + 15..20C on brisk climb (not +40C)
    clock = Clock(0.0)
    ctl = TemperatureTargetFunction(target=300, time_range=2700, time_func=clock, regulate="adaptive")
    ctl.start(0.0)
    # Brief post-reload dip 140 -> 130C over 1 min, then brisk +4 C/min climb
    catch_temp = None
    for _ in range(60):
        m = clock.t / 60.0
        temp = (140.0 - 10.0 * m) if m <= 1.0 else (130.0 + 4.0 * (m - 1.0))
        ctl.update_temperature(temp)
        if ctl.phase == PHASE_REGULATE:
            catch_temp = ctl.filtered_temp
            break
        clock.t += 10
    assert catch_temp is not None and catch_temp < 162.0, f"Warm reload waited too long: {catch_temp}"

    # 5. ignition_fast_timer survives save_state / restore_state and defaults to 0.0 on older saves
    clock = Clock(0.0)
    ctl = TemperatureTargetFunction(target=300, time_range=2700, time_func=clock, regulate="adaptive")
    ctl.start(0.0)
    for _ in range(90):
        ctl.update_temperature(30.0 + (clock.t / 60.0) * 6.0)
        if ctl.ignition_fast_timer > 0 and ctl.phase == PHASE_IGNITION:
            break
        clock.t += 10
    assert ctl.phase == PHASE_IGNITION and ctl.ignition_fast_timer > 0
    saved = ctl.save_state()
    assert saved["ignition_fast_timer"] == round(ctl.ignition_fast_timer, 2)
    ctl2 = TemperatureTargetFunction(target=300, time_range=2700, time_func=clock, regulate="adaptive")
    clock.t += 10
    ctl2.restore_state(saved, 10)
    assert abs(ctl2.ignition_fast_timer - saved["ignition_fast_timer"]) < 1e-6
    saved_old = dict(saved)
    saved_old.pop("ignition_fast_timer")
    ctl3 = TemperatureTargetFunction(target=300, time_range=2700, time_func=clock, regulate="adaptive")
    ctl3.restore_state(saved_old, 10)
    assert ctl3.ignition_fast_timer == 0.0


def test_plateau_stall_detection():
    # 1. Evening 21 Dec 2026 plateau: catches at ~14m, climbs to 190C by 27m, levels off 190-200C
    #    until 48m, then poked and climbs to 281C -> must assert fire_stalled during the plateau
    #    (with 0 back-offs), stay stalled through the slow 190->200C creep, recover cleanly to
    # 1. Low-temp plateau (21 Dec 2026 evening: catches at 14m, climbs to 190C by 27m, levels
    #    off at 190-200C for 24m, then finally flares up at 50m -> 281C -> coals):
    #    Because peak < low_backoff_temp (210C), it tries one back-off (recovering), does not
    #    exit early on +0.9 C/min drift, restores vent and enters stalled after 10 min, then
    #    resumes regulate once rising >= stall_recovery_rise, and finishes in coals.
    points = [
        (0, 115), (4, 101), (11, 105), (14, 130), (18, 170), (27, 190),
        (38, 191), (48, 200), (50, 191), (56, 246), (65, 278), (78, 281), (90, 260),
    ]
    def trace_temp(t_s):
        m = t_s / 60.0
        for (m0, t0), (m1, t1) in zip(points, points[1:]):
            if m <= m1:
                return t0 + (t1 - t0) * (m - m0) / (m1 - m0)
        return points[-1][1]

    for regulate in ("adaptive", "trim", "predict"):
        clock = Clock(0.0)
        ctl = TemperatureTargetFunction(target=300, time_range=2700, time_func=clock, regulate=regulate)
        ctl.start(0.0)
        phases = []
        stalled_at_48m = False
        while clock.t <= 90 * 60:
            ctl.update_temperature(trace_temp(clock.t))
            if not phases or phases[-1][1] != ctl.phase:
                phases.append((clock.t / 60.0, ctl.phase))
            if abs(clock.t - 48 * 60) < 1e-6:
                stalled_at_48m = ctl.fire_stalled
            clock.t += 10
        phase_names = [p for _, p in phases]
        if regulate == "predict":
            # predict stays at 0.25 with no closing step, still > ACTUATOR_DEADBAND so backs off
            pass
        assert ctl.rescues == 1, f"[{regulate}] expected 1 low-temp plateau back-off: {ctl.rescues}"
        assert stalled_at_48m, f"[{regulate}] fire_stalled should be True at 48m, phases={phases}"
        assert phase_names == ["ignition", "regulate", "recovering", "stalled", "regulate", "coals"], (
            f"[{regulate}] unexpected phase sequence: {phases}"
        )

    # 1b. Mid-temp plateau (>= low_backoff_temp=210C, still < target - coals_margin=250C):
    #     must transition directly regulate -> stalled with 0 back-offs.
    for regulate in ("adaptive", "trim", "predict"):
        clock = Clock(0.0)
        ctl = TemperatureTargetFunction(target=300, time_range=2700, time_func=clock, regulate=regulate)
        ctl.start(0.0)
        for _ in range(270):  # 45 min: 0..10m 120->195, 10..20m 195->225, 20..45m flat at 225C
            m = clock.t / 60.0
            if m <= 10:
                t_val = 120.0 + 7.5 * m
            elif m <= 20:
                t_val = 195.0 + 3.0 * (m - 10.0)
            else:
                t_val = 225.0
            ctl.update_temperature(t_val)
            clock.t += 10
        assert ctl.phase == PHASE_STALLED and ctl.fire_stalled, f"[{regulate}] expected stalled, got {ctl.phase}"
        assert ctl.rescues == 0, f"[{regulate}] unexpected back-off on mid-temp plateau: {ctl.rescues}"

    # 2. Plateau near target (peak >= target - coals_margin, e.g. cruising at 280C with target
    #    bumped to 310C) must NOT falsely stall
    clock = Clock(0.0)
    ctl = TemperatureTargetFunction(target=300, time_range=2700, time_func=clock, regulate="adaptive")
    ctl.start(0.0)
    for _ in range(180):  # 30 min climb 120 -> 280C
        ctl.update_temperature(120.0 + (280.0 - 120.0) * min(1.0, clock.t / (20 * 60)))
        clock.t += 10
    ctl.set_target(310)  # now below = True (280 < 285), but peaked_near_target = True (280 >= 260)
    for _ in range(120):  # 20 min flat at 280C
        ctl.update_temperature(280.0)
        clock.t += 10
    assert ctl.phase == PHASE_REGULATE and not ctl.fire_stalled, f"False stall near target: {ctl.phase}"

    # 3. Brief plateau (< plateau_stall_time) followed by climb must NOT stall; nor before stall_min_time
    clock = Clock(0.0)
    ctl = TemperatureTargetFunction(target=300, time_range=2700, time_func=clock, regulate="adaptive")
    ctl.start(0.0)
    # 0..5m catch 120->180C, 5..14m flat at 180C (still before stall_min_time=15m),
    # 14..18m flat (only 3m after stall_min_time < 5m), 18..30m climbs to 300C
    for _ in range(180):
        m = clock.t / 60.0
        if m <= 5:
            t_val = 120.0 + 12.0 * m
        elif m <= 18:
            t_val = 180.0
        else:
            t_val = 180.0 + 10.0 * (m - 18.0)
        ctl.update_temperature(t_val)
        assert not ctl.fire_stalled, f"Premature stall at {m:.1f}m"
        clock.t += 10

    # 4. Pending back-off on active fall after a deliberate close is not preempted by plateau_timer
    clock = Clock(0.0)
    ctl = TemperatureTargetFunction(target=300, time_range=2700, time_func=clock, regulate="adaptive")
    ctl.start(0.0)
    for _ in range(120):  # 20 min climb 120 -> 210C
        ctl.update_temperature(120.0 + 90.0 * min(1.0, clock.t / (10 * 60)))
        clock.t += 10
    assert ctl.phase == PHASE_REGULATE
    ctl.adjust(0.7)  # deliberate close resets plateau_timer and sets big_close_time
    # Hold flat for 3.5 min (typical dead time), then fall at -2 C/min -> must back off
    # (recovering), not be preempted into stalled while slope is already dropping
    for _ in range(21):  # 210s flat
        ctl.update_temperature(210.0)
        clock.t += 10
    assert ctl.phase == PHASE_REGULATE and ctl.plateau_timer > 0
    t_val = 210.0
    while ctl.phase == PHASE_REGULATE and clock.t < 3000:
        t_val -= 2.0 / 6.0
        ctl.update_temperature(t_val)
        clock.t += 10
    assert ctl.phase == PHASE_RECOVERING, f"Expected back-off (recovering), got {ctl.phase}"

    # 5. plateau_timer persists across save_state / restore_state and defaults to 0.0 on older saves
    clock = Clock(0.0)
    ctl = TemperatureTargetFunction(target=300, time_range=2700, time_func=clock, regulate="adaptive")
    ctl.start(0.0)
    for _ in range(120):  # 20 min: 0..8m climb 120->190, 8..20m flat at 190
        m = clock.t / 60.0
        ctl.update_temperature(120.0 + 70.0 * min(1.0, m / 8.0))
        if ctl.plateau_timer >= 120:
            break
        clock.t += 10
    assert ctl.phase == PHASE_REGULATE and ctl.plateau_timer >= 120
    saved = ctl.save_state()
    assert abs(saved["plateau_timer"] - ctl.plateau_timer) < 1e-2
    ctl2 = TemperatureTargetFunction(target=300, time_range=2700, time_func=clock, regulate="adaptive")
    ctl2.restore_state(saved, 10.0)
    assert abs(ctl2.plateau_timer - saved["plateau_timer"]) < 1e-6
    saved_old = dict(saved)
    saved_old.pop("plateau_timer")
    ctl3 = TemperatureTargetFunction(target=300, time_range=2700, time_func=clock, regulate="adaptive")
    ctl3.restore_state(saved_old, 10.0)
    assert ctl3.plateau_timer == 0.0

    # 6. plateau_stall_time=0 disables plateau stall detection
    clock = Clock(0.0)
    ctl = TemperatureTargetFunction(
        target=300, time_range=2700, time_func=clock, regulate="adaptive", plateau_stall_time=0
    )
    ctl.start(0.0)
    for _ in range(300):  # 50 min: catches then flat at 190C forever
        m = clock.t / 60.0
        ctl.update_temperature(120.0 + 70.0 * min(1.0, m / 8.0))
        clock.t += 10
    assert ctl.phase == PHASE_REGULATE and not ctl.fire_stalled


def test_low_temp_plateau_and_fall_recovery():
    """Halt closing on flat trend, 1-shot low-temp back-off (plateau or falling < 210C),
    breakout confirmation, manual rescue exiting stalled, and state persistence."""
    # 1. Adaptive mode halts closing as soon as trend <= plateau_slope (0.5 C/min)
    clock = Clock(0.0)
    ctl = TemperatureTargetFunction(target=300, time_range=3000, time_func=clock, regulate="adaptive")
    ctl.start(0.0)
    # 0..10m climb 125->155C (+3/min -> catches and regulates), then drift at +0.3 C/min
    for _ in range(60):
        ctl.update_temperature(125.0 + 3.0 * (clock.t / 60.0))
        clock.t += 10
    assert ctl.phase == PHASE_REGULATE
    # Let trend settle below plateau_slope while still gently positive (+0.3 C/min)
    t_val = 155.0
    for _ in range(36):  # 6 min at +0.3 C/min -> trend <= 0.5
        t_val += 0.3 / 6.0
        ctl.update_temperature(t_val)
        clock.t += 10
    assert 0.0 < ctl.trend * 60 <= ctl.plateau_slope
    pos_at_flat = ctl.position
    for _ in range(12):  # 2 more min while plateau_timer accumulates (before 300s backoff)
        t_val += 0.3 / 6.0
        ctl.update_temperature(t_val)
        clock.t += 10
    assert ctl.phase == PHASE_REGULATE
    assert abs(ctl.position - pos_at_flat) < 1e-9, (
        f"Vent crept during plateau: {pos_at_flat:.4f} -> {ctl.position:.4f}"
    )

    # 2. Low-temp plateau back-off ignores +0.7 C/min drift flicker, then recovers on breakout
    while ctl.phase == PHASE_REGULATE and clock.t < 3000:
        t_val += 0.3 / 6.0
        ctl.update_temperature(t_val)
        clock.t += 10
    assert ctl.phase == PHASE_RECOVERING and ctl.plateau_recovery and ctl.low_rescues == 1
    assert ctl.position < pos_at_flat - 0.15, "Expected back-off re-opening"
    # Slight +0.7 C/min drift for 3 min must NOT cancel plateau recovery prematurely
    for _ in range(18):
        t_val += 0.7 / 6.0
        ctl.update_temperature(t_val)
        clock.t += 10
    assert ctl.phase == PHASE_RECOVERING, f"Exited plateau recovery prematurely on +0.7/min: {ctl.phase}"
    # Strong breakout (+5 C/min) exits recovering -> regulate cleanly
    for _ in range(30):
        t_val += 5.0 / 6.0
        ctl.update_temperature(t_val)
        clock.t += 10
        if ctl.phase == PHASE_REGULATE:
            break
    assert ctl.phase == PHASE_REGULATE and not ctl.plateau_recovery

    # 3. Low-temp falling (< 210C) after early close expires gets 1 back-off, gets the full
    #    recovery_time (10 min, no 5-min early bailout), then restores vent -> stalled
    clock = Clock(0.0)
    ctl = TemperatureTargetFunction(target=300, time_range=2700, time_func=clock, regulate="adaptive")
    ctl.start(0.0)
    # 0..10m climb 100->145C (catches ~8m, big_close_time ~480s), 10..30m climb slowly 145->178C
    # (so big_close_time expires at ~1680s = 28m while peak stays < 210C)
    for _ in range(180):
        m = clock.t / 60.0
        t_val = 100.0 + 4.5 * m if m <= 10 else 145.0 + 1.65 * (m - 10.0)
        ctl.update_temperature(t_val)
        clock.t += 10
    assert ctl.phase == PHASE_REGULATE and ctl.peak_temp < 210.0 and ctl.position > 0.35
    # Now fall at -1.2 C/min -> must back off once (low_rescues == 1), stay in recovering past
    # recovery_time/2 (300s), and only restore -> stalled at full recovery_time (600s)
    t_val = 178.0
    rescue_start = None
    bail_time = None
    pos_before = ctl.position
    for _ in range(120):  # 20 min
        t_val -= 1.2 / 6.0
        ctl.update_temperature(t_val)
        if ctl.phase == PHASE_RECOVERING and rescue_start is None:
            rescue_start = clock.t
        if rescue_start is not None and ctl.phase == PHASE_STALLED and bail_time is None:
            bail_time = clock.t - rescue_start
        clock.t += 10
    assert rescue_start is not None, "Expected low-temp falling back-off"
    assert bail_time is not None and bail_time >= ctl.recovery_time - 10, (
        f"Low-temp recovery bailed out early at {bail_time}s (expected full {ctl.recovery_time}s)"
    )
    assert ctl.phase == PHASE_STALLED and ctl.low_rescues == 1 and ctl.rescues == 1
    assert ctl.position >= pos_before, "Failed back-off must restore pre-backoff vent position"

    # 4. Manual rescue opening (>= 0.15) while stalled enters recovering (holding manual position,
    #    immune to stale negative trend); second opening stays recovering; closing stays stalled
    ctl.position = 0.85
    ctl.adjust(0.90)  # manual close while stalled stays stalled
    assert ctl.phase == PHASE_STALLED
    ctl.adjust(0.80)  # tiny open (0.10 < 0.15) stays stalled
    assert ctl.phase == PHASE_STALLED
    rescues_before = ctl.rescues
    ctl.adjust(0.55)  # substantial rescue opening (0.25 >= 0.15) enters recovering
    assert ctl.phase == PHASE_RECOVERING and ctl.stall_low is None
    assert ctl.rescues == rescues_before and ctl.pre_backoff_position is None
    # Simulate 2+ min of stale negative trend / brief dip before turning up (31 Dec 23:32 case):
    # must NOT re-stall while turning around, and a second manual opening keeps recovering
    for _ in range(10):
        t_val -= 0.15
        ctl.update_temperature(t_val)
        clock.t += 10
    assert ctl.phase == PHASE_RECOVERING, f"Re-stalled during manual rescue dip: {ctl.phase}"
    ctl.adjust(0.45)  # second opening move keeps recovering
    assert ctl.phase == PHASE_RECOVERING and ctl.pre_backoff_position is None
    for _ in range(30):
        t_val += 4.0 / 6.0
        ctl.update_temperature(t_val)
        clock.t += 10
        if ctl.phase == PHASE_REGULATE:
            break
    assert ctl.phase == PHASE_REGULATE and abs(ctl.position - 0.45) < 0.05

    # 4b. Stale negative 300s trend with positive 120s slope must NOT trigger stall in regulate
    clock = Clock(0.0)
    ctl = TemperatureTargetFunction(target=300, time_range=2700, time_func=clock, regulate="adaptive")
    ctl.start(0.0)
    for _ in range(90):  # 15m continuous climb 120 -> 230C (past low_backoff_temp)
        ctl.update_temperature(120.0 + 110.0 * (clock.t / (15 * 60)))
        clock.t += 10
    assert ctl.phase == PHASE_REGULATE and ctl.peak_temp >= 210.0
    # Drop until confirm_timer reaches ~60s, then turn sharply back up: 120s slope
    # turns positive while 300s trend still lags < -0.5/min, resetting confirm_timer cleanly
    t_val = 230.0
    while ctl.confirm_timer < 60 and clock.t < 2000:
        t_val -= 0.5  # -3 C/min
        ctl.update_temperature(t_val)
        clock.t += 10
    assert ctl.phase == PHASE_REGULATE and ctl.confirm_timer >= 60
    saw_stale_trend_with_pos_slope = False
    for _ in range(18):  # 3m rebound at +6 C/min
        t_val += 1.0
        ctl.update_temperature(t_val)
        if ctl.trend * 60 < -ctl.plateau_slope and ctl.slope >= 0:
            saw_stale_trend_with_pos_slope = True
            assert ctl.confirm_timer == 0.0
        clock.t += 10
    assert saw_stale_trend_with_pos_slope, "Test should exercise negative trend with positive slope"
    assert ctl.phase == PHASE_REGULATE, f"Stale 300s trend falsely stalled turning fire: {ctl.phase}"

    # 5. State persistence & backwards-compatible restore defaults for new fields
    clock = Clock(0.0)
    ctl = TemperatureTargetFunction(target=300, time_range=2700, time_func=clock, regulate="adaptive")
    ctl.start(0.0)
    t_val = 125.0
    for _ in range(210):  # climb to 160C then plateau into recovering
        m = clock.t / 60.0
        t_val = 125.0 + 3.5 * m if m <= 10 else 160.0
        ctl.update_temperature(t_val)
        if ctl.phase == PHASE_RECOVERING:
            break
        clock.t += 10
    assert ctl.phase == PHASE_RECOVERING and ctl.plateau_recovery and ctl.low_rescues == 1
    saved = ctl.save_state()
    assert saved["low_rescues"] == 1
    assert saved["plateau_recovery"] is True
    assert saved["rescue_temp"] is not None
    ctl2 = TemperatureTargetFunction(target=300, time_range=2700, time_func=clock, regulate="adaptive")
    ctl2.restore_state(saved, 10.0)
    assert ctl2.low_rescues == 1 and ctl2.plateau_recovery is True
    assert abs(ctl2.rescue_temp - saved["rescue_temp"]) < 1e-6
    old_saved = dict(saved)
    for k in ("low_rescues", "plateau_recovery", "rescue_temp"):
        old_saved.pop(k)
    ctl3 = TemperatureTargetFunction(target=300, time_range=2700, time_func=clock, regulate="adaptive")
    ctl3.restore_state(old_saved, 10.0)
    assert ctl3.low_rescues == 0 and ctl3.plateau_recovery is False and ctl3.rescue_temp is None


def main():
    tests = [
        test_airvent_single_turn_and_multiturn,
        test_step_mover_chunking_and_stall,
        test_vent_closer_and_closed_edge_cases,
        test_hotspot_temperature,
        test_temperature_target_bugs_fixed,
        test_vent_param_tuning_and_persistence,
        test_hybrid_ignition_criteria,
        test_plateau_stall_detection,
        test_low_temp_plateau_and_fall_recovery,
    ]
    for fn in tests:
        fn()
        print(f"ok   {fn.__name__}")
    print(f"{len(tests)}/{len(tests)} unit test suites passed")


if __name__ == "__main__":
    main()
