import os
import time

try:
    import adafruit_logging as logging
except ImportError:
    import logging

from vent_closer import VentFunctionABC

logger = logging.getLogger(__name__)

# Controller phases
PHASE_IGNITION = "ignition"
PHASE_REGULATE = "regulate"
PHASE_RECOVERING = "recovering"
PHASE_STALLED = "stalled"
PHASE_COALS = "coals"

# Longest time step (s) one control update may act on
MAX_CONTROL_DT = 30
# Smallest vent move the actuator makes (Monitoring.min_steps = 8 motor steps), vent fraction
ACTUATOR_DEADBAND = 0.07
# Physical sanity bounds (degC) to reject corrupted MLX90640 frames (e.g. > 600C or NaN)
MIN_VALID_TEMP = -20.0
MAX_VALID_TEMP = 550.0
# Plateau back-off recovery requires a real breakout rather than a +0.5C/min drift flicker
PLATEAU_RECOVERY_SLOPE = 1.5  # degC/min sustained for confirm_time
PLATEAU_RECOVERY_RISE = 15.0  # degC above rescue_temp while rising
# Manual opening while stalled that exits back to regulate (cooperating with a manual rescue)
MANUAL_RESCUE_OPEN = 0.15


class TemperatureTargetFunction(VentFunctionABC):
    """Vent function that closes the air vent as fast as the fire allows while holding the
    glass-door max temperature at a target, then minimizes air through the coal stage.

    Plugs into VentCloser in place of LinearVentFunction: get_position() returns the desired
    vent position (0.0 open .. 1.0 closed), start()/adjust() handle reloads and manual
    overrides. Temperature samples are pushed in with update_temperature() each time a valid
    thermal camera frame is captured; the control law runs once per sample.

    Phases:
      ignition   - hold the vent where it is (normally fully open after a reload) until the new
                   logs have caught: the temperature has risen ignition_rise above its lowest
                   point since the reload, capped at ignition_low_cap (in the recorded burns a
                   median of 7 minutes, sooner with a hot coal bed), or is already near the
                   target and level. Then optionally
                   close part way to early_position. If the logs haven't caught by
                   stall_min_time and the temperature is level or falling: stalled.
      regulate   - close-only PI on the *predicted* temperature error. Predicting horizon
                   seconds ahead (T + horizon * dT/dt) compensates the 2-3 minute dead time
                   between a vent move and the glass temperature response, so closing starts
                   before the target is overshot. Below target the controller just pauses.
      recovering - the temperature fell well below target shortly after the controller closed
                   the vent: the fire is being starved. Back off (re-open to where the vent was
                   stall_window ago, at most backoff_limit) and wait up to recovery_time for the
                   temperature to rise again; then resume regulating. If more air doesn't help,
                   the fire is fuel-limited: coals if the target was reached, otherwise stalled.
      stalled    - the fire can't reach or hold the target (fire_stalled is asserted for a
                   notification). Entered if logs haven't caught by stall_min_time, if the fire
                   levels off below target for plateau_stall_time without ever getting near the
                   target, if it peaks and falls below target, or after max_rescues back-offs.
                   Close at the linear closer rate: the remaining fraction open takes that fraction
                   of time_range (the HA Closing Duration). If the fire recovers (rising, and
                   stall_recovery_rise above its low while stalled or near the target), regulate
                   again.
      coals      - the target was reached and the temperature has been falling with no closing
                   step for stall_window: the wood has burned down to coals. Less air now both
                   reduces heat lost up the chimney and makes the coals last longer, so close at
                   the linear closer rate and never re-open.

    Telling a stall from the coal stage relies on cause and effect: in the recorded burns, the
    temperature drops that were rescued by hand followed a closing step by a median of 2 minutes,
    while normal coal-stage cooling came a median of 87 minutes after the last closing step.
    Neither the cooling rate nor the hot region on the glass distinguished them.

    The velocity form (move by du each sample instead of computing an absolute position)
    makes manual overrides bumpless and needs no integrator anti-windup: the controller just
    continues from wherever the vent actually is.
    """

    def __init__(
        self,
        target=None,
        time_range=None,
        time_func=time.monotonic,
        kp=None,
        ki=None,
        horizon=None,
        filter_time=None,
        slope_window=None,
        trend_window=None,
        max_close_rate=None,
        noise_band=None,
        ignition_rise=None,
        ignition_low_cap=None,
        early_position=None,
        stall_min_time=None,
        plateau_stall_time=None,
        low_backoff_temp=None,
        margin=None,
        confirm_time=None,
        plateau_slope=None,
        stall_window=None,
        backoff_limit=None,
        recovery_time=None,
        max_rescues=None,
        stall_recovery_rise=None,
        spike_threshold=None,
        stale_timeout=None,
        stale_fallback_time=None,
        regulate=None,
        cold_low=None,
        cold_ignition_temp=None,
        cold_ignition_fast_temp=None,
        ignition_fast_rise=None,
        ignition_fast_slope=None,
        ignition_fast_confirm=None,
        cold_hold_temp=None,
        coals_margin=None,
        trim_band=None,
        dither=None,
        probe_period=None,
        probe_delay=None,
        trim_threshold=None,
        max_lead=None,
        climb_ref=None,
        reload_threshold=0.1,
    ):
        def setting(value, name, default):
            if value is not None:
                return float(value)
            return float(os.getenv(name, default))

        # time_range: seconds for a full open->closed stroke at the linear closer rate, used in
        # the stalled and coals phases. Shared with the HA Closing Duration entity.
        super().__init__(
            time_range=setting(time_range, "VENT_CLOSE_TIME", 3600), time_func=time_func
        )

        # Regulate phase strategy:
        #   "adaptive" (default): trend-modulated baseline + bounded-lead PI overshoot guard,
        #       with no continuous dither swings.
        #   "trim": linear closer baseline + short-horizon guard + probed +/- dither trim.
        #   "predict": close-only velocity-form PI on long-range linear prediction.
        self.regulate = regulate or os.getenv("TT_REGULATE", "adaptive")

        # target: degC, hotspot temperature of the glass-door thermal frame
        self.target = setting(target, "TT_TARGET", 300)
        # Proportional gain: vent fraction per degC of predicted error
        self.kp = setting(kp, "TT_KP", 0.01)
        # Integral gain: vent fraction per degC of predicted error per minute
        self.ki = setting(ki, "TT_KI", 0.006)
        # Prediction horizon (s): roughly the dead time plus a fraction of the lag
        default_horizon = (
            120 if self.regulate == "trim" else (180 if self.regulate == "adaptive" else 450)
        )
        self.horizon = setting(horizon, "TT_HORIZON", default_horizon)
        # Adaptive mode: cap the slope lead (degC) so a steep mid-burn inflection point does not
        # extrapolate into a false overshoot, and set the rise rate (C/min) for full linear closing
        self.max_lead = setting(max_lead, "TT_MAX_LEAD", 60)
        self.climb_ref = setting(climb_ref, "TT_CLIMB_REF", 2.0)
        # Exponential smoothing time constant (s) applied to raw temperature samples
        self.filter_time = setting(filter_time, "TT_FILTER_TIME", 60)
        # Window (s) for the least-squares slope used for prediction (fast)
        self.slope_window = setting(slope_window, "TT_SLOPE_WINDOW", 120)
        # Window (s) for the slope used to decide rising/falling for phase changes (robust)
        self.trend_window = setting(trend_window, "TT_TREND_WINDOW", 300)
        # Max closing speed while regulating, vent fraction per minute
        self.max_close_rate = setting(max_close_rate, "TT_MAX_CLOSE_RATE", 0.2)
        # The PI output may fall this far (vent fraction) below the vent position without
        # re-opening it, so sensor noise moving the output up and down doesn't ratchet the
        # vent closed
        self.noise_band = setting(noise_band, "TT_NOISE_BAND", 0.1)
        # Rise (degC) above the lowest temperature since the reload that marks the logs as caught.
        # In the recorded burns, closing before a 40C rise needed a rescue 13% of the time,
        # closing after it 3%.
        self.ignition_rise = setting(ignition_rise, "TT_IGNITION_RISE", 40)
        # Cap (degC) on that lowest temperature. Starting on an already hot stove (a restart mid
        # burn, or a reload on a big coal bed) the low would be elevated and the rise might never
        # come. 90% of recorded post-reload lows were below 164C; reloads with a low above 150C
        # needed a rescue no more often than others and peaked higher.
        self.ignition_low_cap = setting(ignition_low_cap, "TT_IGNITION_LOW_CAP", 150)
        # Partial close (vent fraction) when ignition completes, before the target is in sight.
        # 0 disables it.
        # About the stove manual's "H" mark, conservatively: closing from wide open once the logs
        # have caught sped up the climb in 79% of the recorded early closes (median close to
        # 0.26; simulation/vent_steps.py). On 18 Oct 2026 the lever's H read 0.35 by the encoder.
        self.early_position = setting(early_position, "TT_EARLY_POSITION", 0.25)
        # A post-reload low below this (degC) is a cold start: there the ignition rise passes
        # long before the fire is established, so require cold_ignition_temp (or the fast-path
        # sustained climb above cold_ignition_fast_temp) instead
        self.cold_low = setting(cold_low, "TT_COLD_LOW", 60)
        self.cold_ignition_temp = setting(cold_ignition_temp, "TT_COLD_IGNITION_TEMP", 140)
        # Hybrid fast-path ignition: engage regulate (and early_position boost) earlier while the
        # stove is still in the 100-160C airflow-boost sweet spot, once draft is established and
        # the climb is brisk and sustained (rejecting brief kindling flashes).
        self.cold_ignition_fast_temp = setting(
            cold_ignition_fast_temp, "TT_COLD_IGNITION_FAST_TEMP", 100
        )
        self.ignition_fast_rise = setting(ignition_fast_rise, "TT_IGNITION_FAST_RISE", 15)
        self.ignition_fast_slope = setting(ignition_fast_slope, "TT_IGNITION_FAST_SLOPE", 2.0)
        self.ignition_fast_confirm = setting(ignition_fast_confirm, "TT_IGNITION_FAST_CONFIRM", 60)
        # Guardrail for early cold-start ignition in adaptive mode: hold at early_position while
        # filtered_temp < cold_hold_temp so the stove gets the 0.25 boost without closing further
        # before the firebox is hot
        self.cold_hold_temp = setting(cold_hold_temp, "TT_COLD_HOLD_TEMP", 140)
        # A fire that peaked within this of the target (degC) and burned down is in the coal
        # stage, not stalled (18 Oct 2026: a birch load peaking at 274C was reported stalled)
        self.coals_margin = setting(coals_margin, "TT_COALS_MARGIN", 50)
        # Trim mode: the vent may deviate this far (fraction) from the linear closer baseline
        self.trim_band = setting(trim_band, "TT_TRIM_BAND", 0.15)
        # Probe: alternate +/- this around baseline + trim while climbing (each switch moves
        # 2x this, above the actuator's 8-step deadband of about 0.07)
        self.dither = setting(dither, "TT_DITHER", 0.05)
        # Probe period (s), and the response delay (s) skipped before measuring the rise rate
        self.probe_period = setting(probe_period, "TT_PROBE_PERIOD", 180)
        self.probe_delay = setting(probe_delay, "TT_PROBE_DELAY", 60)
        # Move the trim when closing by `dither` changes the rise rate by at least this (C/min)
        self.trim_threshold = setting(trim_threshold, "TT_TRIM_THRESHOLD", 0.5)
        # Earliest time (s) after a reload that a load may be judged unable to reach the target,
        # so a slow-catching load isn't mistaken for a weak one
        self.stall_min_time = setting(stall_min_time, "TT_STALL_MIN_TIME", 900)
        # How long (s) a below-target plateau (trend <= plateau_slope) in regulate must persist
        # after stall_min_time (without ever nearing target) before acting on it. 0 disables.
        # Because trend is a 300 s OLS slope on the 60 s EMA, 300 s corresponds to ~7-8 min of
        # flat temperature (93% precision on 227 recorded burns, 0 false positives in sim).
        self.plateau_stall_time = setting(plateau_stall_time, "TT_PLATEAU_STALL_TIME", 300)
        # Peak temperature ceiling (degC) for one automatic low-temp back-off when a cool fire
        # plateaus or sags in regulate with the vent partially closed (e.g. large/slow overnight
        # logs on 30 Dec 2026). Hotter modest loads (>= 210C, like exhausted cold starts) go
        # straight to stalled without wasting air. 0 disables.
        self.low_backoff_temp = setting(low_backoff_temp, "TT_LOW_BACKOFF_TEMP", 210)
        # degC below target that counts as "not at target" (target reached, stall, coals)
        self.margin = setting(margin, "TT_MARGIN", 25)
        # How long (s) a below-target decline or plateau must persist before acting on it
        self.confirm_time = setting(confirm_time, "TT_CONFIRM_TIME", 120)
        # Trend rising slower than this (degC/min) counts as not rising; falling faster as falling
        self.plateau_slope = setting(plateau_slope, "TT_PLATEAU_SLOPE", 0.5)
        # A decline within this long (s) of a closing step is a stall, otherwise coal stage
        self.stall_window = setting(stall_window, "TT_STALL_WINDOW", 1200)
        # Max re-opening (vent fraction) when backing off a stall
        self.backoff_limit = setting(backoff_limit, "TT_BACKOFF_LIMIT", 0.25)
        # Time (s) allowed for the temperature to start rising again after backing off
        self.recovery_time = setting(recovery_time, "TT_RECOVERY_TIME", 600)
        # Back-offs per burn before giving up and declaring the fire stalled
        self.max_rescues = int(setting(max_rescues, "TT_MAX_RESCUES", 2))
        # A stalled fire is regulated again once it is rising and this far (degC) above its low
        # while stalled, e.g. after logs are adjusted or kindling added. Below target the
        # regulate phase holds the vent, so the recovery isn't closed off.
        self.stall_recovery_rise = setting(stall_recovery_rise, "TT_STALL_RECOVERY_RISE", 20)
        # Samples further than this from the filtered value are treated as outliers (e.g. door
        # open exposing the coals) unless they persist for 3 consecutive samples
        self.spike_threshold = setting(spike_threshold, "TT_SPIKE_THRESHOLD", 60)
        # Hold the vent if no valid sample has arrived for this long (s)
        self.stale_timeout = setting(stale_timeout, "TT_STALE_TIMEOUT", 120)
        # With no valid sample for this long (s), close at the linear closer rate like timed_close
        # until samples return, rather than holding e.g. a fully open vent on a fresh load
        self.stale_fallback_time = setting(stale_fallback_time, "TT_STALE_FALLBACK_TIME", 300)
        self.reload_threshold = reload_threshold

        # Signal processing state persists across burns so the filter stays warm
        self.filtered_temp = None  # degC
        self.history = []  # [(time, filtered_temp)] within max(slope_window, trend_window)
        self.last_sample_time = None
        self.spike_count = 0
        self.slope = 0.0  # degC per second, over slope_window
        self.trend = 0.0  # degC per second, over trend_window
        self.predicted_temp = None  # degC

        self._reset_control(0.0)

    def _reset_control(self, position):
        self.phase = PHASE_IGNITION
        self.position = position
        self.pi_position = position
        self.target_reached = False
        self.peak_temp = None
        self.last_error = None
        self.last_control_time = None
        self.close_log = []  # [(time, position before closing)] within stall_window
        self.confirm_timer = 0.0
        self.plateau_timer = 0.0
        self.rescues = 0
        self.low_rescues = 0
        self.rescue_time = None
        self.rescue_temp = None
        self.plateau_recovery = False
        self.pre_backoff_position = None
        self.ignition_low = None
        self.ignition_fast_timer = 0.0
        self.stall_low = None
        self.recover_phase = PHASE_REGULATE
        self.big_close_time = None  # last deliberate close (early, guard, manual)
        self.stale_warned = False
        self.fallback_time = None  # last fallback closing update while samples are missing
        self._actual_position = None
        self._rebase(position)

    def _rebase(self, position):
        "Trim mode: continue the baseline from the vent's actual position, with no trim or probe"
        self.baseline = position
        self.trim = 0.0
        self.probe_sign = 0
        self.probe_start = None
        self.probe_rates = []  # [(mean position, rise rate C/min)] of the last probe periods
        self.probe_sum = 0.0  # commanded position summed over the current period's measurement
        self.probe_count = 0

    @property
    def peaked_near_target(self):
        "The fire came within coals_margin of the target: a later decline is the coal stage"
        return self.target_reached or (
            self.peak_temp is not None and self.peak_temp >= self.target - self.coals_margin
        )

    @property
    def fire_stalled(self):
        "True while the fire can't reach or hold the target"
        return self.phase == PHASE_STALLED

    ## VentFunctionABC interface

    def start(self, vent_current_position):
        super().start(vent_current_position)
        self._reset_control(vent_current_position)
        self._log_event("start: reload (regulate %s)" % self.regulate)

    def adjust(self, new_position):
        """Manual override: continue from the new position. Opening (nearly) fully counts as a
        reload and restarts ignition."""
        new_position = max(0.0, min(new_position, 1.0))
        if new_position < self.reload_threshold and self.phase != PHASE_IGNITION:
            self._log_event("manual move to %.3f: treating as reload" % new_position)
            self.start(new_position)
            return
        old_position = self.position
        now = self.time_func()
        if new_position > self.position:
            self._log_close(now, self.position)
            # After the fire came near the target, closing by hand says it's burning down: a
            # decline is the coal stage, not starvation (on 24 Oct 2026 a back-off was about to
            # undo the close)
            if new_position - self.position >= 0.05 and not self.peaked_near_target:
                self.big_close_time = now
        self.position = new_position
        self.pi_position = new_position
        self._rebase(new_position)
        self.last_error = None  # avoid a proportional kick from the discontinuity
        self.confirm_timer = 0.0
        self.plateau_timer = 0.0
        self.ignition_fast_timer = 0.0
        if self.phase == PHASE_RECOVERING:
            if new_position < old_position:
                # Opening further during recovery: keep waiting with a fresh window and don't
                # undo the user's manual position if recovery times out
                self.rescue_time = now
                self.rescue_temp = self.filtered_temp
                self.pre_backoff_position = None
                self.plateau_recovery = False
            else:
                self.phase = PHASE_REGULATE
                self.pre_backoff_position = None
                self.plateau_recovery = False
                self.rescue_temp = None
        elif self.phase == PHASE_STALLED and old_position - new_position >= MANUAL_RESCUE_OPEN:
            # Substantial manual opening during a stall is a manual rescue: wait in recovering
            # (without consuming rescues or restoring pre_backoff_position on timeout) so stale
            # trailing trend and stove dead time can't immediately re-stall it
            self.phase = PHASE_RECOVERING
            self.rescue_time = now
            self.rescue_temp = self.filtered_temp
            self.pre_backoff_position = None
            self.plateau_recovery = False
            self.recover_phase = PHASE_REGULATE
            self.stall_low = None
        self._log_event("manual move %.3f -> %.3f" % (old_position, new_position))

    def set_target(self, target):
        "Update target temperature without causing a proportional kick on the next control step"
        self.target = float(target)
        self.last_error = None
        self.plateau_timer = 0.0

    def inverse(self, position):
        raise NotImplementedError("TemperatureTargetFunction has no time trajectory")

    def save_state(self):
        "Controller and filter state to resume after a soft reboot (see VentFunctionABC)"
        state = super().save_state()

        def rnd(value, digits):
            return None if value is None else round(value, digits)

        state.update({
            "target": self.target,
            "phase": self.phase,
            "position": rnd(self.position, 4),
            "pi_position": rnd(self.pi_position, 4),
            "target_reached": self.target_reached,
            "peak_temp": rnd(self.peak_temp, 2),
            "last_error": rnd(self.last_error, 2),
            "last_control_age": self._age(self.last_control_time),
            "close_log": [[self._age(t), round(p, 4)] for t, p in self.close_log],
            "confirm_timer": self.confirm_timer,
            "plateau_timer": round(self.plateau_timer, 2),
            "rescues": self.rescues,
            "low_rescues": self.low_rescues,
            "rescue_age": self._age(self.rescue_time),
            "rescue_temp": rnd(self.rescue_temp, 2),
            "plateau_recovery": self.plateau_recovery,
            "ignition_low": rnd(self.ignition_low, 2),
            "stall_low": rnd(self.stall_low, 2),
            "fallback_age": self._age(self.fallback_time),
            "filtered_temp": rnd(self.filtered_temp, 2),
            "history": [[self._age(t), round(y, 2)] for t, y in self.history],
            "last_sample_age": self._age(self.last_sample_time),
            "slope": self.slope,
            "trend": self.trend,
            "predicted_temp": rnd(self.predicted_temp, 2),
            "baseline": rnd(self.baseline, 4),
            "trim": self.trim,
            "probe_sign": self.probe_sign,
            "probe_age": self._age(self.probe_start),
            "probe_rates": [[round(p, 4), round(r, 3)] for p, r in self.probe_rates],
            "probe_sum": round(self.probe_sum, 4),
            "probe_count": self.probe_count,
            "big_close_age": self._age(self.big_close_time),
            "recover_phase": self.recover_phase,
            "pre_backoff_position": rnd(self.pre_backoff_position, 4),
            "ignition_fast_timer": round(self.ignition_fast_timer, 2),
        })
        return state

    def restore_state(self, state, downtime):
        super().restore_state(state, downtime)
        self.target = state["target"]
        self.phase = state["phase"]
        self.position = state["position"]
        self.pi_position = state["pi_position"]
        self.target_reached = state["target_reached"]
        self.peak_temp = state["peak_temp"]
        self.last_error = state["last_error"]
        self.last_control_time = self._time(state["last_control_age"])
        self.close_log = [(self._time(age), p) for age, p in state["close_log"]]
        self.confirm_timer = state["confirm_timer"]
        self.plateau_timer = state.get("plateau_timer", 0.0)
        self.rescues = state["rescues"]
        self.low_rescues = state.get("low_rescues", 0)
        self.rescue_time = self._time(state["rescue_age"])
        self.rescue_temp = state.get("rescue_temp")
        self.plateau_recovery = state.get("plateau_recovery", False)
        self.ignition_low = state["ignition_low"]
        self.stall_low = state["stall_low"]
        self.fallback_time = self._time(state["fallback_age"])
        self.filtered_temp = state["filtered_temp"]
        self.history = [(self._time(age), y) for age, y in state["history"]]
        self.last_sample_time = self._time(state["last_sample_age"])
        self.slope = state["slope"]
        self.trend = state["trend"]
        self.predicted_temp = state["predicted_temp"]
        # Added after the first resumable firmware: a state saved before a deploy that adds a
        # field must still restore, so fields added later default when missing
        self.baseline = state.get("baseline", self.position)
        self.trim = state.get("trim", 0.0)
        self.probe_sign = state.get("probe_sign", 0)
        self.probe_start = self._time(state.get("probe_age"))
        # Saved before 18 Oct 2026 as (sign, rate): drop, it can't be read as positions
        if "probe_sum" in state:
            self.probe_rates = [(p, r) for p, r in state.get("probe_rates", [])]
        else:
            self.probe_rates = []
        self.probe_sum = state.get("probe_sum", 0.0)
        self.probe_count = state.get("probe_count", 0)
        self.big_close_time = self._time(state.get("big_close_age"))
        self.recover_phase = state.get("recover_phase", PHASE_REGULATE)
        self.pre_backoff_position = state.get("pre_backoff_position")
        self.ignition_fast_timer = state.get("ignition_fast_timer", 0.0)
        self._actual_position = None
        self.spike_count = 0
        self.stale_warned = False
        self._log_event("resumed after %ds" % int(downtime))

    def get_position(self):
        if self.start_time is None or self.last_sample_time is None:
            return self.position
        now = self.time_func()
        stale_for = now - self.last_sample_time
        if stale_for > self.stale_timeout and not self.stale_warned:
            logger.warning("temp_control: no valid temperature samples, holding vent")
            self.stale_warned = True
        if stale_for > self.stale_fallback_time and self.time_range > 0:
            if self.fallback_time is None:
                self.fallback_time = now
                self._log_event(
                    "no temperature for %ds: closing at the linear rate" % int(stale_for)
                )
            dt = now - self.fallback_time
            self.fallback_time = now
            if self.position < 1.0:
                # A closing step for stall attribution, at most every 10 s to bound the log
                if not self.close_log or now - self.close_log[-1][0] >= 10:
                    self._log_close(now, self.position)
                self.position = min(1.0, self.position + dt / self.time_range)
                self.pi_position = self.position
        return self.position

    ## Measurement and control

    def update_temperature(self, temperature, actual_position=None):
        """Feed one temperature sample (degC), optionally with the encoder's actual vent
        position (0.0..1.0). Runs the control law if started.

        Returns True if the sample was accepted, False if rejected as invalid or an outlier.
        """
        now = self.time_func()
        self._actual_position = actual_position
        if not self._filter(now, temperature):
            return False
        self.stale_warned = False
        if self.fallback_time is not None:
            self.fallback_time = None
            # Rebase so trim mode doesn't snap back open to the pre-outage baseline
            self._rebase(self.position)
            self.last_error = None
            self._log_event("temperature samples resumed")
        if self.start_time is not None:
            self._control(now)
        return True

    def _filter(self, now, temperature):
        # Reject NaN or physically impossible frames before they can poison the filter (including
        # the very first sample after boot)
        if temperature != temperature or not (MIN_VALID_TEMP <= temperature <= MAX_VALID_TEMP):
            logger.warning("temp_control: rejected out-of-range temperature %s", temperature)
            return False

        if self.filtered_temp is None:
            self.filtered_temp = temperature
            self.history = [(now, temperature)]
            self.last_sample_time = now
            self.predicted_temp = temperature
            return True

        if abs(temperature - self.filtered_temp) > self.spike_threshold:
            self.spike_count += 1
            if self.spike_count < 3:
                logger.debug("temp_control: rejected outlier %.1fC", temperature)
                return False
            # Persistent step change: accept it as the new level
            logger.info("temp_control: step change to %.1fC accepted", temperature)
            self.filtered_temp = temperature
            self.history = []
        self.spike_count = 0

        dt = now - self.last_sample_time
        self.last_sample_time = now
        alpha = dt / (self.filter_time + dt) if dt > 0 else 1.0
        self.filtered_temp += alpha * (temperature - self.filtered_temp)

        # Store filtered samples in history so OLS slopes remain robust to sensor noise
        self.history.append((now, self.filtered_temp))
        keep = max(self.slope_window, self.trend_window)
        while self.history and now - self.history[0][0] > keep:
            self.history.pop(0)
        self.slope = self._least_squares_slope(now - self.slope_window)
        self.trend = self._least_squares_slope(now - self.trend_window)
        lead = self.horizon * self.slope
        if self.regulate == "adaptive":
            lead = max(-self.max_lead, min(lead, self.max_lead))
        self.predicted_temp = self.filtered_temp + lead
        return True

    def _least_squares_slope(self, since):
        points = [(t, y) for t, y in self.history if t >= since]
        n = len(points)
        if n < 3:
            return 0.0
        t0 = points[0][0]
        mean_t = sum(t - t0 for t, _ in points) / n
        mean_y = sum(y for _, y in points) / n
        num = 0.0
        den = 0.0
        for t, y in points:
            dt = t - t0 - mean_t
            num += dt * (y - mean_y)
            den += dt * dt
        return num / den if den > 0 else 0.0

    def _log_close(self, now, position_before):
        self.close_log.append((now, position_before))

    def _trim_close_log(self, now):
        while self.close_log and now - self.close_log[0][0] > self.stall_window:
            self.close_log.pop(0)

    def _log_event(self, event):
        """One INFO line per transition or controller action, with the variables behind it.
        t= is seconds since the reload, the same clock as the StoveLink combustion_time recorded
        in the HDF5 files, so log lines can be matched to frames."""
        now = self.time_func()

        def num(value, fmt="%.1f"):
            return "-" if value is None else fmt % value

        elapsed = now - self.start_time if self.start_time is not None else None
        since_close = now - self.close_log[-1][0] if self.close_log else None
        logger.info(
            "temp_control %s | t=%s phase=%s T=%s pred=%s trend=%s/min peak=%s low=%s "
            "target=%.0f reached=%d vent=%.3f since_close=%s rescues=%d",
            event,
            num(elapsed, "%d"),
            self.phase,
            num(self.filtered_temp),
            num(self.predicted_temp),
            num(self.trend * 60, "%+.1f"),
            num(self.peak_temp),
            num(self.ignition_low),
            self.target,
            self.target_reached,
            self.position,
            num(since_close, "%d"),
            self.rescues,
        )

    def _set_phase(self, phase, elapsed, reason):
        old_phase = self.phase
        self.phase = phase
        self.confirm_timer = 0.0
        self.plateau_timer = 0.0
        self.ignition_fast_timer = 0.0
        if phase == PHASE_STALLED:
            self.stall_low = self.filtered_temp
        self._log_event("%s -> %s: %s" % (old_phase, phase, reason))

    def _confirmed(self, condition, dt):
        "Accumulate time while condition holds; True once it has held for confirm_time"
        if condition:
            self.confirm_timer += dt
            return self.confirm_timer >= self.confirm_time
        self.confirm_timer = 0.0
        return False

    def _can_low_backoff(self):
        "One automatic back-off when a cool fire (< low_backoff_temp) plateaus or sags"
        return (
            self.low_backoff_temp > 0
            and self.peak_temp is not None
            and self.peak_temp < self.low_backoff_temp
            and self.position > ACTUATOR_DEADBAND
            and self.low_rescues == 0
            and self.rescues < self.max_rescues
        )

    def _check_plateau_stall(self, elapsed, dt, below, rising, falling, backoff_pending):
        """A fire in regulate that never came near the target and levels off (not rising) for
        plateau_stall_time after stall_min_time is unlikely to reach target on its own. If its
        peak is still below low_backoff_temp with the vent partially closed (e.g. large slow logs),
        try one automatic back-off first; otherwise transition directly to stalled.
        When a back-off is pending on an active fall (trend or fast slope below -plateau_slope),
        let the falling confirmation resolve it first rather than preempting the rescue."""
        if (
            self.plateau_stall_time > 0
            and below
            and not rising
            and not self.peaked_near_target
            and elapsed >= self.stall_min_time
        ):
            self.plateau_timer += dt
            actively_falling = falling or self.slope * 60 < -self.plateau_slope
            if (
                self.plateau_timer >= self.plateau_stall_time
                and not (actively_falling and backoff_pending)
            ):
                if self._can_low_backoff():
                    self.low_rescues += 1
                    self._back_off(self.time_func(), elapsed, from_plateau=True)
                    return True
                self._set_phase(PHASE_STALLED, elapsed, "fire plateaued below target")
                return True
        else:
            self.plateau_timer = 0.0
        return False

    def _control(self, now):
        elapsed = now - self.start_time
        dt = 0.0 if self.last_control_time is None else now - self.last_control_time
        # After a gap in samples (camera recovery, a blocked main loop) act like one late sample
        # rather than making up the whole gap's worth of closing and confirmation time at once
        dt = min(dt, MAX_CONTROL_DT)
        self.last_control_time = now
        self._trim_close_log(now)

        temp = self.filtered_temp
        trend_per_min = self.trend * 60
        rising = trend_per_min > self.plateau_slope
        falling = trend_per_min < -self.plateau_slope
        below = temp < self.target - self.margin
        if self.peak_temp is None or temp > self.peak_temp:
            self.peak_temp = temp
        if not below:
            self.target_reached = True
        error = self.predicted_temp - self.target  # positive: too hot, close

        if self.phase == PHASE_IGNITION:
            if self.ignition_low is None or temp < self.ignition_low:
                self.ignition_low = temp
            # Rising too: on a hot stove the mark can be exceeded from the start, and the glass
            # dips right after a reload (open door, cold logs) before the new load catches.
            # Hybrid rule:
            #   fast path: modest draft/rise floor + brisk sustained heating rate (confirms
            #       active log pyrolysis and captures the 100-160C early-close airflow boost)
            #   fallback:  higher temp/rise floor + gentle rising trend (for slow/damp loads)
            slope_per_min = self.slope * 60
            # Require the EMA itself to still be advancing meaningfully (not coasting past a
            # kindling peak while the 120 s OLS slope unwinds)
            step_rate = 0.0
            if len(self.history) >= 2:
                hdt = self.history[-1][0] - self.history[-2][0]
                if hdt > 0:
                    step_rate = (self.history[-1][1] - self.history[-2][1]) * 60.0 / hdt
            actively_rising = step_rate >= self.ignition_fast_slope * 0.5
            if self.ignition_low < self.cold_low:
                fast_ok = (
                    actively_rising
                    and temp >= self.cold_ignition_fast_temp
                    and slope_per_min >= self.ignition_fast_slope + 0.5
                    and trend_per_min >= self.ignition_fast_slope
                )
                slow_ok = rising and temp >= self.cold_ignition_temp
            else:
                base_low = min(self.ignition_low, self.ignition_low_cap)
                fast_ok = (
                    actively_rising
                    and temp >= base_low + self.ignition_fast_rise
                    and slope_per_min >= self.ignition_fast_slope
                )
                slow_ok = rising and temp >= base_low + self.ignition_rise

            if fast_ok:
                self.ignition_fast_timer += dt
            else:
                self.ignition_fast_timer = 0.0
            caught = slow_ok or (fast_ok and self.ignition_fast_timer >= self.ignition_fast_confirm)
            if caught or (not rising and not below):
                self.last_error = error
                self._set_phase(PHASE_REGULATE, elapsed, "logs caught" if caught else "near target")
                # early_position 0 disables it (a fully open vent reads slightly below 0.0)
                if caught and self.early_position > 0 and self.position < self.early_position:
                    old_position = self.position
                    self._log_close(now, self.position)
                    self.big_close_time = now
                    self.position = self.early_position
                    self._log_event("early close %.3f -> %.3f" % (old_position, self.position))
                self.pi_position = self.position
                self._rebase(self.position)
                return
            if self.close_log:
                # Sagging after a manual close: starved, not a weak load
                if self._confirmed(below and falling and self.slope < 0, dt):
                    self._back_off(now, elapsed)
            elif self._confirmed(below and not rising and elapsed >= self.stall_min_time, dt):
                self._set_phase(PHASE_STALLED, elapsed, "logs haven't caught")
            return

        if self.phase == PHASE_REGULATE and self.regulate == "adaptive":
            self._regulate_adaptive(
                now, dt, elapsed, temp, trend_per_min, below, rising, falling, error
            )
            return

        if self.phase == PHASE_REGULATE and self.regulate == "trim":
            self._regulate_trim(now, dt, elapsed, temp, below, rising, falling, error)
            return

        if self.phase == PHASE_REGULATE:
            # Close-only velocity-form PI: du = Kp * de + Ki * e * dt
            if self.last_error is None:
                self.last_error = error
            du = self.kp * (error - self.last_error) + self.ki * error * dt / 60
            self.last_error = error
            max_step = self.max_close_rate * dt / 60
            du = max(-max_step, min(du, max_step))
            if error < 0:
                # Below target: never close. Without this, the proportional term closes the vent
                # as a young fire's predicted temperature climbs toward the target.
                du = min(du, 0.0)
            self.pi_position = min(1.0, max(self.position - self.noise_band, self.pi_position + du))
            if self.pi_position > self.position:
                # Close only; a closing step is remembered to attribute a later drop to it
                self._log_close(now, self.position)
                self.position = self.pi_position

            if self.close_log:
                # Falling soon after a closing step: starved by the closing
                if self._confirmed(below and falling and self.slope < 0, dt):
                    self._back_off(now, elapsed)
                    return
            elif self._confirmed(below and falling and self.slope < 0, dt):
                # Peaked and falling with no closing step to blame: burned down, or never got
                # near the target (a slow climber stays here until it peaks)
                if self.peaked_near_target:
                    self._set_phase(PHASE_COALS, elapsed, "coal stage")
                else:
                    self._set_phase(PHASE_STALLED, elapsed, "fire peaked below target")
                return
            self._check_plateau_stall(elapsed, dt, below, rising, falling, bool(self.close_log))
            return

        if self.phase == PHASE_RECOVERING:
            recovery_elapsed = now - self.rescue_time
            low_temp = (
                self.low_backoff_temp > 0
                and self.peak_temp is not None
                and self.peak_temp < self.low_backoff_temp
            )
            # Early 5-min bailout is for hot fuel-exhausted loads; give cool (< low_backoff_temp)
            # loads the full recovery_time so slow-catching logs have time to turn around
            still_falling = (
                not low_temp
                and recovery_elapsed >= self.recovery_time / 2
                and falling
                and self.slope * 60 < -self.plateau_slope
            )
            if self.plateau_recovery:
                # Entered from a near-flat plateau: require a real breakout rather than a
                # transient +0.5 C/min drift flicker before returning to regulate
                recovered = (
                    not below
                    or (
                        self.rescue_temp is not None
                        and temp >= self.rescue_temp + PLATEAU_RECOVERY_RISE
                        and rising
                    )
                    or self._confirmed(trend_per_min >= PLATEAU_RECOVERY_SLOPE, dt)
                )
            else:
                recovered = rising or not below
            if recovered:
                self.last_error = error
                self.pi_position = self.position
                self.close_log = []
                self.pre_backoff_position = None
                self.plateau_recovery = False
                self.rescue_temp = None
                self._rebase(self.position)
                next_phase = self.recover_phase if below else PHASE_REGULATE
                self._set_phase(next_phase, elapsed, "fire recovered")
            elif recovery_elapsed >= self.recovery_time or still_falling:
                # More air didn't help: the fire is fuel-limited, not starved. Undo the
                # failed back-off immediately instead of wasting minutes crawling back
                # through the stroke that was already closed.
                restore_note = ""
                if (
                    self.pre_backoff_position is not None
                    and self.pre_backoff_position > self.position
                ):
                    old_pos = self.position
                    self.position = self.pre_backoff_position
                    self.pi_position = self.position
                    self._rebase(self.position)
                    restore_note = " (restoring vent %.3f -> %.3f)" % (old_pos, self.position)
                self.pre_backoff_position = None
                self.plateau_recovery = False
                self.rescue_temp = None
                if self.peaked_near_target:
                    self._set_phase(
                        PHASE_COALS,
                        elapsed,
                        "no response to back-off: coal stage" + restore_note,
                    )
                else:
                    self._set_phase(
                        PHASE_STALLED,
                        elapsed,
                        "fire did not recover after back-off" + restore_note,
                    )
            return

        if self.phase == PHASE_STALLED:
            if temp < self.stall_low:
                self.stall_low = temp
            recovering = rising and (
                not below or temp >= self.stall_low + self.stall_recovery_rise
            )
            if self._confirmed(recovering, dt):
                # Logs adjusted or kindling added: regulate holds the vent below target and
                # closes once on course for it. Recent closing steps are kept, so a relapse soon
                # after gets a back-off.
                self.last_error = error
                self.pi_position = self.position
                self._rebase(self.position)
                self._set_phase(PHASE_REGULATE, elapsed, "fire recovering")
                return

        # stalled and coals: close at the linear closer rate
        if self.time_range > 0 and self.position < 1.0:
            if self.phase == PHASE_STALLED and (
                not self.close_log or now - self.close_log[-1][0] >= 10
            ):
                # A closing step for stall attribution, at most every 10 s to bound the log
                self._log_close(now, self.position)
            self.position = min(1.0, self.position + dt / self.time_range)

    def _regulate_adaptive(
        self, now, dt, elapsed, temp, trend_per_min, below, rising, falling, error
    ):
        """Trend-modulated closing rate with a bounded-lead integral overshoot guard (no dither):
          baseline  below target, scales the linear closer rate with the fire's rise rate: holds
                    when flat/falling, tapers 0.25x..0.75x for slow-to-moderate climbs so weak
                    fires aren't choked and slow climbers never stall wide open, and closes at
                    full linear rate near target or when climbing briskly below 200C (excess-air
                    regime). Near/above target closes at 1.0x unless falling.
          guard     when the bounded prediction (T + clip(horizon * slope, +/-max_lead)) exceeds
                    target, closes faster via integral action (no proportional noise ratcheting),
                    up to max_close_rate.
        Back-off uses the same deliberate-close rule as trim mode."""
        base_rate = 1.0 / self.time_range if self.time_range > 0 else 0.0
        if below:
            if temp < self.cold_hold_temp and self.position >= self.early_position:
                # Hold at early_position after an early cold-start catch until the firebox is hot
                rate_factor = 0.0
            elif trend_per_min <= self.plateau_slope:
                # Halt closing as soon as the climb flattens into the plateau band
                rate_factor = 0.0
            elif trend_per_min < self.climb_ref:
                span = self.climb_ref - self.plateau_slope
                frac = (trend_per_min - self.plateau_slope) / span if span > 0 else 1.0
                rate_factor = 0.25 + 0.5 * frac
            elif temp < 200.0 and self.position < 0.4:
                # Below 200C from mostly open, excess air cools the flame: close at full linear rate
                rate_factor = 1.0
            else:
                rate_factor = 0.75
        else:
            rate_factor = 1.0 if trend_per_min >= -self.plateau_slope else 0.0

        base_step = rate_factor * base_rate * dt
        max_step = self.max_close_rate * dt / 60

        guard_step = 0.0
        if error > 0 and self.position < 1.0:
            # Integral-only guard: symmetric to zero-mean noise (no proportional ratcheting)
            guard_step = min(max_step, self.ki * error * dt / 60)

        step = min(max_step, max(base_step, guard_step))
        if step > 0 and self.position < 1.0:
            # Count a guard step as a deliberate close only when it meaningfully accelerates
            # beyond the routine linear closer rate (avoids false back-offs from routine
            # baseline creep when a cold-start or small load naturally burns down below target)
            deliberate = guard_step > max(base_step, base_rate * dt) * 1.5
            if deliberate:
                self.big_close_time = now
                if not self.close_log or now - self.close_log[-1][0] >= 10:
                    self._log_close(now, self.position)
            self.position = min(1.0, self.position + step)
            self.pi_position = self.position

        recent_big_close = (
            self.big_close_time is not None and now - self.big_close_time <= self.stall_window
        )
        # Gate decline confirmation on slope < 0 so a turning fire isn't tripped by stale 300s trend
        if self._confirmed(below and falling and self.slope < 0, dt):
            if recent_big_close:
                self._back_off(now, elapsed)
            elif self._can_low_backoff():
                self.low_rescues += 1
                self._back_off(now, elapsed)
            elif self.peaked_near_target:
                self._set_phase(PHASE_COALS, elapsed, "coal stage")
            else:
                self._set_phase(PHASE_STALLED, elapsed, "fire peaked below target")
            return
        self._check_plateau_stall(elapsed, dt, below, rising, falling, recent_big_close)

    def _regulate_trim(self, now, dt, elapsed, temp, below, rising, falling, error):
        """Regulate by the linear closer with a bounded trim:
          baseline  closes at the linear closer rate (time_range per full stroke), from where the
                    vent was when regulating started (after the early close, a manual move or a
                    back-off)
          guard     a short prediction over the target closes faster, up to max_close_rate
          trim      while climbing below the target, the vent alternates +/- the dither around
                    baseline + trim every probe_period. Each period's rise rate (after the
                    response delay) and mean position give, from second differences of three
                    periods, the effect of closing on the rise rate with any steady drift of
                    either cancelled; the trim moves dither toward the faster climb, within
                    +/- trim_band.
        The dither grows with the baseline's closing per period, so each switch still moves the
        vent back past the actuator deadband (on 18 Oct 2026 a fixed +/-0.05 at a 30 min Closing
        Duration never re-opened the vent, and the trim followed noise).

        A drop below the target backs off only after a deliberate close (the early close, the
        guard, a manual close) within stall_window, or when the fire never came near the target;
        a burn-out under the schedule's routine closing is the coal stage (both burns of 18 Oct
        2026 backed off as the fuel ran out)."""
        creep = dt / self.time_range if self.time_range > 0 else 0.0
        # Allow baseline to reach 1.0 - trim so a negative trim never traps the vent below 1.0,
        # and gate guard/probing on the effective position (baseline + trim) rather than baseline
        base_limit = max(1.0, 1.0 - self.trim)
        if self.baseline + self.trim < 1.0:
            self.baseline = min(base_limit, self.baseline + creep)
        base_pos = self.baseline + self.trim
        if error > 0 and base_pos < 1.0:
            # Only a guard step that actually closes the vent is a deliberate close: on 24 Oct
            # 2026 the guard held a closed vent over the target for 40 min, and the burn-out after
            # backed off as if the guard had starved it
            step = min(self.max_close_rate * dt / 60, self.ki * error * dt / 60)
            if step > 0:
                self.baseline = min(base_limit, self.baseline + step)
                base_pos = self.baseline + self.trim
                self.big_close_time = now
        amp = self._dither()
        if below and not falling and self.dither > 0 and base_pos + amp < 0.98:
            self._probe(now)
        else:
            self.probe_sign = 0
            self.probe_start = None
            self.probe_rates = []
        position = min(1.0, max(0.0, base_pos + self.probe_sign * amp))
        if self.probe_start is not None and now - self.probe_start >= self.probe_delay:
            measured_pos = (
                self._actual_position if self._actual_position is not None else position
            )
            self.probe_sum += measured_pos
            self.probe_count += 1
        if position > self.position + creep + 1e-6:
            # A closing step beyond the creep, remembered to attribute a later drop to it
            if not self.close_log or now - self.close_log[-1][0] >= 10:
                self._log_close(now, self.position)
        self.position = position
        self.pi_position = position

        recent_big_close = (
            self.big_close_time is not None and now - self.big_close_time <= self.stall_window
        )
        backoff_eligible = recent_big_close or (
            bool(self.close_log) and not self.peaked_near_target
        )
        if self._confirmed(below and falling and self.slope < 0, dt):
            if backoff_eligible:
                self._back_off(now, elapsed)
            elif self.peaked_near_target:
                self._set_phase(PHASE_COALS, elapsed, "coal stage")
            else:
                self._set_phase(PHASE_STALLED, elapsed, "fire peaked below target")
            return
        self._check_plateau_stall(elapsed, dt, below, rising, falling, backoff_eligible)

    def _dither(self):
        """Probe amplitude: at least dither, and enough that switching from +amplitude to
        -amplitude still re-opens the vent past the actuator deadband after the baseline's
        closing over one period"""
        creep = self.probe_period / self.time_range if self.time_range > 0 else 0.0
        return max(self.dither, (ACTUATOR_DEADBAND + creep) / 2 + 0.01)

    def _probe(self, now):
        "One step of the trim probe; see _regulate_trim"
        if self.probe_start is None:
            self.probe_start = now
            self.probe_sign = 1
            self.probe_rates = []
            self.probe_sum, self.probe_count = 0.0, 0
            return
        if now - self.probe_start < self.probe_period:
            return
        rate = self._least_squares_slope(self.probe_start + self.probe_delay) * 60
        if self.probe_count:
            mean_position = self.probe_sum / self.probe_count
            self.probe_rates = (self.probe_rates + [(mean_position, rate)])[-3:]
        if len(self.probe_rates) == 3:
            (p0, r0), (p1, r1), (p2, r2) = self.probe_rates
            position_curvature = 2 * p1 - p0 - p2
            if abs(position_curvature) >= self.dither:
                # Rise rate change per vent fraction closed, steady drifts cancelled
                gain = (2 * r1 - r0 - r2) / position_curvature
                effect = gain * self.dither
                if abs(effect) >= self.trim_threshold:
                    old = self.trim
                    step = self.dither if effect > 0 else -self.dither
                    self.trim = max(-self.trim_band, min(self.trim_band, self.trim + step))
                    if self.trim != old:
                        self._log_event(
                            "trim %+.2f -> %+.2f: closing %.2f changes the rise by %+.1f/min"
                            % (old, self.trim, self.dither, effect)
                        )
        self.probe_sign = -self.probe_sign
        self.probe_start = now
        self.probe_sum, self.probe_count = 0.0, 0

    def _back_off(self, now, elapsed, from_plateau=False):
        "Re-open to where the vent was before the recent closing steps, limited to backoff_limit"
        if self.rescues >= self.max_rescues:
            reason = "starved again after %d back-offs" % self.rescues
            self._set_phase(PHASE_STALLED, elapsed, reason)
            return
        old_position = self.position
        # Trim mode (and low-temp back-offs in adaptive mode) can back off with no closing step
        # logged in close_log: re-open by backoff_limit
        earlier_position = self.close_log[0][1] if self.close_log else 0.0
        self.position = max(earlier_position, self.position - self.backoff_limit)
        self.rescues += 1
        self.rescue_time = now
        self.rescue_temp = self.filtered_temp
        self.plateau_recovery = from_plateau
        self.pre_backoff_position = old_position
        self.recover_phase = self.phase
        self._rebase(self.position)
        prefix = "low-temp plateau" if from_plateau else "starved by closing"
        reason = "%s, back-off %.3f -> %.3f" % (prefix, old_position, self.position)
        self._set_phase(PHASE_RECOVERING, elapsed, reason)
        self.close_log = []

    def get_status(self):
        "Controller diagnostics for Home Assistant and logging"
        return {
            "phase": self.phase if self.start_time is not None else "stopped",
            "fire_stalled": self.start_time is not None and self.fire_stalled,
            "target": self.target,
            "temperature": self.filtered_temp,
            "predicted": self.predicted_temp,
            "slope": self.slope * 60,  # degC per minute
            "position": self.position,
            "rescues": self.rescues,
        }
