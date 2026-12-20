import os
import time

try:
    import adafruit_logging as logging
except ImportError:
    import logging

from state_machine import State, StateMachine
from vent_mover import StepMover

logger = logging.getLogger(__name__)


class VentFunctionABC():
    """Abstract base class for an adjustable air vent position vs time function. Calculates the desired
    position of the air vent, from 0.0 to 1.0, at the current time.

    To allow for manual overriding of the computed trajectory, the function may be adjusted to a new
    position, resulting in a change of the end time to reach the closed position such that the new
    computed trajectory continues at the same rate.
    """

    def __init__(self, time_range=30*60, time_func=time.time):
        self.time_range = time_range
        self.time_func = time_func
        self.start_time = None
        self.time_adjustment = 0

    def start(self, vent_current_position):
        self.start_time = self.time_func()
        self.start_position = vent_current_position
        self.time_adjustment = 0

    def get_position(self):
        "Calculates the position at the current (adjusted) time"
        raise NotImplementedError

    def inverse(self, position) -> float:
        "Returns the time for given position in range (0, time_range)"
        raise NotImplementedError

    def get_elapsed_time(self):
        "Get time since start() was called, un-adjusted"
        if self.start_time is None:
            return 0
        return self.time_func() - self.start_time

    def get_adjusted_time(self):
        "Get adjusted elapsed time since start in range of 0 to time_range"
        if self.start_time is None:
            return 0
        elapsed_time = self.time_func() + self.time_adjustment - self.start_time
        # logger.debug("Function elapsed_time=%d", elapsed_time)
        return elapsed_time

    def adjust(self, new_position):
        new_position = max(0.0, min(new_position,1.0))
        self.time_adjustment = self.inverse(new_position) - self.time_func() + self.start_time
        logger.info("Function adjust: time_adjustment=%d", self.time_adjustment)

    def save_state(self):
        """State needed to resume after a soft reboot, as a JSON-able dict. Times are saved as
        ages in seconds, as the clock behind time_func may restart with the program."""
        return {
            "time_range": self.time_range,
            "age": self._age(self.start_time),
            "start_position": getattr(self, "start_position", None),
            "time_adjustment": self.time_adjustment,
        }

    def restore_state(self, state, downtime):
        """Resume from save_state() output. downtime: seconds between the save and now."""
        self._restore_now = self.time_func() - downtime
        self.time_range = state["time_range"]
        self.start_time = self._time(state["age"])
        self.start_position = state["start_position"]
        self.time_adjustment = state["time_adjustment"]

    def _age(self, timestamp):
        "Seconds before now of a time_func() timestamp, for save_state()"
        return None if timestamp is None else round(self.time_func() - timestamp, 2)

    def _time(self, age):
        "time_func() timestamp of an age saved by save_state(), during restore_state()"
        return None if age is None else self._restore_now - age


class LinearVentFunction(VentFunctionABC):
    """Closes at a constant rate of 1.0 / time_range (a full stroke takes time_range seconds)."""

    def inverse(self, position):
        return (position - self.start_position) * self.time_range

    def get_position(self):
        if self.time_range <= 0:
            return 1.0
        target_pos = self.start_position + self.get_adjusted_time() / self.time_range
        target_pos = max(0.0, min(target_pos, 1.0))
        return target_pos


class Monitoring(State):

    def __init__(self, min_steps=None, override_sensitivity=0.01):
        super().__init__("monitoring")
        self.min_steps = (
            int(os.getenv("VENT_MIN_STEPS", 8)) if min_steps is None else int(min_steps)
        )
        self.override_sensitivity = override_sensitivity

    def enter(self, machine):
        "Record the initial vent position for override detection"
        hardware = machine.data["hardware"]
        vent = machine.data["vent"]
        vent.update_from_hardware(hardware.read_raw_angle())
        self.vent_position = vent.get_position()
        logger.info("Monitoring: vent_position=%.3f", self.vent_position)
        hardware.set_pixel_blue()

    def resume(self, machine):
        "Update vent_position to prevent erroneous override detection"
        hardware = machine.data["hardware"]
        vent = machine.data["vent"]
        vent.update_from_hardware(hardware.read_raw_angle())
        self.vent_position = vent.get_position()
        machine.data["stall_cooldown_until"] = 0

    def update(self, machine):
        hardware = machine.data["hardware"]
        vent = machine.data["vent"]
        func = machine.data["function"]
        machine.mqtt_loop()
        vent.update_from_hardware(hardware.read_raw_angle())

        # Override detection
        displacement = vent.get_position() - self.vent_position
        if abs(displacement) > self.override_sensitivity:
            logger.debug("monitoring: displacement=%.3f", displacement)
            machine.set_state("override")
        else:
            # Should initiate motion?
            ideal_position = func.get_position()
            cooldown_until = machine.data.get("stall_cooldown_until", 0)
            if cooldown_until:
                now = func.time_func()
                stall_target = machine.data.get("stall_target")
                if now < cooldown_until and (
                    stall_target is None or abs(ideal_position - stall_target) < 0.05
                ):
                    return
                machine.data["stall_cooldown_until"] = 0
            steps = vent.move_to_position(ideal_position)[0]
            if steps >= self.min_steps or ideal_position > 0.999:
                logger.debug("ideal_position=%.4f, steps=%d, displacement=%.3f", ideal_position, steps, displacement)
                # Initiate motion
                machine.set_state("closing")

    def handle_move_request(self, machine, target_position):
        "Always allow manual move requests while monitoring"
        return True

class Override(State):
    """Wait for externally-actuated motion to stop.
    """

    def __init__(self, open_position_threshold = 0.1, sensitivity = 0.005, settle_time = 3.0):
        super().__init__("override")
        self.open_position_threshold = open_position_threshold
        self.sensitivity = sensitivity
        self.settle_time = settle_time

    def enter(self, machine):
        logger.info("Detected manual override")
        hardware = machine.data["hardware"]
        vent = machine.data["vent"]
        vent.update_from_hardware(hardware.read_raw_angle())
        self.vent_position = vent.get_position()
        hardware.set_pixel_green()
        self.last_check_time = time.time()
        logger.info("Override: vent_position=%.3f", self.vent_position)

    def update(self, machine):
        hardware = machine.data["hardware"]
        vent = machine.data["vent"]
        machine.mqtt_loop()

        # Override detection
        vent.update_from_hardware(hardware.read_raw_angle())
        position = vent.get_position()
        displacement = position - self.vent_position
        if abs(displacement) > self.sensitivity:
            # Movement observed - update vent position and indicate vent is open if it is
            self.last_check_time = time.time()
            self.vent_position = position
            if position < self.open_position_threshold:
                # Indicate vent is open
                hardware.set_pixel_color((0, 64, 64))  # teal
        elif time.time() - self.last_check_time > self.settle_time:
            # No movement ovserved for the settling time
            func = machine.data["function"]
            if machine.data["vent_closed"] and position < self.open_position_threshold:
                # Vent moved open - reset function to start
                func.start(position)
                machine.data["vent_closed"] = False
                logger.info("Override: vent moved open - reset function to start")
            else:
                func.adjust(position)
                logger.info("Override: adjusted function to position %.3f", position)
            machine.data["stall_cooldown_until"] = 0
            machine.set_state("monitoring")


class Closing(State):
    """Move the air vent to the function's target position using chunked, stall-protected steps."""

    def __init__(
        self,
        min_steps=None,
        overshoot=None,
        closed_threshold=0.999,
        move_chunk=15,
        stall_cooldown=None,
    ):
        super().__init__("closing")
        self.closed_threshold = closed_threshold
        self.stall_cooldown = (
            float(os.getenv("VENT_STALL_COOLDOWN", 60.0))
            if stall_cooldown is None
            else float(stall_cooldown)
        )
        resolved_min_steps = (
            int(os.getenv("VENT_CLOSING_MIN_STEPS", 5))
            if min_steps is None
            else int(min_steps)
        )
        self.mover = StepMover(
            min_steps=resolved_min_steps,
            overshoot=overshoot,
            move_chunk=move_chunk,
        )

    def enter(self, machine):
        hardware = machine.data["hardware"]
        hardware.set_pixel_red()
        func = machine.data["function"]
        self.ideal_position = func.get_position()
        self.mover.reset()
        logger.info("Closing to position %.3f", self.ideal_position)

    def update(self, machine):
        machine.mqtt_loop()
        hardware = machine.data["hardware"]
        vent = machine.data["vent"]
        func = machine.data["function"]
        self.ideal_position = func.get_position()
        if self.ideal_position < self.closed_threshold:
            if self.mover.step_toward(hardware, vent, self.ideal_position):
                if self.mover.stalled and self.stall_cooldown > 0:
                    machine.data["stall_cooldown_until"] = (
                        func.time_func() + self.stall_cooldown
                    )
                    machine.data["stall_target"] = self.ideal_position
                    logger.warning(
                        "Closing: pausing retries for %.0fs after stall toward %.3f",
                        self.stall_cooldown,
                        self.ideal_position,
                    )
                else:
                    machine.data["stall_cooldown_until"] = 0
                machine.set_state("monitoring")
        else:
            machine.set_state("closed")

    def exit(self, machine):
        self.mover.release(machine.data["hardware"])

    def handle_move_request(self, machine, target_position):
        "Allow manual move requests while closing"
        return True


class Closed(State):
    """Final state reached after air vent is fully closed. On entry seats the vent closed,
    then waits until the air vent is moved to full open and resets function.
    """

    def __init__(
        self, open_position_threshold=0.1, extra_steps=None, sensitivity=0.001,
        reopen_threshold=0.98, move_chunk=15,
    ):
        super().__init__("closed")
        self.open_position_threshold = open_position_threshold
        self.reopen_threshold = reopen_threshold
        self.extra_steps = (
            int(os.getenv("VENT_CLOSED_EXTRA_STEPS", 7))
            if extra_steps is None
            else int(extra_steps)
        )
        self.sensitivity = sensitivity
        self.move_chunk = move_chunk

    def enter(self, machine):
        hardware = machine.data["hardware"]
        vent = machine.data["vent"]
        hardware.set_pixel_white(64)
        machine.mqtt_loop()
        vent.update_from_hardware(hardware.read_raw_angle())
        steps, direction, _, _ = vent.move_to_position(1.0)
        # Only drive further closed when not already at or past the closed stop
        if direction == vent.DIR_CLOSE and (steps > 0 or vent.get_position() < 1.0):
            remaining = steps + self.extra_steps
            while remaining > 0:
                chunk = min(remaining, self.move_chunk)
                remaining -= chunk
                hardware.close_vent(chunk, release=(remaining == 0))
                vent.update_from_hardware(hardware.read_raw_angle())
            time.sleep(0.1)
            vent.update_from_hardware(hardware.read_raw_angle())
        self.last_position = vent.get_position()
        machine.data["vent_closed"] = True
        logger.info("Closed")

    def update(self, machine):
        hardware = machine.data["hardware"]
        vent = machine.data["vent"]

        machine.mqtt_loop()

        vent.update_from_hardware(hardware.read_raw_angle())
        vent_position = vent.get_position()
        if vent_position < self.open_position_threshold:
            func = machine.data["function"]
            func.start(vent_position)
            machine.data["vent_closed"] = False
            machine.set_state("monitoring")
        elif vent_position < self.last_position - 0.01:
            # Vent is moving open
            machine.set_state("override")
        else:
            # The function may ask for the vent to open again, e.g. a temp_control back-off when
            # the fire sags after closing. The Closing state moves in either direction.
            ideal_position = machine.data["function"].get_position()
            if ideal_position < self.reopen_threshold:
                logger.info("Closed: function requests position %.3f", ideal_position)
                machine.data["vent_closed"] = False
                machine.set_state("closing")

    def handle_move_request(self, machine, target_position):
        "Always allow manual move requests while closed"
        return True

    def resume(self, machine):
        "Sync last_position after a manual HA move so we don't trigger a spurious override"
        hardware = machine.data["hardware"]
        vent = machine.data["vent"]
        vent.update_from_hardware(hardware.read_raw_angle())
        self.last_position = vent.get_position()
        if self.last_position < self.reopen_threshold:
            machine.data["vent_closed"] = False
            machine.set_state("monitoring")


class VentCloser(State):
    """
    Closes the air vent gradually according to a provided function.
    """

    def __init__(self, function, name="timed_close"):
        super().__init__(name)
        self.machine = StateMachine()
        self.machine.add_state(Monitoring())
        self.machine.add_state(Override())
        self.machine.add_state(Closing())
        self.machine.add_state(Closed())
        self.machine.data["function"] = function
        self.machine.data["vent_closed"] = False

    def handle_move_request(self, machine, target_position):
        # Deligate to sub-states
        if self.machine.handle_move_request(target_position):
            # Allow interruption
            machine.data["target_position"] = target_position
            machine.push_state("move_vent")
            return True
        return False

    def enter(self, machine):
        for key in "vent", "hardware", "mqtt_client":
            self.machine.data[key] = machine.data[key]
        hardware = machine.data["hardware"]
        vent = machine.data['vent']
        vent.update_from_hardware(hardware.read_raw_angle())
        function = self.machine.data["function"]

        # Normal start
        function.start(vent.get_position())

        self.machine.set_state("monitoring")
        logger.info("%s entered", self.name)

    def resume(self, machine):
        "Resume current sub-state after adjusting function for new position"
        hardware = machine.data["hardware"]
        vent = machine.data['vent']
        vent.update_from_hardware(hardware.read_raw_angle())
        function = self.machine.data["function"]

        # Resuming logic: Adjust function to current position
        function.adjust(vent.get_position())
        self.machine.states[self.machine.current_state].resume(self.machine)
        logger.info("%s resumed", self.name)

    def restore(self, machine, vent_closed):
        """Re-enter after a soft reboot with the function already restored (no start()).
        Monitoring takes it from there: closing, or straight to closed if the function says so."""
        for key in "vent", "hardware", "mqtt_client":
            self.machine.data[key] = machine.data[key]
        self.machine.data["vent_closed"] = vent_closed
        self.machine.set_state("monitoring")
        logger.info("%s resumed after reload", self.name)

    def exit(self, machine):
        logger.info("exit %s", self.name)

    def update(self, machine):
        self.machine.update()
