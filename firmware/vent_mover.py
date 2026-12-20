import os

try:
    import adafruit_logging as logging
except ImportError:
    import logging

from state_machine import State

logger = logging.getLogger(__name__)


class StepMover:
    """Chunked, stall-protected closed-loop stepper positioning helper.

    Shared by MoveVentState and VentCloser's Closing state so every move:
      - executes in bounded chunks (keeping MQTT responsive and encoder tracking current),
      - applies overshoot only on the final chunk to counter friction/springback without
        oscillating, and
      - detects mechanical stalls via encoder progress rather than hammering the motor.
    """

    def __init__(
        self,
        min_steps=3,
        overshoot=None,
        move_chunk=15,
        max_updates=3,
        max_stalls=2,
        max_chunks=25,
    ):
        self.min_steps = min_steps
        self.overshoot = (
            int(os.getenv("VENT_OVERSHOOT", 5)) if overshoot is None else int(overshoot)
        )
        self.move_chunk = move_chunk
        self.max_updates = max_updates
        self.max_stalls = max_stalls
        self.max_chunks = max_chunks
        self.reset()

    def reset(self):
        self.update_counter = self.max_updates
        self.stall_count = 0
        self.chunk_count = 0
        self.stalled = False

    def release(self, hardware):
        "Release stepper coils so they are never left energized between moves"
        motor = getattr(hardware, "motor", None)
        if motor is not None:
            motor.release()

    def step_toward(self, hardware, vent, target_position):
        """Advance one chunk toward target_position.

        Returns True when the move is finished (target reached, stalled, or limit hit),
        False if more chunks are needed.
        """
        vent.update_from_hardware(hardware.read_raw_angle())
        steps, direction, _, _ = vent.move_to_position(target_position)

        if steps <= self.min_steps or self.update_counter <= 0:
            self.release(hardware)
            return True
        if self.chunk_count >= self.max_chunks:
            logger.warning(
                "StepMover: max chunks (%d) reached at %.3f (target %.3f)",
                self.max_chunks,
                vent.get_position(),
                target_position,
            )
            self.release(hardware)
            return True

        is_final_chunk = steps <= self.move_chunk
        chunk = steps + self.overshoot if is_final_chunk else self.move_chunk
        # Hold coils between intermediate chunks so multi-chunk moves don't pay linkage
        # windup/springback on every chunk; release once on the final chunk or on abort
        if direction == vent.DIR_OPEN:
            logger.debug(
                "StepMover: opening %d steps (rem=%d, counter=%d)",
                chunk,
                steps,
                self.update_counter,
            )
            hardware.open_vent(chunk, release=is_final_chunk)
        elif direction == vent.DIR_CLOSE:
            logger.debug(
                "StepMover: closing %d steps (rem=%d, counter=%d)",
                chunk,
                steps,
                self.update_counter,
            )
            hardware.close_vent(chunk, release=is_final_chunk)

        self.chunk_count += 1
        if is_final_chunk:
            self.update_counter -= 1

        # Re-read encoder to verify physical progress (detect mechanical jam or slip)
        vent.update_from_hardware(hardware.read_raw_angle())
        new_steps, new_direction, _, _ = vent.move_to_position(target_position)
        if new_steps <= self.min_steps:
            if not is_final_chunk:
                self.release(hardware)
            return True

        progress = (steps - new_steps) if new_direction == direction else (steps + new_steps)
        min_expected = max(1, chunk // 4)
        if progress < min_expected:
            self.stall_count += 1
            logger.warning(
                "StepMover: low progress (%d/%d steps, stall %d/%d) at %.3f -> %.3f",
                progress,
                chunk,
                self.stall_count,
                self.max_stalls,
                vent.get_position(),
                target_position,
            )
            if self.stall_count >= self.max_stalls:
                self.stalled = True
                logger.error(
                    "StepMover: motor stalled at %.3f (target %.3f); aborting move",
                    vent.get_position(),
                    target_position,
                )
                if not is_final_chunk:
                    self.release(hardware)
                return True
        else:
            self.stall_count = 0

        if self.update_counter <= 0:
            if not is_final_chunk:
                self.release(hardware)
            return True
        return False


class MoveVentState(State):
    def __init__(self, min_steps=3, overshoot=None, max_updates=3, move_chunk=15):
        super().__init__("move_vent")
        self.target_position = None
        self.mover = StepMover(
            min_steps=min_steps,
            overshoot=overshoot,
            move_chunk=move_chunk,
            max_updates=max_updates,
        )

    def handle_move_request(self, machine, target_position):
        # If we are already moving, update the target and reset progress limits
        self.target_position = target_position
        self.mover.reset()
        logger.info("MoveVentState: target updated to %.3f", self.target_position)
        return True

    def enter(self, machine):
        self.target_position = machine.data.get("target_position")
        self.mover.reset()
        logger.info("Moving to %.3f", self.target_position)

    def update(self, machine):
        machine.mqtt_loop()
        hardware = machine.data["hardware"]
        vent = machine.data["vent"]

        if self.mover.step_toward(hardware, vent, self.target_position):
            logger.info("Target reached, popping state")
            machine.pop_state()

    def exit(self, machine):
        self.mover.release(machine.data["hardware"])
