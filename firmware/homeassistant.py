import os
import json
import wifi
import adafruit_logging as logging
from adafruit_minimqtt.adafruit_minimqtt import MMQTTStateError

try:
    from typing import Callable
except ImportError:
    pass

from state_machine import StateMachine
from airvent import Vent, create_vent_from_env
from measurement_buffer import MeasurementBuffer

logger = logging.getLogger(__name__)

discovery_prefix_default = os.getenv("HA_DISCOVERY_PREFIX", "homeassistant")


class HomeAssistant:
    def __init__(
        self,
        machine: StateMachine,
        topic_prefix: str,
        device_name: str,
        discovery_prefix: str = discovery_prefix_default,
        closed_threshold=3,
        measurement_buffer_interval: int = 15,
    ):
        self.discovery_prefix = discovery_prefix
        self.device_name = device_name
        self.topic_prefix = topic_prefix
        self.machine: StateMachine = machine
        self.vent: Vent = machine.data["vent"]
        self.mqtt_client = machine.data["mqtt_client"]
        self.saved_values = {}
        self.closed_threshold = closed_threshold
        self.last_thermal_stats = None
        self.measurement_buffer = MeasurementBuffer(measurement_buffer_interval)
        self.refresh_discovery = False

        # Use temporary Vent to determine the number of motor steps from open to closed
        # so we can match this to the range for the Home Assistant Valve integration
        temp_vent = create_vent_from_env()
        temp_vent.update_from_hardware(temp_vent.open_position)  # Fully open the valve
        steps, angle_delta, revs = temp_vent.close(1.0)  # Get steps to fully close
        self.position_open = steps

    def mqtt_discovery(self) -> dict[str, str]:
        discovery_topic = f"{self.discovery_prefix}/device/{self.device_name}/config"

        discovery_dict = {
            "dev": {
                "ids": self.device_name,
                "name": "Burnie",
            },
            "o": {
                "name": "Burnie",
            },
            "cmps": {
                "rssi": {
                    "name": "RSSI",
                    "p": "sensor",
                    "device_class": "signal_strength",
                    "unit_of_meas": "dBm",
                    "ent_cat": "diagnostic",
                    "unique_id": f"{self.device_name}_rssi",
                    "state_topic": f"{self.topic_prefix}/rssi/state",
                    "avty": [
                        {"topic": f"{self.topic_prefix}/status"},
                    ],
                },
                "encoder_magnet_detected": {
                    "name": "AS5600 magnet detected",
                    "p": "binary_sensor",
                    "ent_cat": "diagnostic",
                    "unique_id": f"{self.device_name}_encoder_md",
                    "state_topic": f"{self.topic_prefix}/encoder_md/state",
                    "icon": "mdi:magnet",
                    "avty": [
                        {"topic": f"{self.topic_prefix}/status"},
                    ],
                },
                "encoder_magnet_weak": {
                    "name": "AS5600 magnet weak",
                    "p": "binary_sensor",
                    "ent_cat": "diagnostic",
                    "unique_id": f"{self.device_name}_encoder_ml",
                    "state_topic": f"{self.topic_prefix}/encoder_ml/state",
                    "icon": "mdi:magnet",
                    "avty": [
                        {"topic": f"{self.topic_prefix}/status"},
                    ],
                },
                "encoder_magnet_strong": {
                    "name": "AS5600 magnet strong",
                    "p": "binary_sensor",
                    "ent_cat": "diagnostic",
                    "unique_id": f"{self.device_name}_encoder_mh",
                    "state_topic": f"{self.topic_prefix}/encoder_mh/state",
                    "icon": "mdi:magnet",
                    "avty": [
                        {"topic": f"{self.topic_prefix}/status"},
                    ],
                },
                "encoder_raw_angle": {
                    "name": "AS5600 raw angle",
                    "p": "sensor",
                    "ent_cat": "diagnostic",
                    "unique_id": f"{self.device_name}_encoder_raw_angle",
                    "state_topic": f"{self.topic_prefix}/encoder_raw_angle/state",
                    "icon": "mdi:rotate-right",
                    "avty": [
                        {"topic": f"{self.topic_prefix}/status"},
                    ],
                },
                "mem_free": {
                    "name": "Memory free",
                    "p": "sensor",
                    "device_class": "data_size",
                    "unit_of_measurement": "B",
                    "ent_cat": "diagnostic",
                    "unique_id": f"{self.device_name}_mem_free",
                    "state_topic": f"{self.topic_prefix}/mem_free/state",
                    "icon": "mdi:memory",
                    "avty": [
                        {"topic": f"{self.topic_prefix}/status"},
                    ],
                },
                "camera_ok": {
                    "name": "Camera OK",
                    "p": "binary_sensor",
                    "ent_cat": "diagnostic",
                    "unique_id": f"{self.device_name}_camera_ok",
                    "state_topic": f"{self.topic_prefix}/camera_ok/state",
                    "icon": "mdi:camera",
                    "avty": [
                        {"topic": f"{self.topic_prefix}/status"},
                    ],
                },
                "sequence_id": {
                    "name": "Stovelink Sequence",
                    "p": "sensor",
                    "ent_cat": "diagnostic",
                    "unique_id": f"{self.device_name}_seq_id",
                    "state_topic": f"{self.topic_prefix}/service/state",
                    "value_template": "{{ value_json.sequence_id }}",
                    "avty": [
                        {"topic": f"{self.topic_prefix}/status"},
                    ],
                },
                "timestamp_ms": {
                    "name": "Stovelink uptime",
                    "p": "sensor",
                    "device_class": "duration",
                    "unit_of_meas": "ms",
                    "ent_cat": "diagnostic",
                    "unique_id": f"{self.device_name}_timestamp_ms",
                    "state_topic": f"{self.topic_prefix}/service/state",
                    "value_template": "{{ value_json.timestamp_ms }}",
                    "avty": [
                        {"topic": f"{self.topic_prefix}/status"},
                    ],
                },
                "air_vent": {
                    "name": "Air Vent",
                    "p": "valve",
                    "unique_id": f"{self.device_name}_air_vent",
                    "reports_position": True,
                    "position_open": self.position_open,
                    "~": f"{self.topic_prefix}/air_vent",
                    "state_topic": "~/state",
                    "command_topic": "~/set",
                    "avty": [
                        {"topic": f"{self.topic_prefix}/status"},
                    ],
                },
                "reload": {
                    "name": "Reload",
                    "p": "button",
                    "unique_id": f"{self.device_name}_reload",
                    "command_topic": f"{self.topic_prefix}/command",
                    "payload_press": "reload",
                    "ent_cat": "config",
                    "icon": "mdi:restart",
                    "avty": [
                        {"topic": f"{self.topic_prefix}/status"},
                    ],
                },
                "operating_state": {
                    "name": "State Machine",
                    "p": "select",
                    "unique_id": f"{self.device_name}_state",
                    "command_topic": f"{self.topic_prefix}/command",
                    "state_topic": f"{self.topic_prefix}/state",
                    "options": [
                        "idle",
                        "timed_close",
                        "temp_control",
                    ],
                    "avty": [
                        {"topic": f"{self.topic_prefix}/status"},
                    ],
                },
                "closing_duration": {
                    "name": "Closing Duration",
                    "p": "number",
                    "unique_id": f"{self.device_name}_duration",
                    "command_topic": f"{self.topic_prefix}/duration/set",
                    "state_topic": f"{self.topic_prefix}/duration/state",
                    "device_class": "duration",
                    "unit_of_meas": "minutes",
                    "min": 5,
                    "max": 60,
                    "avty": [
                        {"topic": f"{self.topic_prefix}/status"},
                    ],
                },
                "target_temperature": {
                    "name": "Target Temperature",
                    "p": "number",
                    "unique_id": f"{self.device_name}_target_temperature",
                    "command_topic": f"{self.topic_prefix}/temp_control/target/set",
                    "state_topic": f"{self.topic_prefix}/temp_control/target/state",
                    "device_class": "temperature",
                    "unit_of_meas": "°C",
                    "min": 150,
                    "max": 400,
                    "step": 5,
                    "mode": "box",
                    "avty": [
                        {"topic": f"{self.topic_prefix}/status"},
                    ],
                },
                "controller_phase": {
                    "name": "Controller Phase",
                    "p": "sensor",
                    "unique_id": f"{self.device_name}_controller_phase",
                    "state_topic": f"{self.topic_prefix}/temp_control/phase/state",
                    "ent_cat": "diagnostic",
                    "avty": [
                        {"topic": f"{self.topic_prefix}/status"},
                    ],
                },
                "fire_stalled": {
                    "name": "Fire Stalled",
                    "p": "binary_sensor",
                    "device_class": "problem",
                    "unique_id": f"{self.device_name}_fire_stalled",
                    "state_topic": f"{self.topic_prefix}/temp_control/fire_stalled/state",
                    "avty": [
                        {"topic": f"{self.topic_prefix}/status"},
                    ],
                },
                "predicted_temperature": {
                    "name": "Predicted Max Temperature",
                    "p": "sensor",
                    "device_class": "temperature",
                    "unit_of_meas": "°C",
                    "unique_id": f"{self.device_name}_predicted_temperature",
                    "state_topic": f"{self.topic_prefix}/temp_control/predicted/state",
                    "ent_cat": "diagnostic",
                    "avty": [
                        {"topic": f"{self.topic_prefix}/status"},
                    ],
                },
                "tmp36": {
                    "name": "TMP36",
                    "p": "sensor",
                    "device_class": "temperature",
                    "unit_of_meas": "°C",
                    "unique_id": f"{self.device_name}_tmp36",
                    "state_topic": f"{self.topic_prefix}/tmp36/state",
                    "avty": [
                        {"topic": f"{self.topic_prefix}/status"},
                    ],
                },
                "thermal_camera": {
                    "name": "Thermal Camera DR",
                    "p": "camera",
                    "unique_id": f"{self.device_name}_thermal_camera_dynamic",
                    "topic": f"{self.topic_prefix}/thermal_camera/dynamic",
                    "image_encoding": "b64",
                    "avty": [
                        {"topic": f"{self.topic_prefix}/status"},
                    ],
                },
                "thermal_camera_static": {
                    "name": "Thermal Camera SR",
                    "p": "camera",
                    "unique_id": f"{self.device_name}_thermal_camera_static",
                    "topic": f"{self.topic_prefix}/thermal_camera/static",
                    "image_encoding": "b64",
                    "avty": [
                        {"topic": f"{self.topic_prefix}/status"},
                    ],
                },
                "thermal_temp_min": {
                    "name": "Thermal Min Temperature",
                    "p": "sensor",
                    "device_class": "temperature",
                    "unit_of_meas": "°C",
                    "unique_id": f"{self.device_name}_thermal_temp_min",
                    "state_topic": f"{self.topic_prefix}/thermal/min/state",
                    "avty": [
                        {"topic": f"{self.topic_prefix}/status"},
                    ],
                },
                "thermal_temp_max": {
                    "name": "Thermal Max Temperature",
                    "p": "sensor",
                    "device_class": "temperature",
                    "unit_of_meas": "°C",
                    "unique_id": f"{self.device_name}_thermal_temp_max",
                    "state_topic": f"{self.topic_prefix}/thermal/max/state",
                    "avty": [
                        {"topic": f"{self.topic_prefix}/status"},
                    ],
                },
                "thermal_temp_mean": {
                    "name": "Thermal Mean Temperature",
                    "p": "sensor",
                    "device_class": "temperature",
                    "unit_of_meas": "°C",
                    "unique_id": f"{self.device_name}_thermal_temp_mean",
                    "state_topic": f"{self.topic_prefix}/thermal/mean/state",
                    "avty": [
                        {"topic": f"{self.topic_prefix}/status"},
                    ],
                },
                "thermal_temp_median": {
                    "name": "Thermal Median Temperature",
                    "p": "sensor",
                    "device_class": "temperature",
                    "unit_of_meas": "°C",
                    "unique_id": f"{self.device_name}_thermal_temp_median",
                    "state_topic": f"{self.topic_prefix}/thermal/median/state",
                    "avty": [
                        {"topic": f"{self.topic_prefix}/status"},
                    ],
                },
                "burn_time": {
                    "name": "Burn time",
                    "p": "sensor",
                    "device_class": "duration",
                    "unit_of_meas": "s",
                    "unique_id": f"{self.device_name}_burn_time",
                    "state_topic": f"{self.topic_prefix}/service/state",
                    "value_template": "{{ value_json.combustion_time }}",
                    "avty": [
                        {"topic": f"{self.topic_prefix}/status"},
                    ],
                },
                "step_initial_delay": {
                    "name": "Step Initial Delay",
                    "p": "number",
                    "unique_id": f"{self.device_name}_step_initial_delay",
                    "command_topic": f"{self.topic_prefix}/step_params/initial_delay/set",
                    "state_topic": f"{self.topic_prefix}/step_params/initial_delay/state",
                    "unit_of_meas": "s",
                    "min": 0.01,
                    "max": 0.25,
                    "step": 0.001,
                    "mode": "box",
                    "ent_cat": "config",
                    "avty": [
                        {"topic": f"{self.topic_prefix}/status"},
                    ],
                },
                "step_min_delay": {
                    "name": "Step Min Delay",
                    "p": "number",
                    "unique_id": f"{self.device_name}_step_min_delay",
                    "command_topic": f"{self.topic_prefix}/step_params/min_delay/set",
                    "state_topic": f"{self.topic_prefix}/step_params/min_delay/state",
                    "unit_of_meas": "s",
                    "min": 0.01,
                    "max": 0.25,
                    "step": 0.001,
                    "mode": "box",
                    "ent_cat": "config",
                    "avty": [
                        {"topic": f"{self.topic_prefix}/status"},
                    ],
                },
                "step_final_delay": {
                    "name": "Step Final Delay",
                    "p": "number",
                    "unique_id": f"{self.device_name}_step_final_delay",
                    "command_topic": f"{self.topic_prefix}/step_params/final_delay/set",
                    "state_topic": f"{self.topic_prefix}/step_params/final_delay/state",
                    "unit_of_meas": "s",
                    "min": 0.01,
                    "max": 0.25,
                    "step": 0.001,
                    "mode": "box",
                    "ent_cat": "config",
                    "avty": [
                        {"topic": f"{self.topic_prefix}/status"},
                    ],
                },
                "step_acceleration": {
                    "name": "Step Acceleration",
                    "p": "number",
                    "unique_id": f"{self.device_name}_step_acceleration",
                    "command_topic": f"{self.topic_prefix}/step_params/acceleration/set",
                    "state_topic": f"{self.topic_prefix}/step_params/acceleration/state",
                    "unit_of_meas": "s",
                    "min": 0.001,
                    "max": 0.1,
                    "step": 0.001,
                    "mode": "box",
                    "ent_cat": "config",
                    "avty": [
                        {"topic": f"{self.topic_prefix}/status"},
                    ],
                },
                "step_deceleration": {
                    "name": "Step Deceleration",
                    "p": "number",
                    "unique_id": f"{self.device_name}_step_deceleration",
                    "command_topic": f"{self.topic_prefix}/step_params/deceleration/set",
                    "state_topic": f"{self.topic_prefix}/step_params/deceleration/state",
                    "unit_of_meas": "s",
                    "min": 0.001,
                    "max": 0.1,
                    "step": 0.001,
                    "mode": "box",
                    "ent_cat": "config",
                    "avty": [
                        {"topic": f"{self.topic_prefix}/status"},
                    ],
                },
                "vent_overshoot": {
                    "name": "Vent Overshoot",
                    "p": "number",
                    "unique_id": f"{self.device_name}_vent_overshoot",
                    "command_topic": f"{self.topic_prefix}/vent_params/overshoot/set",
                    "state_topic": f"{self.topic_prefix}/vent_params/overshoot/state",
                    "unit_of_meas": "steps",
                    "min": 0,
                    "max": 15,
                    "step": 1,
                    "mode": "box",
                    "ent_cat": "config",
                    "avty": [
                        {"topic": f"{self.topic_prefix}/status"},
                    ],
                },
                "closed_extra_steps": {
                    "name": "Closed Extra Steps",
                    "p": "number",
                    "unique_id": f"{self.device_name}_closed_extra_steps",
                    "command_topic": f"{self.topic_prefix}/vent_params/closed_extra_steps/set",
                    "state_topic": f"{self.topic_prefix}/vent_params/closed_extra_steps/state",
                    "unit_of_meas": "steps",
                    "min": 0,
                    "max": 15,
                    "step": 1,
                    "mode": "box",
                    "ent_cat": "config",
                    "avty": [
                        {"topic": f"{self.topic_prefix}/status"},
                    ],
                },
                "position_error": {
                    "name": "Position Error",
                    "p": "sensor",
                    "unit_of_meas": "°",
                    "unique_id": f"{self.device_name}_position_error",
                    "state_topic": f"{self.topic_prefix}/position_error/state",
                    "ent_cat": "diagnostic",
                    "icon": "mdi:delta",
                    "avty": [
                        {"topic": f"{self.topic_prefix}/status"},
                    ],
                },
            },
            "qos": 0,
        }

        discovery_json = json.dumps(discovery_dict)

        return {"topic": discovery_topic, "message": discovery_json}

    def publish(self, topic, message):
        "Publish a message to an MQTT topic, handling MMQTTStateErrors"
        try:
            self.mqtt_client.publish(topic, message)
        except MMQTTStateError as e:
            logger.warning("MMQTTStateError during MQTT publication: %s", e)

    def ha_status(self, message):
        if message == "online":
            # Prepare to resend discovery
            logger.info("Received Home Assistant birth message")
            self.refresh_discovery = True
            self.clear_cached_state()

    def set_air_vent(self, message):
        "Attempt to move the air vent to the requested position"
        logger.debug("set_air_vent: %s", message)
        try:
            vent_position = 1.0 - float(message) / self.position_open
            vent_position = max(0.0, min(vent_position, 1.0))

            if self.machine.handle_move_request(vent_position):
                logger.info(
                    "Set vent request accepted: vent_position=%.3f", vent_position
                )
            else:
                logger.warning(
                    "Set vent request rejected by state %s", self.machine.current_state
                )

        except ValueError as ve:
            logger.error("set_air_vent: %s", ve)

    def set_duration(self, message):
        """Closing duration of the linear closer. Also sets the closing rate of temp_control's
        stalled and coals phases."""
        try:
            for name in ("timed_close", "temp_control"):
                state = self.machine.states.get(name)
                if state:
                    state.machine.data["function"].time_range = int(message) * 60
            logger.info("Set closing duration to %d seconds", int(message) * 60)
        except Exception as e:
            logger.error("set_duration: %s", e)

    def get_temp_function(self):
        "The temperature target controller, or None if the temp_control mode is not configured"
        temp_control = self.machine.states.get("temp_control")
        if temp_control:
            return temp_control.machine.data.get("function")
        return None

    def set_target_temperature(self, message):
        try:
            function = self.get_temp_function()
            target = max(150.0, min(float(message), 400.0))
            if hasattr(function, "set_target"):
                function.set_target(target)
            else:
                function.target = target
            logger.info("Set target temperature to %.0fC", function.target)
        except Exception as e:
            logger.error("set_target_temperature: %s", e)

    def set_step_param(
        self, param_name: str, min_value: float, max_value: float, message: str
    ):
        """
        Update a step_params parameter with validation.

        Args:
            param_name: Name of parameter in step_params dict
            min_value: Minimum allowed value
            max_value: Maximum allowed value
            message: MQTT message containing the new value
        """
        try:
            value = float(message)
            # Validate and clamp to range
            value = max(min_value, min(value, max_value))
            hardware = self.machine.data["hardware"]
            hardware.step_params[param_name] = value
            logger.info("Set step_params %s to %.4f s", param_name, value)
        except ValueError as e:
            logger.error("set_step_param %s: %s", param_name, e)

    def _get_vent_overshoot(self):
        for name in ("temp_control", "timed_close"):
            state = self.machine.states.get(name)
            if state is not None and hasattr(state, "machine"):
                closing = state.machine.states.get("closing")
                if closing is not None:
                    return closing.mover.overshoot
        move_state = self.machine.states.get("move_vent")
        if move_state is not None:
            return move_state.mover.overshoot
        return None

    def _get_closed_extra_steps(self):
        for name in ("temp_control", "timed_close"):
            state = self.machine.states.get(name)
            if state is not None and hasattr(state, "machine"):
                closed = state.machine.states.get("closed")
                if closed is not None:
                    return closed.extra_steps
        return None

    def set_vent_overshoot(self, message: str):
        "Update final-chunk overshoot (steps) on Closing and MoveVentState"
        try:
            value = max(0, min(int(round(float(message))), 15))
            move_state = self.machine.states.get("move_vent")
            if move_state is not None:
                move_state.mover.overshoot = value
            for name in ("timed_close", "temp_control"):
                state = self.machine.states.get(name)
                if state is not None and hasattr(state, "machine"):
                    closing = state.machine.states.get("closing")
                    if closing is not None:
                        closing.mover.overshoot = value
            logger.info("Set vent overshoot to %d steps", value)
        except ValueError as e:
            logger.error("set_vent_overshoot: %s", e)

    def set_closed_extra_steps(self, message: str):
        "Update extra seating steps used when entering Closed"
        try:
            value = max(0, min(int(round(float(message))), 15))
            for name in ("timed_close", "temp_control"):
                state = self.machine.states.get(name)
                if state is not None and hasattr(state, "machine"):
                    closed = state.machine.states.get("closed")
                    if closed is not None:
                        closed.extra_steps = value
            logger.info("Set closed extra_steps to %d steps", value)
        except ValueError as e:
            logger.error("set_closed_extra_steps: %s", e)

    def get_command_handlers(self) -> dict[str, Callable[[str], None]]:
        "Provide the callbacks for MQTT command_topics"
        return {
            f"{self.topic_prefix}/air_vent/set": self.set_air_vent,
            f"{self.topic_prefix}/duration/set": self.set_duration,
            f"{self.topic_prefix}/temp_control/target/set": self.set_target_temperature,
            f"{self.topic_prefix}/step_params/initial_delay/set": (
                lambda msg: self.set_step_param("initial_delay", 0.01, 0.25, msg)
            ),
            f"{self.topic_prefix}/step_params/min_delay/set": (
                lambda msg: self.set_step_param("min_delay", 0.01, 0.25, msg)
            ),
            f"{self.topic_prefix}/step_params/final_delay/set": (
                lambda msg: self.set_step_param("final_delay", 0.01, 0.25, msg)
            ),
            f"{self.topic_prefix}/step_params/acceleration/set": (
                lambda msg: self.set_step_param("acceleration", 0.001, 0.1, msg)
            ),
            f"{self.topic_prefix}/step_params/deceleration/set": (
                lambda msg: self.set_step_param("deceleration", 0.001, 0.1, msg)
            ),
            f"{self.topic_prefix}/vent_params/overshoot/set": self.set_vent_overshoot,
            f"{self.topic_prefix}/vent_params/closed_extra_steps/set": (
                self.set_closed_extra_steps
            ),
            f"{self.discovery_prefix}/status": self.ha_status,
        }

    def send_encoder_status(self, status_md, status_ml, status_mh):
        """Update encoder_magnet_detected, encoder_magnet_weak, and encoder_magnet_strong components"""
        state_string = lambda value: "ON" if value else "OFF"
        self.publish(f"{self.topic_prefix}/encoder_md/state", state_string(status_md))
        self.publish(f"{self.topic_prefix}/encoder_ml/state", state_string(status_ml))
        self.publish(f"{self.topic_prefix}/encoder_mh/state", state_string(status_mh))

    def clear_cached_state(self):
        self.saved_values.clear()

    def update_mqtt_state(self, topic, value):
        "Send a single state update on a topic only if it changed since last"
        if self.saved_values.get(topic) != value:
            self.publish(f"{self.topic_prefix}/{topic}", str(value))
            self.saved_values[topic] = value

    def update_thermal_camera(self, base64_image):
        """
        Publish thermal camera image to Home Assistant via MQTT.

        Args:
            base64_image: Base64-encoded image data
        """
        try:
            self.publish(f"{self.topic_prefix}/thermal_camera", base64_image)
        except Exception as e:
            logger.error("Failed to publish thermal camera image: %s", e)

    def validate_thermal_stats(self, stats, max_change):
        """
        Validate thermal statistics against previous reading to detect erroneous data.

        Args:
            stats: Dictionary with keys: min, max, mean, median
            max_change: Maximum allowed change in degrees C for any statistic

        Returns:
            bool: True if stats are valid, False if they should be discarded
        """
        if self.last_thermal_stats is None:
            # First reading - accept it
            self.last_thermal_stats = stats
            return True

        # Check each statistic for excessive change
        for key in ["min", "max", "mean", "median"]:
            change = abs(stats[key] - self.last_thermal_stats[key])
            if change > max_change:
                logger.warning(
                    "Thermal stats anomaly: %s changed by %.1fC (threshold: %.1fC) - "
                    "min=%.1fC max=%.1fC mean=%.1fC median=%.1fC",
                    key,
                    change,
                    max_change,
                    stats["min"],
                    stats["max"],
                    stats["mean"],
                    stats["median"],
                )
                # Prevent recurring warnings, thus only one anomaly will be filtered
                self.last_thermal_stats = None
                return False

        # All stats within threshold - accept and update last reading
        self.last_thermal_stats = stats
        return True

    def update_thermal_statistics(self, stats):
        """
        Publish thermal camera temperature statistics to Home Assistant via MQTT.

        Args:
            stats: Dictionary with keys: min, max, mean, median
        """
        try:
            self.update_mqtt_state("thermal/min/state", f"{stats['min']:.1f}")
            self.update_mqtt_state("thermal/max/state", f"{stats['max']:.1f}")
            self.update_mqtt_state("thermal/mean/state", f"{stats['mean']:.1f}")
            self.update_mqtt_state("thermal/median/state", f"{stats['median']:.1f}")
        except Exception as e:
            logger.error("Failed to publish thermal statistics: %s", e)

    def update(self):
        "Update HA entities"
        # Buffer RSSI measurements
        try:
            rssi = wifi.radio.ap_info.rssi
            self.measurement_buffer.add_measurement("rssi", rssi)
            if self.measurement_buffer.should_publish("rssi"):
                rssi_avg = self.measurement_buffer.publish("rssi")
                self.update_mqtt_state("rssi/state", rssi_avg)
        except Exception as e:
            logger.error("sending rssi: %s", e)

        vent_position = self.vent.get_position()
        ha_vent = min(
            self.position_open, max(round(self.position_open * (1 - vent_position)), 0)
        )
        # Adjust vent position so almost closed appears closed
        if ha_vent < self.closed_threshold:
            ha_vent = 0

        hardware = self.machine.data["hardware"]
        self.update_mqtt_state("air_vent/state", str(ha_vent))
        self.update_mqtt_state("state", self.machine.current_state)

        # Buffer TMP36 temperature measurements
        tmp36_temp = hardware.tmp36_temperature_C()
        self.measurement_buffer.add_measurement("tmp36", tmp36_temp)
        if self.measurement_buffer.should_publish("tmp36"):
            tmp36_avg = self.measurement_buffer.publish("tmp36")
            self.update_mqtt_state("tmp36/state", tmp36_avg)

        # kludge alert
        timed_close = self.machine.states.get("timed_close")
        if timed_close:
            function = timed_close.machine.data.get("function")
            if function:
                duration = int(function.time_range / 60)
                self.update_mqtt_state("duration/state", duration)

        temp_function = self.get_temp_function()
        if temp_function:
            status = temp_function.get_status()
            self.update_mqtt_state("temp_control/target/state", f"{status['target']:.0f}")
            self.update_mqtt_state("temp_control/phase/state", status["phase"])
            self.update_mqtt_state(
                "temp_control/fire_stalled/state", "ON" if status["fire_stalled"] else "OFF"
            )
            if status["predicted"] is not None:
                self.update_mqtt_state(
                    "temp_control/predicted/state", f"{status['predicted']:.1f}"
                )

        # Publish step_params state to Home Assistant
        for param_name in [
            "initial_delay",
            "min_delay",
            "final_delay",
            "acceleration",
            "deceleration",
        ]:
            param_value = hardware.step_params[param_name]
            self.update_mqtt_state(
                f"step_params/{param_name}/state", f"{param_value:.4f}"
            )

        # Publish vent_params state to Home Assistant
        vent_overshoot = self._get_vent_overshoot()
        if vent_overshoot is not None:
            self.update_mqtt_state("vent_params/overshoot/state", str(vent_overshoot))
        closed_extra = self._get_closed_extra_steps()
        if closed_extra is not None:
            self.update_mqtt_state("vent_params/closed_extra_steps/state", str(closed_extra))

        # Publish encoder_raw_angle state to Home Assistant
        self.update_mqtt_state("encoder_raw_angle/state", self.vent.last_angle)

        # Update position_error state to Home Assistant, ignoring values near
        # the vent position extremes
        if vent_position > 0.1 and vent_position < 0.9:
            self.update_mqtt_state(
                "position_error/state",
                hardware.position_error and f"{hardware.position_error:.2f}" or "None"
            )

    def update_camera_ok(self, ok):
        self.update_mqtt_state("camera_ok/state", "ON" if ok else "OFF")

    def update_mem_free(self, mem_free):
        self.update_mqtt_state("mem_free/state", mem_free)
