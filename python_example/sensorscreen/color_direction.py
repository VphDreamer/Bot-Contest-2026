"""Choose a direction from learned HuskyLens color positions."""

import logging
import time
from typing import Protocol

from protocol import HuskylensFrame, SERVO_TYPE_180, SERVO_TYPE_270, SERVO_TYPE_CONTINUOUS

logger = logging.getLogger("sensorscreen")


class ColorServoClient(Protocol):
    def queue_set_servo_speed(self, channel: int, speed: int, force: bool = False) -> None: ...

    def queue_set_servo_angle(self, channel: int, angle: int, force: bool = False) -> None: ...


class ColorDirectionController:
    """Track the first learned color ID and control S1 plus continuous drive servos."""

    SERVO_CHANNELS = (2, 3)
    POSITIONAL_SERVO_CHANNEL = 1
    POSITIONAL_HOME_ANGLE = 180
    POSITIONAL_HOLD_SECONDS = 0.5
    DIRECTION_SPEEDS = {
        "MOVE_FORWARD": (50, -50),
        "TURN_LEFT": (-50, -50),
        "TURN_RIGHT": (50, 50),
    }

    def __init__(self, client: ColorServoClient) -> None:
        self.client = client
        self.seen_color_ids: list[int] = []
        self.target_color_id: int | None = None
        self._last_direction: str | None = None
        self._last_invalid_position: tuple[int, int] | None = None
        self._last_speeds = (0, 0)
        self._warned_servo_modes = False
        self._warned_positional_mode = False
        self._positional_servo_type: int | None = None
        self._last_positional_angle: int | None = None
        self._last_target_angle: int | None = None
        self._return_home_at: float | None = None

    def update(self, frame: HuskylensFrame | None, servo_types: tuple[int, ...]) -> None:
        positional_servo_ready = self._prepare_positional_servo(servo_types)
        if frame is None:
            self._last_direction = None
            self._send_speeds((0, 0), servo_types)
            self._return_positional_home(positional_servo_ready, forget_target=True)
            return

        for block in frame.blocks:
            if block.id > 0 and block.id not in self.seen_color_ids:
                self.seen_color_ids.append(block.id)
        if self.target_color_id is None and self.seen_color_ids:
            self.target_color_id = self.seen_color_ids[0]

        target = next((block for block in frame.blocks if block.id == self.target_color_id), None)
        if target is None:
            self._last_direction = None
            self._send_speeds((0, 0), servo_types)
            self._return_positional_home(positional_servo_ready, forget_target=True)
            return
        if frame.width <= 1 or not 0 <= target.x_center < frame.width:
            invalid_position = (target.x_center, frame.width)
            if invalid_position != self._last_invalid_position:
                logger.warning("Invalid HuskyLens position x=%d for width=%d", *invalid_position)
                self._last_invalid_position = invalid_position
            self._last_direction = None
            self._send_speeds((0, 0), servo_types)
            self._return_positional_home(positional_servo_ready, forget_target=True)
            return
        self._last_invalid_position = None
        if 3 * target.x_center < frame.width:
            direction = "TURN_LEFT"
        elif 3 * target.x_center >= 2 * frame.width:
            direction = "TURN_RIGHT"
        else:
            direction = "MOVE_FORWARD"
        if direction != self._last_direction:
            print(direction)
            self._last_direction = direction
        self._send_speeds(self.DIRECTION_SPEEDS[direction], servo_types)
        self._track_positional_servo(target.x_center, frame.width, positional_servo_ready)

    def shutdown(self, servo_types: tuple[int, ...]) -> None:
        positional_servo_ready = self._prepare_positional_servo(servo_types)
        self._send_speeds((0, 0), servo_types)
        self._return_positional_home(positional_servo_ready, forget_target=True)
        self._last_direction = None

    def _prepare_positional_servo(self, servo_types: tuple[int, ...]) -> bool:
        if not servo_types:
            return False
        servo_type = servo_types[self.POSITIONAL_SERVO_CHANNEL]
        if servo_type not in (SERVO_TYPE_180, SERVO_TYPE_270):
            if not self._warned_positional_mode:
                logger.warning("Color positioning requires S1 to be a positional servo")
                self._warned_positional_mode = True
            self._positional_servo_type = servo_type
            self._last_target_angle = None
            self._return_home_at = None
            return False

        if servo_type != self._positional_servo_type or self._last_positional_angle is None:
            self._queue_positional_angle(self.POSITIONAL_HOME_ANGLE)
            self._last_target_angle = None
            self._return_home_at = None
        self._positional_servo_type = servo_type
        if servo_type != SERVO_TYPE_270:
            if not self._warned_positional_mode:
                logger.warning("Color positioning requires S1 configured as a 270-degree servo")
                self._warned_positional_mode = True
            return False
        self._warned_positional_mode = False
        return True

    def _track_positional_servo(self, x_center: int, frame_width: int, ready: bool) -> None:
        if not ready:
            return
        target_angle = round(
            self.POSITIONAL_HOME_ANGLE
            + (x_center - (frame_width - 1) / 2) * 180 / (frame_width - 1)
        )
        target_angle = max(90, min(270, target_angle))
        if target_angle != self._last_target_angle:
            self._last_target_angle = target_angle
            if target_angle == self.POSITIONAL_HOME_ANGLE:
                self._return_positional_home(ready, forget_target=False)
            else:
                self._queue_positional_angle(target_angle)
                self._return_home_at = time.monotonic() + self.POSITIONAL_HOLD_SECONDS
        if self._return_home_at is not None and time.monotonic() >= self._return_home_at:
            self._return_positional_home(ready, forget_target=False)

    def _return_positional_home(self, ready: bool, *, forget_target: bool) -> None:
        if ready and self._last_positional_angle != self.POSITIONAL_HOME_ANGLE:
            self._queue_positional_angle(self.POSITIONAL_HOME_ANGLE)
        if ready:
            self._last_positional_angle = self.POSITIONAL_HOME_ANGLE
        self._return_home_at = None
        if forget_target:
            self._last_target_angle = None

    def _queue_positional_angle(self, angle: int) -> None:
        self.client.queue_set_servo_angle(self.POSITIONAL_SERVO_CHANNEL, angle, force=True)
        self._last_positional_angle = angle

    def _send_speeds(self, speeds: tuple[int, int], servo_types: tuple[int, ...]) -> None:
        if any(
            channel >= len(servo_types) or servo_types[channel] != SERVO_TYPE_CONTINUOUS
            for channel in self.SERVO_CHANNELS
        ):
            if not self._warned_servo_modes:
                logger.warning("Color steering requires S3 and S4 to be configured as continuous servos")
                self._warned_servo_modes = True
            self._last_speeds = None
            return
        self._warned_servo_modes = False
        if speeds == self._last_speeds:
            return
        for channel, speed in zip(self.SERVO_CHANNELS, speeds):
            self.client.queue_set_servo_speed(channel, speed, force=True)
        self._last_speeds = speeds
