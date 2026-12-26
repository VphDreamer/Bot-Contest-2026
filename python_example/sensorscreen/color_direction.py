"""Choose a direction from learned HuskyLens color positions."""

import logging
from typing import Protocol

from protocol import HuskylensFrame, SERVO_TYPE_CONTINUOUS

logger = logging.getLogger("sensorscreen")


class ColorServoClient(Protocol):
    def queue_set_servo_speed(self, channel: int, speed: int, force: bool = False) -> None: ...


class ColorDirectionController:
    """Track the first learned color ID and steer continuous S2/S3 servos."""

    SERVO_CHANNELS = (2, 3)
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

    def update(self, frame: HuskylensFrame | None, servo_types: tuple[int, ...]) -> None:
        if frame is None:
            self._last_direction = None
            self._send_speeds((0, 0), servo_types)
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
            return
        if frame.width <= 0 or not 0 <= target.x_center < frame.width:
            invalid_position = (target.x_center, frame.width)
            if invalid_position != self._last_invalid_position:
                logger.warning("Invalid HuskyLens position x=%d for width=%d", *invalid_position)
                self._last_invalid_position = invalid_position
            self._last_direction = None
            self._send_speeds((0, 0), servo_types)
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

    def _send_speeds(self, speeds: tuple[int, int], servo_types: tuple[int, ...]) -> None:
        if any(
            channel >= len(servo_types) or servo_types[channel] != SERVO_TYPE_CONTINUOUS
            for channel in self.SERVO_CHANNELS
        ):
            if not self._warned_servo_modes:
                logger.warning("Color steering requires S2 and S3 to be configured as continuous servos")
                self._warned_servo_modes = True
            self._last_speeds = None
            return
        self._warned_servo_modes = False
        if speeds == self._last_speeds:
            return
        for channel, speed in zip(self.SERVO_CHANNELS, speeds):
            self.client.queue_set_servo_speed(channel, speed, force=True)
        self._last_speeds = speeds
