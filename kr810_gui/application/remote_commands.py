"""Decode remote application commands without Qt or transport dependencies."""


class RemoteCommandHandler:
    def __init__(self, ros, *, get_speed, log=None):
        self.ros = ros
        self.get_speed = get_speed
        self.log = log

    def _log(self, message):
        if callable(self.log):
            self.log(message)

    def handle(self, payload):
        command = str(payload.get("command", "")).strip().lower()
        self._log(f"MQTT command received: {command}")
        if command == "home":
            self.ros.home(self.get_speed())
        elif command == "gripper_open":
            self.ros.gripper_open()
        elif command == "gripper_close":
            self.ros.gripper_close()
        elif command in {"pick_place", "pick_place_reverse"}:
            # The taught A/B cycle is gone; a process is only started by an operator at the application.
            self._log(f"MQTT command refused: {command} is no longer supported")
        else:
            self._log(f"Unsupported MQTT command: {command}")
