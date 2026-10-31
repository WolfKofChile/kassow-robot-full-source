"""Decode remote application commands without Qt or transport dependencies."""

from ..settings.motion import DEFAULT_PHASE1_CARTESIAN_SPEED_MM_S


class RemoteCommandHandler:
    def __init__(
        self,
        ros,
        *,
        get_speed,
        ensure_taught_points,
        get_taught_points,
        log=None,
    ):
        self.ros = ros
        self.get_speed = get_speed
        self.ensure_taught_points = ensure_taught_points
        self.get_taught_points = get_taught_points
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
            if not self.ensure_taught_points():
                return
            points = self.get_taught_points()
            self.ros.run_phase1_pick_place(
                points["point_a"],
                points["point_b"],
                float(payload.get("speed_deg_s", self.get_speed())),
                point_a_tcp=points["point_a_tcp"],
                point_b_tcp=points["point_b_tcp"],
                point_a_prime=points["point_a_prime"],
                point_b_prime=points["point_b_prime"],
                point_a_prime_tcp=points["point_a_prime_tcp"],
                point_b_prime_tcp=points["point_b_prime_tcp"],
                cartesian_speed_mm_s=float(
                    payload.get(
                        "cartesian_speed_mm_s",
                        DEFAULT_PHASE1_CARTESIAN_SPEED_MM_S,
                    )
                ),
                direction="B_TO_A" if command == "pick_place_reverse" else "A_TO_B",
            )
        else:
            self._log(f"Unsupported MQTT command: {command}")
