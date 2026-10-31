"""Command-line MQTT adapter/simulator for non-robot peripherals."""

import argparse
from datetime import datetime
import json
import os
import sys
import time

from .peripherals import PeripheralSimulationCore


LIVE_CONFIRMATION = "I_UNDERSTAND_THIS_CAN_MOVE_THE_ROBOT"


def _parser():
    parser = argparse.ArgumentParser(
        description=(
            "Observe the real ESP32 signal, simulate the external KR810 "
            "interlocks, and optionally translate successful robot completion "
            "into a conveyor-resume command."
        )
    )
    parser.add_argument("--host", default=os.getenv("KR810_MQTT_HOST", "127.0.0.1"))
    parser.add_argument(
        "--port", type=int, default=int(os.getenv("KR810_MQTT_PORT", "1883"))
    )
    parser.add_argument("--username", default=os.getenv("KR810_MQTT_USERNAME", ""))
    parser.add_argument("--password", default=os.getenv("KR810_MQTT_PASSWORD", ""))
    parser.add_argument(
        "--export-topic",
        default=os.getenv("KR810_MQTT_EXPORT_TOPIC", "kr810/process/export"),
    )
    parser.add_argument(
        "--import-topic",
        default=os.getenv("KR810_MQTT_IMPORT_TOPIC", "kr810/process/import"),
    )
    parser.add_argument(
        "--raw-sensor-topic",
        default=os.getenv("KR810_SIM_RAW_SENSOR_TOPIC", "esp32/sensor/status"),
    )
    parser.add_argument(
        "--sensor-interlock-topic",
        default=os.getenv(
            "KR810_SIM_SENSOR_INTERLOCK_TOPIC", "sim/esp32/sensor/interlock"
        ),
    )
    parser.add_argument(
        "--conveyor-topic",
        default=os.getenv("KR810_SIM_CONVEYOR_TOPIC", "sim/plc/conveyor/status"),
    )
    parser.add_argument(
        "--conveyor-command-topic",
        default=os.getenv("KR810_SIM_CONVEYOR_COMMAND_TOPIC", "MASTER"),
        help="Plain-text conveyor command topic used for the resume payload.",
    )
    parser.add_argument(
        "--conveyor-resume-payload",
        default=os.getenv("KR810_SIM_CONVEYOR_RESUME_PAYLOAD", "CONVON"),
        help="Plain-text payload proposed only after successful robot completion.",
    )
    parser.add_argument(
        "--sensor-trigger-mode",
        choices=("state-transition", "detect-only"),
        default=os.getenv(
            "KR810_SIM_SENSOR_TRIGGER_MODE", "state-transition"
        ).strip().lower(),
        help=(
            "state-transition requires OFF -> ON; detect-only accepts one fresh "
            "configured payload per active job."
        ),
    )
    parser.add_argument(
        "--detected-payload",
        default=os.getenv("KR810_SIM_DETECTED_PAYLOAD", "ON"),
        help="Exact fresh payload accepted in detect-only mode.",
    )
    parser.add_argument(
        "--ready-settle-sec",
        type=float,
        default=float(os.getenv("KR810_SIM_READY_SETTLE_SEC", "0.5")),
    )
    parser.add_argument(
        "--conveyor-delay-sec",
        type=float,
        default=float(os.getenv("KR810_SIM_CONVEYOR_DELAY_SEC", "1.5")),
    )
    parser.add_argument(
        "--publish-interlocks",
        action="store_true",
        help=(
            "Actually publish interlocks and conveyor resume. Default only logs "
            "proposals."
        ),
    )
    parser.add_argument(
        "--observe-test-process",
        choices=("export", "import"),
        help=(
            "Create an in-memory test job for the selected process while remaining "
            "observe-only. This never publishes a process start or interlock."
        ),
    )
    parser.add_argument(
        "--confirm-live-interlock",
        default="",
        help="Required exact acknowledgement when --publish-interlocks is used.",
    )
    return parser


def _mqtt_client(mqtt):
    try:
        return mqtt.Client(mqtt.CallbackAPIVersion.VERSION1)
    except Exception:
        return mqtt.Client()


def _encode_action_payload(payload):
    """Encode JSON interlocks but keep external conveyor commands plain text."""
    if isinstance(payload, str):
        return payload
    return json.dumps(payload, separators=(",", ":"))


def _observe_test_start(core, process, *, wall_time=None, monotonic_time=None):
    """Create a valid application-owned job only inside the local state machine."""
    wall_time = time.time() if wall_time is None else float(wall_time)
    monotonic_time = (
        time.monotonic() if monotonic_time is None else float(monotonic_time)
    )
    prefix = "EXP" if process == "export" else "IMP"
    stamp = datetime.fromtimestamp(wall_time).strftime("%Y%m%d_%H%M%S")
    job_id = f"{prefix}_{stamp}"
    topic = core.export_topic if process == "export" else core.import_topic
    payload = {
        "event": f"{process}_start",
        "process": process,
        "job_id": job_id,
        "source": "kr810_app",
        "timestamp": wall_time,
    }
    actions = core.handle_message(
        topic,
        json.dumps(payload, separators=(",", ":")),
        retained=False,
        wall_time=wall_time,
        monotonic_time=monotonic_time,
    )
    return job_id, actions


def main(argv=None):
    args = _parser().parse_args(argv)
    if args.observe_test_process and args.publish_interlocks:
        raise SystemExit(
            "Refusing unsafe option combination: --observe-test-process is "
            "observe-only and cannot be combined with --publish-interlocks."
        )
    if args.publish_interlocks and args.confirm_live_interlock != LIVE_CONFIRMATION:
        raise SystemExit(
            "Refusing live interlock publication. Add --confirm-live-interlock "
            + LIVE_CONFIRMATION
        )

    try:
        import paho.mqtt.client as mqtt
    except ImportError as exc:
        raise SystemExit("paho-mqtt is required: python3 -m pip install paho-mqtt") from exc

    core = PeripheralSimulationCore(
        export_topic=args.export_topic,
        import_topic=args.import_topic,
        raw_sensor_topic=args.raw_sensor_topic,
        sensor_interlock_topic=args.sensor_interlock_topic,
        conveyor_topic=args.conveyor_topic,
        conveyor_command_topic=args.conveyor_command_topic,
        conveyor_resume_payload=args.conveyor_resume_payload,
        sensor_trigger_mode=args.sensor_trigger_mode,
        detected_payload=args.detected_payload,
        ready_settle_sec=args.ready_settle_sec,
        conveyor_delay_sec=args.conveyor_delay_sec,
    )
    client = _mqtt_client(mqtt)
    if args.username:
        client.username_pw_set(args.username, args.password or None)

    mode = "LIVE MQTT OUTPUT" if args.publish_interlocks else "OBSERVE ONLY"
    print(f"KR810 peripheral simulator mode: {mode}")
    print(f"Broker: {args.host}:{args.port}")
    print(f"Real ESP32 input: {args.raw_sensor_topic}")
    print(f"Normalized sensor output: {args.sensor_interlock_topic}")
    print(f"Simulated conveyor output: {args.conveyor_topic}")
    print(
        "Conveyor resume output: "
        f"{args.conveyor_command_topic} -> {args.conveyor_resume_payload}"
    )
    print(
        f"Sensor trigger: {args.sensor_trigger_mode}"
        + (
            f" payload={args.detected_payload}"
            if args.sensor_trigger_mode == "detect-only"
            else ""
        )
    )
    if args.publish_interlocks:
        print(
            "WARNING: accepted output can release KR810 motion interlocks and "
            "resume the conveyor."
        )
    elif args.observe_test_process:
        print(
            "In-memory test job: "
            f"{args.observe_test_process.upper()} (no MQTT process start publication)"
        )

    def dispatch(actions):
        for action in actions:
            body = _encode_action_payload(action.payload)
            if args.publish_interlocks:
                info = client.publish(action.topic, body, qos=1, retain=False)
                rc = getattr(info, "rc", mqtt.MQTT_ERR_SUCCESS)
                label = "PUBLISHED" if rc == mqtt.MQTT_ERR_SUCCESS else f"FAILED rc={rc}"
            else:
                label = "WOULD_PUBLISH"
            print(f"{label} {action.topic} {body} | {action.reason}", flush=True)

    observe_test_state = {"started": False}

    def on_connect(connected_client, userdata, flags, rc):
        if rc != 0:
            print(f"MQTT connection failed rc={rc}", file=sys.stderr, flush=True)
            return
        topics = dict.fromkeys(
            (args.export_topic, args.import_topic, args.raw_sensor_topic)
        )
        for topic in topics:
            connected_client.subscribe(topic, qos=1)
        print("MQTT connected; subscriptions active", flush=True)
        if args.observe_test_process and not observe_test_state["started"]:
            job_id, actions = _observe_test_start(core, args.observe_test_process)
            observe_test_state["started"] = True
            if args.sensor_trigger_mode == "detect-only":
                wait_for = f"payload {args.detected_payload}"
            else:
                wait_for = "OFF -> ON"
            print(
                f"IN_MEMORY_TEST_JOB {job_id}; waiting for real ESP32 {wait_for}",
                flush=True,
            )
            dispatch(actions)

    def on_message(connected_client, userdata, message):
        if str(message.topic) == args.raw_sensor_topic:
            retained = int(bool(getattr(message, "retain", False)))
            if args.sensor_trigger_mode == "detect-only":
                payload = core._raw_text(message.payload)
                payload = "INVALID_UTF8" if payload is None else repr(payload[:128])
                print(
                    f"OBSERVED_RAW_SENSOR payload={payload} retained={retained}",
                    flush=True,
                )
            else:
                state = core._sensor_state(message.payload) or "INVALID"
                print(
                    f"OBSERVED_RAW_SENSOR state={state} retained={retained}",
                    flush=True,
                )
        actions = core.handle_message(
            str(message.topic),
            message.payload,
            retained=bool(getattr(message, "retain", False)),
        )
        dispatch(actions)

    client.on_connect = on_connect
    client.on_message = on_message
    client.connect(args.host, args.port, 60)
    client.loop_start()
    try:
        while True:
            dispatch(core.tick())
            time.sleep(0.05)
    except KeyboardInterrupt:
        print("Stopping peripheral simulator", flush=True)
    finally:
        client.loop_stop()
        client.disconnect()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
