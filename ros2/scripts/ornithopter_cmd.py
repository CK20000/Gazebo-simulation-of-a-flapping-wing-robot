#!/usr/bin/env python3
"""Send commands to a flying ornithopter (ROS 2 topics bridged to the generic Gazebo system).

    ros2 run ornithopter_sim ornithopter_cmd.py --model bird3 start            # start pose + launch, height hold on
    ros2 run ornithopter_sim ornithopter_cmd.py --model bird3 frequency 7.5    # manual flapping frequency [Hz]
    ros2 run ornithopter_sim ornithopter_cmd.py --model bird3 height 5         # hold 5 m
    ros2 run ornithopter_sim ornithopter_cmd.py --model bird3 hold off
    ros2 run ornithopter_sim ornithopter_cmd.py --model bird3 sticks 0.3 0 0   # roll right (roll, pitch, yaw: -1..1)
    ros2 run ornithopter_sim ornithopter_cmd.py --model bird3 watch            # print the telemetry

Without ROS the same topics exist in gz-transport: gz topic -t /bird3/start -m gz.msgs.Boolean -p 'data: true'
"""
import argparse
from collections import deque
from statistics import fmean
import signal
import sys
import time

import rclpy
from rclpy.duration import Duration
from rclpy.executors import ExternalShutdownException
from rclpy.signals import SignalHandlerOptions
from geometry_msgs.msg import Vector3
from std_msgs.msg import Bool, Float32


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--model", default="bird3")
    parser.add_argument("command", choices=["start", "frequency", "height", "hold", "sticks", "watch"])
    parser.add_argument("values", nargs="*")
    args = parser.parse_args()
    stopping = False

    def request_stop(signum, frame):
        nonlocal stopping
        stopping = True

    if args.command == "watch":
        # Do not interrupt a native take_message call or invalidate the ROS
        # context inside a callback. Leave the spin loop and tear down in order.
        rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
        signal.signal(signal.SIGINT, request_stop)
        signal.signal(signal.SIGTERM, request_stop)
    else:
        rclpy.init()
    node = rclpy.create_node("ornithopter_cmd")
    ns = f"/{args.model}"
    if args.command == "watch":
        # Average fast-changing values over ~one simulation second at the bundled
        # 50 Hz publish rate. Do not mix partial callbacks into multiple lines.
        latest = {}
        windows = {field: deque(maxlen=50) for field in ("flap_frequency", "electrical_power", "airspeed")}

        def receive(field, value):
            if field in windows:
                windows[field].append(value)
                value = fmean(windows[field])
            latest[field] = value

        for name in ("height", "airspeed", "flap_frequency", "electrical_power", "state_of_charge"):
            node.create_subscription(Float32, f"{ns}/telemetry/{name}", lambda m, n=name: receive(n, m.data), 10)
        node.create_subscription(Vector3, f"{ns}/telemetry/attitude", lambda m: latest.__setitem__("attitude", (m.x, m.y, m.z)), 10)
        next_print = 0.0
        try:
            while rclpy.ok() and not stopping:
                rclpy.spin_once(node, timeout_sec=0.5)
                complete = len(latest) == 6 and all(len(q) == q.maxlen for q in windows.values())
                if complete and time.monotonic() >= next_print:
                    next_print = time.monotonic() + 0.2
                    att = latest.get("attitude", (0, 0, 0))
                    print(f"h {latest.get('height', 0):6.2f} m  V {latest.get('airspeed', 0):5.2f} m/s  f {latest.get('flap_frequency', 0):5.2f} Hz  "
                          f"P avg {latest.get('electrical_power', 0):6.1f} W  SoC {latest.get('state_of_charge', 0):4.2f}  "
                          f"roll {att[0] * 57.3:6.1f}  pitch {att[1] * 57.3:6.1f}  heading {att[2] * 57.3:6.1f} deg", end="\r" if sys.stdout.isatty() else "\n", flush=True)
        except (KeyboardInterrupt, ExternalShutdownException):
            pass
        finally:
            node.destroy_node()
            rclpy.try_shutdown()
        return 0
    if args.command == "start":
        topic, message = f"{ns}/start", Bool(data=True)
        kind = Bool
    elif args.command == "frequency":
        topic, message, kind = f"{ns}/frequency", Float32(data=float(args.values[0])), Float32
    elif args.command == "height":
        topic, message, kind = f"{ns}/height_setpoint", Float32(data=float(args.values[0])), Float32
    elif args.command == "hold":
        topic, message, kind = f"{ns}/height_hold", Bool(data=(args.values or ["on"])[0] in ("on", "true", "1")), Bool
    else:
        roll, pitch, yaw = (float(v) for v in (args.values + ["0", "0", "0"])[:3])
        topic, message, kind = f"{ns}/sticks", Vector3(x=roll, y=pitch, z=yaw), Vector3
    publisher = node.create_publisher(kind, topic, 10)
    try:
        deadline = time.monotonic() + 10.0
        while publisher.get_subscription_count() == 0:
            if time.monotonic() >= deadline:
                print(f"No ROS subscriber for {topic}; is the bridge running?", file=sys.stderr)
                return 1
            rclpy.spin_once(node, timeout_sec=0.05)
        # Start is an event, not a level. Repeating it for reliability causes
        # multiple resets of the same aircraft over several simulation steps.
        publisher.publish(message)
        if not publisher.wait_for_all_acked(Duration(seconds=2)):
            print(f"No acknowledgement for {topic}", file=sys.stderr)
            return 1
        return 0
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    sys.exit(main())
