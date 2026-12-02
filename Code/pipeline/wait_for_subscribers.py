#!/usr/bin/env python3
"""Wait until the named nodes subscribe to the named topics, then exit 0 (exit 1 after a timeout).

  python3 Code/pipeline/wait_for_subscribers.py /scan=slam_toolbox,pose_recorder /ground_truth=pose_recorder

replay.launch.py runs it before `ros2 bag play`, so the bag never starts before SLAM and the trajectory recorder are
listening. A fixed delay isn't enough: on a busy or slower machine they connect later and miss the start of the bag,
which changes the result (2026-12-02: 0.74 s missed -> 991 instead of 995 poses).
"""
import sys
import time

import rclpy

TIMEOUT_S = 60.0


def main():
    need = {}
    for arg in sys.argv[1:]:
        topic, nodes = arg.split('=')
        need[topic] = set(nodes.split(','))
    rclpy.init()
    node = rclpy.create_node('wait_for_subscribers')
    start = time.monotonic()
    while True:
        # The ROS graph updates in the background (discovery); no spinning needed.
        missing = {topic: names - {info.node_name for info in node.get_subscriptions_info_by_topic(topic)}
                   for topic, names in need.items()}
        missing = {topic: names for topic, names in missing.items() if names}
        if not missing:
            print(f'all subscribers ready after {time.monotonic() - start:.1f} s', flush=True)
            code = 0
            break
        if time.monotonic() - start > TIMEOUT_S:
            print(f'gave up after {TIMEOUT_S:.0f} s, still missing: {missing}', file=sys.stderr, flush=True)
            code = 1
            break
        time.sleep(0.2)
    node.destroy_node()
    rclpy.shutdown()
    sys.exit(code)


if __name__ == '__main__':
    main()
