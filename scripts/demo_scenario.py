#!/usr/bin/env python3
"""Drive a real Gazebo mission through ROS and verify both interruptions."""

import json
import math
import time

import rclpy
from geometry_msgs.msg import Twist
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from std_msgs.msg import String
from std_srvs.srv import Trigger
from tf2_msgs.msg import TFMessage


class Scenario(Node):
    def __init__(self):
        super().__init__('vize_scenario')
        self.events = []
        self.speech_cuts = []
        self.resumed_waypoint = ''
        self.positions = []
        self.stops = []
        status_qos = QoSProfile(depth=20, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(String, '/store/status', self.on_status, status_qos)
        self.create_subscription(String, '/store/speech', self.on_speech, 10)
        self.create_subscription(Twist, '/cmd_vel', self.on_command, 10)
        self.create_subscription(TFMessage, '/store/ground_truth', self.on_pose, 10)
        self.interrupt = self.create_publisher(String, '/store/barge_in', 10)
        self.start = self.create_client(Trigger, '/store/guide')

    def on_status(self, message):
        event, _, caption = message.data.partition('|')
        self.events.append((event, time.monotonic()))
        if event == 'NAVIGATION_RESUMED':
            self.resumed_waypoint = caption
        print(f'{event}  {caption}', flush=True)

    def on_speech(self, message):
        if not message.data:
            self.speech_cuts.append(time.monotonic())

    def on_command(self, command):
        if command.linear.x == 0.0 and command.angular.z == 0.0:
            self.stops.append(time.monotonic())

    def on_pose(self, message):
        for pose in message.transforms:
            if pose.child_frame_id.endswith('store_robot'):
                point = pose.transform.translation
                self.positions.append((time.monotonic(), point.x, point.y))

    def wait(self, predicate, timeout, description):
        deadline = time.monotonic() + timeout
        while not predicate():
            if time.monotonic() >= deadline:
                raise RuntimeError(f'Timed out waiting for {description}')
            rclpy.spin_once(self, timeout_sec=0.05)

    def pause(self, seconds):
        deadline = time.monotonic() + seconds
        self.wait(lambda: time.monotonic() >= deadline, seconds + 0.5, 'pause')

    def event(self, name, count=1, timeout=15):
        self.wait(lambda: sum(event == name for event, _ in self.events) >= count,
                  timeout, name)

    def ask_accessories(self):
        self.interrupt.publish(String(data='aksesuar'))

    def run(self):
        self.event('READY', timeout=35)
        self.wait(lambda: self.start.service_is_ready() and self.interrupt.get_subscription_count(),
                  10, 'ROS interfaces')
        self.wait(lambda: self.positions, 10, 'Gazebo model pose')
        self.pause(1.0)
        response = self.start.call_async(Trigger.Request())
        self.wait(response.done, 5, 'guide service response')
        if not response.result().success:
            raise RuntimeError(response.result().message)

        self.event('WELCOME')
        self.event('DIRECTIONS')
        self.pause(1.35)
        requested = time.monotonic()
        self.ask_accessories()
        self.event('BARGE_IN')
        self.wait(lambda: any(cut >= requested for cut in self.speech_cuts), 2, 'TTS stop')
        speech_cut_ms = 1000 * (next(cut for cut in self.speech_cuts if cut >= requested) - requested)
        self.event('ANSWER')
        self.event('DIRECTIONS', count=2)
        self.event('NAVIGATING')

        self.wait(lambda: self.positions[-1][1] > 6.0 and self.positions[-1][2] > 0.8,
                  28, 'physical travel on the second leg')
        requested = time.monotonic()
        self.ask_accessories()
        self.event('BARGE_IN', count=2)
        self.wait(lambda: any(stop >= requested for stop in self.stops), 2, 'stop command')
        stop_ms = 1000 * (next(stop for stop in self.stops if stop >= requested) - requested)
        self.event('ANSWER', count=2)
        self.event('NAVIGATION_RESUMED')
        if not self.resumed_waypoint.endswith('2/3'):
            raise RuntimeError(f'Expected resume at the second waypoint: {self.resumed_waypoint}')
        resumed = next(stamp for event, stamp in self.events if event == 'NAVIGATION_RESUMED')
        stationary = [(x, y) for t, x, y in self.positions if requested + 0.55 < t < resumed]
        drift = max((math.dist(stationary[0], point) for point in stationary), default=math.inf)
        if stop_ms > 300 or len(stationary) < 3 or drift > 0.12:
            raise RuntimeError(f'Robot did not stop reliably: {stop_ms:.0f} ms, {drift:.3f} m drift')

        self.event('ARRIVED', timeout=45)
        self.event('MISSION_COMPLETE')
        final_pose = self.positions[-1][1:]
        if math.dist(final_pose, (4.5, 4.1)) > 0.6:
            raise RuntimeError(f'Gazebo robot stopped outside the destination: {final_pose}')
        print('TEST_OK  Konuşma kesildi. Robot durdu, rotaya döndü ve reyona ulaştı.', flush=True)
        print(json.dumps({
            'result': 'PASS',
            'speech_stop_signal_latency_ms': round(speech_cut_ms, 1),
            'stop_command_latency_ms': round(stop_ms, 1),
            'position_drift_while_answering_m': round(drift, 3),
            'destination_ground_truth_m': [round(value, 3) for value in final_pose],
            'events': [event for event, _ in self.events],
        }, ensure_ascii=False), flush=True)


def main():
    rclpy.init()
    node = Scenario()
    try:
        node.run()
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
