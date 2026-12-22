#!/usr/bin/env python3
"""Verify dialogue interruption and giving way to a customer in Gazebo."""

import json
import math
import time

import rclpy
from geometry_msgs.msg import Twist
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from ros_gz_interfaces.srv import SetEntityPose
from std_msgs.msg import String
from std_srvs.srv import Trigger
from tf2_msgs.msg import TFMessage


class Scenario(Node):
    def __init__(self):
        super().__init__('vize_scenario')
        self.events = []
        self.speech_cuts = []
        self.resumed_waypoint = ''
        self.yield_waypoint = ''
        self.positions = []
        self.stops = []
        self.commands = []
        self.customer_position = None
        self.customer_distances = []
        status_qos = QoSProfile(depth=20, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(String, '/store/status', self.on_status, status_qos)
        self.create_subscription(String, '/store/speech', self.on_speech, 10)
        self.create_subscription(Twist, '/cmd_vel', self.on_command, 10)
        self.create_subscription(TFMessage, '/store/ground_truth', self.on_pose, 10)
        self.create_subscription(TFMessage, '/store/customer_pose', self.on_customer_pose, 10)
        self.interrupt = self.create_publisher(String, '/store/barge_in', 10)
        self.start = self.create_client(Trigger, '/store/guide')
        self.set_pose = self.create_client(SetEntityPose, '/world/electronics_store/set_pose')

    def on_status(self, message):
        event, _, caption = message.data.partition('|')
        self.events.append((event, time.monotonic()))
        if event == 'NAVIGATION_RESUMED':
            self.resumed_waypoint = caption
        if event == 'YIELD_RESUMED':
            self.yield_waypoint = caption
        print(f'{event}  {caption}', flush=True)

    def on_speech(self, message):
        if not message.data:
            self.speech_cuts.append(time.monotonic())

    def on_command(self, command):
        stamp = time.monotonic()
        self.commands.append((stamp, command.linear.x, command.angular.z))
        if command.linear.x == 0.0 and command.angular.z == 0.0:
            self.stops.append(stamp)

    def on_pose(self, message):
        for pose in message.transforms:
            if pose.child_frame_id.endswith('store_robot'):
                point = pose.transform.translation
                stamp = time.monotonic()
                self.positions.append((stamp, point.x, point.y))
                if self.customer_position is not None:
                    distance = math.dist((point.x, point.y), self.customer_position)
                    self.customer_distances.append((stamp, distance))

    def on_customer_pose(self, message):
        if message.transforms:
            point = message.transforms[0].transform.translation
            self.customer_position = (point.x, point.y)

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

    def walk_customer(self, destination, steps):
        x, y = self.customer_position
        dx, dy = (goal - start for goal, start in zip(destination, (x, y)))
        for step in range(1, steps + 1):
            point = (x + dx * step / steps, y + dy * step / steps)
            request = SetEntityPose.Request()
            request.entity.name = 'customer'
            request.pose.position.x, request.pose.position.y = point
            request.pose.orientation.z = 1.0
            response = self.set_pose.call_async(request)
            self.wait(response.done, 3, 'customer movement service')
            if not response.result().success:
                raise RuntimeError('Gazebo rejected the customer movement')
            self.wait(lambda: math.dist(self.customer_position, point) < 0.04,
                      3, 'updated customer pose in Gazebo')
            self.pause(0.09)

    def check_customer_crossing(self):
        self.wait(lambda: self.positions[-1][2] >= 1.05 and self.commands[-1][1] > 0.55,
                  12, 'cruising on the second leg')
        approached = time.monotonic()
        cruise_speed = self.commands[-1][1]
        self.walk_customer((6.40, 3.10), steps=9)
        self.event('YIELD_SLOW', timeout=8)
        self.event('YIELD_STOP', timeout=15)
        slow_at = next(stamp for name, stamp in self.events if name == 'YIELD_SLOW')
        stop_at = next(stamp for name, stamp in self.events if name == 'YIELD_STOP')
        slow_speeds = [speed for stamp, speed, _ in self.commands
                       if slow_at <= stamp <= stop_at and 0 < speed < cruise_speed - 0.10]
        if not approached <= slow_at < stop_at or not slow_speeds:
            raise RuntimeError('Robot did not slow down before giving way')

        self.pause(1.4)
        leaving = time.monotonic()
        still = [(x, y) for stamp, x, y in self.positions if stop_at + 0.40 < stamp < leaving]
        if len(still) < 3:
            raise RuntimeError('Too few Gazebo poses while the customer blocked the corridor')
        drift = max(math.dist(still[0], point) for point in still)
        if drift > 0.10 or any(speed or turn for stamp, speed, turn in self.commands
                              if stop_at + 0.15 < stamp < leaving):
            raise RuntimeError(f'Robot moved while the customer blocked its path: {drift:.3f} m')
        self.walk_customer((5.05, 2.65), steps=9)
        self.event('YIELD_RESUMED', timeout=8)
        resume_at = next(stamp for name, stamp in self.events if name == 'YIELD_RESUMED')
        if resume_at <= leaving or not self.yield_waypoint.endswith('2/3'):
            raise RuntimeError(f'Robot resumed early or changed waypoint: {self.yield_waypoint}')
        self.wait(lambda: any(stamp >= resume_at and speed > 0.10
                             for stamp, speed, _ in self.commands), 6, 'motion after yielding')
        moving_at = next(stamp for stamp, speed, _ in self.commands if stamp >= resume_at and speed > 0.10)
        minimum_distance = min(distance for stamp, distance in self.customer_distances
                               if approached <= stamp <= moving_at)
        if minimum_distance < 0.80:
            raise RuntimeError(f'Robot got too close to the customer: {minimum_distance:.3f} m')
        return {
            'cruise_command_m_s': round(cruise_speed, 3),
            'slowest_forward_command_m_s': round(min(slow_speeds), 3),
            'minimum_center_distance_m': round(minimum_distance, 3),
            'position_drift_while_yielding_m': round(drift, 3),
            'yield_duration_s': round(moving_at - stop_at, 3),
            'resumed_waypoint': self.yield_waypoint.rsplit(' ', 1)[-1],
        }

    def run(self):
        self.event('READY', timeout=35)
        self.wait(lambda: self.start.service_is_ready() and self.interrupt.get_subscription_count(),
                  10, 'ROS interfaces')
        self.wait(lambda: self.positions, 10, 'Gazebo model pose')
        self.wait(lambda: self.customer_position is not None and self.set_pose.service_is_ready(),
                  10, 'Gazebo customer and movement service')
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

        crossing = self.check_customer_crossing()
        self.event('ARRIVED', timeout=45)
        self.event('MISSION_COMPLETE')
        final_pose = self.positions[-1][1:]
        if math.dist(final_pose, (4.5, 4.1)) > 0.6:
            raise RuntimeError(f'Gazebo robot stopped outside the destination: {final_pose}')
        print('TEST_OK  Söz kesme ve müşteriye yol verme sonrası robot reyona ulaştı.', flush=True)
        print(json.dumps({
            'result': 'PASS',
            'speech_stop_signal_latency_ms': round(speech_cut_ms, 1),
            'stop_command_latency_ms': round(stop_ms, 1),
            'position_drift_while_answering_m': round(drift, 3),
            'destination_ground_truth_m': [round(value, 3) for value in final_pose],
            'customer_crossing': crossing,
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
