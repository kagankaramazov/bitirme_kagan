"""Carry microphone commands and audio over the interactive Docker pipes."""

import base64
import json
from queue import Empty, SimpleQueue
import sys
from threading import Thread

import rclpy
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from std_msgs.msg import String
from std_srvs.srv import Trigger

from speech import Speech


def send(**event):
    print(json.dumps(event, ensure_ascii=False), flush=True)


def read_commands(commands):
    for line in sys.stdin:
        if (command := line.strip()) in {'guide', 'accessories'}:
            commands.put(command)
    commands.put('close')


class LiveBridge(Node):
    def __init__(self, log):
        super().__init__('store_live_bridge')
        self.log = log
        self.commands = SimpleQueue()
        self.received_ready = False
        self.announced_ready = False
        self.done = False
        self.pending_guide = None
        self.guide = self.create_client(Trigger, '/store/guide')
        self.barge_in = self.create_publisher(String, '/store/barge_in', 10)
        self.create_subscription(String, '/store/status', self.status,
                                 QoSProfile(depth=20, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.create_timer(0.05, self.tick)
        Thread(target=read_commands, args=(self.commands,), daemon=True).start()

    def status(self, message):
        name, _, caption = message.data.partition('|')
        print(f'{name}  {caption}', file=self.log, flush=True)
        send(event=name, caption=caption)
        if name == 'READY':
            self.received_ready = True
        if name == 'MISSION_COMPLETE':
            self.done = True

    def tick(self):
        if (not self.announced_ready and self.received_ready and self.guide.service_is_ready()
                and self.barge_in.get_subscription_count()):
            self.announced_ready = True
            send(event='INPUT_READY')
        if self.pending_guide is not None and self.pending_guide.done():
            result = self.pending_guide.result()
            if result is None or not result.success:
                raise RuntimeError(result.message if result else 'Rehberlik servisi yanıt vermedi.')
            self.pending_guide = None
        try:
            command = self.commands.get_nowait()
        except Empty:
            return
        if command == 'close':
            self.done = True
        elif command == 'guide' and self.announced_ready and self.pending_guide is None:
            self.pending_guide = self.guide.call_async(Trigger.Request())
        elif command == 'accessories' and self.announced_ready:
            self.barge_in.publish(String(data='aksesuar'))


def main():
    rclpy.init()
    executor = SingleThreadedExecutor()
    with open(sys.argv[1], 'a', encoding='utf-8') as log:
        bridge = LiveBridge(log)
        speech = Speech(on_audio=lambda wav: send(audio=base64.b64encode(wav).decode('ascii')))
        executor.add_node(bridge)
        executor.add_node(speech)
        try:
            while not bridge.done:
                executor.spin_once(timeout_sec=0.1)
        finally:
            executor.shutdown()
            speech.stop()
            speech.destroy_node()
            bridge.destroy_node()
            rclpy.try_shutdown()


if __name__ == '__main__':
    main()
