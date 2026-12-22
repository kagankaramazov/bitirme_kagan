#!/usr/bin/env python3
"""Play local Turkish speech and stop playback on an empty message."""

import subprocess
import tempfile

import rclpy
from rclpy.node import Node
from std_msgs.msg import String


class Speech(Node):
    def __init__(self, on_audio=None):
        super().__init__('store_speech')
        self.player = None
        self.on_audio = on_audio
        self.subscription = self.create_subscription(String, '/store/speech', self.speak, 10)

    def stop(self):
        if self.player and self.player.poll() is None:
            self.player.terminate()
            self.player.wait(timeout=1)

    def speak(self, message):
        self.stop()
        if not message.data:
            if self.on_audio is not None:
                self.on_audio(b'')
            return
        wav = subprocess.check_output(['espeak-ng', '--stdout', '-v', 'tr', '-s', '150', message.data])
        if self.on_audio is not None:
            self.on_audio(wav)
        with tempfile.TemporaryFile() as audio:
            audio.write(wav)
            audio.seek(0)
            self.player = subprocess.Popen(['paplay'], stdin=audio)


def main():
    rclpy.init()
    node = Speech()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        node.stop()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
