#!/usr/bin/env python3
"""
qr_reader_node — reads QR codes off a camera it opens itself, no image topic.

out  /hydrone/qr       std_msgs/String, each accepted text ONCE, the first time it
                       is read (transient local: a late subscriber still gets them)
     /hydrone/qr/seen  std_msgs/String, everything read so far, e.g. "2/5: A C"
                       (transient local: `ros2 topic echo` it any time)

Params:
  camera     /dev/videoN, a /dev/v4l/by-id path, an index, or a video file /
             image pattern (frames/%03d.png): the simpler backend for tests
  width, height, rate_hz   capture size, and the rate frames are decoded at.
             The camera is asked for rate_hz fps, so no stale frames pile up
  backend    crop (default) | opencv | wechat, see hydrone_vision/qr_reader.py
  accept     texts that count, default the Phase 4 letters A-E
  show       preview window with the frame and what was read (laptop only)
  save_dir   '' = off; else each new read saves the frame there as
             <HHMMSS>_<text>.jpg, with what was read written on it

Each read is printed for the judge and the log; a decoded text outside
`accept` is printed once as well, and not published.
"""
import os
import threading
import time

import cv2
import rclpy
from rcl_interfaces.msg import ParameterDescriptor
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import String

from hydrone_vision.qr_reader import LETTERS, Reader


class QrReaderNode(Node):
    def __init__(self):
        super().__init__('qr_reader_node')
        self.declare_parameter('camera', '/dev/video0', ParameterDescriptor(dynamic_typing=True))
        p = {q.name: q.value for q in self.declare_parameters('', [
            ('width', 640),
            ('height', 480),
            ('rate_hz', 5.0),
            ('backend', 'crop'),
            ('accept', list(LETTERS)),
            ('topic', '/hydrone/qr'),
            ('show', False),
            ('save_dir', ''),
        ])}
        self.p = p
        self.reader = Reader(p['backend'], p['accept'])
        qos = QoSProfile(depth=20, reliability=ReliabilityPolicy.RELIABLE,
                         durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.pub = self.create_publisher(String, p['topic'], qos)
        self.pub_seen = self.create_publisher(String, p['topic'] + '/seen', qos)
        self.pub_seen.publish(String(data=f"0/{len(self.reader.accept)}: -"))
        if p['save_dir']:
            os.makedirs(p['save_dir'], exist_ok=True)

        src = str(self.get_parameter('camera').value)
        self.cap = cv2.VideoCapture(int(src) if src.isdigit() else src)
        self.cap.set(cv2.CAP_PROP_FRAME_WIDTH, p['width'])
        self.cap.set(cv2.CAP_PROP_FRAME_HEIGHT, p['height'])
        self.cap.set(cv2.CAP_PROP_FPS, p['rate_hz'])
        if not self.cap.isOpened():
            raise RuntimeError(f"camera '{src}' would not open")
        self.get_logger().info(
            f"camera '{src}' open, {p['backend']} at {p['rate_hz']:.0f} Hz, "
            f"accepting {' '.join(self.reader.accept)} -> {p['topic']}")
        self.run = True
        self.worker = threading.Thread(target=self._loop, daemon=True)
        self.worker.start()

    def _loop(self):
        period = 1.0 / max(self.p['rate_hz'], 0.5)
        misses, n, t_dec = 0, 0, 0.0
        t_stat = time.time()
        while self.run and rclpy.ok():
            t0 = time.time()
            ok, frame = self.cap.read()
            if not ok:
                misses += 1
                if misses in (10, 100) or misses % 1000 == 0:
                    self.get_logger().warn(f'camera gave no frame {misses}x in a row')
                if misses >= 10 and not str(self.get_parameter('camera').value).startswith('/dev'):
                    self.get_logger().info('end of the file')
                    return
                time.sleep(period)
                continue
            misses = 0
            new, odd = self.reader.read(frame)
            t_dec += time.time() - t0
            n += 1
            for t in new:
                self.pub.publish(String(data=t))
                seen = f"{len(self.reader.seen)}/{len(self.reader.accept)}: {' '.join(self.reader.seen)}"
                self.pub_seen.publish(String(data=seen))
                self.get_logger().info(f'[FASE 4] QR LIDO: {t}   ({seen})')
                if self.p['save_dir']:
                    self._snapshot(frame, t, seen)
            for t in odd:
                self.get_logger().warn(f"QR fora da lista, nao conta: '{t}'")
            if self.p['show']:
                self._preview(frame)
            if time.time() - t_stat > 30.0:
                self.get_logger().info(f'{n / (time.time() - t_stat):.1f} frames/s, '
                                       f'{1000 * t_dec / max(n, 1):.0f} ms each')
                n, t_dec, t_stat = 0, 0.0, time.time()
            time.sleep(max(0.0, period - (time.time() - t0)))

    def _snapshot(self, frame, text, seen):
        img = frame.copy()
        stamp = time.strftime('%H%M%S')
        for k, (s, y) in enumerate(((f'QR {text}', 40), (f'{stamp}  lidos {seen}', 75))):
            cv2.putText(img, s, (10, y), cv2.FONT_HERSHEY_SIMPLEX, 1.0 if k == 0 else 0.7,
                        (0, 0, 255), 2)
        path = os.path.join(self.p['save_dir'], f'{stamp}_{text}.jpg')
        if cv2.imwrite(path, img):
            self.get_logger().info(f'QR {text}: frame saved to {path}')
        else:
            self.get_logger().warn(f'QR {text}: could not write {path}')

    def _preview(self, frame):
        cv2.putText(frame, 'lidos: ' + (' '.join(self.reader.seen) or '-'), (10, 30),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.9, (0, 255, 0), 2)
        cv2.imshow('qr_reader', frame)
        if cv2.waitKey(1) & 0xFF == ord('q'):
            self.run = False

    def destroy_node(self):
        self.run = False
        self.worker.join(timeout=2.0)
        self.cap.release()
        super().destroy_node()


def main():
    rclpy.init()
    node = QrReaderNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
