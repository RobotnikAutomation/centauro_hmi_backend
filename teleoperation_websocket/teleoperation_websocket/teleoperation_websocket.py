"""Compose the ROS backend with the WebSocket adapter."""

import asyncio
from concurrent.futures import TimeoutError

import rclpy

from teleoperation_backend.teleoperation_backend import TeleoperationBackend
from .adapter import WebSocketAdapter


def main(args=None):
    rclpy.init(args=args)
    backend = None
    adapter = None
    try:
        backend = TeleoperationBackend()
        adapter = WebSocketAdapter.from_node(backend)
        start = asyncio.run_coroutine_threadsafe(adapter.start(), backend.loop)
        try:
            start.result(timeout=10.0)
        except TimeoutError:
            start.cancel()
            raise RuntimeError('WebSocket adapter did not start within 10 seconds')
        try:
            rclpy.spin(backend)
        except KeyboardInterrupt:
            pass
    finally:
        try:
            if backend is not None:
                try:
                    if adapter is not None and backend.loop.is_running():
                        stop = asyncio.run_coroutine_threadsafe(adapter.stop(), backend.loop)
                        try:
                            stop.result(timeout=2.0)
                        except TimeoutError:
                            stop.cancel()
                            backend.get_logger().error(
                                'WebSocket adapter did not stop within 2 seconds')
                finally:
                    backend.destroy_node()
        finally:
            if rclpy.ok():
                rclpy.shutdown()
