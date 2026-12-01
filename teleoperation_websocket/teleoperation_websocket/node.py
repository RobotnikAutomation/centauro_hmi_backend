"""Compose the ROS backend with the WebSocket frontend."""

import asyncio
from concurrent.futures import TimeoutError

import rclpy

from teleoperation_hmi_backend.node import HmiBackend
from .frontend import WebSocketFrontend


def main(args=None):
    rclpy.init(args=args)
    backend = None
    frontend = None
    try:
        backend = HmiBackend()
        frontend = WebSocketFrontend.from_node(backend)
        start = asyncio.run_coroutine_threadsafe(frontend.start(), backend.loop)
        try:
            start.result(timeout=10.0)
        except TimeoutError:
            start.cancel()
            raise RuntimeError('WebSocket frontend did not start within 10 seconds')
        try:
            rclpy.spin(backend)
        except KeyboardInterrupt:
            pass
    finally:
        try:
            if backend is not None:
                try:
                    if frontend is not None and backend.loop.is_running():
                        stop = asyncio.run_coroutine_threadsafe(frontend.stop(), backend.loop)
                        try:
                            stop.result(timeout=2.0)
                        except TimeoutError:
                            stop.cancel()
                            backend.get_logger().error(
                                'WebSocket frontend did not stop within 2 seconds')
                finally:
                    backend.destroy_node()
        finally:
            if rclpy.ok():
                rclpy.shutdown()
