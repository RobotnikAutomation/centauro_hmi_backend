"""Track receipt freshness independently for each configured sensor stream."""

import math
import threading
import time


class SensorAvailability:
    def __init__(self, timeout_sec):
        if (isinstance(timeout_sec, bool) or not math.isfinite(timeout_sec)
                or timeout_sec <= 0):
            raise ValueError('sensor_freshness_timeout_sec must be positive and finite')
        self._timeout = float(timeout_sec)
        self._streams = {}
        self._lock = threading.Lock()

    def register(self, name, topic):
        with self._lock:
            if name in self._streams:
                raise ValueError(f'duplicate monitored sensor stream: {name}')
            self._streams[name] = [topic, None]

    def received(self, name):
        with self._lock:
            self._streams[name][1] = time.monotonic()

    def snapshot(self):
        with self._lock:
            now = time.monotonic()
            result = {}
            for name, (topic, last_received) in self._streams.items():
                available = last_received is not None and now - last_received <= self._timeout
                reason = 'no message received' if last_received is None else 'message stream is stale'
                result[name] = {
                    'topic': topic, 'available': available,
                    'error': None if available else {
                        'code': 'sensor_unavailable',
                        'message': f'{name} ({topic}): {reason}',
                    },
                }
            return result
