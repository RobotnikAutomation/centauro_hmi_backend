"""JSON envelope used by the ROS command, state and event topics."""

import json
import time


def message(kind, payload, request_id=None):
    return {'type': kind, 'timestamp': time.time(), 'request_id': request_id, 'payload': payload}


def encode(value):
    return json.dumps(value, separators=(',', ':'))
