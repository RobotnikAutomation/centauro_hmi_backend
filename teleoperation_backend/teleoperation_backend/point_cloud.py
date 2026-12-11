import base64
import math
import struct
import threading

from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan, PointCloud2, PointField

DEFAULT_SCANS_TOPIC = '/robot/laser/filtered_scan'
DEFAULT_POINTCLOUD_TOPIC = '/robot/top_3d_laser/points'


def scan_to_point_cloud(scan: LaserScan) -> PointCloud2:
    """Project valid returns into the scan's own frame, without a TF transform."""
    data = bytearray()
    for index, distance in enumerate(scan.ranges):
        if math.isfinite(distance) and scan.range_min <= distance <= scan.range_max:
            angle = scan.angle_min + index * scan.angle_increment
            data.extend(struct.pack('<fff', distance * math.cos(angle),
                                    distance * math.sin(angle), 0.0))
    return PointCloud2(
        header=scan.header, height=1, width=len(data) // 12,
        fields=[
            PointField(name=name, offset=offset, datatype=PointField.FLOAT32, count=1)
            for name, offset in (('x', 0), ('y', 4), ('z', 8))
        ],
        is_bigendian=False, point_step=12, row_step=len(data),
        data=bytes(data), is_dense=True,
    )


def point_cloud_payload(cloud: PointCloud2, topic: str, source: str) -> dict:
    return {
        'stream_id': source,
        'source': source,
        'topic': topic,
        'frame_id': cloud.header.frame_id,
        'encoding': 'base64',
        'format': 'ros_pointcloud2',
        'data': base64.b64encode(bytes(cloud.data)).decode('ascii'),
        'height': cloud.height,
        'width': cloud.width,
        'fields': [
            {'name': field.name, 'offset': field.offset,
             'datatype': field.datatype, 'count': field.count}
            for field in cloud.fields
        ],
        'is_bigendian': bool(cloud.is_bigendian),
        'point_step': cloud.point_step,
        'row_step': cloud.row_step,
        'is_dense': bool(cloud.is_dense),
        'timestamp': {
            'sec': cloud.header.stamp.sec,
            'nanosec': cloud.header.stamp.nanosec,
        },
    }


class LivePointCloudBridge:
    """Keep the newest live cloud per source until the next telemetry tick."""

    def __init__(self, node, scans_topic, pointcloud_topic, sensor_availability=None):
        self._lock = threading.Lock()
        self._sensor_availability = sensor_availability
        self._frames = {}
        self._sequences = {}
        self._subscriptions = []
        for source, topic, message_type in (
            ('scans', scans_topic, LaserScan),
            ('pointcloud', pointcloud_topic, PointCloud2),
        ):
            if topic:
                if sensor_availability is not None:
                    sensor_availability.register(source, topic)
                self._sequences[source] = 0
                self._subscriptions.append(node.create_subscription(
                    message_type, topic,
                    lambda msg, key=source, source_topic=topic: self._callback(
                        msg, key, source_topic),
                    qos_profile_sensor_data,
                ))

    def _callback(self, msg, source, topic):
        cloud = scan_to_point_cloud(msg) if source == 'scans' else msg
        payload = point_cloud_payload(cloud, topic, source)
        with self._lock:
            self._sequences[source] += 1
            payload['sequence'] = self._sequences[source]
            self._frames[source] = payload
        if self._sensor_availability is not None:
            self._sensor_availability.received(source)

    def snapshot(self):
        with self._lock:
            frames = list(self._frames.values())
            self._frames.clear()
        return frames
