#!/usr/bin/env python3
"""Convert an R3LIVE-dataset sequence from the ROS 2 MCAP mirror (huggingface.co/datasets/DapengFeng/MCAP)
back to a ROS 1 bag with the three topics R3LIVE / FAST-LIO consume.

usage: mcap_to_bag.py <rosbag2_dir (metadata.yaml + *.mcap)> <out.bag>
"""
import sys
from pathlib import Path

from rosbags.rosbag1 import Writer
from rosbags.rosbag2 import Reader
from rosbags.typesys import Stores, get_types_from_msg, get_typestore

TOPICS = ['/livox/imu', '/livox/lidar', '/camera/image_color/compressed']

LIVOX_POINT = """
uint32 offset_time
float32 x
float32 y
float32 z
uint8 reflectivity
uint8 tag
uint8 line
"""
LIVOX_MSG = """
std_msgs/Header header
uint64 timebase
uint32 point_num
uint8 lidar_id
uint8[3] rsvd
livox_ros_driver/CustomPoint[] points
"""


def main():
    src, dst = Path(sys.argv[1]), Path(sys.argv[2])
    types = {}
    types.update(get_types_from_msg(LIVOX_POINT, 'livox_ros_driver/msg/CustomPoint'))
    types.update(get_types_from_msg(LIVOX_MSG, 'livox_ros_driver/msg/CustomMsg'))
    ts2 = get_typestore(Stores.ROS2_FOXY)    # to read CDR
    ts1 = get_typestore(Stores.ROS1_NOETIC)  # for ROS 1 msgdef / md5
    ts2.register(types)
    ts1.register(types)

    tmp = dst.with_suffix('.bag.part')
    if tmp.exists():
        tmp.unlink()
    counts = {}
    with Reader(src) as reader, Writer(tmp) as writer:
        conns = [c for c in reader.connections if c.topic in TOPICS]
        out = {}
        for c in conns:
            out[c.id] = writer.add_connection(c.topic, c.msgtype, typestore=ts1)
            print(f'{c.topic}: {c.msgtype} md5={out[c.id].digest}', flush=True)
        for conn, t, raw in reader.messages(connections=conns):
            writer.write(out[conn.id], t, ts2.cdr_to_ros1(raw, conn.msgtype))
            counts[conn.topic] = counts.get(conn.topic, 0) + 1
    tmp.rename(dst)
    for k, v in counts.items():
        print(f'  {k}: {v} msgs')


if __name__ == '__main__':
    main()
