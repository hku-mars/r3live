#!/usr/bin/env python3
"""Record a nav_msgs/Odometry topic to a TUM trajectory file (t x y z qx qy qz qw).
usage: record_odom.py <topic> <out.tum>"""
import sys
import rospy
from nav_msgs.msg import Odometry

topic, path = sys.argv[1], sys.argv[2]
f = open(path, 'w', buffering=1)


def cb(m):
    p, q = m.pose.pose.position, m.pose.pose.orientation
    f.write('%.6f %.6f %.6f %.6f %.6f %.6f %.6f %.6f\n' % (
        m.header.stamp.to_sec(), p.x, p.y, p.z, q.x, q.y, q.z, q.w))


rospy.init_node('odom_recorder_' + topic.strip('/').replace('/', '_'), anonymous=True)
rospy.Subscriber(topic, Odometry, cb, queue_size=10000)
rospy.spin()
f.close()
