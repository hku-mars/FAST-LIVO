#!/usr/bin/env python3
"""Writes /aft_mapped_to_init (nav_msgs/Odometry) to a TUM file: t x y z qx qy qz qw."""
import sys
import rospy
from nav_msgs.msg import Odometry

out = open(sys.argv[1], 'w')
count = [0]


def cb(m):
    p, q = m.pose.pose.position, m.pose.pose.orientation
    out.write(f"{m.header.stamp.to_sec():.6f} {p.x:.6f} {p.y:.6f} {p.z:.6f} {q.x:.8f} {q.y:.8f} {q.z:.8f} {q.w:.8f}\n")
    out.flush()
    count[0] += 1


rospy.init_node('traj_recorder', anonymous=True)
rospy.Subscriber('/aft_mapped_to_init', Odometry, cb, queue_size=1000)
rospy.on_shutdown(lambda: (out.close(), print(f"[traj_recorder] wrote {count[0]} poses")))
rospy.spin()
