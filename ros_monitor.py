#!/usr/bin/env python
"""Optional ROS 1 subscriber for live, wall-stamped observations."""
from navigation.monitor import Monitor


def main():
    import rospy
    from nav_msgs.msg import Odometry
    from sensor_msgs.msg import LaserScan

    rospy.init_node("navigation_observer", anonymous=True)
    monitor = Monitor()
    rospy.Subscriber("/scan", LaserScan, monitor.scan_callback, queue_size=1)
    rospy.Subscriber("/odom", Odometry, monitor.odom_callback, queue_size=1)
    rospy.Subscriber("/wheel_odom", Odometry, monitor.wheel_callback, queue_size=1)
    previous = None
    while not rospy.is_shutdown():
        current = monitor.status()
        if current != previous:
            rospy.loginfo("Observation state %s (%s)", *current)
            previous = current
        monitor.clock.sleep(0.02)


if __name__ == "__main__":
    main()
