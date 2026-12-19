#!/usr/bin/env python3
"""
safety_monitor
--------------
Blok PERSEPSI + KONTROL (lapisan keselamatan).

* Subscribe  /scan                (sensor_msgs/LaserScan)
* Subscribe  /cmd_vel_nav         (geometry_msgs/Twist)   <- keluaran move_base
* Publish    /obstacle_status     (eas_5022241066/ObstacleStatus)
* Publish    /cmd_vel             (geometry_msgs/Twist)   -> aktuator (diff drive Gazebo)
* Publish    /safety_marker       (visualization_msgs/Marker) untuk RViz

Node menghitung rintangan terdekat (jarak + sudut) dan mengklasifikasikannya
menjadi SAFE / WARNING / DANGER. Perintah kecepatan dari move_base diteruskan
ke /cmd_vel; bila ada rintangan pada sektor depan yang lebih dekat dari
stop_distance, komponen maju (linear.x > 0) ditahan (hanya rotasi / mundur
yang diloloskan) sehingga robot tidak menabrak.
"""
import math

import rospy
from geometry_msgs.msg import Twist
from sensor_msgs.msg import LaserScan
from visualization_msgs.msg import Marker

from eas_5022241066.msg import ObstacleStatus


def wrap(a):
    return math.atan2(math.sin(a), math.cos(a))


class SafetyMonitor(object):
    def __init__(self):
        self.warn_dist = rospy.get_param("~warning_distance", 0.35)
        self.danger_dist = rospy.get_param("~danger_distance", 0.20)
        self.stop_dist = rospy.get_param("~stop_distance", 0.16)
        self.front_half = math.radians(rospy.get_param("~front_half_angle_deg", 30.0))
        self.enable_gate = rospy.get_param("~enable_cmd_gate", True)
        self.cmd_timeout = rospy.get_param("~cmd_timeout", 0.5)

        self.status_pub = rospy.Publisher("obstacle_status", ObstacleStatus, queue_size=10)
        self.cmd_pub = rospy.Publisher("cmd_vel", Twist, queue_size=10)
        self.marker_pub = rospy.Publisher("safety_marker", Marker, queue_size=2)

        self.front_distance = float("inf")
        self.blocking = False
        self.last_cmd_time = rospy.Time(0)
        self.block_count = 0

        rospy.Subscriber("scan", LaserScan, self.scan_cb, queue_size=1)
        rospy.Subscriber("cmd_vel_nav", Twist, self.cmd_cb, queue_size=10)
        rospy.loginfo("[safety_monitor] warn=%.2f danger=%.2f stop=%.2f m, gate=%s",
                      self.warn_dist, self.danger_dist, self.stop_dist, self.enable_gate)

    # ------------------------------------------------------------------ scan
    def scan_cb(self, scan):
        best_r, best_a = float("inf"), 0.0
        front = float("inf")
        a = scan.angle_min
        for r in scan.ranges:
            if scan.range_min <= r <= scan.range_max and not math.isnan(r):
                ang = wrap(a)
                if r < best_r:
                    best_r, best_a = r, ang
                if abs(ang) <= self.front_half and r < front:
                    front = r
            a += scan.angle_increment
        self.front_distance = front

        if best_r < self.danger_dist:
            level, name = ObstacleStatus.DANGER, "DANGER"
        elif best_r < self.warn_dist:
            level, name = ObstacleStatus.WARNING, "WARNING"
        else:
            level, name = ObstacleStatus.SAFE, "SAFE"

        msg = ObstacleStatus()
        msg.header.stamp = scan.header.stamp
        msg.header.frame_id = scan.header.frame_id
        msg.distance = best_r
        msg.angle = best_a
        msg.front_distance = front
        msg.level = level
        msg.level_name = name
        msg.blocking = self.blocking
        self.status_pub.publish(msg)
        self.publish_marker(scan.header, best_r, best_a, level)

    def publish_marker(self, header, r, a, level):
        m = Marker()
        m.header = header
        m.ns = "nearest_obstacle"
        m.id = 0
        m.type = Marker.ARROW
        if math.isinf(r):
            m.action = Marker.DELETE
        else:
            m.action = Marker.ADD
            from geometry_msgs.msg import Point
            m.points = [Point(0, 0, 0.05), Point(r * math.cos(a), r * math.sin(a), 0.05)]
            m.scale.x, m.scale.y, m.scale.z = 0.02, 0.05, 0.05
            m.color.a = 1.0
            m.color.r, m.color.g, m.color.b = [(0.1, 0.8, 0.1), (1.0, 0.7, 0.0), (1.0, 0.0, 0.0)][level]
        self.marker_pub.publish(m)

    # ------------------------------------------------------------------- cmd
    def cmd_cb(self, cmd):
        out = Twist()
        out.linear.x, out.angular.z = cmd.linear.x, cmd.angular.z
        blocked = self.enable_gate and cmd.linear.x > 0.0 and self.front_distance < self.stop_dist
        if blocked:
            out.linear.x = 0.0
            if not self.blocking:
                self.block_count += 1
                rospy.logwarn("[safety_monitor] maju ditahan: rintangan depan %.2f m (#%d)",
                              self.front_distance, self.block_count)
        self.blocking = blocked
        self.last_cmd_time = rospy.Time.now()
        self.cmd_pub.publish(out)

    def spin(self):
        rate = rospy.Rate(10)
        while not rospy.is_shutdown():
            # Watchdog: jika move_base berhenti mengirim perintah, hentikan robot.
            if self.last_cmd_time != rospy.Time(0) and \
                    (rospy.Time.now() - self.last_cmd_time).to_sec() > self.cmd_timeout:
                self.cmd_pub.publish(Twist())
                self.last_cmd_time = rospy.Time(0)
            rate.sleep()


if __name__ == "__main__":
    rospy.init_node("safety_monitor")
    SafetyMonitor().spin()
