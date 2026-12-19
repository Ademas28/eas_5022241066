#!/usr/bin/env python3
"""
path_metrics
------------
Node ketiga: visualisasi jalur + pencatat metrik misi.

* Subscribe /odom (nav_msgs/Odometry), /amcl_pose (PoseWithCovarianceStamped),
  /obstacle_status (ObstacleStatus), /mission/status (PatrolStatus), /cmd_vel (Twist)
* Publish   /trajectory/amcl (nav_msgs/Path, frame map)  -> jalur robot di RViz
            /trajectory/odom (nav_msgs/Path, frame odom)
            /mission/distance (std_msgs/Float32)          -> jarak tempuh kumulatif
* Menulis ~results_dir/trajectory.csv dan metrics_summary.yaml
"""
import csv
import math
import os

import rospy
import yaml
from geometry_msgs.msg import PoseStamped, PoseWithCovarianceStamped, Twist
from nav_msgs.msg import Odometry, Path
from std_msgs.msg import Float32
from tf.transformations import euler_from_quaternion

from eas_5022241066.msg import ObstacleStatus, PatrolStatus


def yaw_of(q):
    return euler_from_quaternion([q.x, q.y, q.z, q.w])[2]


class PathMetrics(object):
    def __init__(self):
        self.min_step = rospy.get_param("~min_step", 0.05)
        self.results_dir = os.path.expanduser(rospy.get_param("~results_dir", "~/.ros/eas_results"))
        if not os.path.isdir(self.results_dir):
            os.makedirs(self.results_dir)

        self.amcl_path = Path()
        self.amcl_path.header.frame_id = "map"
        self.odom_path = Path()
        self.odom_path.header.frame_id = "odom"
        self.distance = 0.0
        self.last_odom_xy = None
        self.last_amcl_xy = None
        self.last_odom_path_xy = None
        self.min_obstacle = float("inf")
        self.max_lin = 0.0
        self.sum_lin, self.n_cmd = 0.0, 0
        self.mission_state = "IDLE"
        self.t0 = None
        self.odom = None

        self.amcl_pub = rospy.Publisher("trajectory/amcl", Path, queue_size=2, latch=True)
        self.odom_pub = rospy.Publisher("trajectory/odom", Path, queue_size=2, latch=True)
        self.dist_pub = rospy.Publisher("mission/distance", Float32, queue_size=2)

        self.csv_f = open(os.path.join(self.results_dir, "trajectory.csv"), "w")
        self.csv = csv.writer(self.csv_f)
        self.csv.writerow(["t", "source", "x", "y", "yaw", "qz", "qw", "cov_xx", "cov_yy", "cov_tt"])

        rospy.Subscriber("odom", Odometry, self.odom_cb, queue_size=20)
        rospy.Subscriber("amcl_pose", PoseWithCovarianceStamped, self.amcl_cb, queue_size=5)
        rospy.Subscriber("obstacle_status", ObstacleStatus, self.obs_cb, queue_size=5)
        rospy.Subscriber("mission/status", PatrolStatus, self.status_cb, queue_size=5)
        rospy.Subscriber("cmd_vel", Twist, self.cmd_cb, queue_size=20)
        rospy.on_shutdown(self.shutdown)

    def stamp(self, st):
        if self.t0 is None:
            self.t0 = st
        return (st - self.t0).to_sec()

    def odom_cb(self, m):
        p, q = m.pose.pose.position, m.pose.pose.orientation
        xy = (p.x, p.y)
        if self.last_odom_xy is not None:
            self.distance += math.hypot(xy[0] - self.last_odom_xy[0], xy[1] - self.last_odom_xy[1])
        self.last_odom_xy = xy
        if self.last_odom_path_xy is None or \
                math.hypot(xy[0] - self.last_odom_path_xy[0], xy[1] - self.last_odom_path_xy[1]) > self.min_step:
            self.last_odom_path_xy = xy
            ps = PoseStamped()
            ps.header = m.header
            ps.pose = m.pose.pose
            self.odom_path.poses.append(ps)
            self.odom_path.header.stamp = m.header.stamp
            self.odom_pub.publish(self.odom_path)
            self.csv.writerow(["%.3f" % self.stamp(m.header.stamp), "odom", "%.4f" % p.x, "%.4f" % p.y,
                               "%.5f" % yaw_of(q), "%.5f" % q.z, "%.5f" % q.w, "", "", ""])
        self.dist_pub.publish(Float32(self.distance))

    def amcl_cb(self, m):
        p, q, c = m.pose.pose.position, m.pose.pose.orientation, m.pose.covariance
        ps = PoseStamped()
        ps.header = m.header
        ps.pose = m.pose.pose
        self.amcl_path.poses.append(ps)
        self.amcl_path.header.stamp = m.header.stamp
        self.amcl_pub.publish(self.amcl_path)
        self.csv.writerow(["%.3f" % self.stamp(m.header.stamp), "amcl", "%.4f" % p.x, "%.4f" % p.y,
                           "%.5f" % yaw_of(q), "%.5f" % q.z, "%.5f" % q.w,
                           "%.5f" % c[0], "%.5f" % c[7], "%.5f" % c[35]])

    def obs_cb(self, m):
        if self.mission_state in ("RUNNING", "RETURNING") and m.distance < self.min_obstacle:
            self.min_obstacle = m.distance

    def status_cb(self, m):
        if m.state != self.mission_state:
            rospy.loginfo("[path_metrics] mission state %s -> %s, jarak tempuh %.2f m",
                          self.mission_state, m.state, self.distance)
        self.mission_state = m.state
        if m.state in ("FINISHED", "ABORTED"):
            self.write_summary()

    def cmd_cb(self, m):
        if self.mission_state in ("RUNNING", "RETURNING"):
            self.max_lin = max(self.max_lin, abs(m.linear.x))
            self.sum_lin += abs(m.linear.x)
            self.n_cmd += 1

    def write_summary(self):
        s = {"distance_travelled_m": round(self.distance, 3),
             "min_obstacle_distance_m": round(self.min_obstacle, 3) if not math.isinf(self.min_obstacle) else None,
             "max_cmd_linear_mps": round(self.max_lin, 3),
             "mean_cmd_linear_mps": round(self.sum_lin / self.n_cmd, 3) if self.n_cmd else 0.0,
             "amcl_samples": len(self.amcl_path.poses), "mission_state": self.mission_state}
        with open(os.path.join(self.results_dir, "metrics_summary.yaml"), "w") as f:
            yaml.safe_dump(s, f, default_flow_style=False)

    def shutdown(self):
        try:
            self.write_summary()
            self.csv_f.close()
        except Exception:
            pass


if __name__ == "__main__":
    rospy.init_node("path_metrics")
    PathMetrics()
    rospy.spin()
