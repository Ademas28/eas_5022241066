#!/usr/bin/env python3
"""
mission_manager
---------------
Blok KEPUTUSAN (decision layer) robot patroli.

* Membaca titik patroli dari parameter ~patrol_points (berkas YAML) atau dari
  service /start_patrol (tidak ada titik yang ditulis di kode).
* Mengirim goal satu per satu ke move_base melalui actionlib
  (move_base_msgs/MoveBaseAction), lalu kembali ke titik awal (home).
* Service  /start_patrol (eas_5022241066/StartPatrol)
* Service  /set_mode     (eas_5022241066/SetMode)  : PAUSE / RESUME / ABORT / HOME
* Publish  /mission/status  (eas_5022241066/PatrolStatus)
* Publish  /mission/markers (visualization_msgs/MarkerArray)
* Subscribe /amcl_pose (home & galat akhir), /obstacle_status (log kejadian)
* Hasil tiap titik ditulis ke ~results_dir/patrol_results.{csv,yaml}
"""
import csv
import math
import os
import threading

import actionlib
import rospy
import yaml
from actionlib_msgs.msg import GoalStatus
from geometry_msgs.msg import Pose2D, PoseWithCovarianceStamped, Quaternion
from move_base_msgs.msg import MoveBaseAction, MoveBaseGoal
from tf.transformations import euler_from_quaternion, quaternion_from_euler
from visualization_msgs.msg import Marker, MarkerArray

from eas_5022241066.msg import ObstacleStatus, PatrolStatus
from eas_5022241066.srv import SetMode, SetModeResponse, StartPatrol, StartPatrolResponse

STATUS_TEXT = {GoalStatus.SUCCEEDED: "SUCCEEDED", GoalStatus.ABORTED: "ABORTED",
               GoalStatus.REJECTED: "REJECTED", GoalStatus.PREEMPTED: "PREEMPTED",
               GoalStatus.RECALLED: "RECALLED", GoalStatus.LOST: "LOST"}


class Waypoint(object):
    def __init__(self, name, room, x, y, theta, is_home=False):
        self.name, self.room = name, room
        self.x, self.y, self.theta = float(x), float(y), float(theta)
        self.is_home = is_home
        self.status = "PENDING"
        self.attempts = 0
        self.t_start = None
        self.duration = 0.0
        self.final_error = float("nan")


class MissionManager(object):
    def __init__(self):
        self.frame = rospy.get_param("~frame_id", "map")
        self.goal_timeout = rospy.get_param("~goal_timeout", 180.0)
        self.max_retries = rospy.get_param("~max_retries", 1)
        self.dwell_time = rospy.get_param("~dwell_time", 2.0)
        self.return_home = rospy.get_param("~return_home", True)
        self.autostart = rospy.get_param("~autostart", True)
        self.start_delay = rospy.get_param("~start_delay", 5.0)
        self.results_dir = os.path.expanduser(rospy.get_param("~results_dir", "~/.ros/eas_results"))
        home = rospy.get_param("~home", None)  # dict {x,y,theta}; None = pose AMCL saat mulai

        self.home_param = home
        self.lock = threading.RLock()
        self.state = "IDLE"
        self.mode = "PATROL"
        self.waypoints = []
        self.index = -1
        self.t_mission = None
        self.current_pose = None
        self.danger_events = 0
        self._last_level = ObstacleStatus.SAFE
        self.goal_active = False
        self.t_end = None

        self.status_pub = rospy.Publisher("mission/status", PatrolStatus, queue_size=10, latch=True)
        self.marker_pub = rospy.Publisher("mission/markers", MarkerArray, queue_size=2, latch=True)
        rospy.Subscriber("amcl_pose", PoseWithCovarianceStamped, self.pose_cb, queue_size=5)
        rospy.Subscriber("obstacle_status", ObstacleStatus, self.obstacle_cb, queue_size=5)

        self.client = actionlib.SimpleActionClient("move_base", MoveBaseAction)
        rospy.loginfo("[mission_manager] menunggu action server move_base ...")
        self.client.wait_for_server()
        rospy.loginfo("[mission_manager] move_base siap")

        rospy.Service("start_patrol", StartPatrol, self.srv_start)
        rospy.Service("set_mode", SetMode, self.srv_mode)

    # ------------------------------------------------------------ callbacks
    def pose_cb(self, msg):
        p = msg.pose.pose
        yaw = euler_from_quaternion([p.orientation.x, p.orientation.y,
                                     p.orientation.z, p.orientation.w])[2]
        self.current_pose = (p.position.x, p.position.y, yaw)

    def obstacle_cb(self, msg):
        if msg.level == ObstacleStatus.DANGER and self._last_level != ObstacleStatus.DANGER \
                and self.state in ("RUNNING", "RETURNING"):
            self.danger_events += 1
            rospy.logwarn("[mission_manager] rintangan DANGER %.2f m @ %.0f deg",
                          msg.distance, math.degrees(msg.angle))
        self._last_level = msg.level

    # ------------------------------------------------------------- services
    def srv_start(self, req):
        with self.lock:
            if self.state in ("RUNNING", "RETURNING", "PAUSED"):
                return StartPatrolResponse(False, "misi sedang berjalan (%s)" % self.state, 0)
            if len(req.points) > 0:
                pts = []
                for i, p in enumerate(req.points):
                    name = req.names[i] if i < len(req.names) else "P%d" % (i + 1)
                    pts.append(Waypoint(name, name, p.x, p.y, p.theta))
                rospy.loginfo("[mission_manager] %d titik diterima dari service", len(pts))
            else:
                pts = self.load_param_points()
            if not pts:
                return StartPatrolResponse(False, "daftar titik kosong", 0)
            self.return_home = req.return_home
            self.start_mission(pts)
            return StartPatrolResponse(True, "patroli dimulai", len(pts))

    def srv_mode(self, req):
        mode = req.mode.strip().upper()
        with self.lock:
            if mode == "PAUSE" and self.state in ("RUNNING", "RETURNING"):
                self.resume_state = self.state
                self.client.cancel_all_goals()
                self.goal_active = False
                self.state = "PAUSED"
            elif mode == "RESUME" and self.state == "PAUSED":
                self.state = self.resume_state
                self.send_current()
            elif mode == "ABORT":
                self.client.cancel_all_goals()
                self.goal_active = False
                self.state = "ABORTED"
                self.finish()
            elif mode == "HOME" and self.state in ("RUNNING", "PAUSED") and self.return_home:
                self.client.cancel_all_goals()
                self.goal_active = False
                for w in self.waypoints[self.index:-1]:
                    if w.status in ("PENDING", "ACTIVE"):
                        w.status = "SKIPPED"
                self.index = len(self.waypoints) - 1
                self.state = "RETURNING"
                self.send_current()
            else:
                return SetModeResponse(False, "mode %s tidak valid pada state %s" % (mode, self.state),
                                       self.state)
            self.mode = mode
            rospy.loginfo("[mission_manager] mode -> %s, state=%s", mode, self.state)
            self.publish_status()
            return SetModeResponse(True, "ok", self.state)

    # -------------------------------------------------------------- mission
    def load_param_points(self):
        raw = rospy.get_param("~patrol_points", [])
        pts = []
        for i, p in enumerate(raw):
            pts.append(Waypoint(p.get("name", "P%d" % (i + 1)), p.get("room", "-"),
                                p["x"], p["y"], p.get("theta", 0.0)))
        rospy.loginfo("[mission_manager] %d titik patroli dimuat dari parameter", len(pts))
        return pts

    def start_mission(self, pts):
        if self.home_param:
            h = self.home_param
            home = Waypoint("HOME", h.get("room", "start"), h["x"], h["y"], h.get("theta", 0.0), True)
        else:
            x, y, th = self.current_pose if self.current_pose else (0.0, 0.0, 0.0)
            home = Waypoint("HOME", "start", x, y, th, True)
        self.waypoints = list(pts) + ([home] if self.return_home else [])
        self.index = 0
        self.danger_events = 0
        self.t_mission = rospy.Time.now()
        self.t_end = None
        self.state = "RUNNING"
        self.mode = "PATROL"
        for i, w in enumerate(self.waypoints):
            rospy.loginfo("  [%d] %-10s %-12s x=%6.2f y=%6.2f th=%5.2f", i, w.name, w.room, w.x, w.y, w.theta)
        self.publish_markers()
        self.send_current()

    def send_current(self):
        w = self.waypoints[self.index]
        goal = MoveBaseGoal()
        goal.target_pose.header.frame_id = self.frame
        goal.target_pose.header.stamp = rospy.Time.now()
        goal.target_pose.pose.position.x = w.x
        goal.target_pose.pose.position.y = w.y
        goal.target_pose.pose.orientation = Quaternion(*quaternion_from_euler(0.0, 0.0, w.theta))
        w.status = "ACTIVE"
        w.attempts += 1
        if w.t_start is None:
            w.t_start = rospy.Time.now()
        self.goal_sent = rospy.Time.now()
        self.goal_active = True
        if w.is_home:
            self.state = "RETURNING"
        rospy.loginfo("[mission_manager] -> goal %d/%d '%s' (%.2f, %.2f, %.2f) percobaan %d",
                      self.index + 1, len(self.waypoints), w.name, w.x, w.y, w.theta, w.attempts)
        self.client.send_goal(goal)
        self.publish_markers()

    def step(self):
        """Dipanggil periodik: cek hasil goal aktif dan putuskan langkah berikutnya."""
        with self.lock:
            if self.state not in ("RUNNING", "RETURNING") or not self.goal_active:
                return
            w = self.waypoints[self.index]
            st = self.client.get_state()
            elapsed = (rospy.Time.now() - self.goal_sent).to_sec()
            if st in (GoalStatus.PENDING, GoalStatus.ACTIVE):
                if elapsed > self.goal_timeout:
                    rospy.logwarn("[mission_manager] goal '%s' timeout %.0fs", w.name, elapsed)
                    self.client.cancel_goal()
                    self.handle_result(w, "TIMEOUT")
                return
            self.handle_result(w, STATUS_TEXT.get(st, str(st)))

    def handle_result(self, w, result):
        self.goal_active = False
        if result == "SUCCEEDED":
            w.status = "REACHED"
            w.duration = (rospy.Time.now() - w.t_start).to_sec()
            if self.current_pose:
                w.final_error = math.hypot(self.current_pose[0] - w.x, self.current_pose[1] - w.y)
            rospy.loginfo("[mission_manager] TERCAPAI '%s' dalam %.1fs (galat %.3f m)",
                          w.name, w.duration, w.final_error)
            rospy.sleep(self.dwell_time)
        elif w.attempts <= self.max_retries:
            rospy.logwarn("[mission_manager] '%s' gagal (%s), coba ulang", w.name, result)
            self.send_current()
            return
        else:
            w.status = "FAILED(%s)" % result
            w.duration = (rospy.Time.now() - w.t_start).to_sec()
            rospy.logerr("[mission_manager] '%s' GAGAL (%s), lanjut ke titik berikutnya", w.name, result)
        self.index += 1
        if self.index >= len(self.waypoints):
            self.state = "FINISHED"
            self.finish()
        else:
            self.send_current()

    def finish(self):
        self.t_end = rospy.Time.now()
        total = (self.t_end - self.t_mission).to_sec() if self.t_mission else 0.0
        rospy.loginfo("[mission_manager] MISI %s, total %.1fs, kejadian DANGER=%d",
                      self.state, total, self.danger_events)
        for w in self.waypoints:
            rospy.loginfo("   %-8s %-12s %-10s t=%6.1fs err=%.3f", w.name, w.room, w.status,
                          w.duration, w.final_error)
        self.write_results(total)
        self.publish_markers()
        self.publish_status()

    def write_results(self, total):
        try:
            if not os.path.isdir(self.results_dir):
                os.makedirs(self.results_dir)
            path_csv = os.path.join(self.results_dir, "patrol_results.csv")
            with open(path_csv, "w") as f:
                wr = csv.writer(f)
                wr.writerow(["no", "name", "room", "x", "y", "theta", "status", "attempts",
                             "time_s", "final_error_m"])
                for i, w in enumerate(self.waypoints):
                    wr.writerow([i + 1, w.name, w.room, "%.3f" % w.x, "%.3f" % w.y, "%.3f" % w.theta,
                                 w.status, w.attempts, "%.1f" % w.duration, "%.3f" % w.final_error])
            summary = {"state": self.state, "total_time_s": round(total, 1),
                       "reached": sum(1 for w in self.waypoints if w.status == "REACHED"),
                       "num_goals": len(self.waypoints), "danger_events": self.danger_events}
            with open(os.path.join(self.results_dir, "patrol_summary.yaml"), "w") as f:
                yaml.safe_dump(summary, f, default_flow_style=False)
            rospy.loginfo("[mission_manager] hasil ditulis ke %s", path_csv)
        except Exception as e:  # noqa
            rospy.logerr("[mission_manager] gagal menulis hasil: %s", e)

    # --------------------------------------------------------- visualisasi
    def publish_status(self):
        s = PatrolStatus()
        s.header.stamp = rospy.Time.now()
        s.state, s.mode = self.state, self.mode
        npatrol = len([w for w in self.waypoints if not w.is_home])
        s.current_index = self.index if 0 <= self.index < len(self.waypoints) else -1
        s.current_name = self.waypoints[self.index].name if s.current_index >= 0 else ""
        s.reached = sum(1 for w in self.waypoints if w.status == "REACHED")
        s.failed = sum(1 for w in self.waypoints if w.status.startswith("FAILED"))
        s.total = npatrol
        t_ref = self.t_end if self.t_end is not None else rospy.Time.now()
        s.elapsed = (t_ref - self.t_mission).to_sec() if self.t_mission else 0.0
        self.status_pub.publish(s)

    def publish_markers(self):
        arr = MarkerArray()
        colors = {"PENDING": (0.6, 0.6, 0.6), "ACTIVE": (1.0, 0.8, 0.0), "REACHED": (0.0, 0.9, 0.2)}
        for i, w in enumerate(self.waypoints):
            c = colors.get(w.status, (1.0, 0.1, 0.1))
            q = Quaternion(*quaternion_from_euler(0, 0, w.theta))
            m = Marker()
            m.header.frame_id = self.frame
            m.header.stamp = rospy.Time.now()
            m.ns, m.id, m.type, m.action = "patrol_points", i, Marker.ARROW, Marker.ADD
            m.pose.position.x, m.pose.position.y, m.pose.position.z = w.x, w.y, 0.05
            m.pose.orientation = q
            m.scale.x, m.scale.y, m.scale.z = 0.45, 0.10, 0.10
            m.color.r, m.color.g, m.color.b, m.color.a = c[0], c[1], c[2], 0.9
            arr.markers.append(m)
            t = Marker()
            t.header = m.header
            t.ns, t.id, t.type, t.action = "patrol_labels", i, Marker.TEXT_VIEW_FACING, Marker.ADD
            t.pose.position.x, t.pose.position.y, t.pose.position.z = w.x, w.y + 0.3, 0.4
            t.pose.orientation.w = 1.0
            t.scale.z = 0.28
            t.color.r = t.color.g = t.color.b = 0.05
            t.color.a = 1.0
            t.text = w.name if w.is_home else "%s (%s)" % (w.name, w.room)
            arr.markers.append(t)
        self.marker_pub.publish(arr)

    # ----------------------------------------------------------------- loop
    def spin(self):
        if self.autostart:
            rospy.loginfo("[mission_manager] autostart dalam %.1fs", self.start_delay)
            rospy.sleep(self.start_delay)
            with self.lock:
                if self.state == "IDLE":
                    self.start_mission(self.load_param_points())
        else:
            rospy.loginfo("[mission_manager] menunggu panggilan service /start_patrol")
        rate = rospy.Rate(5)
        k = 0
        while not rospy.is_shutdown():
            self.step()
            k += 1
            if k % 5 == 0:
                self.publish_status()
            rate.sleep()


if __name__ == "__main__":
    rospy.init_node("mission_manager")
    MissionManager().spin()
