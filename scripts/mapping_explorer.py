#!/usr/bin/env python3
"""
mapping_explorer
----------------
Alat bantu tahap pemetaan (Soal 3), pengganti teleop: mengirim rangkaian
goal eksplorasi (dari parameter ~route, berkas config/mapping_route.yaml)
ke move_base yang berjalan di atas peta gmapping yang sedang dibangun.
Goal yang gagal dilewati agar eksplorasi tetap berlanjut.
"""
import math

import actionlib
import rospy
from geometry_msgs.msg import Quaternion
from move_base_msgs.msg import MoveBaseAction, MoveBaseGoal
from tf.transformations import quaternion_from_euler


def main():
    rospy.init_node("mapping_explorer")
    route = rospy.get_param("~route", [])
    timeout = rospy.get_param("~goal_timeout", 120.0)
    spin_at_goal = rospy.get_param("~spin_at_goal", True)
    client = actionlib.SimpleActionClient("move_base", MoveBaseAction)
    client.wait_for_server()
    rospy.sleep(rospy.get_param("~start_delay", 3.0))
    for i, p in enumerate(route):
        thetas = [p.get("theta", 0.0)]
        if spin_at_goal and p.get("spin", False):
            thetas += [thetas[0] + k * math.pi / 2 for k in (1, 2, 3)]
        for th in thetas:
            g = MoveBaseGoal()
            g.target_pose.header.frame_id = "map"
            g.target_pose.header.stamp = rospy.Time.now()
            g.target_pose.pose.position.x = p["x"]
            g.target_pose.pose.position.y = p["y"]
            g.target_pose.pose.orientation = Quaternion(*quaternion_from_euler(0, 0, th))
            rospy.loginfo("[explorer] %d/%d %s (%.2f, %.2f, %.2f)", i + 1, len(route),
                          p.get("name", ""), p["x"], p["y"], th)
            client.send_goal(g)
            ok = client.wait_for_result(rospy.Duration(timeout))
            rospy.loginfo("[explorer]   -> %s", client.get_state() if ok else "TIMEOUT")
            if not ok:
                client.cancel_goal()
            if rospy.is_shutdown():
                return
    rospy.loginfo("[explorer] rute eksplorasi selesai")


if __name__ == "__main__":
    main()
