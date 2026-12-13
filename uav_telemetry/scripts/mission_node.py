#!/usr/bin/env python3
import math
import rospy
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Odometry

class WaypointMission:
    def __init__(self):
        rospy.init_node('waypoint_mission_node')

        self.waypoints = [
            ('A', rospy.get_param('~point_A', [-13.0, 0.0, 1.0])),
            ('B', rospy.get_param('~point_B', [0.0, 9.0, 1.0])),
            ('C', rospy.get_param('~point_C', [7.0, -3.0, 1.0])),
            ('D', rospy.get_param('~point_D', [-4.0, -8.0, 1.0])),
        ]
        self.tolerance = rospy.get_param('~tolerance', 0.4)
        self.curr_pos = None

        self.goal_pub = rospy.Publisher('/move_base_simple/goal', PoseStamped, queue_size=10)
        rospy.Subscriber('/drone_0_visual_slam/odom', Odometry, self.odom_cb)

    def odom_cb(self, msg):
        self.curr_pos = (
            msg.pose.pose.position.x,
            msg.pose.pose.position.y,
            msg.pose.pose.position.z
        )

    def send_goal(self, coords):
        goal = PoseStamped()
        goal.header.stamp = rospy.Time.now()
        goal.header.frame_id = 'world'
        goal.pose.position.x = float(coords[0])
        goal.pose.position.y = float(coords[1])
        goal.pose.position.z = float(coords[2])
        goal.pose.orientation.w = 1.0
        self.goal_pub.publish(goal)

    def run(self):
        rospy.loginfo("Waiting for odometry...")
        while not rospy.is_shutdown() and self.curr_pos is None:
            rospy.sleep(0.2)

        while not rospy.is_shutdown() and self.goal_pub.get_num_connections() == 0:
            rospy.sleep(0.2)
        rospy.sleep(1.0)

        route = [
            self.waypoints[0],
            self.waypoints[1],
            self.waypoints[2],
            self.waypoints[3],
            self.waypoints[0],
        ]

        rate = rospy.Rate(5)
        for idx in range(len(route) - 1):
            if rospy.is_shutdown():
                break

            curr_name, _ = route[idx]
            next_name, target = route[idx + 1]

            rospy.loginfo("Flying: %s -> %s (%.1f, %.1f, %.1f)",
                          curr_name, next_name, target[0], target[1], target[2])
            self.send_goal(target)

            last_pub = rospy.Time.now()
            while not rospy.is_shutdown():
                dx = target[0] - self.curr_pos[0]
                dy = target[1] - self.curr_pos[1]
                dist = math.hypot(dx, dy)

                if dist < self.tolerance:
                    rospy.loginfo("Reached point %s (error: %.2f m)", next_name, dist)
                    rospy.sleep(1.0)
                    break

                if (rospy.Time.now() - last_pub).to_sec() > 2.0:
                    self.send_goal(target)
                    last_pub = rospy.Time.now()

                rate.sleep()

        rospy.loginfo("Mission completed!")

if __name__ == '__main__':
    try:
        mission = WaypointMission()
        mission.run()
    except rospy.ROSInterruptException:
        pass
