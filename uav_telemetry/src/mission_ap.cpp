//Dmytro Demchenko AA-42

#include <ros/ros.h>
#include <geometry_msgs/PoseStamped.h>
#include <mavros_msgs/State.h>
#include <mavros_msgs/CommandBool.h>
#include <mavros_msgs/CommandTOL.h>
#include <mavros_msgs/SetMode.h>

#include <cmath>
#include <cstdlib>
#include <fstream>
#include <iomanip>
#include <string>
#include <vector>

struct Waypoint {
    std::string name;
    double x;
    double y;
    double z;
};

mavros_msgs::State current_state;
geometry_msgs::PoseStamped current_pose;
bool has_pose = false;

void stateCallback(const mavros_msgs::State::ConstPtr& msg) {
    current_state = *msg;
}

void poseCallback(const geometry_msgs::PoseStamped::ConstPtr& msg) {
    current_pose = *msg;
    has_pose = true;
}

double distance3D(double x1, double y1, double z1, double x2, double y2, double z2) {
    return std::sqrt(std::pow(x2 - x1, 2) + std::pow(y2 - y1, 2) + std::pow(z2 - z1, 2));
}

int main(int argc, char** argv) {
    ros::init(argc, argv, "mission_ap");
    ros::NodeHandle nh;
    ros::NodeHandle pnh("~");

    double h = 10.0;
    double tolerance = 0.5;
    std::vector<double> pA = {0.0, 0.0, 10.0};
    std::vector<double> pB = {20.0, 0.0, 10.0};
    std::vector<double> pC = {20.0, 20.0, 10.0};
    std::vector<double> pD = {0.0, 20.0, 10.0};

    pnh.param("h", h, 10.0);
    pnh.param("tolerance", tolerance, 0.5);
    pnh.getParam("point_A", pA);
    pnh.getParam("point_B", pB);
    pnh.getParam("point_C", pC);
    pnh.getParam("point_D", pD);

    // Якщо висоту h передано окремо, використовуємо її як Z для всіх точок
    if (pnh.hasParam("h")) {
        if (pA.size() >= 3) pA[2] = h;
        if (pB.size() >= 3) pB[2] = h;
        if (pC.size() >= 3) pC[2] = h;
        if (pD.size() >= 3) pD[2] = h;
    } else if (pA.size() >= 3) {
        h = pA[2];
    }

    const char* home_env = std::getenv("HOME");
    std::string default_csv = home_env ? (std::string(home_env) + "/mission_ap_log.csv") : "mission_ap_log.csv";
    std::string csv_path = default_csv;
    pnh.param("csv_path", csv_path, default_csv);

    std::vector<Waypoint> route = {
        {"A_start", pA[0], pA[1], pA[2]},
        {"B",       pB[0], pB[1], pB[2]},
        {"C",       pC[0], pC[1], pC[2]},
        {"D",       pD[0], pD[1], pD[2]},
        {"A_end",   pA[0], pA[1], pA[2]}
    };

    ros::Subscriber state_sub = nh.subscribe<mavros_msgs::State>("/mavros/state", 10, stateCallback);
    ros::Subscriber pose_sub = nh.subscribe<geometry_msgs::PoseStamped>("/mavros/local_position/pose", 10, poseCallback);
    ros::Publisher setpoint_pub = nh.advertise<geometry_msgs::PoseStamped>("/mavros/setpoint_position/local", 10);

    ros::ServiceClient set_mode_client = nh.serviceClient<mavros_msgs::SetMode>("/mavros/set_mode");
    ros::ServiceClient arming_client = nh.serviceClient<mavros_msgs::CommandBool>("/mavros/cmd/arming");
    ros::ServiceClient takeoff_client = nh.serviceClient<mavros_msgs::CommandTOL>("/mavros/cmd/takeoff");

    ros::Rate rate(20.0);

    // 1. Очікування підключення MAVROS
    ROS_INFO("[MISSION_AP] Waiting for FCU connection...");
    while (ros::ok() && (!current_state.connected || !has_pose)) {
        ros::spinOnce();
        rate.sleep();
    }
    ROS_INFO("[MISSION_AP] Connected to FCU.");

    // 2. Перехід у режим GUIDED
    mavros_msgs::SetMode guided_srv;
    guided_srv.request.custom_mode = "GUIDED";
    ros::Time last_req = ros::Time(0);

    while (ros::ok() && current_state.mode != "GUIDED") {
        if ((ros::Time::now() - last_req).toSec() > 1.0) {
            if (set_mode_client.call(guided_srv) && guided_srv.response.mode_sent) {
                ROS_INFO("[MISSION_AP] GUIDED mode requested...");
            }
            last_req = ros::Time::now();
        }
        ros::spinOnce();
        rate.sleep();
    }
    ROS_INFO("[MISSION_AP] Mode GUIDED active.");

    // 3. Arming та зліт до >= 0.95 * h (із поверненням до arm у разі авто-disarm)
    bool takeoff_completed = false;
    while (ros::ok() && !takeoff_completed) {
        mavros_msgs::CommandBool arm_srv;
        arm_srv.request.value = true;
        last_req = ros::Time(0);

        while (ros::ok() && !current_state.armed) {
            if ((ros::Time::now() - last_req).toSec() > 1.5) {
                if (arming_client.call(arm_srv) && arm_srv.response.success) {
                    ROS_INFO("[MISSION_AP] Arm accepted, waiting for ARMED state...");
                } else {
                    ROS_WARN("[MISSION_AP] Not armed yet, retrying in 1.5s...");
                }
                last_req = ros::Time::now();
            }
            ros::spinOnce();
            rate.sleep();
        }
        if (!ros::ok()) return 0;
        ROS_INFO("[MISSION_AP] Vehicle ARMED. Taking off to %.1f m...", h);

        mavros_msgs::CommandTOL takeoff_srv;
        takeoff_srv.request.altitude = h;
        bool takeoff_sent = takeoff_client.call(takeoff_srv) && takeoff_srv.response.success;
        last_req = ros::Time::now();

        while (ros::ok()) {
            ros::spinOnce();

            if (!current_state.armed) {
                ROS_WARN("[MISSION_AP] Disarmed before reaching altitude! Returning to arming...");
                break;
            }

            if (!takeoff_sent && (ros::Time::now() - last_req).toSec() > 0.5) {
                takeoff_sent = takeoff_client.call(takeoff_srv) && takeoff_srv.response.success;
                last_req = ros::Time::now();
            }

            if (current_pose.pose.position.z >= 0.95 * h) {
                ROS_INFO("[MISSION_AP] Takeoff altitude reached: %.2f m", current_pose.pose.position.z);
                takeoff_completed = true;
                break;
            }
            rate.sleep();
        }
    }

    // 4. Проходження маршруту A -> B -> C -> D -> A та запис CSV
    std::ofstream csv(csv_path);
    csv << "time_s,waypoint,target_x,target_y,target_z,cur_x,cur_y,cur_z,dist_m\n";

    ros::Time mission_start = ros::Time::now();
    double total_path = 0.0;
    double prev_x = current_pose.pose.position.x;
    double prev_y = current_pose.pose.position.y;
    double prev_z = current_pose.pose.position.z;

    std::vector<std::pair<std::string, double>> segment_times;

    for (size_t i = 0; i < route.size() && ros::ok(); ++i) {
        const auto& wp = route[i];
        ROS_INFO("[MISSION_AP] Flying to %s: (%.2f, %.2f, %.2f)", wp.name.c_str(), wp.x, wp.y, wp.z);

        ros::Time seg_start = ros::Time::now();
        bool in_zone = false;
        ros::Time enter_zone_time;

        while (ros::ok()) {
            ros::spinOnce();

            geometry_msgs::PoseStamped target_msg;
            target_msg.header.stamp = ros::Time::now();
            target_msg.header.frame_id = "map";
            target_msg.pose.position.x = wp.x;
            target_msg.pose.position.y = wp.y;
            target_msg.pose.position.z = wp.z;
            target_msg.pose.orientation.w = 1.0;
            setpoint_pub.publish(target_msg);

            double cx_pos = current_pose.pose.position.x;
            double cy_pos = current_pose.pose.position.y;
            double cz_pos = current_pose.pose.position.z;

            total_path += distance3D(prev_x, prev_y, prev_z, cx_pos, cy_pos, cz_pos);
            prev_x = cx_pos;
            prev_y = cy_pos;
            prev_z = cz_pos;

            double dist = distance3D(cx_pos, cy_pos, cz_pos, wp.x, wp.y, wp.z);
            double elapsed = (ros::Time::now() - mission_start).toSec();

            csv << std::fixed << std::setprecision(3)
                << elapsed << "," << wp.name << ","
                << wp.x << "," << wp.y << "," << wp.z << ","
                << cx_pos << "," << cy_pos << "," << cz_pos << "," << dist << "\n";

            if (dist < tolerance) {
                if (!in_zone) {
                    in_zone = true;
                    enter_zone_time = ros::Time::now();
                } else if ((ros::Time::now() - enter_zone_time).toSec() >= 1.0) {
                    double seg_dur = (ros::Time::now() - seg_start).toSec();
                    segment_times.push_back({wp.name, seg_dur});
                    ROS_INFO("[MISSION_AP] Reached %s in %.2f s", wp.name.c_str(), seg_dur);
                    break;
                }
            } else {
                in_zone = false;
            }

            rate.sleep();
        }
    }
    csv.close();

    // 5. Посадка в режимі LAND та очікування авто-disarm
    mavros_msgs::SetMode land_srv;
    land_srv.request.custom_mode = "LAND";
    last_req = ros::Time(0);

    ROS_INFO("[MISSION_AP] Switching to LAND mode...");
    while (ros::ok() && current_state.armed) {
        if (current_state.mode != "LAND" && (ros::Time::now() - last_req).toSec() > 1.0) {
            set_mode_client.call(land_srv);
            last_req = ros::Time::now();
        }
        ros::spinOnce();
        rate.sleep();
    }

    // 6. Підсумок польоту
    double total_time = (ros::Time::now() - mission_start).toSec();
    ROS_INFO("==========================================");
    ROS_INFO("[MISSION_AP] MISSION COMPLETED (DISARMED)");
    ROS_INFO("Total mission time : %.2f s", total_time);
    ROS_INFO("Total path length  : %.2f m", total_path);
    for (const auto& seg : segment_times) {
        ROS_INFO("  Segment to %-8s: %.2f s", seg.first.c_str(), seg.second);
    }
    ROS_INFO("CSV log saved to   : %s", csv_path.c_str());
    ROS_INFO("==========================================");

    return 0;
}
