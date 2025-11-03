# include <iostream>
# include <string>
# include <fstream>
# include <iomanip>
# include "pure_pursuit/enu_tf.hpp"
# include <ros/ros.h>
# include <morai_msgs/GPSMessage.h>
# include <morai_msgs/CtrlCmd.h>
# include <sensor_msgs/Imu.h> //imu 데이터값 들어있는 메세지 헤더파일 include
# include <std_msgs/Float64.h>
# include <cmath>
# include <ros/package.h>
# define _USE_MATH_DEFINES

using namespace std;

ros::Publisher pub;


double current_steer = 0.0;

void imuCallback (const sensor_msgs::Imu::ConstPtr& msg) {

    getYaw (msg, current_yaw);

}

void enuCallback (const morai_msgs::GPSMessage::ConstPtr& msg) {

    gpsTf (msg, current_e, current_n);
    
    double L_d_min = 4.0;
    double L_d_max = 100.0;
    double kv = 0.4;
    double v_mps = 10.0;

    // if (current_steer > 0.05 || current_steer < -0.05) {
    //     kv = 0.3;
    //     v_mps = 10.0;
    // }
    // else {
    //     kv = 1.2;
    //     v_mps = 18.0;
    // }

    // if (current_steer > 0.1 || current_steer < -0.1) {
    //     kv = 0.3;
    //     v_mps = 10.0;
    // }
    // else if (0 < current_steer < 0.1) {
    //     kv = -0.9*current_steer + 1.2;
    //     v_mps = 25.0;
    // }
    // else if (-0.1 < current_steer < 0) {
    //     kv = 0.9*current_steer + 1.2;
    //     v_mps = 25.0;
    // }

    double L_d = max(L_d_min, min(L_d_min + kv * v_mps, L_d_max));

    egoPath bestPoint = findWaypoint(path, L_d);
    double steer_angle = getSteerAngle(bestPoint, L_d);

    morai_msgs::CtrlCmd cmd_msg;
    cmd_msg.longlCmdType = 2;
    cmd_msg.velocity = v_mps;
    cmd_msg.steering = steer_angle;

    pub.publish(cmd_msg);

    current_steer = steer_angle;
}


int main(int argc, char** argv) {

    ros::init(argc, argv, "steerangle");
    ros::NodeHandle nh;

    if (!loadPath()) {
        ROS_ERROR("Failed to load path file. Shutting down.");
        return 1; // 오류 코드로 종료
    }
    cout << "Path loaded successfully with %lu points.", path.size();

    pub = nh.advertise <morai_msgs::CtrlCmd>("/ctrl_cmd", 10);

    ros::Subscriber sub_imu = nh.subscribe("/imu", 10, imuCallback);
    ros::Subscriber sub_gps = nh.subscribe("/gps", 10, enuCallback);
    

        ros::spin();

    return 0;
}