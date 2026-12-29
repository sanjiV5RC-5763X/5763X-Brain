#pragma once
#define _PROS_MOTOR_GROUP_HPP_
#include "pros/motor_group.hpp"
#include <cassert>
#include <string>
#include <vector>
#include "robot_ports.hpp"
#include "named_motor_group.hpp"
inline brain::MotorGroup cascade("CASCADE", {-10,9,1,-2});
bool field=false, disabled=false, autonomous=false, tracking=true, calibrated=true;
int imuState=0, dispatch=-1, poseReads=0;
double T[22]={};
std::vector<int> reads;
routes::Pose pose{};
struct Drive {
 std::vector<pros::Motor> left_motors{{-15},{-14}},right_motors{{16},{17}};
 bool odom_enabled(){return tracking;}
 bool drive_imu_calibrated(){return calibrated;}
 auto odom_pose_get(){ ++poseReads;struct O {double x,y,theta;};return O{pose.x,pose.y,pose.h};}
} chassis;
namespace pros {
enum {E_IMU_STATUS_ERROR=255,E_IMU_STATUS_CALIBRATING=1};
namespace c {
double motor_get_temperature(int port){assert(port>0&&port<22);reads.push_back(port);return T[port];}
int imu_get_status(int port){assert(port==19);return imuState;}
}
namespace competition {
bool is_disabled(){return disabled;}
bool is_autonomous(){return autonomous;}
bool is_connected(){return field;}
}
}
void routes::execute(int i){dispatch=i;}
