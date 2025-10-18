
#include <iostream>
#include <Eigen/Core>
#include "interfaces.h"

Eigen::Matrix3f getRx(float rad_x)
{
    Eigen::Matrix3f res;
    res << 1, 0, 0, 
        0, cos(rad_x), -sin(rad_x),
        0, sin(rad_x), cos(rad_x);
    return res;
}

Eigen::Matrix3f getRy(float rad_y)
{
    Eigen::Matrix3f res;
    res << cos(rad_y), 0, sin(rad_y),
        0, 1, 0,
        -sin(rad_y), 0, cos(rad_y);
    return res;
}

Eigen::Matrix3f getRz(float rad_z)
{
    Eigen::Matrix3f res;
    res << cos(rad_z), -sin(rad_z), 0,
        sin(rad_z), cos(rad_z), 0,
        0, 0, 1;
    return res;
}

/**
 * @brief 将避障原始点云数据（角度、测距），经标定参数，转换成robot系中的直角坐标系(x,y,z)
 * @param length 原始点云数据-测距 (单位：mm)
 * @param theta 原始点云数据-角度 (单位：degree)
 * @param avd_extrinsics 由避障数据标定的外参，参看Params
 * @param nav_extrinsics 由导航数据标定的外参，参看LaserRobotParam
 * @param result[3] 点云数据在robot系中的坐标依次为x、y、z （单位：mm）
 */
void transfer_avd_to_robotcoord(float length, float theta, const Params& avd_extrinsics, const LaserRobotParam& nav_extrinsics, float* result)
{
    // 以激光射出方向为x轴正方向
    Eigen::Vector3f L_in_init(length, 0, 0);
    
    Eigen::Matrix3f R_pitchself = getRy(DEG2RAD(avd_extrinsics.pitch_self));
    Eigen::Matrix3f R_theta = getRz(DEG2RAD(theta));
    // 依次绕y轴、z轴旋转，表示为激光器坐标系下
    Eigen::Vector3f L_in_laser_coord = R_theta * R_pitchself * L_in_init;

    Eigen::Matrix3f R_pitch = getRy(DEG2RAD(avd_extrinsics.pitch));
    Eigen::Matrix3f R_roll = getRx(DEG2RAD(avd_extrinsics.roll));
    Eigen::Matrix3f R_yaw = getRz(DEG2RAD(nav_extrinsics.laser_robot_yaw_));
    Eigen::Vector3f t_laser2robot(nav_extrinsics.laser_robot_x_, nav_extrinsics.laser_robot_y_, avd_extrinsics.height);
    Eigen::Matrix3f R_laser2robot = R_yaw * R_roll * R_pitch;
    // 依次完成pitch/roll/yaw旋转，以及平移，表示为robot坐标系下
    Eigen::Vector3f L_in_robot_coord = R_laser2robot * L_in_laser_coord + t_laser2robot;

    result[0] = L_in_robot_coord[0];
    result[1] = L_in_robot_coord[1];
    result[2] = L_in_robot_coord[2];

    return;
}

std::vector<std::vector<Eigen::Vector3f>> runTransfer(const std::vector<std::vector<_lidar_data_t>> &avoid_scans, const Params &avd_extrinsics, const LaserRobotParam& nav_extrinsics)
{
    std::vector<std::vector<Eigen::Vector3f>> res;
    // std::ofstream wfile("result.csv");
    for (int i=0; i<avoid_scans.size(); ++i){
        std::vector<Eigen::Vector3f> pts;
        for (int j=0; j<avoid_scans[i].size(); ++j){
            float angle = avoid_scans[i][j].angle;
            float distance = avoid_scans[i][j].distance;
            float result[3] = {0, 0, 0};
            transfer_avd_to_robotcoord(distance, angle, avd_extrinsics, nav_extrinsics, result);
            Eigen::Vector3f pt(result[0], result[1], result[2]);
            pts.push_back(pt);
            // wfile << result[0] << "," << result[1] << "," << result[2] << "\n";
        }
        res.push_back(pts);
    }
    // wfile.close();

    return res;
}