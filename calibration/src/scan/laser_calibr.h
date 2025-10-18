/*
 * @Author: jiangxinyu
 * @Date: 2020-09-07 21:04:40
 * @LastEditTime: 2020-11-01 14:37:36
 * @LastEditors: Please set LastEditors
 * @Description: In User Settings Edit
 */
#ifndef __LASER_CALIBR_H__
#define __LASER_CALIBR_H__

#include "ceresBundle.h"
#include <vector>
#include <string>

#include "types.h"
#include "spdlog/spdlog.h"

#ifndef M_PI
#define M_PI    3.1415926
#endif

#ifndef RAD2DEG
#define RAD2DEG(x) ((x)*180./M_PI)
#endif

#ifndef DEG2RAD
#define DEG2RAD(x) ((x)*M_PI / 180.)
#endif

struct LaserRobotParam
{
    double laser_robot_x_;
    double laser_robot_y_;
    double laser_robot_yaw_;
}; // 雷达外参


class LaserCalibritionHandler
{
public:
    std::vector<std::vector<double> > points_r_;
    std::vector<std::vector<double> > points_l_;
    lidar_data_t  closed_point;
    std::vector<float> min_range_vec;
    std::shared_ptr<spdlog::logger> logger_;

    LaserCalibritionHandler(std::shared_ptr<spdlog::logger> logger=nullptr);
    ~LaserCalibritionHandler() {}

    void GetLRpoints( const std::vector<std::vector<lidar_data_t>> &data );

    bool isInLimit( double x_, double min_, double max_);

    // 判断外参是否合格(区间由之前标定结果的统计值给出)
    bool  is_calibr_sucessed( const std::vector<double> &laser_robot_T );

    /**
     * @brief Lidar标定程序的外部调用接口
     *
     * @param data  10帧数据 struct _lidar_data_t
     * @param laser_robot_params  雷达外参
     * @return true
     * @return false
     */
    double LaserCalibitionAPI( const std::vector<std::vector<lidar_data_t>> &data, LaserRobotParam &laser_robot_params, double pA_x_ = 855, double pA_y_  = 1, double pA_theta_ = 0);

};

#endif