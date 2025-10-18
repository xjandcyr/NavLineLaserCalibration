#pragma once

//#include <unistd.h>
#include <vector>
#include <string>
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

#ifdef __cplusplus
extern "C" {
#endif

typedef struct _lidar_data_t
{
    float   angle = 0;        // degree
    uint16_t    timestamp = 0;
    float    distance = 0;    // mm
    uint16_t    confidence = 0;
} lidar_data_t; // 激光点云

struct LaserRobotParam
{
    double laser_robot_x_;   // mm
    double laser_robot_y_;   // mm
    double laser_robot_yaw_; // degree
}; // 雷达外参

class LaserCalibritionHandler
{
public:
    std::vector<std::vector<double> > points_r_;
    std::vector<std::vector<double> > points_l_;
    lidar_data_t  closed_point;
    std::vector<float> min_range_vec;
    std::shared_ptr<spdlog::logger> logger_;
    /**
     * @brief OA标定程序的初始化函数
     * @param logger  日志记录器，若为空，默认创建文件logs/log_laser_calib.txt并记录info级别日志
     */
    LaserCalibritionHandler(std::shared_ptr<spdlog::logger> logger=nullptr);
    ~LaserCalibritionHandler() {}

    /**
     * @brief Lidar标定程序的外部调用接口
     *
     * @param data  点云数据
     * @param laser_robot_params  雷达外参
     * @param pA_x_ 标定台三角顶点在robot系下的x坐标值（经验值，以实际安装为准，单位：mm）
     * @param pA_y_ 标定台三角顶点在robot系下的y坐标值（经验值，以实际安装为准，单位：mm）
     * @param pA_theta_ robot系x轴（前进方向）与标定台中轴的夹角（经验值，以实际安装为准，单位：°）
     * @return rmse 误差值 mm
     */
    double LaserCalibitionAPI( const std::vector<std::vector<lidar_data_t>> &data, LaserRobotParam &laser_robot_params, double pA_x_ = 855.0, double pA_y_  = -30.0, double pA_theta_ = 0);
};

typedef struct Params
{   
public:
    double pitch_self; // degree
    double pitch;      // degree
    double roll;       // degree
    double height;     // mm
    double height_rmse;// mm
    Params() {
        pitch_self = 10.4286;
        pitch=1.0;
        roll=-0.5;
        height=65;
        height_rmse = 0.0;
    }

    Params(double a,double b ,double c,double d,double e)
        :pitch_self(a),pitch(b),roll(c),height(d),height_rmse(e) {}

    Params(const Params& s) {  
        *this = s;
    }
}Params; // 雷达外参2


/*
* @brief：雷达三个角度扫描范围
*         theta_3    theta_2  theta_1
*        (-55, -25] [-15, 15] [25, 55)
*
* @param[in] theta1_range  角度1范围
* @param[in] theta2_range  角度2范围
* @param[in] theta3_range  角度3范围
* @param[in] numPtsTH_1    角度1范围内的点云数量阈值
* @param[in] numPtsTH_2    角度2范围内的点云数量阈值
* @param[in] numPtsTH_3    角度3范围内的点云数量阈值
*/
typedef struct ScanRange {
    std::pair<double, double> theta1_range;
    std::pair<double, double> theta2_range;
    std::pair<double, double> theta3_range;
    int numPtsTH_1, numPtsTH_2, numPtsTH_3;

    ScanRange() {
        theta1_range = { 25, 55 };
        theta2_range = { -15, 15 };
        theta3_range = { -55, -25 };

        numPtsTH_1 = 100;
        numPtsTH_2 = 100;
        numPtsTH_3 = 100;
    }

    ScanRange(std::pair<double, double> a, std::pair<double, double> b, std::pair<double, double> c,
        int numPts1, int numPts2, int numPts3)
        : theta1_range(a), theta2_range(b), theta3_range(c),
        numPtsTH_1(numPts1), numPtsTH_2(numPts2), numPtsTH_3(numPts3) {
    }

}ScanRange;

typedef struct Height
{   
public:
    double left;   // 标定工位左台阶高度 mm
    double middle; // 标定工位中地板高度 mm 
    double right;  // 标定工位右台阶高度 mm

    Height(double a,double b,double c)
        :left(a),middle(b),right(c) {}
        
    Height() {
        left=32.5;
        middle=0.1;
        right=32.5;
    }

}Height; // 标定台参数

class OACalibration
{
public:
    /**
     * @brief OA标定程序的初始化函数
     *
     * @param X0       目标参数的初值
     * @param range    雷达三个角度扫描范围
     * @param height   标定工位的真实值
     * @param rmse_th  高度均方根误差阈值
     * @param logger   日志记录器，若为空，默认创建文件logs/log_laser_calib.txt并记录info级别日志
     */
    OACalibration(const Params X0, const ScanRange range, const Height height, const double rmse_th, std::shared_ptr<spdlog::logger> logger = nullptr);

    /**
     * @brief 重置参数，每次调用RunCalibration前，需重置一次
     *
     * @param X0      目标参数的初值
     * @param height  标定工位的真实值
     */
    void reset(const Params X0, const Height height);

    /**
     * @brief OA标定程序的外部调用接口
     *
     * @param avoid_scans  点云数据
     * @param X0_optimized  标定结果
     * @return 0: failure   1 : sucessed    -1:标定数据量不足
     */
    int RunCalibration(const std::vector<std::vector<_lidar_data_t>> &avoid_scans, Params &X0_optimized);

    ~OACalibration(){};

private:

    std::shared_ptr<spdlog::logger> logger_;

    Params X0_;
    Height Height_;
    ScanRange Range_;

    std::vector<double> thetas1_;
    std::vector<double> thetas2_;
    std::vector<double> thetas3_;
    std::vector<double> target_dist1_;
    std::vector<double> target_dist2_;
    std::vector<double> target_dist3_;

    double height_rmse_TH_;
};

#ifdef __cplusplus
}
#endif