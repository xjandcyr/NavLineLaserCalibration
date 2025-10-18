#include "scan/ceresBundle.h"
#include <vector>
#include <string>
#include "scan/laser_calibr.h"
#include "spdlog/spdlog.h"
#include "spdlog/sinks/rotating_file_sink.h"

LaserCalibritionHandler::LaserCalibritionHandler(std::shared_ptr<spdlog::logger> logger)
{
    if (logger==nullptr){
        int max_size = 3 * 1024 * 1024;
        int max_num_logfiles = 5;
        auto file_logger = std::make_shared<spdlog::logger>("HCCalib", std::make_shared<spdlog::sinks::rotating_file_sink_mt>("logs/log_lidar_calib.txt", max_size, max_num_logfiles));
        file_logger->set_level(spdlog::level::info);
        file_logger->flush_on(spdlog::level::info);
    }else{
        logger_ = logger;
    }

    logger_->info("laser calib version: v1.5");
}

void LaserCalibritionHandler::GetLRpoints( const std::vector<std::vector<lidar_data_t>> &data )
{
    if (data.size() == 0 || data.empty())
    {
        logger_->error("calib laser data empty!");
        return ;
    }

    for ( auto curScan : data )
    {
        int size = (int)curScan.size();
        double min_range = 1.5;
        int min_range_index = 0;
        if (size < 1)
            continue;

        //找每一帧最近的点
        // 按角度范围(-10°, 10°)寻找，而不是按个数(size/2-15, size/2+15)范围
        for (int i = 0; i < size; ++i)
        {
            if (curScan[i].angle < 10 && curScan[i].angle > -10 && curScan[i].distance / 1000.0 < min_range)
            {
                min_range = curScan[i].distance / 1000.0;
                min_range_index = i;
                closed_point.angle = curScan[i].angle;
                closed_point.distance = curScan[i].distance;
            }
        }
        // for test
        // std::cout << "min_range = " << min_range <<"    angle = "<<curScan[min_range_index].angle << std::endl;
        // std::cout << "range size = " << size <<" min_range_index" << min_range_index << std::endl;

        min_range_vec.push_back(min_range);

        // 从最近点向正方向搜索
        for (int i = min_range_index + 2 ; i < size ; i++ )
        {
            if(std::fabs((curScan[i].distance / 1000.0) - (curScan[i - 1].distance / 1000.0) ) < 0.05)
            {
                std::vector<double> p_r;
                p_r.push_back(curScan[i].distance / 1000.0 * std::cos( DEG2RAD(curScan[i].angle)));
                p_r.push_back(curScan[i].distance / 1000.0 * std::sin( DEG2RAD(curScan[i].angle)));
                points_r_.push_back(p_r);
            }
            else
            {
                break;
            }
        }
        // 从最近点向负方向搜
        for (int i = min_range_index - 2 ; i >= 0 ; i-- )
        {
            if(std::fabs((curScan[i].distance / 1000.0) - (curScan[i + 1].distance / 1000.0) ) < 0.05)
            {
                std::vector<double> p_l;
                p_l.push_back(curScan[i].distance / 1000.0 * std::cos( DEG2RAD(curScan[i].angle)));
                p_l.push_back(curScan[i].distance / 1000.0 * std::sin( DEG2RAD(curScan[i].angle)));
                points_l_.push_back(p_l);
            }
            else
            {
                break;
            }
        } //for
    }// for
    logger_->debug("points_l.size:::{}", points_l_.size());
    logger_->debug("points_r.size:::{}", points_r_.size());
    // std::cout << "points_l_x:";
    // for(size_t i = 0 ; i < points_l_.size() ; i++)
    // {
    //     std::cout << points_l_[i][0] << " ";
    // }
    // std::cout << std::endl << "points_l_y:";
    // for(size_t i = 0 ; i < points_l_.size() ; i++)
    // {
    //     std::cout << points_l_[i][1] << " ";
    // }
    // std::cout << std::endl << "points_r_x:";
    // for(size_t i = 0 ; i < points_r_.size() ; i++)
    // {
    //     std::cout << points_r_[i][0] << " ";
    // }
    // std::cout << endl << "points_r_y:";
    // for(size_t i = 0 ; i < points_r_.size() ; i++)
    // {
    //     std::cout << points_r_[i][1] << " ";
    // }
    // std::cout << endl;
} // function: Get

bool LaserCalibritionHandler::isInLimit( double x_, double min_, double max_)
{
    if (x_ < max_ && x_ > min_) return true;
    return false;
}

// 判断外参是否合格(区间由之前标定结果的统计值给出)
bool LaserCalibritionHandler::is_calibr_sucessed( const std::vector<double> &laser_robot_T )
{
    // if( ! isInLimit(laser_robot_T[0], 0.05514, 0.162669) ) return false;
    // if( ! isInLimit(laser_robot_T[1], -0.02917, 0.06535557) ) return false;
    // if( ! isInLimit(laser_robot_T[2], -0.105298, 0.105298)) return false;
    if( ! isInLimit(laser_robot_T[0], 0.08, 0.17) ) return false;
    if( ! isInLimit(laser_robot_T[1], -0.05, 0.05) ) return false;
    if( ! isInLimit(laser_robot_T[2], -0.1, 0.1)) return false;
    return true;
}

/**
    * @brief Lidar标定程序的外部调用接口
    *
    * @param data  10帧数据 struct _lidar_data_t
    * @param laser_robot_params  雷达外参
    * @return rmse 误差值
    */
double LaserCalibritionHandler::LaserCalibitionAPI( const std::vector<std::vector<lidar_data_t>> &data, LaserRobotParam &laser_robot_params, double pA_x_, double pA_y_, double pA_theta_)
{
    points_r_.clear();
    points_l_.clear();
    min_range_vec.clear();
    
    GetLRpoints(data);
    //std::vector<double> center_point {pA_x_/1000.0, pA_y_/1000.0};
    pA_x_ /= 1000.0;
    pA_y_ /= 1000.0;

    //pA_theta_ 整机固定后相对于标定台垂直正前方的角度，顺正逆负
    pA_x_ = std::cos(pA_theta_ / 180.0 * M_PI) * pA_x_;
    pA_y_ = std::sin(pA_theta_ / 180.0 * M_PI) * pA_x_ + std::cos(pA_theta_ / 180.0 * M_PI) * pA_y_;
    // pA_y_ = std::sin(pA_theta_ / 180.0 * M_PI) * pA_x_ ;

    std::vector<double> laser_robot_T {0.160, 0, 0};
    //计算标定台正交直线方程的斜率和截距
    LineParam line_param_l, line_param_r;
    int theta_l = 45 + pA_theta_, theta_r = -45 + pA_theta_;
    line_param_l.slope = std::tan(DEG2RAD(theta_l));
    line_param_l.intercept = pA_y_ - line_param_l.slope * pA_x_;
    line_param_r.slope = std::tan(DEG2RAD(theta_r));
    line_param_r.intercept = pA_y_ - line_param_r.slope * pA_x_;
    
    // 调用ceres求解
    double rmse = SolveProblem(line_param_l, line_param_r, points_l_, points_r_, laser_robot_T);
    laser_robot_params.laser_robot_x_ = laser_robot_T[0] * 1000.0;
    laser_robot_params.laser_robot_y_ = laser_robot_T[1] * 1000.0;
    laser_robot_params.laser_robot_yaw_ = RAD2DEG(laser_robot_T[2]);
    rmse *= 1000.0;

    if ( is_calibr_sucessed(laser_robot_T) && rmse < 5 )
    {
        // printf("HC LidarCalib Done! The result: %.4f, %.4f, %.4f. \n", laser_robot_params.laser_robot_x_, laser_robot_params.laser_robot_y_, laser_robot_params.laser_robot_yaw_);
        logger_->info("HC LidarCalib Done! [rmse, x, y, yaw]=[{:.4f}, {:.4f}, {:.4f}, {:.4f}].", rmse, laser_robot_params.laser_robot_x_, laser_robot_params.laser_robot_y_, laser_robot_params.laser_robot_yaw_);
        // std::cout << "Successed !!!  <<<  laser_robot_T::" << laser_robot_T[0] << " " << laser_robot_T[1] << " " << laser_robot_T[2] << std::endl;
    }
    else
    {
        // printf("HC LidarCalib WARNING! The result exceed empirical values. %.4f, %.4f, %.4f \n", laser_robot_params.laser_robot_x_, laser_robot_params.laser_robot_y_, laser_robot_params.laser_robot_yaw_);
        logger_->info("HC LidarCalib WARNING! The result exceed empirical values. [rmse, x, y, yaw]=[{:.4f}, {:.4f}, {:.4f}, {:.4f}].", rmse, laser_robot_params.laser_robot_x_, laser_robot_params.laser_robot_y_, laser_robot_params.laser_robot_yaw_);
        // std::cout << "HC  lidar calibr fail !!!  <<<  laser_robot_T::" << laser_robot_T[0] << " " << laser_robot_T[1] << " " << laser_robot_T[2] << std::endl;
    }
    return rmse;
} // LaserCalibition

