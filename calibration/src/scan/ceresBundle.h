/*
 * @Author: your name
 * @Date: 2020-09-09 10:03:51
 * @LastEditTime: 2020-10-12 10:41:42
 * @LastEditors: Please set LastEditors
 * @Description: In User Settings Edit
 * @FilePath: /laser_bing/ceresBundle.h
 */
#ifndef CERESBUNDLE_H
#define CERESBUNDLE_H

#include "pointLineFactor.h"
using namespace ceres;
using namespace std;

inline double calcMeanDistance( const std::vector<double> &laser_robot_T, const LineParam& line_param,  std::vector<double>& point)
{
    double x = std::cos(laser_robot_T[2]) * point[0] -  std::sin(laser_robot_T[2]) * point[1] + laser_robot_T[0];
    double y = std::sin(laser_robot_T[2]) * point[0] +  std::cos(laser_robot_T[2]) * point[1] + laser_robot_T[1];
    
    double dist = std::abs((line_param.slope * x - y + line_param.intercept) / std::sqrt(std::pow(line_param.slope, 2) + 1));
    return dist;
}

inline double SolveProblem(LineParam line_param_l, LineParam line_param_r, std::vector<std::vector<double> > point_l, std::vector<std::vector<double> > point_r, std::vector<double>& laser_robot_T)
{

    ceres::Problem problem;
    ceres::LossFunction* loss_function = new ceres::HuberLoss(0.3);
    double l_p[3] = {laser_robot_T[0], laser_robot_T[1], laser_robot_T[2]};
    for (int i = 0; i < (int)point_l.size(); i++)
    {
        problem.AddResidualBlock( PointLineCostFunction::CreateAutoDiffCostFunction(line_param_l, point_l[i]), loss_function, l_p);
    }

    for (int i = 0; i < (int)point_r.size(); i++)
    {
        problem.AddResidualBlock( PointLineCostFunction::CreateAutoDiffCostFunction(line_param_r, point_r[i]), loss_function, l_p);
    }

    ceres::Solver::Options options;
    options.linear_solver_type = ceres::DENSE_NORMAL_CHOLESKY;
    options.minimizer_progress_to_stdout = false ;

    ceres::Solver::Summary summary;
    ceres::Solve(options, &problem, &summary);
    // std::cout << summary.FullReport() << "\n";

    laser_robot_T[0] = l_p[0];
    laser_robot_T[1] = l_p[1];
    laser_robot_T[2] = l_p[2];

    // output rmse(mm)
    std::vector<float> errors;
    double errors_sqr_sum = 0.;
    for (int i = 0; i < point_l.size(); ++i){
        double error = calcMeanDistance(laser_robot_T, line_param_l, point_l[i]);
        errors_sqr_sum += error * error;
    }
    for (int i = 0; i < point_r.size(); ++i){
        double error = calcMeanDistance(laser_robot_T, line_param_r, point_r[i]);
        errors_sqr_sum += error * error;
    }
    
    if (point_l.size() + point_r.size() < 1){
        return 999.0;
    }

    return std::sqrt(errors_sqr_sum / double(point_l.size() + point_r.size()));
}
#endif

