#ifndef POINTLINEFACTOR_H
#define POINTLINEFACTOR_H

#include <iostream>
#include <math.h>
#include <vector>
// #include <ceres/ceres.h>
// #include <ceres/rotation.h>
#include "ceres/autodiff_cost_function.h"
#include "ceres/solver.h"
#include "ceres/ceres.h"
#include "types.h"


class PointLineCostFunction
{
public:

    static ceres::CostFunction* CreateAutoDiffCostFunction(const LineParam& line_param, const std::vector<double> laser_point)
    {
        return new ceres::AutoDiffCostFunction<PointLineCostFunction, 1 /* residuals */, 3 /* pose variables */>( new PointLineCostFunction(line_param, laser_point));
    }

    template<typename T>
    bool operator()(const T* const laser_robot_T, T* residuals)const
    {
        auto x = cos(laser_robot_T[2]) * laser_point_[0] -  sin(laser_robot_T[2]) * laser_point_[1] + laser_robot_T[0];
        auto y = sin(laser_robot_T[2]) * laser_point_[0] +  cos(laser_robot_T[2]) * laser_point_[1] + laser_robot_T[1];
        T errs = (line_param_.slope * x - y + line_param_.intercept) / std::sqrt(std::pow(line_param_.slope, 2) + 1);
        // T r1 = normal_vector[0] * (cos(laser_robot_T[2]) * laser_point_[0] -  sin(laser_robot_T[2]) * laser_point_[1] + laser_robot_T[0]);
        // T r2 = normal_vector[1] * (sin(laser_robot_T[2]) * laser_point_[0] +  cos(laser_robot_T[2]) * laser_point_[1] + laser_robot_T[1]);
        // 对y加约束
        // residuals[0] = laser_robot_T[1] >= 0.0 ? r1 + r2 + 100.0 * laser_robot_T[1] : r1 + r2 - 100.0 * laser_robot_T[1];
        residuals[0] = errs;
        return true;
    }

private:

    explicit PointLineCostFunction(const LineParam& line_param, const std::vector<double> laser_point)
        : line_param_(line_param),
          laser_point_(laser_point) {}

    PointLineCostFunction(const PointLineCostFunction&) = delete;
    PointLineCostFunction& operator=( const PointLineCostFunction&) = delete;

    const LineParam line_param_;
    const std::vector<double> laser_point_;
};

#endif



