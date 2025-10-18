/* *****************************************************************
 * @File_Name   :   oa_calibr.h
 * @Auth0r      :   Li.Chen
 * @Email       :   li.chen@camsense.cn
 * @Data        :   2023-12-12 10:52:24
 * @Copyright   :   
 * @Brief       :   obstacle avoiding lidar calibration
 ******************************************************************/

#ifndef OACALIBRATION_H_
#define OACALIBRATION_H_
/* *****************************************************************/
#include <stdint.h>
#include <float.h>
#include <map>
#include <vector>
#include <string>
#include <functional>
#include <math.h>

#include <opencv2/imgproc/imgproc.hpp>
#include <opencv2/highgui/highgui.hpp>
#include <opencv2/core.hpp>

#include "ceres/autodiff_cost_function.h"
#include "ceres/solver.h"
#include "ceres/ceres.h"

#include "types.h"

#include "spdlog/spdlog.h"

typedef struct Params
{   
public:
    double pitch_self;
    double pitch;
    double roll;
    double height;
    double height_rmse;
    Params()
    {
        pitch_self = 10.0;//degree
        pitch = 0.0;//degree
        roll = 0.0;//degree
        height = 65;//mm
        height_rmse = 0.0;//mm
    }

    Params(double a,double b ,double c,double d,double e)
        :pitch_self(a),pitch(b),roll(c),height(d),height_rmse(e) {}

    Params(const Params& s)
    {  
        *this = s;
    }

}Params;


typedef struct ScanRange {
    std::pair<double, double> theta1_range; 
    std::pair<double, double> theta2_range;
    std::pair<double, double> theta3_range;
    int numPtsTH_1, numPtsTH_2, numPtsTH_3;

    ScanRange() {
        theta1_range = {25, 55};
        theta2_range = {-15, 15};
        theta3_range = {-55, -25};

        numPtsTH_1 = 100;
        numPtsTH_2 = 100;
        numPtsTH_3 = 100;
    }

    ScanRange(std::pair<double, double> a, std::pair<double, double> b, std::pair<double, double> c,
        int numPts1, int numPts2, int numPts3)
        : theta1_range(a), theta2_range(b), theta3_range(c),
        numPtsTH_1(numPts1), numPtsTH_2(numPts2), numPtsTH_3(numPts3) {}

}ScanRange;


typedef struct Height
{   
public:
    double left;
    double middle;
    double right;

    Height(double a,double b,double c)
        :left(a),middle(b),right(c) {}
        
    Height()
    {
        left = 32.5;
        middle = 0.1;
        right = 32.5;
    }

}Height;


class OACalibration
{
public:
    OACalibration(const Params X0, const ScanRange range, const Height height, const double height_rmse_th, std::shared_ptr<spdlog::logger> logger = nullptr);

    void reset(const Params X0, const Height height);

    double CalculateDistance(const double theta, const double pitch_self,const double pitch,
                             const double roll,const double height, const cv::Mat origin_axis_3x1);
    double CalculateHeight(const double theta, const double pitch_self, const double pitch,
                           const double roll, const double height, const double length, 
                           const cv::Mat origin_axis_3x1);
    double GetResiduals(Params X0,const cv::Mat origin_axis_3x1,const double theta, 
                        const double target_distance, const double target_height_gt);
    void RemoveOutliers(std::vector<double> &target_dists, std::vector<double> &thetas);
    int RunCalibration(const std::vector<std::vector<_lidar_data_t>> &avoid_scans, Params &X0_optimized);
    Params SolveProblem(const cv::Mat origin_axis_3x1,const std::vector<double> &thetas, 
                        const std::vector<double> &target_distances,const std::vector<double> &target_height_gt);

    struct ErrFunctor;

private:

    std::shared_ptr<spdlog::logger> logger_;

    Params X0_;
    Height Height_;
    ScanRange Range_;

    cv::Mat GetRx(const double angle_rad);
    cv::Mat GetRy(const double angle_rad);
    cv::Mat GetRz(const double angle_rad);

    std::vector<double> thetas1_;
    std::vector<double> thetas2_;
    std::vector<double> thetas3_;
    std::vector<double> target_dist1_;
    std::vector<double> target_dist2_;
    std::vector<double> target_dist3_;

    double height_rmse_TH_;
};


#endif //OACALIBRATION_H_