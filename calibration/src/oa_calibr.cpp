/* *****************************************************************
 * @File_Name   :   oa_calibr.cpp
 * @Auth0r      :   Li.Chen
 * @Email       :   
 * @Data        :   2023-12-12 10:52:24
 * @Copyright   :   
 * @Brief       :   obstacle avoiding lidar calibration
 ******************************************************************/
#include "scan/oa_calibr.h"
////////////////////////////////////////////////////////////////
#include "ceres/ceres.h"
#include "ceres/rotation.h"
#include "spdlog/spdlog.h"
#include "spdlog/sinks/rotating_file_sink.h"
////////////////////////////////////////////////////////////////
    
OACalibration::OACalibration(const Params X0, const ScanRange range, const Height height, const double height_rmse_th, std::shared_ptr<spdlog::logger> logger)
{
    
    X0_ = X0;
    Height_ = height;
    Range_ = range;
    height_rmse_TH_ = height_rmse_th;

    if (logger==nullptr){
        int max_size = 3 * 1024 * 1024;
        int max_num_logfiles = 5;
        auto file_logger = std::make_shared<spdlog::logger>("HCCalib", std::make_shared<spdlog::sinks::rotating_file_sink_mt>("logs/log_lidar_calib.txt", max_size, max_num_logfiles));
        file_logger->set_level(spdlog::level::info);
        file_logger->flush_on(spdlog::level::info);
    }else{
        logger_ = logger;
    }

    logger_->info("avoid calib version: v1.5");

}

void OACalibration::reset(const Params X0, const Height height)
{
    X0_ = X0;
    Height_ = height;
    thetas1_.clear();
    thetas2_.clear();
    thetas3_.clear();
    target_dist1_.clear();
    target_dist2_.clear();
    target_dist3_.clear();
}

cv::Mat OACalibration::GetRx(const double angle_rad)
{
    double cs = cos(angle_rad);
    double sa = sin(angle_rad);
    cv::Mat R_3x3 = (cv::Mat_<double>(3,3)<<1.0,0.0,0.0, 0.0,cs,-sa, 0.0,sa,cs);
    return R_3x3;
}

cv::Mat OACalibration::GetRy(const double angle_rad)
{
    double cs = cos(angle_rad);
    double sa = sin(angle_rad);
    cv::Mat R_3x3 = (cv::Mat_<double>(3,3)<<cs,0.0,sa, 0.0,1.0,0.0, -sa,0.0,cs);
    return R_3x3;
}

cv::Mat OACalibration::GetRz(const double angle_rad)
{
    double cs = cos(angle_rad);
    double sa = sin(angle_rad);
    cv::Mat R_3x3 = (cv::Mat_<double>(3,3)<<cs,-sa,0.0, sa,cs,0.0, 0.0,0.0,1.0);
    return R_3x3;
}

double OACalibration::CalculateDistance(const double theta, const double pitch_self,
                                        const double pitch, const double roll, const double height, 
                                        const cv::Mat origin_axis_3x1)
{
    cv::Mat Ry  = GetRy(DEG2RAD(pitch_self));
    cv::Mat Rz  = GetRz(DEG2RAD(theta)); 
    cv::Mat Ry_ = GetRy(DEG2RAD(pitch)); 
    cv::Mat Rx  = GetRx(DEG2RAD(roll));
    cv::Mat new_origin_axis_3x1 = Rx*Ry_*Rz*Ry*origin_axis_3x1;
    double dist = height / (-new_origin_axis_3x1.at<double>(2));

    return dist;
}

double OACalibration::CalculateHeight(const double theta, const double pitch_self, const double pitch,
                                      const double roll, const double height, const double length, 
                                      const cv::Mat origin_axis_3x1)
{
    cv::Mat Ry  = GetRy(DEG2RAD(pitch_self));
    cv::Mat Rz  = GetRz(DEG2RAD(theta)); 
    cv::Mat Ry_ = GetRy(DEG2RAD(pitch)); 
    cv::Mat Rx  = GetRx(DEG2RAD(roll));
    cv::Mat new_origin_axis_3x1 = Rx*Ry_*Rz*Ry*origin_axis_3x1;
    double target_height = height - length * (-new_origin_axis_3x1.at<double>(2));

    return target_height;
}

struct OACalibration::ErrFunctor
{
public:
    ErrFunctor(const Params X0,const cv::Mat origin_axis_3x1,const double theta,const double target_distance, const double target_height_gt)
               :X0_(X0),origin_axis_3x1_(origin_axis_3x1),theta_(theta),target_distance_(target_distance),target_height_gt_(target_height_gt) {}
    template <typename T>
    bool operator()( const T* X_, T* residuals) const
    {
        // Ry  = GetRy(DEG2RAD(pitch_self));
        // Rz  = GetRz(DEG2RAD(theta)); 
        // Ry_ = GetRy(DEG2RAD(pitch)); 
        // Rx  = GetRx(DEG2RAD(roll));
        // new_origin_axis_3x1 = Rx*Ry_*Rz*Ry*origin_axis_3x1;
        // double target_height = height - length * (-new_origin_axis_3x1.at<double>(2));
        //   |1   0   0   |     |cos  0  sin |    |cos -sin  0 |
        //Rx=|0  cos -sin | Ry= | 0   1   0  | Rz=|sin  cos  0 |
        //   |0  sin  cos |     |-sin 0  cos |    | 0    0   1 |
        // if origin_axis_3x1=[1,0,0], then new_origin_axis_3x1.at<double>(2) = ((-c1*s2*c3+s1*s3)*c4-c1*c2*s4)*
    
        const double kPi = 3.14159265358979323846;
        const T degrees_to_radians(kPi / 180.0);

        const T yaw(theta_*degrees_to_radians);
        const T pitch_self(X_[0]*degrees_to_radians);
        const T pitch(X_[1]*degrees_to_radians);
        const T roll(X_[2]*degrees_to_radians);
        const T height0(X_[3]);   
        const T length(target_distance_) ;
        const T height_gt = T(target_height_gt_);
        
        const T c1 = cos(roll);
        const T s1 = sin(roll);
        const T c2 = cos(pitch);
        const T s2 = sin(pitch);
        const T c3 = cos(yaw);
        const T s3 = sin(yaw);
        const T c4 = cos(pitch_self);
        const T s4 = sin(pitch_self);
        const T sintheta = ((-c1*s2*c3+s1*s3)*c4-c1*c2*s4);
        const T target_height = height0 - length*(-sintheta);

        residuals[0] = height_gt - target_height;
        //printf("height_gt:%f - target_height:%f = residual:%f  \n",height_gt,target_height,residual[0]);

        return true;    
    }

    static ceres::CostFunction* Create(Params X0,const cv::Mat origin_axis_3x1,
               const double theta,const double target_distance, const double target_height_gt)
    {
        return new ceres::AutoDiffCostFunction<ErrFunctor,1,4>
                ( new ErrFunctor(X0,origin_axis_3x1,theta,target_distance,target_height_gt));
    }

private:
    Params X0_;
    cv::Mat origin_axis_3x1_;
    double theta_;
    double target_distance_;
    double target_height_gt_;
};

Params OACalibration::SolveProblem(const cv::Mat origin_axis_3x1,const std::vector<double> &thetas, 
                                   const std::vector<double> &target_distances,
                                   const std::vector<double> &target_heights_gt)
{    
    double x_[4]={X0_.pitch_self,X0_.pitch,X0_.roll,X0_.height};
    std::vector<double> residuals;
    ceres::Problem problem;
    for(int i=0;i<thetas.size();++i)
    {
        ceres::CostFunction * cost_funtion = 
            ErrFunctor::Create(X0_,origin_axis_3x1,thetas[i],
                               target_distances[i],target_heights_gt[i]);
        problem.AddResidualBlock(cost_funtion,new ceres::CauchyLoss(0.8),x_);
        //printf("thetas[%d]:%f  target_distances[%d]:%f  target_heights_gt[%d]:%f \n",i,thetas[i],i,target_distances[i],i,target_heights_gt[i]);
    }

    ceres::Solver::Options options;
    options.linear_solver_type = ceres::DENSE_NORMAL_CHOLESKY;
    options.max_num_iterations = 100;
    options.trust_region_strategy_type = ceres::LEVENBERG_MARQUARDT;
    options.minimizer_progress_to_stdout =false;
    options.function_tolerance = 1e-10;
    options.parameter_tolerance = 1e-12;

    ceres::Solver::Summary summary;
    ceres::Solve(options, &problem, &summary);

    Params X_(x_[0],x_[1],x_[2],x_[3],0.0);
    for(int i=0;i<thetas.size();++i)
    {
        double residual = GetResiduals(X_,origin_axis_3x1,thetas[i],target_distances[i],target_heights_gt[i]);
        residuals.emplace_back(residual);
        //printf("residuals[%d]:  %f \n", i, residual);
    }
    double height_mse = cv::mean(residuals)[0];
    double height_rmse = pow(height_mse,0.5);
    double max1,min1;
    cv::minMaxIdx(residuals,&min1,&max1,NULL,NULL);
    
    //std::cout << summary.FullReport() << "\n";
    // printf("X0[%f, %f, %f, %f]\n",X0_.pitch_self,X0_.pitch,X0_.roll,X0_.height);
    // printf("X_[%f, %f, %f, %f]\n",x_[0],x_[1],x_[2],x_[3]);
    // printf("height_mse:%f, height_rmse: %f, max: %f \n\n",height_mse,height_rmse,pow(max1,0.5));

    logger_->debug("X0[{}, {}, {}, {}]",X0_.pitch_self,X0_.pitch,X0_.roll,X0_.height);
    logger_->debug("X_[{}, {}, {}, {}]",x_[0],x_[1],x_[2],x_[3]);
    logger_->debug("height_mse:{}, height_rmse: {}, max: {}",height_mse,height_rmse,pow(max1,0.5));

    Params X_optimized(x_[0],x_[1],x_[2],x_[3],height_rmse);
    return X_optimized;
}

void OACalibration::RemoveOutliers(std::vector<double> &target_dists, std::vector<double> &thetas)
{
    int size_ = target_dists.size();
    double avg = cv::mean(target_dists)[0];
    for(int i=0; i<target_dists.size();)
    {   
        //if(thetas[i] <59  && thetas[i] >21 )
        //    printf("target_dists[%d]: %f- avg: %f = %f,    %f \n",i,target_dists[i],avg,abs(target_dists[i]-avg),avg*0.05);
        if(abs(target_dists[i]-avg)>avg*0.05)
        {
            target_dists.erase(target_dists.begin()+i);
            thetas.erase(thetas.begin()+i);
        }  
        else
        {
            i++;
        }
    }

    if(target_dists.size() >0)
    {
        cv::Scalar mean1;
        cv::Mat stddevMat1;
        cv::meanStdDev(target_dists,mean1,stddevMat1);
        double stddev = stddevMat1.at<double>(0);
        logger_->debug("RemoveOutliers:  before:{},  after:{}   mean: {}  {} , stddev: {}",
                        size_, target_dists.size(), mean1[0], avg, stddev);
        // printf("RemoveOutliers:  before:{},  after:{}   mean: {:%f}  {:%f} , stddev: {:%f} \n",
        //                 size_, target_dists.size(), mean1[0], avg, stddev);
    }
    else
    {
        logger_->error("RemoveOutliers:   before:{},  after:{}", size_, target_dists.size());
        // printf("RemoveOutliers:   before:%d,  after:%d \n", size_, target_dists.size());
    }
    // if ( target_dists.size() < 0.1 * size_)
    // {
    //     printf("RemoveOutliers:   before:%d,  after:%d \n", size_, target_dists.size());
    // }
}

double OACalibration::GetResiduals(Params X0,const cv::Mat origin_axis_3x1,const double theta, 
                                   const double target_distance, const double target_height_gt)
{
    const double kPi = 3.14159265358979323846;
    const double degrees_to_radians(kPi / 180.0);

    const double yaw(theta*degrees_to_radians);
    const double pitch_self(X0.pitch_self*degrees_to_radians);
    const double pitch(X0.pitch*degrees_to_radians);
    const double roll(X0.roll*degrees_to_radians);
    const double height0(X0.height);   
    const double length(target_distance) ;
    const double height_gt(target_height_gt);
    
    const double c1 = cos(roll);
    const double s1 = sin(roll);
    const double c2 = cos(pitch);
    const double s2 = sin(pitch);
    const double c3 = cos(yaw);
    const double s3 = sin(yaw);
    const double c4 = cos(pitch_self);
    const double s4 = sin(pitch_self);
    const double sintheta = ((-c1*s2*c3+s1*s3)*c4-c1*c2*s4);
    const double target_height = height0 - length*(-sintheta);

    double residual = pow((height_gt - target_height),2);

    return residual;
}

//return:   0: failure   1 : sucessed    -1:标定数据量不足
int OACalibration::RunCalibration(const std::vector<std::vector<_lidar_data_t>> &avoid_scans, Params &X0_optimized)
{
    double pitch_angle = X0_.pitch_self;
    for(int i=0;i<avoid_scans.size();++i)
    {
        for(int j=0;j<avoid_scans[i].size();++j)
        {
            double angle = avoid_scans[i][j].angle;
            double dist = avoid_scans[i][j].distance;
            if(isinf(dist))
            {
                dist = 0.0;
            }
            else if (dist > 100)
            {
                //             (30)3     (30)2    (30)1
                // range: (-55, -25] [-15, 15] [25, 55)
                //        (-60, -21] [-20, 20) [21, 60)
                int flag_cluster = -1;
                if (angle >= Range_.theta1_range.first && angle < Range_.theta1_range.second)
                {
                    thetas1_.push_back(angle);
                    target_dist1_.push_back(dist);
                }
                else if (angle <= Range_.theta3_range.second && angle > Range_.theta3_range.first)
                {
                    thetas3_.push_back(angle);
                    target_dist3_.push_back(dist);
                }
                else if (angle >= Range_.theta2_range.first && angle <= Range_.theta2_range.second)
                {
                    thetas2_.push_back(angle);
                    target_dist2_.push_back(dist);
                }
            }
        }
    }

    RemoveOutliers(target_dist1_,thetas1_);
    RemoveOutliers(target_dist2_,thetas2_);
    RemoveOutliers(target_dist3_,thetas3_);

    if(thetas1_.size() < Range_.numPtsTH_1 || thetas2_.size() < Range_.numPtsTH_2 || thetas3_.size() < Range_.numPtsTH_3)
        return -1;//标定数据量不足

    std::vector<double> thetas;
    thetas.insert(thetas.end(),thetas1_.begin(),thetas1_.end());
    thetas.insert(thetas.end(),thetas2_.begin(),thetas2_.end());
    thetas.insert(thetas.end(),thetas3_.begin(),thetas3_.end());

    std::vector<double> target_distances;
    target_distances.insert(target_distances.end(),target_dist1_.begin(),target_dist1_.end()); 
    target_distances.insert(target_distances.end(),target_dist2_.begin(),target_dist2_.end());
    target_distances.insert(target_distances.end(),target_dist3_.begin(),target_dist3_.end());
    
    std::vector<double> target_heights_mm_1(thetas1_.size(),Height_.left);
    std::vector<double> target_heights_mm_2(thetas2_.size(),Height_.middle);
    std::vector<double> target_heights_mm_3(thetas3_.size(),Height_.right);
    std::vector<double> target_heights_gt;//  = target_heights_mm_1 + target_heights_mm_2 + target_heights_mm_3;
    target_heights_gt.insert(target_heights_gt.end(),target_heights_mm_1.begin(),target_heights_mm_1.end()); 
    target_heights_gt.insert(target_heights_gt.end(),target_heights_mm_2.begin(),target_heights_mm_2.end()); 
    target_heights_gt.insert(target_heights_gt.end(),target_heights_mm_3.begin(),target_heights_mm_3.end()); 

    cv::Mat origin_axis_3x1 = (cv::Mat_<double>(3,1) << 1.0, 0.0, 0.0);
    X0_optimized = SolveProblem(origin_axis_3x1,thetas,target_distances,target_heights_gt);

    if(X0_optimized.height_rmse < height_rmse_TH_){
        logger_->info("HC OACalib Done! [rmse, pitchself, pitch, roll, height]=[{:.4f}, {:.4f}, {:.4f}, {:.4f}, {:.4f}].", 
                        X0_optimized.height_rmse, X0_optimized.pitch_self, X0_optimized.pitch, X0_optimized.roll, X0_optimized.height);
        return 1;//标定成功
    }
    else{
        logger_->info("HC OACalib WARNNING! [rmse, pitchself, pitch, roll, height]=[{:.4f}, {:.4f}, {:.4f}, {:.4f}, {:.4f}].", 
                        X0_optimized.height_rmse, X0_optimized.pitch_self, X0_optimized.pitch, X0_optimized.roll, X0_optimized.height);
        return 0;//标定失败
    }
}
