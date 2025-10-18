#include <iostream>
#include <vector>
#include <fstream>
#include <string>
#include "interfaces.h"
#include "transfer.h"
#include <opencv2/opencv.hpp>

void split_filename(const std::string&str,const std::string&spliter,
    std::string& front,std::string&rear)
{
    size_t found = str.find_first_of(spliter);
    front = str.substr(0,found);
    rear = str.substr(found+1);
}

int main(void){

    std::string file_path = "./data/data_avoid.csv";
    std::ifstream scan_csv(file_path);
    std::vector<std::vector<double>> ranges_array;
    if(!scan_csv.is_open())
    {
        std::cout<<"Could not open file";
        return 0;
    }
    else
    {
        std::cout<<"Open file susessfully!  "<< file_path << std::endl;
    }
    std::vector<std::vector<_lidar_data_t>> avoid_scans_; // dimension: [frames] * [number of points per frame]
    std::vector<std::vector<_lidar_data_t>> calib_scans_; // dimension: [frames] * [number of points per frame]
    std::string line;
    std::vector<_lidar_data_t> scan;
    int idx = 0;
    while(getline(scan_csv,line))
    {
        std::string front, rear, remain_string;
        std::string spliter=",";
        remain_string = line;
        split_filename(line,spliter,front,rear);
        int cur_idx = std::stoi(front);
        _lidar_data_t data;

        if(cur_idx == idx)
        {
            split_filename(rear,spliter,front,rear);
            data.angle = std::stof(front);
            split_filename(rear,spliter,front,rear);
            split_filename(rear,spliter,front,rear);
            data.distance = std::stof(front); 
            if (data.distance == 0 || std::isinf(data.distance)){
                continue;
            }
            scan.emplace_back(data);
        }   
        else
        {
            avoid_scans_.push_back(scan);
            idx = cur_idx;
            scan.clear();
            split_filename(rear,spliter,front,rear);
            data.angle = std::stof(front);
            split_filename(rear,spliter,front,rear);
            split_filename(rear,spliter,front,rear);
            data.distance = std::stof(front); 
            if (data.distance == 0|| std::isinf(data.distance)){
                continue;
            }
            scan.emplace_back(data);

        }
        
    }
    scan_csv.close();
    printf("Reading csv file over!\n");

    // run calibration every 10 frames
    int num = 10;
    int count = 0;
    for(int i=0;i<avoid_scans_.size();++i)
    {
        if(calib_scans_.size()<=num )
        {
            calib_scans_.emplace_back(avoid_scans_[i]);
        }
        else if (calib_scans_.size()>=num)
        {
            // params from avoid calibration
            Params avoid_params;
            avoid_params.height = 61.382065;
            avoid_params.pitch_self = 9.44186;
            avoid_params.pitch = -0.011211;
            avoid_params.roll = 0.202463;

            // params from laser calibration
            LaserRobotParam laser_params;
            laser_params.laser_robot_x_ = 173.329;
            laser_params.laser_robot_y_ = -39.029;
            laser_params.laser_robot_yaw_ = 1.0293;
            if (count == 4){
                // do coordinate transfering
                std::vector<std::vector<Eigen::Vector3f>> points = runTransfer(calib_scans_, avoid_params, laser_params);
                
                // visualization
                cv::Mat img = cv::Mat::zeros(500, 500, CV_8UC3);
                for (int i=0; i<points.size(); ++i){
                    if (i == 4){
                        float max_x = (std::max_element(points[i].begin(), points[i].end(), [](const Eigen::Vector3f& a, const Eigen::Vector3f& b){return a[0]<b[0];}))[0][0];
                        float max_y = (std::max_element(points[i].begin(), points[i].end(), [](const Eigen::Vector3f& a, const Eigen::Vector3f& b){return a[1]<b[1];}))[0][1];
                        float max_z = (std::max_element(points[i].begin(), points[i].end(), [](const Eigen::Vector3f& a, const Eigen::Vector3f& b){return a[2]<b[2];}))[0][2];
                        float min_x = (std::min_element(points[i].begin(), points[i].end(), [](const Eigen::Vector3f& a, const Eigen::Vector3f& b){return a[0]<b[0];}))[0][0];
                        float min_y = (std::min_element(points[i].begin(), points[i].end(), [](const Eigen::Vector3f& a, const Eigen::Vector3f& b){return a[1]<b[1];}))[0][1];
                        float min_z = (std::min_element(points[i].begin(), points[i].end(), [](const Eigen::Vector3f& a, const Eigen::Vector3f& b){return a[2]<b[2];}))[0][2];
                        std::vector<cv::Point2f> pts2d_cv;
                        std::vector<float> heights;
                        for (int j=0; j<points[i].size(); ++j){
                            cv::Point2f pt2d((points[i][j][0]-min_x)/(max_x-min_x)*499, (points[i][j][1]-min_y)/(max_y-min_y)*499);
                            float norm_z = (points[i][j][2]-min_z)/(max_z-min_z);
                            cv::Scalar color = cv::Scalar(255 * norm_z, 0, 255 * (1 - norm_z));
                            cv::circle(img, pt2d, 3, color, cv::FILLED);
                        }
                        cv::namedWindow("3D points with height as color", cv::WINDOW_AUTOSIZE);
                        cv::imshow("3D points with height as color", img);
                        cv::waitKey(0);
                    }
                }
            }
            count++;
            calib_scans_.clear();
        }
    }

    return 0;

}