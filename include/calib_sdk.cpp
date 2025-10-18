#include "calib_sdk.h"
#include <iostream>
#include <vector>
#include <fstream>
#include <string>
#include <cmath>
#include "spdlog/sinks/rotating_file_sink.h"

void split_filename(const std::string& str, const std::string& spliter,
                   std::string& front, std::string& rear) {
    size_t found = str.find_first_of(spliter);
    front = str.substr(0, found);
    rear = str.substr(found + 1);
}

int avoid_calib(Params* out_params, const Params X0, const ScanRange Range,
                const Height Target_height_gt, const double Height_rmse_th,
                const char* file_path) {
    // 创建logger
    int max_size = 3 * 1024 * 1024;
    int max_num_logfiles = 5;
    auto file_logger = std::make_shared<spdlog::logger>("HCCalib", 
        std::make_shared<spdlog::sinks::rotating_file_sink_mt>("logs/log_lidar_calib.txt", max_size, max_num_logfiles));
    file_logger->set_level(spdlog::level::info);
    file_logger->flush_on(spdlog::level::info);

    // 打开文件
    std::ifstream scan_csv(file_path);
    if (!scan_csv.is_open()) {
        file_logger->error("Could not open file {}.", file_path);
        return 0;
    }
    file_logger->info("Open file {} successfully!", file_path);

    // 读取数据
    std::vector<std::vector<_lidar_data_t>> avoid_scans_;
    std::vector<std::vector<_lidar_data_t>> calib_scans_;
    std::string line;
    std::vector<_lidar_data_t> scan;
    int idx = 0;

    while (getline(scan_csv, line)) {
        std::string front, rear;
        std::string spliter = ",";
        split_filename(line, spliter, front, rear);
        int cur_idx = std::stoi(front);
        _lidar_data_t data;

        if (cur_idx == idx) {
            split_filename(rear, spliter, front, rear);
            data.angle = std::stof(front);
            split_filename(rear, spliter, front, rear);
            split_filename(rear, spliter, front, rear);
            data.distance = std::stof(front);
            if (data.distance == 0 || std::isinf(data.distance)) {
                continue;
            }
            scan.emplace_back(data);
        } else {
            avoid_scans_.push_back(scan);
            idx = cur_idx;
            scan.clear();
            split_filename(rear, spliter, front, rear);
            data.angle = std::stof(front);
            split_filename(rear, spliter, front, rear);
            split_filename(rear, spliter, front, rear);
            data.distance = std::stof(front);
            if (data.distance == 0 || std::isinf(data.distance)) {
                continue;
            }
            scan.emplace_back(data);
        }
    }

    scan_csv.close();
    file_logger->info("Reading csv file over!");

    // 执行标定
    OACalibration oa(X0, Range, Target_height_gt, Height_rmse_th, file_logger);
    int num = 10;
    for (int i = 0; i < avoid_scans_.size(); ++i) {
        if (calib_scans_.size() <= num) {
            calib_scans_.emplace_back(avoid_scans_[i]);
        } else if (calib_scans_.size() >= num) {
            oa.reset(X0, Target_height_gt);
            int flag_res = oa.RunCalibration(calib_scans_, *out_params);
            if (flag_res == 1) {
                file_logger->info("avoid calib done.");
            } else {
                file_logger->error("avoid calib failed.");
            }
            calib_scans_.clear();
        }
    }
    return 1;
}

int navi_calib(LaserRobotParam* out_params, double pA_x, double pA_y, double pA_theta, const char* file_path) {
    // 创建logger
    int max_size = 3 * 1024 * 1024;
    int max_num_logfiles = 5;
    auto file_logger = std::make_shared<spdlog::logger>("HCCalib", 
        std::make_shared<spdlog::sinks::rotating_file_sink_mt>("logs/log_lidar_calib.txt", max_size, max_num_logfiles));
    file_logger->set_level(spdlog::level::info);
    file_logger->flush_on(spdlog::level::info);

    // 打开文件
    std::ifstream scan_csv(file_path);
    if (!scan_csv.is_open()) {
        file_logger->error("Could not open file {}.", file_path);
        return 0;
    }
    file_logger->info("Open file {} successfully!", file_path);

    // 读取数据
    std::vector<std::vector<_lidar_data_t>> laser_scans_;
    std::string line;
    std::vector<_lidar_data_t> scan;
    int idx = 0;

    while (getline(scan_csv, line)) {
        std::string front, rear;
        std::string spliter = ",";
        split_filename(line, spliter, front, rear);
        int cur_idx = std::stoi(front);
        _lidar_data_t data;

        if (cur_idx == idx) {
            split_filename(rear, spliter, front, rear);
            data.angle = std::stof(front);
            split_filename(rear, spliter, front, rear);
            split_filename(rear, spliter, front, rear);
            data.distance = std::stof(front);
            if (data.distance == 0 || std::isinf(data.distance)) {
                continue;
            }
            scan.emplace_back(data);
        } else {
            laser_scans_.push_back(scan);
            idx = cur_idx;
            scan.clear();
            split_filename(rear, spliter, front, rear);
            data.angle = std::stof(front);
            split_filename(rear, spliter, front, rear);
            split_filename(rear, spliter, front, rear);
            data.distance = std::stof(front);
            if (data.distance == 0 || std::isinf(data.distance)) {
                continue;
            }
            scan.emplace_back(data);
        }
    }

    scan_csv.close();
    file_logger->info("Reading csv file over!");

    // 执行标定
    LaserCalibritionHandler hander(file_logger);
    double rmse = hander.LaserCalibitionAPI(laser_scans_, *out_params, pA_x, pA_y, pA_theta);
    if (rmse < 5) {
        file_logger->info("laser calib done.");
        return 1;
    } else {
        file_logger->error("laser calib failed.");
        return 0;
    }
} 