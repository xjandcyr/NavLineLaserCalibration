#include "calib_sdk.h"
#include <iostream>

int main(void) {
    // 初始化参数
    double pA_x = 855.0;
    double pA_y = -30.0;
    double pA_theta = 0.0;
    const char* file_path = "./data/data_navi.csv";

    // 调用标定接口
    LaserRobotParam out_params;
    int result = navi_calib(&out_params, pA_x, pA_y, pA_theta, file_path);
    if (result == 1) {
        std::cout << "navi calib success!" << std::endl;
    } else {
        std::cout << "navi calib failed!" << std::endl;
    }
    return 0;
}