#include "calib_sdk.h"
#include <iostream>

int main(void) {
    // 初始化参数
    Params X0(10.0, 0.0, 0.0, 60, 0.0);
    ScanRange Range({ 25, 55 }, { -15, 15 }, { -55, -25 }, 100, 100, 100);
    Height Target_height_gt(32.83, 0.1, 32.90);
    double Height_rmse_th = 1.0;
    const char* file_path = "./data/data_avoid.csv";

    // 调用标定接口
    Params out_params;
    int result = avoid_calib(&out_params, X0, Range, Target_height_gt, Height_rmse_th, file_path);
    if (result == 1) {
        std::cout << "avoid calib success!" << std::endl;
    } else {
        std::cout << "avoid calib failed!" << std::endl;
    }
    return 0;
}