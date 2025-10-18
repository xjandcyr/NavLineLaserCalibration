#ifndef CALIB_H
#define CALIB_H

#include "interfaces.h"

#ifdef __cplusplus
extern "C" {
#endif

/*
* @brief 避障标定接口
* @param[out] out_params          标定结果
* @param[in]  X0                  输入参数
* @param[in]  Range               靶面扫描范围
* @param[in]  Target_height_gt    靶面高度真值
* @param[in]  Height_rmse_th      高度收敛误差阈值
* @param[in]  file_path           数据文件路径
* @return                         1:成功 0:失败
*/
int avoid_calib(Params* out_params, const Params X0, const ScanRange Range,
                const Height Target_height_gt, const double Height_rmse_th,
                const char* file_path);

/*
* @brief 导航标定接口
* @param[out] out_params          标定结果
* @param[in]  pA_x                靶面端点相对于治具原点的水平位移
* @param[in]  pA_y                靶面端点相对于治具原点的垂直位移
* @param[in]  pA_theta            靶面端点相对于治具原点的夹角
* @param[in]  file_path           数据文件路径
* @return                         1:成功 0:失败
*/
int navi_calib(LaserRobotParam* out_params, double pA_x, double pA_y, double pA_theta, const char* file_path);

#ifdef __cplusplus
}
#endif

#endif // CALIB_H 