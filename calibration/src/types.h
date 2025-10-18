/*
 * @Author: your name
 * @Date: 2020-09-22 10:52:24
 * @LastEditTime: 2020-11-01 14:54:29
 * @LastEditors: Please set LastEditors
 * @Description: In User Settings Edit
 * @FilePath: /calibration/src/types.h
 */
/* *****************************************************************/
#pragma once
/* *****************************************************************/
#include <stdint.h>
#include <float.h>
#include <map>
#include <vector>
#include <string>
#include <functional>
/* *****************************************************************/
typedef int8_t         _s8;
typedef uint8_t        _u8;

typedef int16_t        _s16;
typedef uint16_t       _u16;

typedef int32_t        _s32;
typedef uint32_t       _u32;

typedef int64_t        _s64;
typedef uint64_t       _u64;
/* *****************************************************************/
#ifndef M_PI
#define M_PI 3.141592f
#endif
#ifndef DEG2RAD
#define DEG2RAD(DEG) ((DEG)*0.017453f)
#endif
#ifndef RAD2DEG
#define RAD2DEG(RAD) ((RAD)*57.295791f)
#endif
/* *****************************************************************/
typedef struct _lidar_data_t
{
    float   angle = 0;
    _u16    timestamp = 0;
    float    distance = 0;
    _u16    confidence = 0;
} lidar_data_t;
/* *****************************************************************/
template <class Type>
Type str2num(const std::string& str)
{
    std::istringstream iss(str);
    Type num;
    iss >> num;
    return num;
}
/* *****************************************************************/
struct LineParam
{
    double slope;
    double intercept;
};//直线参数，斜率和截距
/* *****************************************************************/