## demo_lidar_calib
    特定工位上获取模组点云数据后，标定导航、避障模块的外参。
### 文件组织
#### ./lib
    算法库
##### CMakeLists.txt
    编译算法库的cmake文件
##### ./lib/build.sh
##### ./lib/build_lib_windows.bat
    算法库自动编译脚本（Linux/Win）供参考，需要进入lib文件夹执行脚本，自动编译算法库到当前文件夹，供demo或使用者调用
#### ./include
    interface.h 算法库对应的头文件，包括核心的接口和参数结构
#### ./scripts
    demo，供调用参考
#### ./data
    demo中采用的离线原始数据
    文件格式：
        1. 命名方式：避障点云数据：[timestamp]_avoid.csv； 导航点云数据：[timestamp]_navi.csv
        2. 数据格式：[frameid],[angle(degree)],[intensity],[distance(mm)]
#### ./build.sh
#### ./build_windows.bat
    demo工程自动编译脚本（Linux/Win）供参考
#### ./CMakeLists.txt
    cmake文件
### 运行环境推荐
    1. Ubuntu20.04 / Windows 10
    2. OpenCV 3.4.2
    3. Ceres 2.0.0
    4. Eigen 3.3.7
### demo验证步骤
    1. 确认运行环境；
    2. 编译：命令行执行 ./build.sh(windows下build_windows.bat)，自动开始编译
    3. 离线标定，处理样本数据./data/data_oa.csv:
        a. 避障外参：命令行执行 ./build/demo_oa_lidar_calib
        b. 导航外参：命令行执行 ./build/demo_laser_lidar_calib
### 结果
    1. 导航demo:
        a. 输出数据格式详见interface.h中的LaserRobotParam
        b. 正常打印为 "HC LidarCalib Done! [rmse, x, y, yaw]=[ ]"，日志级别debug；
        c. 异常打印为 “HC LidarCalib WARNING! The result exceed empirical values. [rmse, x, y, yaw]=[ ]”，日志级别info；
    2. 避障demo：
        a. 输出数据格式详见interface.h中的Params
        a. 正常打印为 “HC OACalib Done! [rmse, pitchself, pitch, roll, height]=[ ]”，日志级别debug；
        b. 异常打印为 “HC OACalib WARNNING! [rmse, pitchself, pitch, roll, height]=[ ]”，日志级别info；
