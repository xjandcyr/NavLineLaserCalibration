cmake_minimum_required(VERSION 3.5)
project(demo_lidar_calib)

set(CMAKE_CXX_STANDARD 14)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

if(MSVC)
    message("当前使用 MSVC")
    include(CMakeLists_windows.txt)
endif(MSVC)

if(UNIX)
    message("当前使用 UNIX")
    include(CMakeLists_linux.txt)
endif(UNIX)