@echo off
setlocal

:: 设置build目录的路径
set "build_dir=.\build"

:: 检查build目录是否存在
if not exist "%build_dir%" (
    echo Build directory does not exist, creating...
    mkdir "%build_dir%"
) else (
    :: 删除build目录下除了Release文件夹之外的所有文件和文件夹
    for /d %%i in (%build_dir%\*) do (
        if /i not "%%~nxi"=="Release" (
            rd /s /q "%%i"
        )
    )

    :: 删除所有不在文件夹中的文件
    del /q %build_dir%\*.*
)

:: 显示完成消息
echo Done deleting files and folders except Release folder or creating build directory.

:: 执行CMake命令
echo Running CMake...
cmake -B %build_dir% -S . -DCMAKE_BUILD_TYPE=Release
echo CMake configuration complete.

:: 执行编译命令
echo Running build...
cmake --build %build_dir% --config Release
echo build complete.

endlocal

