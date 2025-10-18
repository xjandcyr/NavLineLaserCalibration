@echo off
setlocal

:: 设置build目录的路径
set "build_dir=%~dp0build"

:: 检查build目录是否存在
if not exist "%build_dir%" (
    echo Build directory does not exist, creating...
    mkdir "%build_dir%"
) else (
    del %build_dir%
)

:: 显示完成消息
echo Done deleting files and folders except Release folder or creating build directory.

:: 执行CMake命令
echo Running CMake...
cmake -B %build_dir% -S %~dp0 -DCMAKE_BUILD_TYPE=Release
echo CMake configuration complete.

:: 执行编译命令
echo Running build...
cmake --build %build_dir% --config Release
echo build complete.

:: 拷贝构建的文件到指定目录
echo Copying build outputs...
xcopy "%build_dir%\Release\*.*" "%~dp0" /Y /I
echo Copy operation complete.

endlocal