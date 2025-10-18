#~/bin/bash
if [ -d "build" ]; then
    echo "目录 'build' 存在，正在清理..."
    sudo rm -rf "build"/*
else
    echo "目录 'build' 不存在，正在创建..."
    sudo mkdir build
fi

cd build
cmake ..
make -j4
cd ..