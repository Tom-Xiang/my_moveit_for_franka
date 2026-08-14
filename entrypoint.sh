#!/bin/bash
set -e

# 自动加载 ROS 2 基础环境和你的工作空间环境
source /opt/ros/rolling/setup.bash
if [ -f "/ws_moveit/install/setup.bash" ]; then
    source /ws_moveit/install/setup.bash
fi

# 执行传递给 Docker 的具体命令
exec "$@"