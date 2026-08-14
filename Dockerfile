# 使用 ROS 2 Rolling 桌面版作为基础镜像
FROM osrf/ros:rolling-desktop

# 设置容器内的工作目录
WORKDIR /ws_moveit

# 将本地的 src 文件夹和入口脚本复制到容器中
COPY ./src ./src
COPY ./entrypoint.sh /

# 更新包列表并使用 rosdep 自动安装你 src 目录下所有包所需的依赖
RUN apt-get update && rosdep update && \
    rosdep install --from-paths src --ignore-src -r -y && \
    rm -rf /var/lib/apt/lists/*

# 在容器内部编译工作空间
RUN /bin/bash -c "source /opt/ros/rolling/setup.bash && colcon build --mixin release --parallel-workers 4"

# 设置入口点
ENTRYPOINT ["/entrypoint.sh"]

# 默认打开一个 bash 终端
CMD ["bash"]