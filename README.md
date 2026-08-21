


================================================== 配置环境 ========================================================

#以ubuntu 22.04 ros2 humble为底座
直接打开终端ctrl+alt+t，在根目录下复制粘贴下面的命令

- 1.加载安装的ros版本
'''
source /opt/ros/humble/setup.bash
'''
注意：与 ROS 1 的设置脚本不同，在 ROS 2 中，设置脚本不会尝试切换你正在使用的 ROS 版本。这意味着如果你之前已经源入了其他版本的 ROS，包括从你的 .bashrc 文件中，你会在构建步骤中遇到错误。要修复这个问题，更改你在 .bashrc 中源入的内容，并启动一个新的终端


- 2.安装 rosdep 以安装系统依赖项
'''
sudo apt install python3-rosdep
'''

- 3.确保拥有ros2的最新软件包
'''（这是四条命令）
sudo rosdep init
rosdep update
sudo apt update
sudo apt dist-upgrade
'''

- 4.使用 mixin 安装 Colcon ROS 2 构建系统
'''
sudo apt install python3-colcon-common-extensions
sudo apt install python3-colcon-mixin
colcon mixin add default https://raw.githubusercontent.com/colcon/colcon-mixin-repository/master/index.yaml
colcon mixin update default
‘’‘

- 5.安装vcstool，用以自动补齐文件中缺失的其他隐藏文件
'''
sudo apt install python3-vcstool
'''







================================================ 创建工作区 ========================================================

- 1.创建工作空间,下载moveit2框架源码及对应案例代码（moveit2可以作为二进制包下载到ros2的/include下，但这里就用源码下载编译以供学习）
'''
cd ~/ws_moveit/src
git clone -b <branch> https://github.com/moveit/moveit2_tutorials    //这里的<branch>替换为对应的ros版本，这里用humble
'''

- 2.vcs工具下载moveit剩余源码
'''
vcs import --recursive < moveit2_tutorials/moveit2_tutorials.repos
'''

- 3.首先删除之前安装的所有moveit二进制文件
'''
sudo apt remove ros-$ROS_DISTRO-moveit*
'''

- 4.以下将从 Debian 安装任何尚未在工作区中的包依赖项。这是安装 MoveIt 及其所有依赖项的步骤
'''
sudo apt update && rosdep install -r --from-paths . --ignore-src --rosdistro $ROS_DISTRO -y
'''

- 5.编译工作区
'''
cd ~/ws_moveit
colcon build --mixin release
'''
注意：如果发现编译失败，尝试用colcon build --mixin release --parallel-workers <x> #<x>替换为具体数字，2、4等
这是设置编译线程。总共编译大概10min-20min

- 6.设置工作空间
'''
    source ~/ws_moveit/install/setup.bash
'''
注意：以后你每次开一个终端都要执行一遍‘source /opt/ros/humble/setup.bash'和'source ~/ws_moveit/install/setup.bash'
或者直接将这两行写进系统的.bashrc文件中，作为环境变量，以后开启每一个终端，都会自动执行这两行命令



==============================================项目架构===========================================================
- 1.build/install/log文件
都是编译后的自动生成的文件
build：编译缓存文件
install：可执行文件，程序真正运行的地方
log：编译日志记录

- 2.几个重要的文件夹


    hello_moveit:自建ros功能包，编译代码，示例功能

    moveit_resources:模型文件，定义franka机械臂份额种型号的模型文件和参数配置文件（urdf、srdf等）

    moveit_task_constructor:mtc框架源代码，一般不用动他

    moveit2:moveit框架源码文件，不用动他

    moveit2_tutorials:示例功能，包括rviz可视化（一个显示机械臂模型并且对运动该规划进行可视化的一个工具）

    mtc_tutorials:mtc自建ros功能包，这个最重要，就是我自建节点规划的主要文件夹






===========================================ros功能包介绍=========================================
ros的本质：就是一个统一规范的通信架构，一个中间件，并非机器人开发中的一个必需品
ros几个关键的概念：node节点、功能包、topic话题、service服务、action动作、run/launch、TF（机器人坐标转换关系工具）
    1.节点node是功能包组成的最小单元，比如我们想实现一个机器人导航的功能，就创建一个导航功能包，其中需要视觉摄像头、imu惯性单元、雷达等多个传感器的协同工作来实现导航的功能，则每个传感器的使用可以分别写成一个节点node

    2.topic、service、action只是功能包内及包外的节点通信的三个机制：节点间收发数据、发布需求、处理需求等需要一个数据通信机制和协议（具体可以问ai）

    3.ros2 run 就是启动节点命令；ros2 launch是同时启动多个节点的命令，需要额外写一个python的脚本文件，配置同时启动哪些节点



- 1.功能包创建
'''
ros2 pkg create \
 --build-type ament_cmake \
 --dependencies moveit_ros_planning_interface rclcpp \
 --node-name hello_moveit hello_moveit
'''

功能包创的初始结构：
hello_moveit/
    |——src/
    |   |——hello_moveit.cpp
    |——CMakeList.txt
    |——package.xml

 注释：

    --build-type,这个别管

    --dependencies，该功能包正常运行所需要的依赖包（第三方依赖工具），添加的依赖包（如moveit_ros_planning_interface、rclcpp）会自动写进 package.xml 文件（这是一个文本文件，专门存放外部依赖包的说明书清单，就是说明这个功能包中有哪些依赖包）

    --node-name，这个参数是直接创建一个名为hello_moveit的功能包（文件夹，功能包本质就是一个文件夹），文件夹下会自动建一个 src/ 文件夹用于存放ros节点源码，然后src下自动创建一个名为 hello_moveit 的 c++ 节点


- 2.功能包配置
创建完功能包后同时在包下会自动创建 CMakeList.txt 和 package.xml 文件:

    cmakelist: 是写关于编译该功能包中哪些节点文件、依赖包文件以及如何编译的配置文件，也就是之后每创建一个新的节点，你都要简单配置一下这个cmakelist文件（具体操作可以ai问一下）

    package: 新建c++节点（/src下的每个代码文件可以称之为节点node）后如果该节点有新的依赖库（就是代码开头import那些）导入，需要在这个文件中声明（具体操作可以ai）


- 3.功能包编译
    配置完cmakelist和package，回到工作空间：
    '''
    colcon build --mixin debug --package-select hello_moveit
    source install/setup.bash # 刷新一下环境，注意以后每次编译后都要source一遍
    '''
    注释：--package-select 就是指定工作空间下的某个功能包进行编译，如果不加这个参数，就会编译整个工作空间下的所有可编译文件（当然这样也没什么问题）


    编译成功后，功能包文件夹下会多处三个新的文件夹（一般不用管）：build/、include/、log/，分别存放编译缓存、可执行文件（这个重要，实际运行的代码文件）、编译日志


- 4.功能包节点运行

    快速运行体验 hello_moveit 轨迹可视化/避障案例：
    '''
    # 打开终端1（这个是在启动 moveit2_tutorials 功能包下的 demo.launch.py文件，这个终端的作用就是服务端，提供加载机械臂模型，以及运动结算服务，就等待终端2（客户端）发送指令）：
    ros2 launch moveit2_tutorials demo.launch.py
    '''
    -这个时候会运行rviz画面，加载机械臂模型
    -rviz（手动）配置：1.左上角菜单栏"panels" -> "add new panel" -> 点击"RvizVisuaToolGui"+"OK" -> 左下角多出一个"next"
    -取消勾选display面板中"MotionPlanning"
    -点击display下方的“add”，下滑找到markery勾选，回到display面板，在markery下的的topic改成“/rviz_visual_tools”

    '''
    # 打开终端2,发送客户端命令，启动节点：
    ros2 run hello_moveit hello_moveit
    '''
    -这个时候看终端2提示，直接点击rviz中的“next”按钮，就可以实行规划和运动


- 5.快速体验MTC架构功能，pick_and_place moveit （MTC）案例
    '''
    -/home/xiang/ws_moveit/src/moveit2_tutorials/doc/tutorials/pick_and_place_with_moveit_task_constructor/launch/mtc_demo.launch.py

    -/home/xiang/ws_moveit/src/mtc_tutorial/launch/pick_place_demo.launch.py

    打开终端1：
    ~/ws_moveit$ ros2 launch moveit2_tutorials mtc_demo.launch.py

    打开终端2：
    ~/ws_moveit$ ros2 launch mtc_tutorial pick_place_demo.launch.py
    ‘’‘

- 6.快速体验本次实验MTC规划
    '''
    在 ws_moveit路径下
    终端1：ros2 launch moveit2_tutorials mtc_demo.launch.py

    终端2（可以分别执行下面命令尝试）：
        ros2 launch mtc_tutorial grasp_rotate_advance_demo.launch.py （generate_csv:=false）

        ros2 launch mtc_tutorial advance_x20_demo.launch.py （generate_csv:=false）
        # 这个是机械臂向前笔直移动20cm
        # 如果不加“generate_csv:=false“，节点运行结束后，会在/trajectory目录下生成这两个文件：
        20260811_171149_gripper_actions.csv   20260811_171149_joint_trajectory.csv 

        ros2 launch mtc_tutorial advance_x20_rot90_demo.launch.py （generate_csv:=false）
        # 这个是机械臂末端旋转90度
        20260811_182048_gripper_actions.csv   20260811_182048_joint_trajectory.csv

        ros2 launch mtc_tutorial advance_x20_alt_demo.launch.py （generate_csv:=false）
        # 这个是本次实验的最终代码
        20260811_185600_gripper_actions.csv   20260811_185600_joint_trajectory.csv
    '''

    注释：generate_csv:=false，这个参数是“不要“生成轨迹文件.csv 存放在/trajectory下，建议先加上这个命令
