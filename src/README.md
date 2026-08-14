
1.pick_and_place moveit （MTC）案例

-/home/xiang/ws_moveit/src/moveit2_tutorials/doc/tutorials/pick_and_place_with_moveit_task_constructor/launch/mtc_demo.launch.py

-/home/xiang/ws_moveit/src/mtc_tutorial/launch/pick_place_demo.launch.py

终端1：
~/ws_moveit$ ros2 launch moveit2_tutorials mtc_demo.launch.py

终端2：
~/ws_moveit$ ros2 launch mtc_tutorial pick_place_demo.launch.py

==============================================================================================================

2.hello_moveit ,轨迹可视化/避障案例

终端1：
ros2 launch moveit2_tutorials demo.launch.py

/home/xiang/ws_moveit/src/moveit2_tutorials/doc/tutorials/quickstart_in_rviz/launch/demo.launch.py

-rviz（手动）配置：1.左上角菜单栏"panels" -> "add new panel" -> 点击"RvizVisuaToolGui"+"OK" -> 可以点"next"
-取消display面板"MotionPlanning"

markery的topic改成“/rviz_visual_tools”

终端2：
ros2 run hello_moveit hello_moveit

==============================================================================================================

3.快速找文件方法

按下快捷键 Ctrl + P（Mac 系统是 Cmd + P）。

在弹出的搜索框中直接输入 mtc_demo.launch.py。

按回车，VS Code 就会自动帮你定位并打开这个文件

==============================================================================================================

4.编译文件

colcon build --mixin release --parallel-workers <x>

colcon build --mixin release --packages-select <功能包>

==============================================================================================================

5.处理终端的僵尸进程

killall -9 ros2_control_node move_group rviz2
ros2 daemon stop

==============================================================================================================

6.自主规划mtc

prompt：  
"用 MTC 实现：末端掌心朝世界 +X 方向（水平朝前、y=0），夹爪闭合后循环 20 次——法兰绕掌心轴转 90° 再转回、每次前移 1cm（沿 +X），最后回 ready。注意提供翻肘/正肘多候选 IK 提高成功率，法兰旋转用单关节目标避免笛卡尔 IK 不连续。"

关键信息我一开始缺的就是：
  1. 坐标系完整定义：掌心 = hand Z → world
  +X，手指开合 = hand X → world +Y，手背 = hand Y
  → world ±Z（翻肘）
  2. 多候选 IK：同一位置给两种手背朝向，让 IK
  自己选
  3. 旋转用关节空间：法兰只改 joint7，不依赖笛卡尔
  IK

终端1：ros2 launch moveit2_tutorials mtc_demo.launch.py

终端2：ros2 launch mtc_tutorial grasp_rotate_advance_demo.launch.py （generate_csv:=false）


      ros2 launch mtc_tutorial advance_x20_demo.launch.py （generate_csv:=false）
      20260811_171149_gripper_actions.csv   20260811_171149_joint_trajectory.csv 

      ros2 launch mtc_tutorial advance_x20_rot90_demo.launch.py （generate_csv:=false）
      20260811_182048_gripper_actions.csv   20260811_182048_joint_trajectory.csv

      ros2 launch mtc_tutorial advance_x20_alt_demo.launch.py （generate_csv:=false）
      20260811_185600_gripper_actions.csv   20260811_185600_joint_trajectory.csv
===============================================================================================================
  笛卡尔位姿方案为什么失败

  MoveTo 收到 PoseStamped 目标时，内部流程是：

  PoseStamped → 解 IK → 得到关节值 →
  调用规划器找路

  核心问题出在两次 IK 给了两个完全不同的 joint7。

  举个例子

  假设 Panda 当前状态（经过 gripper forward
  阶段后）：
  joint7 = 1.2 rad (≈ 69°)
  末端掌心朝 +X，手背朝上

  Step 0 旋转 90°： 目标姿态 = 同样位置、掌心仍朝
  +X、但手指从 +Y 旋到了 +Z。

  MoveTo 内部解 IK，返回：
  joint7 = -0.37 rad (≈ -21°)
  // 其他 6 个关节也有值
  为什么会这样？Panda 有 7
  个自由度，同一个末端位姿有无穷多组关节解。IK
  求解器从 seed（ready
  姿态）出发，碰到了另一个分支。

  PipelinePlanner 要从当前 joint7=1.2 规划到
  joint7=-0.37，差值是 1.57 rad
  (90°)，这看起来还行。

  Step 1 旋转 90°（前进 1cm 后）：

  同样的笛卡尔姿态（位置差 1cm），解 IK：
  joint7 = -1.5 rad (≈ -86°)
  // 另一个 IK 分支

  PipelinePlanner 要从当前
  joint7=1.2（转回来了）规划到 joint7=-1.5，差值
  2.7 rad (155°)，逼近 ±166° 极限。累加到后面几步
  → 超出关节限制 → 规划失败。

  根本原因

  ┌───────────────────────────────────────────────
  ──┐
  │  同一个末端位姿 (掌心+X, 同一位置)
    │
  │
    │
  │  IK 分支 A: joint7 = +1.2  ← step 0 返回这个
   │
  │  IK 分支 B: joint7 = -0.37 ← step 0 也返回这个
    │
  │  IK 分支 C: joint7 = -1.5  ← step 1 返回这个
    │
  │  ...
    │
  │
    │
  │  MoveTo 不保证每次解 IK 选同一分支
    │
  │  → 相邻两步 joint7 跳跃 155° → 推爆关节极限
   │
  └───────────────────────────────────────────────
  ──┘

  单关节方案为什么成功

  MoveTo({"panda_joint7": base_j7 + π/2})

  不经过 IK → 目标的关节值是我直接指定的 →
  确定性的

    Step 0: joint7 = base + 90° → 转 90° ✓

    Step 1: joint7 = base + 90° → 转 90° ✓
  (同一目标)
    Step 2: joint7 = base + 90° → 转 90° ✓

    ...

    每次都是 base±90°, 用
  JointInterpolationPlanner
    做单关节平滑插值, 没有分支跳跃, 没有极限风险

