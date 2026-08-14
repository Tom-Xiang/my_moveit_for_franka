// ============================================================================
// 模块 1: 头文件包含
// ============================================================================
// ROS 2 核心库：节点、日志、多线程执行器
#include <rclcpp/rclcpp.hpp>

// MoveIt Task Constructor (MTC) 核心组件
//   task.h       — 任务容器，管理全流水线的 init → plan → execute 生命周期
//   solvers.h    — 求解器集合：采样规划器 / 关节插值规划器 / 笛卡尔路径规划器
//   stages.h     — 阶段集合：CurrentState, Connect, MoveTo, MoveRelative,
//                  FixedCartesianPoses, ComputeIK, SerialContainer...
#include <moveit/task_constructor/task.h>
#include <moveit/task_constructor/solvers.h>
#include <moveit/task_constructor/stages.h>

// MoveIt 机器人模型和状态：用于预计算 IK, 提取基线 joint7 值
#include <moveit/robot_model/robot_model.h>
#include <moveit/robot_state/robot_state.h>

// 轨迹数据结构：提取 waypoints 用于 CSV 导出
#include <moveit/robot_trajectory/robot_trajectory.h>

// tf2：坐标变换与 Eigen 转换
#if __has_include(<tf2_geometry_msgs/tf2_geometry_msgs.hpp>)
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>
#else
#include <tf2_geometry_msgs/tf2_geometry_msgs.h>
#endif
#if __has_include(<tf2_eigen/tf2_eigen.hpp>)
#include <tf2_eigen/tf2_eigen.hpp>
#else
#include <tf2_eigen/tf2_eigen.h>
#endif

// C++ 标准库：文件 I/O、格式化、lambda 递归
#include <fstream>
#include <iomanip>
#include <ctime>
#include <functional>

// 终端交互：方向键选择菜单 (termios + read) — 仅在直接运行时可用
#include <termios.h>
#include <unistd.h>
#include <sys/select.h>

// ============================================================================
// 模块 2: 全局常量与命名空间别名
// ============================================================================

// 全局日志标签 — 所有 RCLCPP_* 宏统一使用此 logger
static const rclcpp::Logger LOGGER = rclcpp::get_logger("mtc_grasp_rotate_advance");

// 命名空间别名 — mtc:: 代替 moveit::task_constructor::, 提升代码可读性
namespace mtc = moveit::task_constructor;

// ============================================================================
// 模块 3: MTCTaskNode 类声明
// ============================================================================
//
// 【任务目标】
//   1. 将 Panda 末端执行器从当前 "ready" 姿态移动至 y=0 位置,
//      掌心 (hand Z) 指向世界 +X 方向 (水平朝前)。
//   2. 闭合夹爪。
//   3. 循环 20 次:
//      ┌─ 爪子绕世界 X 轴笛卡尔旋转 +90° (效果≈手腕转动)
//      ├─ 停顿 1 秒
//      ├─ 爪子绕世界 X 轴回转 -90° 回到 close-hand 时刻的绝对朝向
//      ├─ 停顿 1 秒
//      ├─ 末端沿世界 +X 方向前移 1 cm
//      └─ 停顿 1 秒
//   4. 回到 "ready" 默认姿态。
//
// 【坐标系约定 (Panda hand 坐标系 → 世界坐标系)】
//   hand Z (掌心伸出方向 / 接近轴) → world +X  (前方)
//   hand Y (手背方向)              → world +Z  (上方, "手背朝上")
//   hand X (手指开合方向)          → world +Y  (水平, 左右开合)
//   翻转版本 (B): hand Y → world -Z (手背朝下, "翻肘")
//
// 【笛卡尔旋转策略 (手腕转动)】
//   通过 FixedCartesianPoses + ComputeIK 实现绕绝对世界 X 轴的笛卡尔旋转:
//     Q_target = q_rot_x(±90°) * Q_current  (左乘 = 绕世界轴)
//   掌心轴 (hand Z) 对齐世界 X, 因此旋转主轴就是世界 X,
//   IK 自然偏好只动 joint7, 效果≈手腕转动而非手肘转动。
//   停顿通过轨迹后处理 (addPausesToSolution) 在 SubTrajectory 末尾
//   追加 1s 停顿 waypoint 实现。

// 前向声明
void addPausesToSolution(mtc::SolutionBase& solution);

class MTCTaskNode
{
public:
  MTCTaskNode(const rclcpp::NodeOptions& options);
  rclcpp::node_interfaces::NodeBaseInterface::SharedPtr getNodeBaseInterface();
  void doTask();

private:
  mtc::Task createTask();   // 构建完整流水线 (核心)
  void saveTrajectoryToCSV();  // 导出规划结果到 CSV
  bool promptGenerateCSV();    // 终端交互：上下键选择是否生成 CSV
  mtc::Task task_;          // MTC 任务对象
  rclcpp::Node::SharedPtr node_;
  std::string output_dir_;  // CSV 输出目录
};

// ============================================================================
// 模块 4: 构造函数与基础方法
// ============================================================================

// 构造函数：创建名为 "mtc_grasp_rotate_advance_node" 的 ROS 2 节点
MTCTaskNode::MTCTaskNode(const rclcpp::NodeOptions& options)
  : node_{ std::make_shared<rclcpp::Node>("mtc_grasp_rotate_advance_node", options) }
{
  // automatically_declare_parameters_from_overrides 已自动声明 launch 传入的参数
  if (node_->has_parameter("trajectory_output_dir"))
    output_dir_ = node_->get_parameter("trajectory_output_dir").as_string();
  else
    output_dir_ = "/home/xiang/ws_moveit/trajectories";
  RCLCPP_INFO_STREAM(LOGGER, "Trajectory CSV output dir: " << output_dir_);
}

// 返回节点基础接口 — 多线程执行器需要此接口来调度回调
rclcpp::node_interfaces::NodeBaseInterface::SharedPtr MTCTaskNode::getNodeBaseInterface()
{
  return node_->get_node_base_interface();
}

// ============================================================================
// 模块 5: doTask() — 任务执行顶层入口
// ============================================================================
//
// MTC 任务的标准生命周期分为 4 步:
//
//   ① createTask()  → 构建流水线 (纯声明式, 不触发任何规划)
//   ② task_.init()  → 校验各阶段参数 & 初始化内部数据结构
//   ③ task_.plan(5) → 生成最多 5 个可行运动方案 (核心计算)
//   ④ task_.execute() → 将最优方案发送给机器人控制器执行
//
// 步骤 ③ 和 ④ 之间通过 publishSolution() 将结果发布到 RViz 可视化。

void MTCTaskNode::doTask()
{
  task_ = createTask();

  try { task_.init(); }
  catch (mtc::InitStageException& e)
  {
    RCLCPP_ERROR_STREAM(LOGGER, e);
    return;
  }

  if (!task_.plan(5))
  {
    RCLCPP_ERROR_STREAM(LOGGER, "Task planning failed");
    return;
  }

  // 后处理: 在每个旋转/前进动作后插入 1 秒停顿 waypoint
  addPausesToSolution(
      const_cast<mtc::SolutionBase&>(*task_.solutions().front()));

  if (promptGenerateCSV())
    saveTrajectoryToCSV();
  task_.introspection().publishSolution(*task_.solutions().front());

  auto result = task_.execute(*task_.solutions().front());
  if (result.val != moveit_msgs::msg::MoveItErrorCodes::SUCCESS)
  {
    RCLCPP_ERROR_STREAM(LOGGER, "Task execution failed");
    return;
  }

  RCLCPP_INFO(LOGGER, "Grasp-rotate-advance task completed!");
}

// ============================================================================
// 模块 6: createTask() — 构建完整流水线 (核心逻辑)
// ============================================================================
//
// 总流水线结构 (树形):
//
//   ┌────────────────────────────────────────────────────────────┐
//   │ "grasp rotate advance"  (根任务)                           │
//   │                                                            │
//   │  1. CurrentState          — 捕获当前机器人真实关节状态     │
//   │                                                            │
//   │  2. SerialContainer "gripper forward"                      │
//   │     ├─ Connect            — PipelinePlanner 自由空间运动   │
//   │     ├─ FixedCartesianPoses — 8 候选位姿 (4位置×2朝向)     │
//   │     └─ ComputeIK          — IK 求解 + 筛选可行解          │
//   │                                                            │
//   │  3. MoveTo("close")       — 夹爪闭合 (hand 运动组)        │
//   │                                                            │
//   │  4. [循环 20 次] SerialContainer "cycle_i"                 │
//   │     ├─ SerialContainer "rot90"                             │
//   │     │   ├─ Connect        — 桥接到旋转 IK 解              │
//   │     │   └─ ComputeIK      — 绕世界 X 转 +90° (笛卡尔)    │
//   │     ├─ SerialContainer "rot0"                              │
//   │     │   ├─ Connect        — 桥接到回转 IK 解              │
//   │     │   └─ ComputeIK      — 绕世界 X 转 -90° 回正        │
//   │     └─ MoveRelative(+X,1cm) — 前移 1cm (笛卡尔空间)      │
//   │     [停顿: addPausesToSolution 后处理追加 1s waypoint]     │
//   │                                                            │
//   │  5. MoveTo("ready")       — 回默认姿态 (关节空间插值)     │
//   └────────────────────────────────────────────────────────────┘
//
// 【三种规划器的分工】
//   PipelinePlanner         → 大范围自由空间运动 (gripper forward)
//   JointInterpolationPlanner → 已知关节目标 (回 ready)
//   CartesianPath           → 短距离直线运动 (1cm 前移)
//
// 【"翻肘"逻辑 (多候选 IK)】
//   gripper-forward 阶段给 8 个候选 (4 个位置 × 2 种手背朝向),
//   ComputeIK 分别求解, 自动丢弃不可行解。
//
// 【笛卡尔旋转: 为何用 IK 而非单关节】
//   目标: 爪子绕绝对世界 X 轴旋转 90° (笛卡尔结果), 而非 joint7 电机转 90°。
//   FixedCartesianPoses 生成目标位姿 Q_target = q_rot_x * Q_current,
//   ComputeIK 求解关节值。掌心轴对齐世界 X, IK 自然偏好只动 joint7,
//   效果≈手腕转动。这是笛卡尔语义: 不假设 joint7 轴永远完美对齐世界 X,
//   万一对齐有微小偏差, IK 可用其他关节补偿, 保证爪子确实绕世界 X 转了 90°。

mtc::Task MTCTaskNode::createTask()
{
  // ======================================================================
  // 6.1 任务初始化
  // ======================================================================
  mtc::Task task;
  task.stages()->setName("grasp rotate advance");  // 根任务名称
  task.loadRobotModel(node_);  // 从 ROS 参数服务器加载 URDF/SRDF

  // 定义运动组和参考坐标系名称
  const auto& arm_group_name = "panda_arm";   // 机械臂运动组 (7 DOF)
  const auto& hand_group_name = "hand";       // 手爪运动组 (夹爪开合)
  const auto& hand_frame = "panda_hand";      // 末端 TCP 参考坐标系

  // 将关键参数设为任务属性, 子阶段通过 configureInitFrom 自动继承
  task.setProperty("group", arm_group_name);
  task.setProperty("eef", hand_group_name);     // 末端执行器运动组名
  task.setProperty("ik_frame", hand_frame);    // IK 参考坐标系

  // ======================================================================
  // 6.2 Stage 1: CurrentState — 捕获当前机器人状态
  // ======================================================================
  // 所有 MTC 任务的第一个阶段必须是 CurrentState:
  //   - 读取当前关节角度 (从 /joint_states)
  //   - 读取当前规划场景 (碰撞对象、附着关系)
  //   - 作为后续所有阶段的"起点"
  //
  // 保存裸指针 current_state_ptr: FixedCartesianPoses 需要通过
  // setMonitoredStage() 声明"我依赖这个阶段先完成", 确保
  // 位姿生成使用的场景状态与机器人当前状态一致。
  mtc::Stage* current_state_ptr = nullptr;
  auto stage_current = std::make_unique<mtc::stages::CurrentState>("current state");
  current_state_ptr = stage_current.get();
  task.add(std::move(stage_current));

  // ======================================================================
  // 6.3 创建三种规划器 (求解器)
  // ======================================================================
  //   不同阶段使用不同规划器, 按需分工:

  // (a) 采样规划器: 基于 OMPL 的全局运动规划器
  //     大范围自由空间运动, 自动处理关节极限/奇异点/碰撞
  auto sampling_planner = std::make_shared<mtc::solvers::PipelinePlanner>(node_);

  // (b) 关节插值规划器: 在关节空间内线性插值
  //     已知起始和目标关节值时的平滑运动 (单关节旋转、回 ready)
  auto interpolation_planner = std::make_shared<mtc::solvers::JointInterpolationPlanner>();

  // ======================================================================
  // 6.4 固定参数 & 姿态定义
  // ======================================================================
  // (c) 笛卡尔路径规划器: 在笛卡尔空间中沿直线运动
  //     需精确控制末端轨迹的操作 (1cm 前移)
  auto cartesian_planner = std::make_shared<mtc::solvers::CartesianPath>();
  cartesian_planner->setMaxVelocityScalingFactor(0.2);       // 全速度的 20%
  cartesian_planner->setMaxAccelerationScalingFactor(0.1);   // 全加速的 10%
  cartesian_planner->setStepSize(.001);                       // 插值步长 1mm

  // ---- 姿态 A: 爪子水平朝前, 手背朝上 (正肘) ----
  //   hand Z (掌心) → world +X  ─┐
  //   hand Y (手背) → world +Z   ├─ 正交右手系
  //   hand X (手指) → world +Y  ─┘
  Eigen::Matrix3d rot_A;
  rot_A.col(0) = Eigen::Vector3d(0, 1, 0);   // X_hand in world
  rot_A.col(1) = Eigen::Vector3d(0, 0, 1);   // Y_hand in world
  rot_A.col(2) = Eigen::Vector3d(1, 0, 0);   // Z_hand in world
  Eigen::Quaterniond q_A(rot_A);

  // ---- 姿态 B: 爪子水平朝前, 手背朝下 (翻肘) ----
  //   hand Z → world +X  (掌心方向不变)
  //   hand Y → world -Z  (手背指向地面 — 对应不同的肘部配置)
  //   hand X → world -Y
  Eigen::Matrix3d rot_B;
  rot_B.col(0) = Eigen::Vector3d(0, -1, 0);
  rot_B.col(1) = Eigen::Vector3d(0, 0, -1);
  rot_B.col(2) = Eigen::Vector3d(1, 0, 0);
  Eigen::Quaterniond q_B(rot_B);

  // ======================================================================
  // 6.5 Stage 2: 爪子水平朝前 (gripper forward)
  // ======================================================================
  // 这是一个 SerialContainer (子流水线), 内部阶段按序执行:
  //   Connect  →  FixedCartesianPoses  →  ComputeIK
  //
  // Connect 阶段: 使用 PipelinePlanner 从 CurrentState 规划到
  //   ComputeIK 给出的目标关节配置。PipelinePlanner 不要求直线,
  //   在关节空间中自由搜索可行路径。
  //
  // FixedCartesianPoses 阶段: 生成 8 个候选末端位姿
  //   (4 个位置 × 2 种手背朝向 A/B), 每个都是一个 PoseStamped。
  //
  // ComputeIK 阶段: 对 8 个候选位姿逐个求解 IK,
  //   每个候选最多保留 8 个关节解, 解间最小关节距离 1.0 rad (去重)。
  //   自动丢弃 IK 无解的候选, 只保留可行的 → 至少 1 个能成功。
  {
    auto move_container = std::make_unique<mtc::SerialContainer>("gripper forward");

    // 属性继承: 从根任务 (PARENT) 复制 group / ik_frame 到子容器
    task.properties().exposeTo(move_container->properties(), { "group", "ik_frame" });
    move_container->properties().configureInitFrom(mtc::Stage::PARENT, { "group", "ik_frame" });

    // ---- Connect: 自由空间连接运动 ----
    // 参数: arm_group 使用采样规划器, 超时 5 秒
    auto connect_stage = std::make_unique<mtc::stages::Connect>(
        "connect to target",
        mtc::stages::Connect::GroupPlannerVector{ { arm_group_name, sampling_planner } });
    connect_stage->setTimeout(5.0);
    connect_stage->properties().configureInitFrom(mtc::Stage::PARENT);
    move_container->insert(std::move(connect_stage));

    // ---- FixedCartesianPoses: 多候选位姿生成 ----
    // setMonitoredStage(current_state_ptr): 声明依赖关系 —
    //   "等我监视的 CurrentState 完成后, 我再开始生成位姿"
    auto gen_pose = std::make_unique<mtc::stages::FixedCartesianPoses>("gen forward poses");
    gen_pose->setMonitoredStage(current_state_ptr);

    // 4 个候选位置 (y=0, x/z 覆盖近—远不同距离)
    const std::vector<std::pair<double, double>> positions = {
      { 0.30, 0.35 }, { 0.35, 0.40 }, { 0.40, 0.45 }, { 0.30, 0.30 },
    };

    // 嵌套循环: 4 位置 × 2 朝向 = 8 候选
    for (const auto& [x, z] : positions)
    {
      for (const auto& q : { q_A, q_B })       // A=正肘, B=翻肘
      {
        geometry_msgs::msg::PoseStamped p;
        p.header.frame_id = "world";
        p.pose.position.x = x;
        p.pose.position.y = 0.0;
        p.pose.position.z = z;
        p.pose.orientation.w = q.w();
        p.pose.orientation.x = q.x();
        p.pose.orientation.y = q.y();
        p.pose.orientation.z = q.z();
        gen_pose->addPose(p);                  // 注入候选池
      }
    }

    // ---- ComputeIK: IK 求解 + 自动筛选 ----
    // WrapperBase: 包裹 FixedCartesianPoses, 对每个子阶段输出的位姿解 IK
    // configureInitFrom(INTERFACE, {"target_pose"}):
    //   从子阶段 (FixedCartesianPoses) 的接口中读取 target_pose 属性
    auto wrapper = std::make_unique<mtc::stages::ComputeIK>("forward pose IK", std::move(gen_pose));
    wrapper->setGroup(arm_group_name);
    wrapper->setIKFrame(hand_frame);           // 将 hand_frame 移动到目标位姿
    wrapper->setMaxIKSolutions(8);             // 每候选最多保留 8 个 IK 解
    wrapper->setMinSolutionDistance(1.0);      // 解间最小关节距离 (去重/去近似)
    wrapper->properties().configureInitFrom(mtc::Stage::INTERFACE, { "target_pose" });
    move_container->insert(std::move(wrapper));

    task.add(std::move(move_container));
  }

  // ======================================================================
  // 6.6 Stage 3: 夹爪闭合
  // ======================================================================
  // MoveTo 阶段:
  //   - setGroup("hand")     → 操作手爪运动组
  //   - setGoal("close")     → 目标为 SRDF 中定义的 "close" 姿态
  //   - 使用 JointInterpolationPlanner → 夹爪电机平滑闭合
  {
    auto stage_close = std::make_unique<mtc::stages::MoveTo>("close hand", interpolation_planner);
    stage_close->setGroup(hand_group_name);
    stage_close->setGoal("close");
    task.add(std::move(stage_close));
  }

  // ======================================================================
  // 6.7 预计算旋转目标姿态 (绝对坐标系下的固定朝向)
  // ======================================================================
  // 左乘 q_rot_x: Q_target = q_rot_x(±90°) * Q_current (绕绝对世界 X 轴)
  // 掌心轴 (hand Z) 对齐世界 X, IK 自然偏好只动 joint7 ≈ 手腕转动

  Eigen::Quaterniond q_rot_x_p90(Eigen::AngleAxisd( M_PI_2, Eigen::Vector3d::UnitX()));
  Eigen::Quaterniond q_rot_x_m90(Eigen::AngleAxisd(-M_PI_2, Eigen::Vector3d::UnitX()));

  Eigen::Quaterniond q_A_rp90 = q_rot_x_p90 * q_A;   // 朝向 A 绕世界 X 转 +90° (rot90 用)
  Eigen::Quaterniond q_B_rp90 = q_rot_x_p90 * q_B;   // 朝向 B 绕世界 X 转 +90° (rot90 用)
  // rot0 直接用 q_A / q_B，无需 -90° 四元数

  // 基准位置候选 (与 gripper forward 相同)
  const std::vector<std::pair<double, double>> base_positions = {
    { 0.30, 0.35 }, { 0.35, 0.40 }, { 0.40, 0.45 }, { 0.30, 0.30 },
  };

  // ======================================================================
  // 6.8 Stage 4: 循环 20 次 — 转+90°→停1s→转回→停1s→前移1cm→停1s
  // ======================================================================
  // 每个 cycle 内部通过 FixedCartesianPoses + ComputeIK 实现笛卡尔旋转,
  // 保证旋转始终相对绝对坐标系 world X 轴:
  //   rot90: 末端绕 world X 转 ±90° (位置不变)
  //   rot0:  末端转回 close-hand 时刻的绝对朝向 (位置不变)
  //   adv:   沿 world +X 平移 1cm

  for (int i = 0; i < 20; ++i)
  {
    auto cycle = std::make_unique<mtc::SerialContainer>("cycle_" + std::to_string(i));
    task.properties().exposeTo(cycle->properties(), { "group", "ik_frame" });
    cycle->properties().configureInitFrom(mtc::Stage::PARENT, { "group", "ik_frame" });

    // ---- rot90: 笛卡尔旋转 ±90° 绕 world X ----
    {
      auto rot_container = std::make_unique<mtc::SerialContainer>("rot90");
      task.properties().exposeTo(rot_container->properties(), { "group", "ik_frame" });
      rot_container->properties().configureInitFrom(mtc::Stage::PARENT, { "group", "ik_frame" });

      // Connect: 从上游状态桥接到 rot90 的 IK 解
      auto conn = std::make_unique<mtc::stages::Connect>(
          "conn_rot90_" + std::to_string(i),
          mtc::stages::Connect::GroupPlannerVector{ { arm_group_name, sampling_planner } });
      conn->setTimeout(5.0);
      conn->properties().configureInitFrom(mtc::Stage::PARENT);
      rot_container->insert(std::move(conn));

      auto gp = std::make_unique<mtc::stages::FixedCartesianPoses>("rot90 poses");
      gp->setMonitoredStage(current_state_ptr);
      for (const auto& [bx, bz] : base_positions)
      {
        for (const auto& q : { q_A_rp90, q_B_rp90 })
        {
          geometry_msgs::msg::PoseStamped p;
          p.header.frame_id = "world";
          p.pose.position.x = bx + i * 0.01;
          p.pose.position.y = 0.0;
          p.pose.position.z = bz;
          p.pose.orientation.w = q.w();
          p.pose.orientation.x = q.x();
          p.pose.orientation.y = q.y();
          p.pose.orientation.z = q.z();
          gp->addPose(p);
        }
      }

      auto ik = std::make_unique<mtc::stages::ComputeIK>("rot90 IK", std::move(gp));
      ik->setGroup(arm_group_name);
      ik->setIKFrame(hand_frame);
      ik->setMaxIKSolutions(8);
      ik->setMinSolutionDistance(1.0);
      ik->properties().configureInitFrom(mtc::Stage::INTERFACE, { "target_pose" });
      rot_container->insert(std::move(ik));
      cycle->insert(std::move(rot_container));
    }

    // ---- rot0: 转回 close-hand 时的绝对朝向 ----
    {
      auto rot_container = std::make_unique<mtc::SerialContainer>("rot0");
      task.properties().exposeTo(rot_container->properties(), { "group", "ik_frame" });
      rot_container->properties().configureInitFrom(mtc::Stage::PARENT, { "group", "ik_frame" });

      // Connect: 从上游状态桥接到 rot0 的 IK 解
      auto conn = std::make_unique<mtc::stages::Connect>(
          "conn_rot0_" + std::to_string(i),
          mtc::stages::Connect::GroupPlannerVector{ { arm_group_name, sampling_planner } });
      conn->setTimeout(5.0);
      conn->properties().configureInitFrom(mtc::Stage::PARENT);
      rot_container->insert(std::move(conn));

      auto gp = std::make_unique<mtc::stages::FixedCartesianPoses>("rot0 poses");
      gp->setMonitoredStage(current_state_ptr);
      for (const auto& [bx, bz] : base_positions)
      {
        for (const auto& q : { q_A, q_B })
        {
          geometry_msgs::msg::PoseStamped p;
          p.header.frame_id = "world";
          p.pose.position.x = bx + i * 0.01;
          p.pose.position.y = 0.0;
          p.pose.position.z = bz;
          p.pose.orientation.w = q.w();
          p.pose.orientation.x = q.x();
          p.pose.orientation.y = q.y();
          p.pose.orientation.z = q.z();
          gp->addPose(p);
        }
      }

      auto ik = std::make_unique<mtc::stages::ComputeIK>("rot0 IK", std::move(gp));
      ik->setGroup(arm_group_name);
      ik->setIKFrame(hand_frame);
      ik->setMaxIKSolutions(8);
      ik->setMinSolutionDistance(1.0);
      ik->properties().configureInitFrom(mtc::Stage::INTERFACE, { "target_pose" });
      rot_container->insert(std::move(ik));
      cycle->insert(std::move(rot_container));
    }

    // ---- advance: 前移 1cm 沿 world +X ----
    {
      auto s = std::make_unique<mtc::stages::MoveRelative>(
          "adv_" + std::to_string(i), cartesian_planner);
      s->properties().configureInitFrom(mtc::Stage::PARENT, { "group" });
      s->setIKFrame(hand_frame);
      s->setMinMaxDistance(0.01, 0.01);
      geometry_msgs::msg::Vector3Stamped vec;
      vec.header.frame_id = "world";
      vec.vector.x = 1.0;
      s->setDirection(vec);
      cycle->insert(std::move(s));
    }

    task.add(std::move(cycle));
  }

  // ======================================================================
  // 6.9 Stage 5: 回到默认姿态
  // ======================================================================
  {
    auto s = std::make_unique<mtc::stages::MoveTo>("return ready", interpolation_planner);
    s->properties().configureInitFrom(mtc::Stage::PARENT, { "group" });
    s->setGroup(arm_group_name);
    s->setGoal("ready");
    task.add(std::move(s));
  }

  return task;  // 返回构建完成的任务对象
}

// ============================================================================
// 模块 7: promptGenerateCSV() — 是否生成 CSV (参数优先, 终端回退)
// ============================================================================
//
// 优先级:
//   1. ROS 参数 generate_csv (bool, 默认 true) — 适配 ros2 launch
//   2. 若终端 stdin 可用, 弹出 ↑↓ 选择菜单 — 适配直接 ./run 运行
//
// 返回: true = 生成 CSV, false = 仅在 RViz 中运行

bool MTCTaskNode::promptGenerateCSV()
{
  // ---- 方式 1: ROS 参数 (ros2 launch 时使用) ----
  if (node_->has_parameter("generate_csv"))
  {
    bool val = node_->get_parameter("generate_csv").as_bool();
    RCLCPP_INFO_STREAM(LOGGER, "generate_csv param = " << (val ? "YES" : "NO"));
    if (!val)
      RCLCPP_INFO(LOGGER, "Skipping CSV export (generate_csv=false)");
    return val;
  }

  // ---- 方式 2: 终端交互菜单 (直接 ./run 时使用) ----
  struct termios old_tio, new_tio;
  if (tcgetattr(STDIN_FILENO, &old_tio) != 0)
  {
    // stdin 不可用 (管道/重定向) → 默认生成 CSV
    RCLCPP_INFO(LOGGER, "stdin unavailable, defaulting to generate CSV");
    return true;
  }

  new_tio = old_tio;
  new_tio.c_lflag &= ~(ICANON | ECHO);
  tcsetattr(STDIN_FILENO, TCSANOW, &new_tio);

  int selected = 0;
  const char* options[] = { " [Yes]  Generate trajectory CSV files ",
                            " [No]   Run in RViz only (skip CSV)   " };

  auto draw_menu = [&]() {
    std::cout << "\033[H\033[J"
              << "\n  ╔══════════════════════════════════════════╗\n"
              << "  ║  Generate trajectory CSV files?          ║\n"
              << "  ╚══════════════════════════════════════════╝\n\n";
    for (int i = 0; i < 2; ++i)
    {
      if (i == selected)
        std::cout << "\033[7m" << options[i] << "\033[0m\n";
      else
        std::cout << options[i] << "\n";
    }
    std::cout << "\n  \342\206\225\357\270\216 select, Enter confirm, y/n shortcut\n" << std::flush;
  };

  draw_menu();

  while (true)
  {
    char c;
    if (read(STDIN_FILENO, &c, 1) <= 0) break;
    if (c == '\033')
    {
      char seq[2];
      if (read(STDIN_FILENO, &seq[0], 1) <= 0) break;
      if (read(STDIN_FILENO, &seq[1], 1) <= 0) break;
      if (seq[0] == '[')
      {
        if (seq[1] == 'A')      selected = 0;
        else if (seq[1] == 'B') selected = 1;
      }
    }
    else if (c == '\n' || c == '\r') break;
    else if (c == 'y' || c == 'Y')   { selected = 0; break; }
    else if (c == 'n' || c == 'N')   { selected = 1; break; }
    draw_menu();
  }

  tcsetattr(STDIN_FILENO, TCSANOW, &old_tio);
  std::cout << "\n" << (selected == 0 ? ">>> Generating CSV files..." : ">>> Skipping CSV, RViz only.")
            << "\n\n" << std::flush;

  return (selected == 0);
}

// ============================================================================
// 模块 8: saveTrajectoryToCSV() — 导出规划结果到 CSV
// ============================================================================
//
// 从 MTC 的最优解中提取所有子轨迹 (SubTrajectory) 的 waypoints,
// 生成两个 CSV 文件:
//
//   1. <output_dir>/<timestamp>_joint_trajectory.csv
//      关节轨迹: 每行 = 时间(秒) + joint1~joint7 + 阶段名称
//      → 供 libfranka 驱动节点解析真实机械臂运动
//
//   2. <output_dir>/<timestamp>_gripper_actions.csv
//      夹爪动作: 每行 = 时间(秒) + 动作类型(open/close) + 阶段名称
//      → 供 libfranka 驱动节点控制夹爪开合时序

void MTCTaskNode::saveTrajectoryToCSV()
{
  if (task_.solutions().empty())
  {
    RCLCPP_ERROR_STREAM(LOGGER, "No solutions to export");
    return;
  }

  // 生成时间戳文件名
  auto t = std::time(nullptr);
  auto tm = *std::localtime(&t);
  std::ostringstream ts;
  ts << std::put_time(&tm, "%Y%m%d_%H%M%S");
  std::string timestamp = ts.str();

  std::string joint_file = output_dir_ + "/" + timestamp + "_joint_trajectory.csv";
  std::string gripper_file = output_dir_ + "/" + timestamp + "_gripper_actions.csv";

  std::ofstream jf(joint_file);
  std::ofstream gf(gripper_file);
  if (!jf.is_open() || !gf.is_open())
  {
    RCLCPP_ERROR_STREAM(LOGGER, "Cannot open CSV output files in " << output_dir_);
    return;
  }

  // CSV 表头
  jf << "time_from_start_s,joint1,joint2,joint3,joint4,joint5,joint6,joint7,stage\n";
  gf << "time_from_start_s,action,stage\n";

  // 递归遍历解树，提取所有 SubTrajectory
  const auto* seq = dynamic_cast<const mtc::SolutionSequence*>(task_.solutions().front().get());
  if (!seq)
  {
    RCLCPP_ERROR_STREAM(LOGGER, "Top-level solution is not a SolutionSequence");
    return;
  }

  double cumulative_time = 0.0;

  // lambda 递归提取 sub-trajectories
  std::function<void(const mtc::SolutionBase*)> extract =
    [&](const mtc::SolutionBase* sol) {
      // 是 SubTrajectory → 提取 waypoints
      if (const auto* sub = dynamic_cast<const mtc::SubTrajectory*>(sol))
      {
        auto* traj = sub->trajectory().get();
        if (!traj || traj->getWayPointCount() == 0)
          return;

        std::string stage_name = sol->creator() ? sol->creator()->name() : "unknown";

        for (size_t wp = 0; wp < traj->getWayPointCount(); ++wp)
        {
          const auto& state = traj->getWayPoint(wp);
          double dt = (wp == 0) ? 0.0 : traj->getWayPointDurationFromPrevious(wp);
          cumulative_time += dt;

          jf << std::fixed << std::setprecision(4) << cumulative_time;
          auto* jmg = traj->getRobotModel()->getJointModelGroup("panda_arm");
          if (jmg)
          {
            std::vector<double> arm_vals;
            state.copyJointGroupPositions(jmg, arm_vals);
            for (double v : arm_vals)
              jf << "," << std::fixed << std::setprecision(6) << v;
          }
          jf << "," << stage_name << "\n";
        }

        // 夹爪动作检测
        std::string action;
        if (stage_name.find("close") != std::string::npos)
          action = "close";
        else if (stage_name.find("open") != std::string::npos)
          action = "open";

        if (!action.empty())
        {
          gf << std::fixed << std::setprecision(4) << cumulative_time
             << "," << action << "," << stage_name << "\n";
        }
      }
      // 是 SolutionSequence → 递归处理子解
      else if (const auto* inner = dynamic_cast<const mtc::SolutionSequence*>(sol))
      {
        for (const auto& child : inner->solutions())
          extract(child);
      }
    };

  extract(seq);

  jf.close();
  gf.close();

  RCLCPP_INFO_STREAM(LOGGER, "Joint trajectory saved: " << joint_file);
  RCLCPP_INFO_STREAM(LOGGER, "Gripper actions saved:    " << gripper_file);
}

// ============================================================================
// 模块 8.5: addPausesToSolution() — 在解的轨迹中插入 1 秒停顿点
// ============================================================================
//
// MTC 框架没有原生的 "Wait" 阶段, 因此通过后处理方式:
//   递归遍历解树, 找到所有由 rot90 / rot0 / advance 阶段产生的
//   SubTrajectory, 在其末尾追加一个停顿 waypoint (dt=1.0s, 关节值不变)。
//
// 停顿插入点 (每个 cycle):
//   rot90 IK 后 → 机器人在旋转后的位置停顿 1s
//   rot0  IK 后 → 机器人在转回后的位置停顿 1s
//   adv_i    后 → 机器人在前进后的位置停顿 1s

void addPausesToSolution(mtc::SolutionBase& solution)
{
  std::function<void(mtc::SolutionBase*)> process = [&](mtc::SolutionBase* sol) {
    if (auto* sub = dynamic_cast<mtc::SubTrajectory*>(sol))
    {
      if (!sub->creator()) return;
      const std::string& name = sub->creator()->name();

      // only append a 1s wait waypoint after rot90 IK / rot0 IK / advance stages
      if (name.find("rot90 IK") != std::string::npos ||
          name.find("rot0 IK")  != std::string::npos ||
          name.find("adv_")     != std::string::npos)
      {
        auto* traj = const_cast<robot_trajectory::RobotTrajectory*>(
            sub->trajectory().get());
        if (traj && traj->getWayPointCount() > 0)
        {
          const auto& last_state = traj->getLastWayPoint();
          traj->addSuffixWayPoint(last_state, 1.0);  // same joint values, 1s later
        }
      }
    }
    else if (auto* seq = dynamic_cast<mtc::SolutionSequence*>(sol))
    {
      for (const auto& child : seq->solutions())
        process(const_cast<mtc::SolutionBase*>(child));
    }
  };

  process(&solution);
}

// ============================================================================
// 模块 9: main() — 程序入口
// ============================================================================
//
// main() 的标准结构:
//   ① rclcpp::init()         → ROS 2 初始化
//   ② 配置 NodeOptions       → 允许从参数文件覆盖参数
//   ③ 创建 MTCTaskNode       → 包含节点和任务
//   ④ 启动多线程执行器       → MTC 需要同时处理 MoveIt 服务调用、
//                              TF 监听等异步操作
//   ⑤ doTask()               → 构建 → 初始化 → 规划 → 执行
//   ⑥ 清理退出

int main(int argc, char** argv)
{
  // ---- ① ROS 2 初始化 ----
  rclcpp::init(argc, argv);

  // ---- ② 配置节点选项: 自动从 YAML 参数覆盖文件声明参数 ----
  rclcpp::NodeOptions options;
  options.automatically_declare_parameters_from_overrides(true);

  // ---- ③ 创建 MTC 任务节点 ----
  auto mtc_task_node = std::make_shared<MTCTaskNode>(options);

  // ---- ④ 启动多线程执行器 ----
  // MTC 任务执行期间需要同时处理多个异步操作
  // (MoveIt 服务调用、TF 坐标变换监听等), 多线程执行器并行处理。
  rclcpp::executors::MultiThreadedExecutor executor;
  auto spin_thread = std::make_unique<std::thread>([&executor, &mtc_task_node]() {
    executor.add_node(mtc_task_node->getNodeBaseInterface());
    executor.spin();                                           // 事件循环 (阻塞)
    executor.remove_node(mtc_task_node->getNodeBaseInterface());
  });

  // ---- ⑤ 执行任务 ----
  mtc_task_node->doTask();

  // ---- ⑥ 清理 ----
  spin_thread->join();
  rclcpp::shutdown();
  return 0;
}
