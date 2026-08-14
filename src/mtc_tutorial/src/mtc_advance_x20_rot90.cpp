// ============================================================================
// 模块 1: 头文件包含
// ============================================================================
// ROS 2 核心库：节点、日志、多线程执行器
#include <rclcpp/rclcpp.hpp>

// MoveIt Task Constructor (MTC) 核心组件
#include <moveit/task_constructor/task.h>
#include <moveit/task_constructor/solvers.h>
#include <moveit/task_constructor/stages.h>

// MoveIt 机器人模型和状态
#include <moveit/robot_model/robot_model.h>
#include <moveit/robot_state/robot_state.h>

// 轨迹数据结构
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

// C++ 标准库
#include <fstream>
#include <iomanip>
#include <ctime>
#include <functional>
#include <thread>
#include <chrono>

// 终端交互
#include <termios.h>
#include <unistd.h>
#include <sys/select.h>

// ============================================================================
// 模块 2: 全局常量与命名空间别名
// ============================================================================

static const rclcpp::Logger LOGGER = rclcpp::get_logger("mtc_advance_x20_rot90");

namespace mtc = moveit::task_constructor;

// ============================================================================
// 模块 3: MTCTaskNode 类声明
// ============================================================================
//
// 【任务目标】
//   1. 将 Panda 末端执行器从当前 "ready" 姿态移动至 y=0 位置,
//      掌心 (hand Z) 指向世界 +X 方向 (水平朝前)。
//   2. 张开夹爪, 等待 5s, 闭合夹爪完成抓取 (grasp), 等待 3s。
//   3. joint7 绕掌心轴 (世界 X) 旋转 90°, 切换 gripper 水平姿态,
//      然后保持新姿态沿世界 +X 方向直线行进 20cm (20步×1cm)。
//   4. 到达终点后等待 2s, 张开夹爪 (松开), 等待 3s, 回到 "ready"。
//
// 【坐标系约定 (Panda hand 坐标系 → 世界坐标系)】
//   hand Z (掌心伸出方向) → world +X  (前方)
//   hand Y (手背方向)     → world +Z  (上方)
//   hand X (手指开合方向) → world +Y  (水平)

class MTCTaskNode
{
public:
  MTCTaskNode(const rclcpp::NodeOptions& options);
  rclcpp::node_interfaces::NodeBaseInterface::SharedPtr getNodeBaseInterface();
  void doTask();

private:
  // 分阶段构建任务
  mtc::Task createPhase1();   // CurrentState → gripper forward → open hand
  mtc::Task createPhase2();   // CurrentState → close hand (grasp)
  mtc::Task createPhase3();   // CurrentState → rotate joint7 90° → 20×1cm advance
  mtc::Task createPhase4();   // CurrentState → open hand (release)
  mtc::Task createPhase5();   // CurrentState → return ready

  // 通用: 初始化 → 规划 → 执行
  bool planAndExecute(mtc::Task& task);

  // 初始化共享组件 (规划器 + 姿态), 只在首次调用时执行
  void initSharedComponents(mtc::Task& task);

  // CSV 数据收集
  void collectTrajectoryData(mtc::Task& task);
  void addGripperActionRow(const std::string& action, const std::string& stage);
  void writeCSVFiles();
  bool promptGenerateCSV();

  rclcpp::Node::SharedPtr node_;
  std::string output_dir_;

  // 规划器 (在 initSharedComponents 中初始化, 各阶段共享)
  moveit::core::RobotModelConstPtr robot_model_ptr_;   // 只加载一次, 所有 Phase 共享
  moveit::task_constructor::Stage* current_state_ptr_;
  std::shared_ptr<moveit::task_constructor::solvers::PipelinePlanner> sampling_planner_;
  std::shared_ptr<moveit::task_constructor::solvers::JointInterpolationPlanner> interpolation_planner_;
  std::shared_ptr<moveit::task_constructor::solvers::CartesianPath> cartesian_planner_;
  Eigen::Quaterniond q_A_;
  Eigen::Quaterniond q_B_;
  Eigen::Quaterniond q_A_rot90_;   // q_A 绕世界 X 转 90°
  Eigen::Quaterniond q_B_rot90_;   // q_B 绕世界 X 转 90°

  // CSV 累积缓冲区
  double cumulative_time_ = 0.0;
  std::ostringstream joint_buf_;
  std::ostringstream gripper_buf_;
  bool csv_enabled_ = false;

  // 固定常量
  const std::string arm_group_name_ = "panda_arm";
  const std::string hand_group_name_ = "hand";
  const std::string hand_frame_ = "panda_hand";
};

// ============================================================================
// 模块 4: 构造函数与基础方法
// ============================================================================

MTCTaskNode::MTCTaskNode(const rclcpp::NodeOptions& options)
  : node_{ std::make_shared<rclcpp::Node>("mtc_advance_x20_rot90_node", options) }
{
  if (node_->has_parameter("trajectory_output_dir"))
    output_dir_ = node_->get_parameter("trajectory_output_dir").as_string();
  else
    output_dir_ = "/home/xiang/ws_moveit/trajectories";
  RCLCPP_INFO_STREAM(LOGGER, "Trajectory CSV output dir: " << output_dir_);
}

rclcpp::node_interfaces::NodeBaseInterface::SharedPtr MTCTaskNode::getNodeBaseInterface()
{
  return node_->get_node_base_interface();
}

// ============================================================================
// 模块 5: doTask() — 5 阶段执行, 阶段之间 sleep 实现等待
// ============================================================================
//
//   Phase 1: CurrentState → gripper forward → open hand     → sleep(5s)
//   Phase 2: CurrentState → close hand (grasp)               → sleep(3s)
//   Phase 3: CurrentState → rotate joint7 90° → 20×1cm adv   → sleep(2s)
//   Phase 4: CurrentState → open hand (release)              → sleep(3s)
//   Phase 5: CurrentState → return ready
//
//   每个 Phase 独立 plan + execute, 阶段间 sleep 保证真正停顿。

void MTCTaskNode::doTask()
{
  csv_enabled_ = promptGenerateCSV();

  // ===== Phase 1: 到达抓取位置 + 张开爪子 =====
  RCLCPP_INFO(LOGGER, "=== Phase 1: move to grasp pose, open hand ===");
  {
    auto task = createPhase1();
    if (!planAndExecute(task)) return;
  }
  if (csv_enabled_) addGripperActionRow("open", "open hand");
  RCLCPP_INFO(LOGGER, "Waiting 5 seconds before grasping...");
  std::this_thread::sleep_for(std::chrono::seconds(5));
  cumulative_time_ += 5.0;

  // ===== Phase 2: 闭合爪子完成抓取 =====
  RCLCPP_INFO(LOGGER, "=== Phase 2: close hand (grasp) ===");
  {
    auto task = createPhase2();
    if (!planAndExecute(task)) return;
  }
  if (csv_enabled_) addGripperActionRow("close", "close hand grasp");
  RCLCPP_INFO(LOGGER, "Waiting 3 seconds after grasping...");
  std::this_thread::sleep_for(std::chrono::seconds(3));
  cumulative_time_ += 3.0;

  // ===== Phase 3: 旋转 joint7 90° + 沿 X 轴前进 20cm =====
  RCLCPP_INFO(LOGGER, "=== Phase 3: rotate joint7 90deg + advance 20cm ===");
  {
    auto task = createPhase3();
    if (!planAndExecute(task)) return;
  }
  RCLCPP_INFO(LOGGER, "Waiting 2 seconds at destination...");
  std::this_thread::sleep_for(std::chrono::seconds(2));
  cumulative_time_ += 2.0;

  // ===== Phase 4: 张开爪子 =====
  RCLCPP_INFO(LOGGER, "=== Phase 4: open hand (release) ===");
  {
    auto task = createPhase4();
    if (!planAndExecute(task)) return;
  }
  if (csv_enabled_) addGripperActionRow("open", "open hand release");
  RCLCPP_INFO(LOGGER, "Waiting 3 seconds after opening hand...");
  std::this_thread::sleep_for(std::chrono::seconds(3));
  cumulative_time_ += 3.0;

  // ===== Phase 5: 回默认姿态 =====
  RCLCPP_INFO(LOGGER, "=== Phase 5: return ready ===");
  {
    auto task = createPhase5();
    if (!planAndExecute(task)) return;
  }

  if (csv_enabled_)
    writeCSVFiles();

  RCLCPP_INFO(LOGGER, "Advance X 20cm with rot90 task completed!");
}

// ============================================================================
// 模块 5.5: planAndExecute() — 通用的 init → plan → execute 流程
// ============================================================================

bool MTCTaskNode::planAndExecute(mtc::Task& task)
{
  try { task.init(); }
  catch (mtc::InitStageException& e)
  {
    RCLCPP_ERROR_STREAM(LOGGER, e);
    return false;
  }

  if (!task.plan(5))
  {
    RCLCPP_ERROR_STREAM(LOGGER, "Task planning failed");
    return false;
  }

  if (csv_enabled_)
    collectTrajectoryData(task);
  task.introspection().publishSolution(*task.solutions().front());

  auto result = task.execute(*task.solutions().front());
  if (result.val != moveit_msgs::msg::MoveItErrorCodes::SUCCESS)
  {
    RCLCPP_ERROR_STREAM(LOGGER, "Task execution failed");
    return false;
  }

  return true;
}

// ============================================================================
// 模块 6.1: 初始化共享组件 (规划器 + 基础姿态 + 旋转90°姿态)
// ============================================================================

void MTCTaskNode::initSharedComponents(mtc::Task& task)
{
  static bool initialized = false;
  if (!initialized)
  {
    // Phase 1 的 task 已经 loadRobotModel, 从此提取共享 model
    robot_model_ptr_ = task.getRobotModel();

    sampling_planner_ = std::make_shared<mtc::solvers::PipelinePlanner>(node_);
    sampling_planner_->init(robot_model_ptr_);

    interpolation_planner_ = std::make_shared<mtc::solvers::JointInterpolationPlanner>();
    interpolation_planner_->init(robot_model_ptr_);

    cartesian_planner_ = std::make_shared<mtc::solvers::CartesianPath>();
    cartesian_planner_->setMaxVelocityScalingFactor(0.2);
    cartesian_planner_->setMaxAccelerationScalingFactor(0.1);
    cartesian_planner_->setStepSize(.001);
    cartesian_planner_->init(robot_model_ptr_);

    // ---- 姿态 A ----
    Eigen::Matrix3d rot_A;
    rot_A.col(0) = Eigen::Vector3d(0, 1, 0);
    rot_A.col(1) = Eigen::Vector3d(0, 0, 1);
    rot_A.col(2) = Eigen::Vector3d(1, 0, 0);
    q_A_ = Eigen::Quaterniond(rot_A);

    // ---- 姿态 B (翻肘) ----
    Eigen::Matrix3d rot_B;
    rot_B.col(0) = Eigen::Vector3d(0, -1, 0);
    rot_B.col(1) = Eigen::Vector3d(0, 0, -1);
    rot_B.col(2) = Eigen::Vector3d(1, 0, 0);
    q_B_ = Eigen::Quaterniond(rot_B);

    // ---- 绕世界 X 转 90° (左乘) ----
    Eigen::Quaterniond q_rot_x_90(
        Eigen::AngleAxisd(M_PI_2, Eigen::Vector3d::UnitX()));
    q_A_rot90_ = q_rot_x_90 * q_A_;
    q_B_rot90_ = q_rot_x_90 * q_B_;

    initialized = true;
  }
  else
  {
    // 后续 Phase 用共享 model (不用 loadRobotModel, 避免多份 model 不匹配)
    task.setRobotModel(robot_model_ptr_);
  }

  task.setProperty("group", arm_group_name_);
  task.setProperty("eef", hand_group_name_);
  task.setProperty("ik_frame", hand_frame_);
}

// ============================================================================
// 模块 6.2: createPhase1() — CurrentState → gripper forward → open hand
// ============================================================================

mtc::Task MTCTaskNode::createPhase1()
{
  mtc::Task task;
  task.stages()->setName("phase1_grasp_pose");
  task.loadRobotModel(node_);       // Phase 1 加载 model, initSharedComponents 提取共享
  initSharedComponents(task);

  // Stage 1: CurrentState
  mtc::Stage* current_state_ptr = nullptr;
  {
    auto s = std::make_unique<mtc::stages::CurrentState>("current state");
    current_state_ptr = s.get();
    task.add(std::move(s));
  }

  // Stage 2: gripper forward
  {
    auto container = std::make_unique<mtc::SerialContainer>("gripper forward");
    task.properties().exposeTo(container->properties(), { "group", "ik_frame" });
    container->properties().configureInitFrom(mtc::Stage::PARENT, { "group", "ik_frame" });

    auto conn = std::make_unique<mtc::stages::Connect>(
        "connect to target",
        mtc::stages::Connect::GroupPlannerVector{ { arm_group_name_, sampling_planner_ } });
    conn->setTimeout(5.0);
    conn->properties().configureInitFrom(mtc::Stage::PARENT);
    container->insert(std::move(conn));

    auto gp = std::make_unique<mtc::stages::FixedCartesianPoses>("gen forward poses");
    gp->setMonitoredStage(current_state_ptr);

    const std::vector<std::pair<double, double>> positions = {
      { 0.30, 0.35 }, { 0.35, 0.40 }, { 0.40, 0.45 }, { 0.30, 0.30 },
    };
    for (const auto& [x, z] : positions)
    {
      for (const auto& q : { q_A_, q_B_ })
      {
        geometry_msgs::msg::PoseStamped p;
        p.header.frame_id = "world";
        p.pose.position.x = x;  p.pose.position.y = 0.0;  p.pose.position.z = z;
        p.pose.orientation.w = q.w();  p.pose.orientation.x = q.x();
        p.pose.orientation.y = q.y();  p.pose.orientation.z = q.z();
        gp->addPose(p);
      }
    }

    auto ik = std::make_unique<mtc::stages::ComputeIK>("forward pose IK", std::move(gp));
    ik->setGroup(arm_group_name_);
    ik->setIKFrame(hand_frame_);
    ik->setMaxIKSolutions(8);
    ik->setMinSolutionDistance(1.0);
    ik->properties().configureInitFrom(mtc::Stage::INTERFACE, { "target_pose" });
    container->insert(std::move(ik));
    task.add(std::move(container));
  }

  // Stage 3: open hand
  {
    auto s = std::make_unique<mtc::stages::MoveTo>("open hand", interpolation_planner_);
    s->setGroup(hand_group_name_);
    s->setGoal("open");
    task.add(std::move(s));
  }

  return task;
}

// ============================================================================
// 模块 6.3: createPhase2() — CurrentState → close hand (grasp)
// ============================================================================

mtc::Task MTCTaskNode::createPhase2()
{
  mtc::Task task;
  task.stages()->setName("phase2_grasp");
  initSharedComponents(task);

  task.add(std::make_unique<mtc::stages::CurrentState>("current state"));

  {
    auto s = std::make_unique<mtc::stages::MoveTo>("close hand grasp", interpolation_planner_);
    s->setGroup(hand_group_name_);
    s->setGoal("close");
    task.add(std::move(s));
  }

  return task;
}

// ============================================================================
// 模块 6.4: createPhase3() — CurrentState → rotate joint7 90° → 20×1cm advance
// ============================================================================
//
// 旋转: FixedCartesianPoses + ComputeIK 实现绕绝对世界 X 轴旋转 90°.
//   Q_target = q_rot_x_90 * Q_current (左乘 = 绕世界 X 轴)
//   掌心轴 (hand Z) ≡ 世界 X, IK 自然偏好只动 joint7 ≈ 手腕转动.
//   旋转完成后 gripper 手指开合方向从世界 Y (水平) 变为世界 Z (垂直),
//   此后以该新姿态沿 X 固定前进.
//
// 位置候选: 与 gripper forward 相同的 4 个候选位置.
//   旋转前后位置不变 (原地旋转), 因此候选位置覆盖抓取阶段可达位置.

mtc::Task MTCTaskNode::createPhase3()
{
  mtc::Task task;
  task.stages()->setName("phase3_rot90_advance");
  initSharedComponents(task);

  // Stage 1: CurrentState
  mtc::Stage* current_state_ptr = nullptr;
  {
    auto s = std::make_unique<mtc::stages::CurrentState>("current state");
    current_state_ptr = s.get();
    task.add(std::move(s));
  }

  // ---- Stage 2: rotate joint7 90° (wrist rotation) ----
  {
    auto rot_container = std::make_unique<mtc::SerialContainer>("rotate wrist 90");
    task.properties().exposeTo(rot_container->properties(), { "group", "ik_frame" });
    rot_container->properties().configureInitFrom(mtc::Stage::PARENT, { "group", "ik_frame" });

    // Connect: 从 CurrentState 桥接到旋转 IK 解
    auto conn = std::make_unique<mtc::stages::Connect>(
        "connect to rot90",
        mtc::stages::Connect::GroupPlannerVector{ { arm_group_name_, sampling_planner_ } });
    conn->setTimeout(5.0);
    conn->properties().configureInitFrom(mtc::Stage::PARENT);
    rot_container->insert(std::move(conn));

    // FixedCartesianPoses: 原地绕世界 X 转 90°
    auto gp = std::make_unique<mtc::stages::FixedCartesianPoses>("rot90 poses");
    gp->setMonitoredStage(current_state_ptr);

    const std::vector<std::pair<double, double>> positions = {
      { 0.30, 0.35 }, { 0.35, 0.40 }, { 0.40, 0.45 }, { 0.30, 0.30 },
    };
    for (const auto& [x, z] : positions)
    {
      for (const auto& q : { q_A_rot90_, q_B_rot90_ })
      {
        geometry_msgs::msg::PoseStamped p;
        p.header.frame_id = "world";
        p.pose.position.x = x;  p.pose.position.y = 0.0;  p.pose.position.z = z;
        p.pose.orientation.w = q.w();  p.pose.orientation.x = q.x();
        p.pose.orientation.y = q.y();  p.pose.orientation.z = q.z();
        gp->addPose(p);
      }
    }

    auto ik = std::make_unique<mtc::stages::ComputeIK>("rot90 IK", std::move(gp));
    ik->setGroup(arm_group_name_);
    ik->setIKFrame(hand_frame_);
    ik->setMaxIKSolutions(8);
    ik->setMinSolutionDistance(1.0);
    ik->properties().configureInitFrom(mtc::Stage::INTERFACE, { "target_pose" });
    rot_container->insert(std::move(ik));
    task.add(std::move(rot_container));
  }

  // ---- Stage 3: 20 步 × 1cm 沿 +X 前进 (保持旋转后姿态) ----
  for (int i = 0; i < 20; ++i)
  {
    auto s = std::make_unique<mtc::stages::MoveRelative>(
        "adv_" + std::to_string(i), cartesian_planner_);
    s->properties().configureInitFrom(mtc::Stage::PARENT, { "group" });
    s->setIKFrame(hand_frame_);
    s->setMinMaxDistance(0.01, 0.01);

    geometry_msgs::msg::Vector3Stamped vec;
    vec.header.frame_id = "world";
    vec.vector.x = 1.0;
    s->setDirection(vec);

    task.add(std::move(s));
  }

  return task;
}

// ============================================================================
// 模块 6.5: createPhase4() — CurrentState → open hand (release)
// ============================================================================

mtc::Task MTCTaskNode::createPhase4()
{
  mtc::Task task;
  task.stages()->setName("phase4_release");
  initSharedComponents(task);

  task.add(std::make_unique<mtc::stages::CurrentState>("current state"));

  {
    auto s = std::make_unique<mtc::stages::MoveTo>("open hand release", interpolation_planner_);
    s->setGroup(hand_group_name_);
    s->setGoal("open");
    task.add(std::move(s));
  }

  return task;
}

// ============================================================================
// 模块 6.6: createPhase5() — CurrentState → return ready
// ============================================================================

mtc::Task MTCTaskNode::createPhase5()
{
  mtc::Task task;
  task.stages()->setName("phase5_return");
  initSharedComponents(task);

  task.add(std::make_unique<mtc::stages::CurrentState>("current state"));

  {
    auto s = std::make_unique<mtc::stages::MoveTo>("return ready", interpolation_planner_);
    s->properties().configureInitFrom(mtc::Stage::PARENT, { "group" });
    s->setGroup(arm_group_name_);
    s->setGoal("ready");
    task.add(std::move(s));
  }

  return task;
}

// ============================================================================
// 模块 7: promptGenerateCSV() — 是否生成 CSV
// ============================================================================

bool MTCTaskNode::promptGenerateCSV()
{
  if (node_->has_parameter("generate_csv"))
  {
    bool val = node_->get_parameter("generate_csv").as_bool();
    RCLCPP_INFO_STREAM(LOGGER, "generate_csv param = " << (val ? "YES" : "NO"));
    if (!val)
      RCLCPP_INFO(LOGGER, "Skipping CSV export (generate_csv=false)");
    return val;
  }

  struct termios old_tio, new_tio;
  if (tcgetattr(STDIN_FILENO, &old_tio) != 0)
  {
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
              << "\n  ==========================================\n"
              << "  Generate trajectory CSV files?\n"
              << "  ==========================================\n\n";
    for (int i = 0; i < 2; ++i)
    {
      if (i == selected)
        std::cout << "\033[7m" << options[i] << "\033[0m\n";
      else
        std::cout << options[i] << "\n";
    }
    std::cout << "\n  select, Enter confirm, y/n shortcut\n" << std::flush;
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
// 模块 8.1: collectTrajectoryData() — 从 Task 解中提取轨迹追加到内存缓冲区
// ============================================================================

void MTCTaskNode::collectTrajectoryData(mtc::Task& task)
{
  if (task.solutions().empty()) return;

  const auto* seq = dynamic_cast<const mtc::SolutionSequence*>(task.solutions().front().get());
  if (!seq) return;

  double phase_time = 0.0;

  std::function<void(const mtc::SolutionBase*)> extract =
    [&](const mtc::SolutionBase* sol) {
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
          phase_time += dt;

          joint_buf_ << std::fixed << std::setprecision(4) << (cumulative_time_ + phase_time);
          auto* jmg = traj->getRobotModel()->getJointModelGroup("panda_arm");
          if (jmg)
          {
            std::vector<double> arm_vals;
            state.copyJointGroupPositions(jmg, arm_vals);
            for (double v : arm_vals)
              joint_buf_ << "," << std::fixed << std::setprecision(6) << v;
          }
          joint_buf_ << "," << stage_name << "\n";
        }
      }
      else if (const auto* inner = dynamic_cast<const mtc::SolutionSequence*>(sol))
      {
        for (const auto& child : inner->solutions())
          extract(child);
      }
    };

  extract(seq);

  cumulative_time_ += phase_time;
}

// ============================================================================
// 模块 8.2: addGripperActionRow() — 追加夹爪动作行到 gripper 缓冲区
// ============================================================================

void MTCTaskNode::addGripperActionRow(const std::string& action, const std::string& stage)
{
  gripper_buf_ << std::fixed << std::setprecision(4) << cumulative_time_
               << "," << action << "," << stage << "\n";
}

// ============================================================================
// 模块 8.3: writeCSVFiles() — 将内存缓冲区写入 2 个 CSV 文件
// ============================================================================

void MTCTaskNode::writeCSVFiles()
{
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

  jf << "time_from_start_s,joint1,joint2,joint3,joint4,joint5,joint6,joint7,stage\n";
  jf << joint_buf_.str();

  gf << "time_from_start_s,action,stage\n";
  gf << gripper_buf_.str();

  jf.close();
  gf.close();

  RCLCPP_INFO_STREAM(LOGGER, "Joint trajectory saved: " << joint_file);
  RCLCPP_INFO_STREAM(LOGGER, "Gripper actions saved:    " << gripper_file);
}

// ============================================================================
// 模块 9: main() — 程序入口
// ============================================================================

int main(int argc, char** argv)
{
  rclcpp::init(argc, argv);

  rclcpp::NodeOptions options;
  options.automatically_declare_parameters_from_overrides(true);

  auto mtc_task_node = std::make_shared<MTCTaskNode>(options);

  rclcpp::executors::MultiThreadedExecutor executor;
  auto spin_thread = std::make_unique<std::thread>([&executor, &mtc_task_node]() {
    executor.add_node(mtc_task_node->getNodeBaseInterface());
    executor.spin();
    executor.remove_node(mtc_task_node->getNodeBaseInterface());
  });

  mtc_task_node->doTask();

  spin_thread->join();
  rclcpp::shutdown();
  return 0;
}
