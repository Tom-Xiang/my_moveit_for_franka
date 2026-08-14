// ============================================================================
// 模块 1: 头文件包含
// ============================================================================
#include <rclcpp/rclcpp.hpp>
#include <moveit/task_constructor/task.h>
#include <moveit/task_constructor/solvers.h>
#include <moveit/task_constructor/stages.h>
#include <moveit/robot_model/robot_model.h>
#include <moveit/robot_state/robot_state.h>
#include <moveit/robot_trajectory/robot_trajectory.h>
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
#include <fstream>
#include <iomanip>
#include <ctime>
#include <functional>
#include <thread>
#include <chrono>
#include <termios.h>
#include <unistd.h>
#include <sys/select.h>

// ============================================================================
// 模块 2: 全局常量与命名空间别名
// ============================================================================

static const rclcpp::Logger LOGGER = rclcpp::get_logger("mtc_advance_x20_alt");

namespace mtc = moveit::task_constructor;

// ============================================================================
// 模块 3: MTCTaskNode 类声明
// ============================================================================
//
// 【任务目标】
//   1. gripper forward → open hand → sleep(5s) → close hand(grasp) → sleep(3s)
//   2. 以姿态1开始, 交替切换姿态1/姿态2, 沿世界 +X 行进 20cm:
//        sleep(1s) → rotate 1→2 → sleep(1s) → advance 1cm → sleep(1s) →
//        rotate 2→1 → sleep(1s) → advance 1cm → sleep(1s) → ... (循环10次共20cm)
//   3. sleep(2s) → open hand(release) → sleep(3s) → return ready
//
//   姿态1 = q_A/q_B (原始水平朝前)
//   姿态2 = q_A_rot90/q_B_rot90 (绕世界 X 转 90°)

class MTCTaskNode
{
public:
  MTCTaskNode(const rclcpp::NodeOptions& options);
  rclcpp::node_interfaces::NodeBaseInterface::SharedPtr getNodeBaseInterface();
  void doTask();

private:
  mtc::Task createPhase1();   // gripper forward → open hand
  mtc::Task createPhase2();   // close hand (grasp)
  mtc::Task createPhase3();   // 交替旋转+前进 20cm
  mtc::Task createPhase4();   // open hand (release)
  mtc::Task createPhase5();   // return ready

  bool planAndExecute(mtc::Task& task);
  void initSharedComponents(mtc::Task& task);

  void collectTrajectoryData(mtc::Task& task);
  void addGripperActionRow(const std::string& action, const std::string& stage);
  void writeCSVFiles();
  bool promptGenerateCSV();

  rclcpp::Node::SharedPtr node_;
  std::string output_dir_;

  moveit::core::RobotModelConstPtr robot_model_ptr_;
  moveit::task_constructor::Stage* current_state_ptr_;
  std::shared_ptr<moveit::task_constructor::solvers::PipelinePlanner> sampling_planner_;
  std::shared_ptr<moveit::task_constructor::solvers::JointInterpolationPlanner> interpolation_planner_;
  std::shared_ptr<moveit::task_constructor::solvers::CartesianPath> cartesian_planner_;
  Eigen::Quaterniond q_A_, q_B_;
  Eigen::Quaterniond q_A_rot90_, q_B_rot90_;

  double cumulative_time_ = 0.0;
  std::ostringstream joint_buf_, gripper_buf_;
  bool csv_enabled_ = false;

  const std::string arm_group_name_ = "panda_arm";
  const std::string hand_group_name_ = "hand";
  const std::string hand_frame_ = "panda_hand";
};

// ============================================================================
// 模块 4: 构造函数
// ============================================================================

MTCTaskNode::MTCTaskNode(const rclcpp::NodeOptions& options)
  : node_{ std::make_shared<rclcpp::Node>("mtc_advance_x20_alt_node", options) }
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
// 模块 5: doTask()
// ============================================================================

void MTCTaskNode::doTask()
{
  csv_enabled_ = promptGenerateCSV();

  // ===== Phase 1: 到达抓取位置 + 张开爪子 =====
  RCLCPP_INFO(LOGGER, "=== Phase 1: gripper forward, open hand ===");
  {
    auto task = createPhase1();
    if (!planAndExecute(task)) return;
  }
  if (csv_enabled_) addGripperActionRow("open", "open hand");
  RCLCPP_INFO(LOGGER, "Waiting 5s...");
  std::this_thread::sleep_for(std::chrono::seconds(5));
  cumulative_time_ += 5.0;

  // ===== Phase 2: 闭合爪子 =====
  RCLCPP_INFO(LOGGER, "=== Phase 2: close hand (grasp) ===");
  {
    auto task = createPhase2();
    if (!planAndExecute(task)) return;
  }
  if (csv_enabled_) addGripperActionRow("close", "close hand grasp");
  RCLCPP_INFO(LOGGER, "Waiting 3s...");
  std::this_thread::sleep_for(std::chrono::seconds(3));
  cumulative_time_ += 3.0;

  // ===== Phase 3: 交替姿态前进 20cm =====
  RCLCPP_INFO(LOGGER, "=== Phase 3: alternating poses, advance 20cm ===");
  {
    auto task = createPhase3();
    if (!planAndExecute(task)) return;
  }
  RCLCPP_INFO(LOGGER, "Waiting 2s at destination...");
  std::this_thread::sleep_for(std::chrono::seconds(2));
  cumulative_time_ += 2.0;

  // ===== Phase 4: 张开爪子 =====
  RCLCPP_INFO(LOGGER, "=== Phase 4: open hand (release) ===");
  {
    auto task = createPhase4();
    if (!planAndExecute(task)) return;
  }
  if (csv_enabled_) addGripperActionRow("open", "open hand release");
  RCLCPP_INFO(LOGGER, "Waiting 3s...");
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

  RCLCPP_INFO(LOGGER, "Alternating advance 20cm task completed!");
}

// ============================================================================
// 模块 5.5: planAndExecute()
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
// 模块 6.1: initSharedComponents()
// ============================================================================

void MTCTaskNode::initSharedComponents(mtc::Task& task)
{
  static bool initialized = false;
  if (!initialized)
  {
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

    // 姿态 A: 爪子水平朝前, 手背朝上
    Eigen::Matrix3d rot_A;
    rot_A.col(0) = Eigen::Vector3d(0, 1, 0);
    rot_A.col(1) = Eigen::Vector3d(0, 0, 1);
    rot_A.col(2) = Eigen::Vector3d(1, 0, 0);
    q_A_ = Eigen::Quaterniond(rot_A);

    // 姿态 B: 翻肘
    Eigen::Matrix3d rot_B;
    rot_B.col(0) = Eigen::Vector3d(0, -1, 0);
    rot_B.col(1) = Eigen::Vector3d(0, 0, -1);
    rot_B.col(2) = Eigen::Vector3d(1, 0, 0);
    q_B_ = Eigen::Quaterniond(rot_B);

    // 绕世界 X 转 90° (左乘)
    Eigen::Quaterniond q_rot_x_90(
        Eigen::AngleAxisd(M_PI_2, Eigen::Vector3d::UnitX()));
    q_A_rot90_ = q_rot_x_90 * q_A_;
    q_B_rot90_ = q_rot_x_90 * q_B_;

    initialized = true;
  }
  else
  {
    task.setRobotModel(robot_model_ptr_);
  }

  task.setProperty("group", arm_group_name_);
  task.setProperty("eef", hand_group_name_);
  task.setProperty("ik_frame", hand_frame_);
}

// ============================================================================
// 模块 6.2: createPhase1() — gripper forward → open hand
// ============================================================================

mtc::Task MTCTaskNode::createPhase1()
{
  mtc::Task task;
  task.stages()->setName("phase1_grasp_pose");
  task.loadRobotModel(node_);
  initSharedComponents(task);

  mtc::Stage* current_state_ptr = nullptr;
  {
    auto s = std::make_unique<mtc::stages::CurrentState>("current state");
    current_state_ptr = s.get();
    task.add(std::move(s));
  }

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
      for (const auto& q : { q_A_, q_B_ })
      {
        geometry_msgs::msg::PoseStamped p;
        p.header.frame_id = "world";
        p.pose.position.x = x;  p.pose.position.y = 0.0;  p.pose.position.z = z;
        p.pose.orientation = tf2::toMsg(q);
        gp->addPose(p);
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

  {
    auto s = std::make_unique<mtc::stages::MoveTo>("open hand", interpolation_planner_);
    s->setGroup(hand_group_name_);
    s->setGoal("open");
    task.add(std::move(s));
  }

  return task;
}

// ============================================================================
// 模块 6.3: createPhase2() — close hand (grasp)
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
// 模块 6.4: createPhase3() — 交替姿态前进 20cm
// ============================================================================
//
//   pose1 = q_A_/q_B_ (原始水平朝前)
//   pose2 = q_A_rot90_/q_B_rot90_ (绕世界 X 转 90°)
//
//   每个 cycle (两两一对) 覆盖 2cm:
//     rotate 1→2 → sleep → adv1cm → sleep → rotate 2→1 → sleep → adv1cm → sleep
//   总共 10 cycles = 20 advances = 20cm

mtc::Task MTCTaskNode::createPhase3()
{
  mtc::Task task;
  task.stages()->setName("phase3_alt_advance");
  initSharedComponents(task);

  // Stage 1: CurrentState
  mtc::Stage* current_state_ptr = nullptr;
  {
    auto s = std::make_unique<mtc::stages::CurrentState>("current state");
    current_state_ptr = s.get();
    task.add(std::move(s));
  }

  // 基准位置候选 (与 gripper forward 相同)
  const std::vector<std::pair<double, double>> base_positions = {
    { 0.30, 0.35 }, { 0.35, 0.40 }, { 0.40, 0.45 }, { 0.30, 0.30 },
  };

  // 循环 10 次, 每次覆盖 2cm (两两交替)
  for (int cycle = 0; cycle < 10; ++cycle)
  {
    // ---- rotate: pose1 → pose2 (绕世界 X 转 +90°) ----
    {
      auto container = std::make_unique<mtc::SerialContainer>(
          "rot_1to2_" + std::to_string(cycle));
      task.properties().exposeTo(container->properties(), { "group", "ik_frame" });
      container->properties().configureInitFrom(mtc::Stage::PARENT, { "group", "ik_frame" });

      auto conn = std::make_unique<mtc::stages::Connect>(
          "conn_" + std::to_string(cycle) + "a",
          mtc::stages::Connect::GroupPlannerVector{ { arm_group_name_, sampling_planner_ } });
      conn->setTimeout(5.0);
      conn->properties().configureInitFrom(mtc::Stage::PARENT);
      container->insert(std::move(conn));

      auto gp = std::make_unique<mtc::stages::FixedCartesianPoses>(
          "poses_1to2_" + std::to_string(cycle));
      gp->setMonitoredStage(current_state_ptr);

      double offset_x = cycle * 0.02;  // 每 cycle 前进 2cm
      for (const auto& [bx, bz] : base_positions)
        for (const auto& q : { q_A_rot90_, q_B_rot90_ })  // 目标: 姿态2
        {
          geometry_msgs::msg::PoseStamped p;
          p.header.frame_id = "world";
          p.pose.position.x = bx + offset_x;
          p.pose.position.y = 0.0;
          p.pose.position.z = bz;
          p.pose.orientation = tf2::toMsg(q);
          gp->addPose(p);
        }

      auto ik = std::make_unique<mtc::stages::ComputeIK>("ik_1to2_" + std::to_string(cycle), std::move(gp));
      ik->setGroup(arm_group_name_);
      ik->setIKFrame(hand_frame_);
      ik->setMaxIKSolutions(8);
      ik->setMinSolutionDistance(1.0);
      ik->properties().configureInitFrom(mtc::Stage::INTERFACE, { "target_pose" });
      container->insert(std::move(ik));
      task.add(std::move(container));
    }

    // ---- advance 1cm (在姿态2) ----
    {
      auto s = std::make_unique<mtc::stages::MoveRelative>(
          "adv_a" + std::to_string(cycle), cartesian_planner_);
      s->properties().configureInitFrom(mtc::Stage::PARENT, { "group" });
      s->setIKFrame(hand_frame_);
      s->setMinMaxDistance(0.01, 0.01);
      geometry_msgs::msg::Vector3Stamped vec;
      vec.header.frame_id = "world";
      vec.vector.x = 1.0;
      s->setDirection(vec);
      task.add(std::move(s));
    }

    // ---- rotate: pose2 → pose1 (绕世界 X 转 -90° 回正) ----
    {
      auto container = std::make_unique<mtc::SerialContainer>(
          "rot_2to1_" + std::to_string(cycle));
      task.properties().exposeTo(container->properties(), { "group", "ik_frame" });
      container->properties().configureInitFrom(mtc::Stage::PARENT, { "group", "ik_frame" });

      auto conn = std::make_unique<mtc::stages::Connect>(
          "conn_" + std::to_string(cycle) + "b",
          mtc::stages::Connect::GroupPlannerVector{ { arm_group_name_, sampling_planner_ } });
      conn->setTimeout(5.0);
      conn->properties().configureInitFrom(mtc::Stage::PARENT);
      container->insert(std::move(conn));

      auto gp = std::make_unique<mtc::stages::FixedCartesianPoses>(
          "poses_2to1_" + std::to_string(cycle));
      gp->setMonitoredStage(current_state_ptr);

      double offset_x = cycle * 0.02 + 0.01;  // 已前进 1cm
      for (const auto& [bx, bz] : base_positions)
        for (const auto& q : { q_A_, q_B_ })  // 目标: 姿态1
        {
          geometry_msgs::msg::PoseStamped p;
          p.header.frame_id = "world";
          p.pose.position.x = bx + offset_x;
          p.pose.position.y = 0.0;
          p.pose.position.z = bz;
          p.pose.orientation = tf2::toMsg(q);
          gp->addPose(p);
        }

      auto ik = std::make_unique<mtc::stages::ComputeIK>("ik_2to1_" + std::to_string(cycle), std::move(gp));
      ik->setGroup(arm_group_name_);
      ik->setIKFrame(hand_frame_);
      ik->setMaxIKSolutions(8);
      ik->setMinSolutionDistance(1.0);
      ik->properties().configureInitFrom(mtc::Stage::INTERFACE, { "target_pose" });
      container->insert(std::move(ik));
      task.add(std::move(container));
    }

    // ---- advance 1cm (在姿态1) ----
    {
      auto s = std::make_unique<mtc::stages::MoveRelative>(
          "adv_b" + std::to_string(cycle), cartesian_planner_);
      s->properties().configureInitFrom(mtc::Stage::PARENT, { "group" });
      s->setIKFrame(hand_frame_);
      s->setMinMaxDistance(0.01, 0.01);
      geometry_msgs::msg::Vector3Stamped vec;
      vec.header.frame_id = "world";
      vec.vector.x = 1.0;
      s->setDirection(vec);
      task.add(std::move(s));
    }
  }

  return task;
}

// ============================================================================
// 模块 6.5: createPhase4() — open hand (release)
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
// 模块 6.6: createPhase5() — return ready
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
// 模块 7: promptGenerateCSV()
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
// 模块 8.1: collectTrajectoryData()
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
        if (!traj || traj->getWayPointCount() == 0) return;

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
// 模块 8.2: addGripperActionRow()
// ============================================================================

void MTCTaskNode::addGripperActionRow(const std::string& action, const std::string& stage)
{
  gripper_buf_ << std::fixed << std::setprecision(4) << cumulative_time_
               << "," << action << "," << stage << "\n";
}

// ============================================================================
// 模块 8.3: writeCSVFiles()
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

  jf.close();  gf.close();

  RCLCPP_INFO_STREAM(LOGGER, "Joint trajectory saved: " << joint_file);
  RCLCPP_INFO_STREAM(LOGGER, "Gripper actions saved:    " << gripper_file);
}

// ============================================================================
// 模块 9: main()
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
