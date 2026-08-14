// ============================================================================
// 模块 1: 头文件包含
// ============================================================================
#include <rclcpp/rclcpp.hpp>
#include <moveit/task_constructor/task.h>
#include <moveit/task_constructor/solvers.h>
#include <moveit/task_constructor/stages.h>
#include <moveit/robot_model/robot_model.h>
#include <moveit/robot_state/robot_state.h>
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
#include <iostream>
#include <cstdio>     // fopen, getc, fclose — 直接读 /dev/tty 绕过 launch 的 stdin 重定向

// ============================================================================
// 模块 2: 全局常量与命名空间别名
// ============================================================================
static const rclcpp::Logger LOGGER = rclcpp::get_logger("mtc_grasp_rotate_advance_step");
namespace mtc = moveit::task_constructor;

// ============================================================================
// 模块 3: MTCTaskNode 类声明
// ============================================================================
// 任务目标 和 mtc_grasp_rotate_advance 相同, 但分 3 阶段交互执行:
//   阶段 1: 爪子水平朝前 + 夹爪闭合 → 等待用户按 Enter
//   阶段 2: 循环 20 次 (转90°→转回→前移1cm) → 等待用户按 Enter
//   阶段 3: 回到 "ready" 默认姿态
//
// 坐标系约定 / 关节空间旋转策略 同原版。

class MTCTaskNode
{
public:
  MTCTaskNode(const rclcpp::NodeOptions& options);
  rclcpp::node_interfaces::NodeBaseInterface::SharedPtr getNodeBaseInterface();
  void doTask();

private:
  // 独立任务方法
  mtc::Task createGripperForwardTask();   // 爪子朝前 (不含夹爪操作)
  mtc::Task createHandTask(const std::string& goal);  // 开/合夹爪
  mtc::Task createPipelineTask();         // 20 次循环
  mtc::Task createReturnReadyTask();      // 回 ready
  bool planAndExecute(mtc::Task& task);   // 通用: init → plan → execute
  void waitForEnter(const std::string& msg);  // 终端提示 + 等待回车

  // 共享数据: 预计算的 joint7 基线 (供阶段 2 使用)
  double base_j7_ = 0.0;
  double rot_dir_ = M_PI_2;

  rclcpp::Node::SharedPtr node_;
};

// ============================================================================
// 模块 4: 构造函数与基础方法
// ============================================================================
MTCTaskNode::MTCTaskNode(const rclcpp::NodeOptions& options)
  : node_{ std::make_shared<rclcpp::Node>("mtc_grasp_rotate_advance_step_node", options) }
{
}

rclcpp::node_interfaces::NodeBaseInterface::SharedPtr MTCTaskNode::getNodeBaseInterface()
{
  return node_->get_node_base_interface();
}

// ============================================================================
// 模块 5: planAndExecute() — 通用任务执行包装
// ============================================================================
// 封装 MTC 标准生命周期: init → plan → publish → execute
// 返回 true 表示成功, false 表示失败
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
// 模块 6: doTask() — 6 阶段交互执行入口
// ============================================================================
//
//   阶段 1: 爪子朝前               → 终端提示 → Enter
//   阶段 2: 张开夹爪               → 终端提示 → Enter
//   阶段 3: 闭合夹爪               → 终端提示 → Enter
//   阶段 4: 循环 20 次             → 终端提示 → Enter
//   阶段 5: 张开夹爪               → 终端提示 → Enter
//   阶段 6: 回 ready

void MTCTaskNode::doTask()
{
  // ====================================================================
  // 阶段 1: 爪子水平朝前
  // ====================================================================
  RCLCPP_INFO(LOGGER, "==============================================");
  RCLCPP_INFO(LOGGER, "Phase 1: Moving to gripper forward pose...");
  RCLCPP_INFO(LOGGER, "==============================================");

  {
    auto task1 = createGripperForwardTask();
    if (!planAndExecute(task1))
      return;
  }
  waitForEnter("Gripper forward pose reached. Press Enter to OPEN hand...");

  // ====================================================================
  // 阶段 2: 张开夹爪
  // ====================================================================
  RCLCPP_INFO(LOGGER, "Phase 2: Opening hand...");
  {
    auto task = createHandTask("open");
    if (!planAndExecute(task))
      return;
  }
  waitForEnter("Hand opened. Press Enter to CLOSE hand...");

  // ====================================================================
  // 阶段 3: 闭合夹爪
  // ====================================================================
  RCLCPP_INFO(LOGGER, "Phase 3: Closing hand...");
  {
    auto task = createHandTask("close");
    if (!planAndExecute(task))
      return;
  }
  waitForEnter("Hand closed. Press Enter to start pipeline...");

  // ====================================================================
  // 阶段 4: 循环 20 次 (旋转 → 转回 → 前移)
  // ====================================================================
  RCLCPP_INFO(LOGGER, "Phase 4: Executing 20-cycle pipeline...");
  {
    auto task4 = createPipelineTask();
    if (!planAndExecute(task4))
      return;
  }
  waitForEnter("Pipeline complete. Press Enter to OPEN hand...");

  // ====================================================================
  // 阶段 5: 张开夹爪
  // ====================================================================
  RCLCPP_INFO(LOGGER, "Phase 5: Opening hand...");
  {
    auto task = createHandTask("open");
    if (!planAndExecute(task))
      return;
  }
  waitForEnter("Hand opened. Press Enter to return to ready pose...");

  // ====================================================================
  // 阶段 6: 回到默认姿态
  // ====================================================================
  RCLCPP_INFO(LOGGER, "Phase 6: Returning to ready pose...");
  {
    auto task6 = createReturnReadyTask();
    if (!planAndExecute(task6))
      return;
  }

  RCLCPP_INFO(LOGGER, "All phases completed!");
}

// waitForEnter() — 终端提示 + 等待回车
void MTCTaskNode::waitForEnter(const std::string& msg)
{
  std::cout << "\n>>> " << msg << std::endl;
  FILE* tty = fopen("/dev/tty", "r");
  if (tty) { getc(tty); fclose(tty); }
}

// ============================================================================
// 模块 7: createGripperForwardTask() — 阶段 1: 爪子水平朝前
// ============================================================================
// 流水线: CurrentState → [Connect → FixedCartesianPoses(8候选) + ComputeIK]
// 注意: 不含夹爪操作, 开合由 createHandTask() 单独处理

mtc::Task MTCTaskNode::createGripperForwardTask()
{
  mtc::Task task;
  task.stages()->setName("phase1 gripper forward + close");
  task.loadRobotModel(node_);

  const auto& arm_group_name = "panda_arm";
  const auto& hand_group_name = "hand";
  const auto& hand_frame = "panda_hand";

  task.setProperty("group", arm_group_name);
  task.setProperty("eef", hand_group_name);
  task.setProperty("ik_frame", hand_frame);

  auto sampling_planner = std::make_shared<mtc::solvers::PipelinePlanner>(node_);

  // 姿态 A / B (正肘 / 翻肘)
  Eigen::Matrix3d rot_A, rot_B;
  rot_A.col(0) = Eigen::Vector3d(0, 1, 0);
  rot_A.col(1) = Eigen::Vector3d(0, 0, 1);
  rot_A.col(2) = Eigen::Vector3d(1, 0, 0);
  rot_B.col(0) = Eigen::Vector3d(0, -1, 0);
  rot_B.col(1) = Eigen::Vector3d(0, 0, -1);
  rot_B.col(2) = Eigen::Vector3d(1, 0, 0);
  Eigen::Quaterniond q_A(rot_A), q_B(rot_B);

  // Stage 1: CurrentState
  mtc::Stage* current_state_ptr = nullptr;
  {
    auto s = std::make_unique<mtc::stages::CurrentState>("current state");
    current_state_ptr = s.get();
    task.add(std::move(s));
  }

  // Stage 2: gripper forward
  {
    auto c = std::make_unique<mtc::SerialContainer>("gripper forward");
    task.properties().exposeTo(c->properties(), { "group", "ik_frame" });
    c->properties().configureInitFrom(mtc::Stage::PARENT, { "group", "ik_frame" });

    // Connect
    {
      auto s = std::make_unique<mtc::stages::Connect>(
          "connect", mtc::stages::Connect::GroupPlannerVector{ { arm_group_name, sampling_planner } });
      s->setTimeout(5.0);
      s->properties().configureInitFrom(mtc::Stage::PARENT);
      c->insert(std::move(s));
    }

    // FixedCartesianPoses (8 候选)
    {
      auto gen = std::make_unique<mtc::stages::FixedCartesianPoses>("gen poses");
      gen->setMonitoredStage(current_state_ptr);
      const std::pair<double, double> pos[] = {{0.30,0.35},{0.35,0.40},{0.40,0.45},{0.30,0.30}};
      for (auto& [x,z] : pos) {
        for (auto& q : { q_A, q_B }) {
          geometry_msgs::msg::PoseStamped p;
          p.header.frame_id = "world";
          p.pose.position.x = x; p.pose.position.y = 0.0; p.pose.position.z = z;
          p.pose.orientation.w = q.w(); p.pose.orientation.x = q.x();
          p.pose.orientation.y = q.y(); p.pose.orientation.z = q.z();
          gen->addPose(p);
        }
      }
      // ComputeIK
      auto ik = std::make_unique<mtc::stages::ComputeIK>("IK", std::move(gen));
      ik->setGroup(arm_group_name);
      ik->setIKFrame(hand_frame);
      ik->setMaxIKSolutions(8);
      ik->setMinSolutionDistance(1.0);
      ik->properties().configureInitFrom(mtc::Stage::INTERFACE, { "target_pose" });
      c->insert(std::move(ik));
    }
    task.add(std::move(c));
  }

  // ---- 预计算 joint7 基线 (同时存到成员变量, 供阶段 4 使用) ----
  {
    const double start_x = 0.30, start_z = 0.35;
    auto robot_model = task.getRobotModel();
    auto jmg = robot_model->getJointModelGroup(arm_group_name);
    const auto& joint_names = jmg->getVariableNames();
    auto it7 = std::find(joint_names.begin(), joint_names.end(), "panda_joint7");
    if (it7 == joint_names.end()) { RCLCPP_ERROR(LOGGER, "joint7 not found!"); return task; }

    Eigen::Isometry3d pose = Eigen::Isometry3d::Identity();
    pose.translation() = Eigen::Vector3d(start_x, 0.0, start_z);
    pose.linear() = rot_A;
    moveit::core::RobotState ik_state(robot_model);
    ik_state.setToDefaultValues(jmg, "ready");

    if (ik_state.setFromIK(jmg, pose, hand_frame, 0.1)) {
      std::vector<double> vals;
      ik_state.copyJointGroupPositions(jmg, vals);
      int j7_idx = static_cast<int>(std::distance(joint_names.begin(), it7));
      base_j7_ = vals[j7_idx];
    } else {
      ik_state.setToDefaultValues(jmg, "ready");
      std::vector<double> vals;
      ik_state.copyJointGroupPositions(jmg, vals);
      int j7_idx = static_cast<int>(std::distance(joint_names.begin(), it7));
      base_j7_ = vals[j7_idx];
    }
    rot_dir_ = (base_j7_ + M_PI_2 <= 2.8973) ? M_PI_2 : -M_PI_2;
    RCLCPP_INFO_STREAM(LOGGER, "Precomputed base_j7=" << base_j7_ << " rad, rot_dir=" << rot_dir_ << " rad");
  }

  return task;
}

// ============================================================================
// 模块 8: createHandTask() — 开/合夹爪
// ============================================================================
// 流水线: CurrentState → MoveTo("open" or "close")
// 非常简单的单阶段任务, 只操作 hand 运动组

mtc::Task MTCTaskNode::createHandTask(const std::string& goal)
{
  mtc::Task task;
  task.stages()->setName("hand " + goal);
  task.loadRobotModel(node_);

  const auto& hand_group_name = "hand";

  auto interpolation_planner = std::make_shared<mtc::solvers::JointInterpolationPlanner>();

  task.add(std::make_unique<mtc::stages::CurrentState>("current state"));

  auto s = std::make_unique<mtc::stages::MoveTo>(goal + " hand", interpolation_planner);
  s->setGroup(hand_group_name);
  s->setGoal(goal);
  task.add(std::move(s));

  return task;
}

// ============================================================================
// 模块 9: createPipelineTask() — 阶段 4: 20 次循环
// ============================================================================
// 流水线: CurrentState → [20× (MoveTo(joint7±90°) → MoveTo(joint7) → MoveRelative(+X,1cm))]

mtc::Task MTCTaskNode::createPipelineTask()
{
  mtc::Task task;
  task.stages()->setName("phase2 pipeline 20 cycles");
  task.loadRobotModel(node_);

  const auto& arm_group_name = "panda_arm";
  const auto& hand_frame = "panda_hand";
  task.setProperty("group", arm_group_name);
  task.setProperty("ik_frame", hand_frame);

  // Stage 1: CurrentState (阶段 1 结束后的真实状态)
  task.add(std::make_unique<mtc::stages::CurrentState>("current state"));

  auto interpolation_planner = std::make_shared<mtc::solvers::JointInterpolationPlanner>();
  auto cartesian_planner = std::make_shared<mtc::solvers::CartesianPath>();
  cartesian_planner->setMaxVelocityScalingFactor(1.0);
  cartesian_planner->setMaxAccelerationScalingFactor(1.0);
  cartesian_planner->setStepSize(.01);

  for (int i = 0; i < 20; ++i)
  {
    auto cycle = std::make_unique<mtc::SerialContainer>("cycle_" + std::to_string(i));
    task.properties().exposeTo(cycle->properties(), { "group" });
    cycle->properties().configureInitFrom(mtc::Stage::PARENT, { "group" });

    // 旋转 +90°/-90°
    {
      std::map<std::string, double> j7;
      j7["panda_joint7"] = base_j7_ + rot_dir_;
      auto s = std::make_unique<mtc::stages::MoveTo>("rot90_" + std::to_string(i), interpolation_planner);
      s->setGroup(arm_group_name);
      s->setGoal(j7);
      cycle->insert(std::move(s));
    }
    // 转回
    {
      std::map<std::string, double> j7;
      j7["panda_joint7"] = base_j7_;
      auto s = std::make_unique<mtc::stages::MoveTo>("rot0_" + std::to_string(i), interpolation_planner);
      s->setGroup(arm_group_name);
      s->setGoal(j7);
      cycle->insert(std::move(s));
    }
    // 前移 1cm +X
    {
      auto s = std::make_unique<mtc::stages::MoveRelative>("adv_" + std::to_string(i), cartesian_planner);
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

  return task;
}

// ============================================================================
// 模块 10: createReturnReadyTask() — 阶段 6: 回默认姿态
// ============================================================================
// 流水线: CurrentState → MoveTo("ready")

mtc::Task MTCTaskNode::createReturnReadyTask()
{
  mtc::Task task;
  task.stages()->setName("phase3 return ready");
  task.loadRobotModel(node_);

  const auto& arm_group_name = "panda_arm";
  task.setProperty("group", arm_group_name);

  auto interpolation_planner = std::make_shared<mtc::solvers::JointInterpolationPlanner>();

  task.add(std::make_unique<mtc::stages::CurrentState>("current state"));

  auto s = std::make_unique<mtc::stages::MoveTo>("return ready", interpolation_planner);
  s->setGroup(arm_group_name);
  s->setGoal("ready");
  task.add(std::move(s));

  return task;
}

// ============================================================================
// 模块 11: main() — 程序入口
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
