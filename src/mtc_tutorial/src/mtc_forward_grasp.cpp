// ============================================================================
// 模块 1: 头文件包含
// ============================================================================
#include <rclcpp/rclcpp.hpp>

#include <moveit/task_constructor/task.h>
#include <moveit/task_constructor/solvers.h>
#include <moveit/task_constructor/stages.h>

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

// ============================================================================
// 模块 2: 全局常量与命名空间别名
// ============================================================================

static const rclcpp::Logger LOGGER = rclcpp::get_logger("mtc_forward_grasp");
namespace mtc = moveit::task_constructor;

// ============================================================================
// 模块 3: MTCTaskNode 类声明
// ============================================================================
// 任务目标：控制 Panda 末端执行器移动到 y=0 的位置，
//         且爪子水平朝前（hand Z 指向世界 +X，hand Y 指向世界 +Z/-Z 保持水平）。

class MTCTaskNode
{
public:
  MTCTaskNode(const rclcpp::NodeOptions& options);
  rclcpp::node_interfaces::NodeBaseInterface::SharedPtr getNodeBaseInterface();
  void doTask();

private:
  mtc::Task createTask();
  mtc::Task task_;
  rclcpp::Node::SharedPtr node_;
};

// ============================================================================
// 模块 4: 构造函数与基础方法
// ============================================================================

MTCTaskNode::MTCTaskNode(const rclcpp::NodeOptions& options)
  : node_{ std::make_shared<rclcpp::Node>("mtc_forward_grasp_node", options) }
{
}

rclcpp::node_interfaces::NodeBaseInterface::SharedPtr MTCTaskNode::getNodeBaseInterface()
{
  return node_->get_node_base_interface();
}

// ============================================================================
// 模块 5: 任务执行流程
// ============================================================================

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

  task_.introspection().publishSolution(*task_.solutions().front());

  auto result = task_.execute(*task_.solutions().front());
  if (result.val != moveit_msgs::msg::MoveItErrorCodes::SUCCESS)
  {
    RCLCPP_ERROR_STREAM(LOGGER, "Task execution failed");
    return;
  }

  RCLCPP_INFO(LOGGER, "Task completed: gripper facing forward horizontally at y=0!");
}

// ============================================================================
// 模块 6: 任务创建 — 移动到 y=0，爪子水平朝前
// ============================================================================
// 目标位姿：
//   - 位置：y=0 (world)，x/z 多候选覆盖不同可达区域
//   - 姿态：hand Z → world +X（掌心朝前），hand Y → world +Z/-Z（水平）
//
// 关键设计 ("翻肘逻辑")：
//   参考 mtc_cartesian_move.cpp 中爪子朝上的成功经验：
//   同一个位置提供 2 种手爪轴朝向（hand Y 朝上 / 朝下），
//   对应不同的肘部配置（翻肘/正肘），让 IK 自动选择可行的。
//
// 流水线：
//   CurrentState → Connect(PipelinePlanner) → FixedCartesianPoses + ComputeIK

mtc::Task MTCTaskNode::createTask()
{
  mtc::Task task;
  task.stages()->setName("move gripper forward");
  task.loadRobotModel(node_);

  const auto& arm_group_name = "panda_arm";
  const auto& hand_frame = "panda_hand";

  task.setProperty("group", arm_group_name);
  task.setProperty("ik_frame", hand_frame);

  // ---- Stage 1: CurrentState ----
  mtc::Stage* current_state_ptr = nullptr;
  auto stage_current = std::make_unique<mtc::stages::CurrentState>("current state");
  current_state_ptr = stage_current.get();
  task.add(std::move(stage_current));

  // ---- 规划器 ----
  auto sampling_planner = std::make_shared<mtc::solvers::PipelinePlanner>(node_);

  // ---- 构建多候选目标位姿 ----
  // 姿态约束：
  //   hand Z (掌心) → world +X (朝前)
  //   hand Y → world +Z 或 -Z (保持水平，对应翻肘/正肘两种配置)
  //
  // 每个位置 × 2 种朝向 = 多个候选，IK 自动筛选可行解

  std::vector<geometry_msgs::msg::PoseStamped> candidate_poses;

  // 候选位置：y=0，x/z 覆盖近-中-远不同距离
  const std::vector<std::pair<double, double>> positions = {
    { 0.30, 0.35 },
    { 0.35, 0.40 },
    { 0.40, 0.45 },
    { 0.30, 0.30 },
  };

  for (const auto& [x, z] : positions)
  {
    // 朝向 A: hand Y → +Z (手背朝上)
    {
      Eigen::Matrix3d rot;
      rot.col(0) = Eigen::Vector3d(0, 1, 0);   // hand X in world
      rot.col(1) = Eigen::Vector3d(0, 0, 1);   // hand Y in world
      rot.col(2) = Eigen::Vector3d(1, 0, 0);   // hand Z in world
      Eigen::Quaterniond q(rot);

      geometry_msgs::msg::PoseStamped pose;
      pose.header.frame_id = "world";
      pose.pose.position.x = x;
      pose.pose.position.y = 0.0;
      pose.pose.position.z = z;
      pose.pose.orientation.x = q.x();
      pose.pose.orientation.y = q.y();
      pose.pose.orientation.z = q.z();
      pose.pose.orientation.w = q.w();
      candidate_poses.push_back(pose);
    }

    // 朝向 B: hand Y → -Z (手背朝下，翻肘配置)
    {
      Eigen::Matrix3d rot;
      rot.col(0) = Eigen::Vector3d(0, -1, 0);  // hand X in world
      rot.col(1) = Eigen::Vector3d(0, 0, -1);  // hand Y in world
      rot.col(2) = Eigen::Vector3d(1, 0, 0);   // hand Z in world
      Eigen::Quaterniond q(rot);

      geometry_msgs::msg::PoseStamped pose;
      pose.header.frame_id = "world";
      pose.pose.position.x = x;
      pose.pose.position.y = 0.0;
      pose.pose.position.z = z;
      pose.pose.orientation.x = q.x();
      pose.pose.orientation.y = q.y();
      pose.pose.orientation.z = q.z();
      pose.pose.orientation.w = q.w();
      candidate_poses.push_back(pose);
    }
  }

  // ---- Stage 2: SerialContainer ----
  {
    auto move_container = std::make_unique<mtc::SerialContainer>("move to target");

    task.properties().exposeTo(move_container->properties(), { "group", "ik_frame" });
    move_container->properties().configureInitFrom(mtc::Stage::PARENT, { "group", "ik_frame" });

    // 2a: Connect — 自由空间运动规划（翻肘等大范围关节运动）
    auto connect_stage = std::make_unique<mtc::stages::Connect>(
        "connect to target",
        mtc::stages::Connect::GroupPlannerVector{ { arm_group_name, sampling_planner } });
    connect_stage->setTimeout(5.0);
    connect_stage->properties().configureInitFrom(mtc::Stage::PARENT);
    move_container->insert(std::move(connect_stage));

    // 2b: FixedCartesianPoses — 多候选目标位姿（4 位置 × 2 朝向 = 8 候选）
    auto gen_pose = std::make_unique<mtc::stages::FixedCartesianPoses>("generate target poses");
    gen_pose->setMonitoredStage(current_state_ptr);
    for (const auto& pose : candidate_poses)
      gen_pose->addPose(pose);
    gen_pose->properties().set("marker_ns", "target_pose");

    // 2c: ComputeIK — 对每个候选求解 IK，自动保留可行解
    auto wrapper = std::make_unique<mtc::stages::ComputeIK>("target pose IK", std::move(gen_pose));
    wrapper->setGroup(arm_group_name);
    wrapper->setIKFrame(hand_frame);
    wrapper->setMaxIKSolutions(8);
    wrapper->setMinSolutionDistance(1.0);
    wrapper->properties().configureInitFrom(mtc::Stage::INTERFACE, { "target_pose" });
    move_container->insert(std::move(wrapper));

    task.add(std::move(move_container));
  }

  return task;
}

// ============================================================================
// 模块 7: 主函数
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
