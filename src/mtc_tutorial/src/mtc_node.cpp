// ============================================================================
// 模块 1: 头文件包含 (Header Includes)
// ============================================================================
// ROS 2 核心库：提供节点、日志、执行器等基础功能
#include <rclcpp/rclcpp.hpp>

// MoveIt 规划场景：用于构建和维护机器人的工作环境模型（碰撞对象、场景信息）
#include <moveit/planning_scene/planning_scene.h>
#include <moveit/planning_scene_interface/planning_scene_interface.h>

// MoveIt Task Constructor (MTC) 核心组件
//   - task.h:      任务容器，管理整个任务的生命周期（初始化、规划、执行）
//   - solvers.h:   求解器集合（采样规划器、关节插值规划器、笛卡尔路径规划器）
//   - stages.h:    阶段集合（各种预定义的任务阶段，如移动到目标、生成抓取姿态等）
#include <moveit/task_constructor/task.h>
#include <moveit/task_constructor/solvers.h>
#include <moveit/task_constructor/stages.h>

// tf2 坐标变换库：用于在不同坐标系之间转换位姿
// 使用 __has_include 宏兼容 ROS 2 Humble 和 Rolling 版本的头文件后缀差异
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
// 模块 2: 全局常量与命名空间别名 (Global Constants & Namespace Alias)
// ============================================================================

// 定义全局日志记录器，所有日志输出统一使用 "mtc_tutorial" 标签
static const rclcpp::Logger LOGGER = rclcpp::get_logger("mtc_tutorial");

// 命名空间别名：用 mtc 简写代替 moveit::task_constructor，提高代码可读性
namespace mtc = moveit::task_constructor;

// ============================================================================
// 模块 3: MTCTaskNode 类声明 (Class Declaration)
// ============================================================================
// MTCTaskNode 是 MTC 教程的顶层控制类，负责：
//   1. 管理 ROS 2 节点
//   2. 设置规划场景（添加碰撞对象）
//   3. 创建、规划并执行 pick-and-place 任务

class MTCTaskNode
{
public:
  // 构造函数：接受 ROS 2 节点选项，内部创建名为 "mtc_node" 的节点
  MTCTaskNode(const rclcpp::NodeOptions& options);

  // 获取节点基础接口指针：供外部执行器 (Executor) 管理该节点的生命周期
  rclcpp::node_interfaces::NodeBaseInterface::SharedPtr getNodeBaseInterface();

  // 执行任务的主入口：依次完成 创建 -> 初始化 -> 规划 -> 执行 的完整流程
  void doTask();

  // 设置规划场景：向场景中添加一个圆柱体作为抓取目标物
  void setupPlanningScene();

private:
  // 构建 pick-and-place 任务的完整流水线（核心逻辑）
  mtc::Task createTask();

  // MTC 任务对象：持有一个完整的任务定义，可重复规划与执行
  mtc::Task task_;

  // ROS 2 节点智能指针：管理节点生命周期并与 ROS 生态系统交互
  rclcpp::Node::SharedPtr node_;
};

// ============================================================================
// 模块 4: 构造函数与基础方法 (Constructor & Basic Methods)
// ============================================================================

// 构造函数：创建名为 "mtc_node" 的 ROS 2 节点，并保存到 node_ 成员变量
MTCTaskNode::MTCTaskNode(const rclcpp::NodeOptions& options)
  : node_{ std::make_shared<rclcpp::Node>("mtc_node", options) }
{
}

// 返回节点基础接口：外部多线程执行器需要此接口来调度节点的回调
rclcpp::node_interfaces::NodeBaseInterface::SharedPtr MTCTaskNode::getNodeBaseInterface()
{
  return node_->get_node_base_interface();
}

// ============================================================================
// 模块 5: 规划场景设置 (Planning Scene Setup)
// ============================================================================
// 在开始任务规划之前，需要向 MoveIt 的规划场景中添加碰撞对象，
// 使规划器能够感知环境中存在的物体，从而生成无碰撞的运动轨迹。

void MTCTaskNode::setupPlanningScene()
{
  // 创建一个碰撞对象消息
  moveit_msgs::msg::CollisionObject object;

  // 设置对象的唯一标识符，后续阶段通过此 ID 引用该对象
  object.id = "object";

  // 指定对象所在的参考坐标系（世界坐标系）
  object.header.frame_id = "world";

  // 定义对象的几何形状：圆柱体
  object.primitives.resize(1);
  object.primitives[0].type = shape_msgs::msg::SolidPrimitive::CYLINDER;

  // 圆柱体尺寸：半径 0.1m，高度 0.02m（类似一个扁平的硬币/罐子盖）
  object.primitives[0].dimensions = { 0.1, 0.02 };

  // 设置对象在 world 坐标系中的位姿
  geometry_msgs::msg::Pose pose;
  pose.position.x = 0.5;    // 放置在机器人前方 0.5m
  pose.position.y = -0.25;  // 偏左侧 0.25m
  pose.position.z = 0.05;   // 高于地面 0.05m（桌面高度）

  pose.orientation.x = 0.0; // 无旋转（四元数单位元）
  pose.orientation.y = 0.0; // 无旋转（四元数单位元）
  pose.orientation.z = 0.0; // 无旋转（四元数单位元）
  pose.orientation.w = 1.0; // 无旋转（四元数单位元）

  object.pose = pose;

  // 使用 PlanningSceneInterface 将碰撞对象发布到 MoveIt 规划场景中
  moveit::planning_interface::PlanningSceneInterface psi;
  psi.applyCollisionObject(object);
}

// ============================================================================
// 模块 6: 任务执行流程 (Task Execution Flow)
// ============================================================================
// doTask() 是任务的顶层入口，负责协调整个 MTC 流水线的执行：
//   1. 调用 createTask() 构建任务流水线
//   2. 初始化任务（校验各阶段的正确性）
//   3. 规划任务（搜索可行的运动方案）
//   4. 发布规划结果（可视化）
//   5. 执行最优方案

void MTCTaskNode::doTask()
{
  // ---- 步骤 1: 构建任务 ----
  task_ = createTask();

  // ---- 步骤 2: 初始化任务 ----
  // init() 会校验所有阶段的参数合理性，并初始化内部数据结构
  try
  {
    task_.init();
  }
  catch (mtc::InitStageException& e)
  {
    // 初始化失败时打印错误信息并退出
    RCLCPP_ERROR_STREAM(LOGGER, e);
    return;
  }

  // ---- 步骤 3: 规划任务 ----
  // plan(5) 尝试生成最多 5 个可行的运动方案
  // 返回 false 表示无法找到任何有效方案
  if (!task_.plan(5))
  {
    RCLCPP_ERROR_STREAM(LOGGER, "Task planning failed");
    return;
  }

  // ---- 步骤 4: 发布规划结果 ----
  // 将最优解（第一个方案）发布到 RViz，供用户可视化验证
  task_.introspection().publishSolution(*task_.solutions().front());

  // ---- 步骤 5: 执行最优方案 ----
  // 将规划结果发送给机器人控制器执行
  auto result = task_.execute(*task_.solutions().front());
  if (result.val != moveit_msgs::msg::MoveItErrorCodes::SUCCESS)
  {
    RCLCPP_ERROR_STREAM(LOGGER, "Task execution failed");
    return;
  }
}

// ============================================================================
// 模块 7: 任务创建 — Pick-and-Place 流水线 (Task Creation)
// ============================================================================
// createTask() 是 MTC 的核心，构建了一个完整的 pick-and-place 任务流水线。
//
// 流水线由多个"阶段" (Stage) 组成，每个阶段完成一个子任务。
// 阶段按照添加顺序依次执行，形成类似流水线的结构：
//
//   总流水线结构:
//   ┌─────────────────────────────────────────────────────┐
//   │ "demo task"                                         │
//   │                                                     │
//   │  1. CurrentState     — 捕获当前机器人状态             │
//   │  2. open hand        — 张开手爪                       │
//   │  3. move to pick     — 移动到抓取预备区域              │
//   │  4. "pick object"    — 抓取子容器 (SerialContainer)   │
//   │     ├── approach object   — 沿 Z 轴靠近物体           │
//   │     ├── generate grasp pose — 生成候选抓取姿态         │
//   │     ├── grasp pose IK     — 逆运动学求解              │
//   │     ├── allow collision   — 临时允许手-物碰撞         │
//   │     ├── close hand        — 闭合手爪                  │
//   │     ├── attach object     — 将物体附着到手爪          │
//   │     └── lift object       — 提起物体                  │
//   │  5. "place object"   — 放置子容器 (SerialContainer)   │
//   │     ├── move to place     — 移动到放置预备区域         │
//   │     ├── generate place pose — 生成放置姿态             │
//   │     ├── place pose IK     — 逆运动学求解              │
//   │     ├── open hand         — 张开手爪                  │
//   │     ├── forbid collision  — 恢复手-物碰撞检测         │
//   │     ├── detach object     — 解除物体附着              │
//   │     └── retreat           — 后退远离物体              │
//   │  6. return home      — 返回初始位姿 (ready)          │
//   └─────────────────────────────────────────────────────┘
//

mtc::Task MTCTaskNode::createTask()
{
  // ---- 7.1 任务初始化 ----
  mtc::Task task;
  task.stages()->setName("demo task");  // 为任务命名，便于调试和可视化

  // 从 ROS 参数服务器加载机器人模型（URDF/SRDF）
  task.loadRobotModel(node_);

  // 定义关键的运动组名称和参考坐标系
  const auto& arm_group_name = "panda_arm";  // 机械臂运动组
  const auto& hand_group_name = "hand";      // 手爪运动组
  const auto& hand_frame = "panda_hand";     // 手爪末端坐标系（TCP 参考点）

  // 将参数设置为任务属性，后续阶段可通过属性继承机制自动获取
  task.setProperty("group", arm_group_name);   // 默认运动组
  task.setProperty("eef", hand_group_name);    // 末端执行器 (End-Effector)
  task.setProperty("ik_frame", hand_frame);   // IK 求解参考坐标系

  // ---- 7.2 CurrentState 阶段：捕获当前状态 ----
  // 这是每个 MTC 任务必需的起始阶段。
  // 它记录当前机器人关节角度和场景状态，作为后续规划的起点。
  // 保存原始指针以便后续作为 GenerateGraspPose 的监视目标。
  mtc::Stage* current_state_ptr = nullptr;
  auto stage_state_current = std::make_unique<mtc::stages::CurrentState>("current");
  current_state_ptr = stage_state_current.get();
  task.add(std::move(stage_state_current));

  // ---- 7.3 创建三种规划器（求解器）----
  // 不同的阶段使用不同类型的规划器，各有适用场景：

  // (a) 采样规划器 (PipelinePlanner)：基于 OMPL 等采样算法的全局规划器
  //     适用于大范围、自由空间中的运动规划（如移动到抓取预备区域）
  auto sampling_planner = std::make_shared<mtc::solvers::PipelinePlanner>(node_);

  // (b) 关节插值规划器 (JointInterpolationPlanner)：在关节空间内线性插值
  //     适用于单一动作组的简单运动（如开/合手爪、回到初始位姿）
  auto interpolation_planner = std::make_shared<mtc::solvers::JointInterpolationPlanner>();

  // (c) 笛卡尔路径规划器 (CartesianPath)：在笛卡尔空间中沿直线运动
  //     适用于需要精确末端轨迹的操作（如靠近物体、提起物体、后退）
  auto cartesian_planner = std::make_shared<mtc::solvers::CartesianPath>();
  cartesian_planner->setMaxVelocityScalingFactor(1.0);      // 最大速度缩放因子 (1.0 = 全速)
  cartesian_planner->setMaxAccelerationScalingFactor(1.0);  // 最大加速度缩放因子 (1.0 = 全加速)
  cartesian_planner->setStepSize(.01);                      // 路径插值步长 (1cm)

  // ---- 7.4 预抓取阶段：张开手爪 ----
  // 在执行抓取操作之前，先确保手爪处于打开状态。
  // 使用关节插值规划器，将 hand 运动组驱动到 "open" 预定义姿态。
  auto stage_open_hand = std::make_unique<mtc::stages::MoveTo>("open hand", interpolation_planner);
  stage_open_hand->setGroup(hand_group_name);  // 指定运动组
  stage_open_hand->setGoal("open");           // 目标姿态名称（在 SRDF 中定义）
  task.add(std::move(stage_open_hand));

  // ---- 7.5 移动到抓取预备区域 ----
  // 使用 Connect 阶段将机械臂从当前位置移动到抓取点附近。
  // Connect 阶段内部会自动计算一个可行的中间连接路径。
  auto stage_move_to_pick = std::make_unique<mtc::stages::Connect>(
      "move to pick",
      mtc::stages::Connect::GroupPlannerVector{ { arm_group_name, sampling_planner } });
  stage_move_to_pick->setTimeout(5.0);  // 规划超时 5 秒
  // 从父阶段继承初始化状态（当前位置）
  stage_move_to_pick->properties().configureInitFrom(mtc::Stage::PARENT);
  task.add(std::move(stage_move_to_pick));

  // =========================================================================
  // 7.6 抓取子容器 "pick object"
  // =========================================================================
  // SerialContainer 是 MTC 中的子流水线容器，用于将多个相关联的阶段
  // 组织成一个逻辑单元。内部阶段按顺序执行。
  // 这里将所有与"抓取"相关的操作（靠近、生成抓取姿态、IK、碰撞处理、
  // 闭合手爪、附着、提起）封装在一个子容器中。
  mtc::Stage* attach_object_stage = nullptr;  // 保存指针，供后续放置阶段监视

  {
    auto grasp = std::make_unique<mtc::SerialContainer>("pick object");

    // 从父任务继承关键属性到子容器，确保子阶段能访问运动组和坐标系信息
    task.properties().exposeTo(grasp->properties(), { "eef", "group", "ik_frame" });
    grasp->properties().configureInitFrom(mtc::Stage::PARENT, { "eef", "group", "ik_frame" });

    // ---- 7.6.1 靠近物体 (Approach) ----
    // 沿手爪坐标系 Z 轴正方向移动 0.1~0.15m，从物体上方靠近。
    // 使用笛卡尔路径规划器确保直线运动。
    auto stage_approach_object =
        std::make_unique<mtc::stages::MoveRelative>("approach object", cartesian_planner);
    stage_approach_object->properties().set("marker_ns", "approach_object");  // RViz 可视化标记命名空间
    stage_approach_object->properties().set("link", hand_frame);              // 运动参考连杆
    stage_approach_object->properties().configureInitFrom(mtc::Stage::PARENT, { "group" });
    stage_approach_object->setMinMaxDistance(0.1, 0.15);  // 移动距离范围 [0.1, 0.15]m

    // 定义运动方向：沿手爪坐标系 Z 轴正方向（即手爪指向物体的方向）
    geometry_msgs::msg::Vector3Stamped vec;
    vec.header.frame_id = hand_frame;
    vec.vector.z = 1.0;
    stage_approach_object->setDirection(vec);
    grasp->insert(std::move(stage_approach_object));

    // ---- 7.6.2 生成候选抓取姿态 (Generate Grasp Pose) ----
    // 根据物体的几何形状，自动生成多个候选抓取姿态。
    // 对于圆柱体，会在其周围按角度增量生成一系列对称的抓取姿态。
    auto stage_generate_grasp_pose =
        std::make_unique<mtc::stages::GenerateGraspPose>("generate grasp pose");
    stage_generate_grasp_pose->properties().configureInitFrom(mtc::Stage::PARENT);
    stage_generate_grasp_pose->properties().set("marker_ns", "grasp_pose");
    stage_generate_grasp_pose->setPreGraspPose("open");  // 抓取前的手爪姿态
    stage_generate_grasp_pose->setObject("object");      // 目标物体 ID
    stage_generate_grasp_pose->setAngleDelta(M_PI / 12); // 角度步长 15°（绕物体对称轴采样）
    stage_generate_grasp_pose->setMonitoredStage(current_state_ptr);  // 监视当前状态以获取场景信息
    // 注意：GenerateGraspPose 作为 ComputeIK 的子阶段（wrapper），不直接插入容器

    // ---- 7.6.3 逆运动学求解 (ComputeIK) ----
    // 将 GenerateGraspPose 生成的每个候选抓取姿态作为 IK 目标，
    // 求解对应的关节角度，并筛选出可行的解。
    auto wrapper =
        std::make_unique<mtc::stages::ComputeIK>("grasp pose IK", std::move(stage_generate_grasp_pose));
    wrapper->setMaxIKSolutions(8);        // 最多保留 8 个 IK 解
    wrapper->setMinSolutionDistance(1.0); // 解之间的最小关节空间距离（去重）

    // --- 新增：计算手掌相对于抓取点的几何偏移 ---
    // 目的：调整 IK 求解的参考坐标系，使手掌的实际位置与物体表面保持合理距离。
    // 默认情况下，抓取姿态的参考点位于手爪的 TCP（Tool Center Point），
    // 但实际抓取时需要让手掌相对于物体有所偏移。
    Eigen::Isometry3d grasp_frame_transform;
    // 构建旋转变换：绕 X、Y、Z 轴各旋转 90°，调整手掌朝向
    Eigen::Quaterniond q = Eigen::AngleAxisd(M_PI / 2.0, Eigen::Vector3d::UnitX()) *
                           Eigen::AngleAxisd(M_PI / 2.0, Eigen::Vector3d::UnitY()) *
                           Eigen::AngleAxisd(M_PI / 2.0, Eigen::Vector3d::UnitZ());
    grasp_frame_transform.linear() = q.matrix();
    // 将手掌沿 Z 轴向后推 0.1 米（留出夹爪长度，使夹爪末端到达物体表面）
    grasp_frame_transform.translation().z() = 0.1;

    // 应用带有偏移的 IK Frame 变换
    wrapper->setIKFrame(grasp_frame_transform, hand_frame);
    // --------------------------------------------

    // 配置属性继承：eef 和 group 从父容器继承，target_pose 从内部接口获取
    wrapper->properties().configureInitFrom(mtc::Stage::PARENT, { "eef", "group" });
    wrapper->properties().configureInitFrom(mtc::Stage::INTERFACE, { "target_pose" });
    grasp->insert(std::move(wrapper));

    // ---- 7.6.4 临时允许碰撞 (Allow Collision) ----
    // 在抓取过程中，手爪必然会与物体接触，因此需要临时禁用
    // 手爪各连杆与物体之间的碰撞检测，否则规划器会认为抓取姿态无效。
    auto stage_allow_collision =
        std::make_unique<mtc::stages::ModifyPlanningScene>("allow collision (hand,object)");
    stage_allow_collision->allowCollisions(
        "object",  // 目标物体
        task.getRobotModel()
            ->getJointModelGroup(hand_group_name)
            ->getLinkModelNamesWithCollisionGeometry(),  // 手爪所有带碰撞几何体的连杆
        true);  // true = 允许碰撞
    grasp->insert(std::move(stage_allow_collision));

    // ---- 7.6.5 闭合手爪 (Close Hand) ----
    // 使用关节插值规划器，将手爪从 "open" 驱动到 "close" 姿态，完成抓取
    auto stage_close_hand = std::make_unique<mtc::stages::MoveTo>("close hand", interpolation_planner);
    stage_close_hand->setGroup(hand_group_name);
    stage_close_hand->setGoal("close");
    grasp->insert(std::move(stage_close_hand));

    // ---- 7.6.6 附着物体 (Attach Object) ----
    // 将物体 "附着" 到手爪的 hand_frame 坐标系上。
    // 这意味着后续运动中，物体会随同手爪一起运动（物体相对于手爪固定）。
    // 保存此阶段的指针，供放置子容器中的 GeneratePlacePose 监视。
    auto stage_attach_object = std::make_unique<mtc::stages::ModifyPlanningScene>("attach object");
    stage_attach_object->attachObject("object", hand_frame);
    attach_object_stage = stage_attach_object.get();
    grasp->insert(std::move(stage_attach_object));

    // ---- 7.6.7 提起物体 (Lift) ----
    // 沿世界坐标系 Z 轴正方向向上提起 0.01~0.05m
    auto stage_lift_object =
        std::make_unique<mtc::stages::MoveRelative>("lift object", cartesian_planner);
    stage_lift_object->properties().configureInitFrom(mtc::Stage::PARENT, { "group" });
    stage_lift_object->setMinMaxDistance(0.01, 0.05);
    stage_lift_object->setIKFrame(hand_frame);
    stage_lift_object->properties().set("marker_ns", "lift_object");

    // 定义提起方向：沿世界坐标系 Z 轴正方向（垂直向上）
    geometry_msgs::msg::Vector3Stamped lift_vec;
    lift_vec.header.frame_id = "world";
    lift_vec.vector.z = 1.0;
    stage_lift_object->setDirection(lift_vec);
    grasp->insert(std::move(stage_lift_object));

    // 将整个抓取子容器添加到任务流水线中
    task.add(std::move(grasp));
  }

  // =========================================================================
  // 7.7 放置子容器 "place object"
  // =========================================================================
  // 与抓取子容器对称，将所有与"放置"相关的操作封装在一个子容器中：
  //   移动到放置区域 -> 生成放置姿态 -> IK 求解 -> 张开手爪 ->
  //   恢复碰撞检测 -> 解除附着 -> 后退
  {
    auto place = std::make_unique<mtc::SerialContainer>("place object");

    // 继承父任务的关键属性
    task.properties().exposeTo(place->properties(), { "eef", "group", "ik_frame" });
    place->properties().configureInitFrom(mtc::Stage::PARENT, { "eef", "group", "ik_frame" });

    // ---- 7.7.1 移动到放置区域 ----
    // 使用 Connect 阶段同时规划机械臂和手爪的运动，移动到放置点的预备位置
    auto stage_move_to_place = std::make_unique<mtc::stages::Connect>(
        "move to place",
        mtc::stages::Connect::GroupPlannerVector{ { arm_group_name, sampling_planner },
                                                  { hand_group_name, interpolation_planner } });
    stage_move_to_place->setTimeout(5.0);
    stage_move_to_place->properties().configureInitFrom(mtc::Stage::PARENT);
    place->insert(std::move(stage_move_to_place));

    // ---- 7.7.2 生成放置姿态 (Generate Place Pose) ----
    // 为物体生成候选放置姿态。
    // 这里指定了一个固定的目标位姿（world 坐标系中 x=0.5, y=0.25, z=0.05），
    // 物体将被放置到该位置。
    auto stage_generate_place_pose =
        std::make_unique<mtc::stages::GeneratePlacePose>("generate place pose");
    stage_generate_place_pose->properties().configureInitFrom(mtc::Stage::PARENT);
    stage_generate_place_pose->properties().set("marker_ns", "place_pose");
    stage_generate_place_pose->setObject("object");

    // 定义目标放置位姿
    geometry_msgs::msg::PoseStamped target_pose_msg;
    target_pose_msg.header.frame_id = "world";
    target_pose_msg.pose.position.x = 0.5;     // 机器人前方 0.5m
    target_pose_msg.pose.position.y = 0.25;    // 偏右侧 0.25m（与抓取位置对称）
    target_pose_msg.pose.position.z = 0.05;    // 桌面高度

    target_pose_msg.pose.orientation.x = 0.0;  // 无旋转
    target_pose_msg.pose.orientation.y = 0.0;  // 无旋转
    target_pose_msg.pose.orientation.z = 0.0;  // 无旋转
    target_pose_msg.pose.orientation.w = 1.0;  // 无旋转
    stage_generate_place_pose->setPose(target_pose_msg);

    // 监视附着阶段：确保放置姿态在物体已被附着的前提下计算
    stage_generate_place_pose->setMonitoredStage(attach_object_stage);

    // ---- 7.7.3 逆运动学求解 (ComputeIK) ----
    // 将生成的候选放置姿态转换为可行的关节配置
    auto wrapper =
        std::make_unique<mtc::stages::ComputeIK>("place pose IK", std::move(stage_generate_place_pose));
    
    Eigen::Isometry3d place_frame_transform;
    Eigen::Quaterniond q = Eigen::AngleAxisd(M_PI / 2.0, Eigen::Vector3d::UnitX()) *
                           Eigen::AngleAxisd(M_PI / 2.0, Eigen::Vector3d::UnitY()) *
                           Eigen::AngleAxisd(M_PI / 2.0, Eigen::Vector3d::UnitZ());
    place_frame_transform.linear() = q.matrix();
    place_frame_transform.translation().z() = 0.1;

    wrapper->setIKFrame(place_frame_transform, hand_frame);
    
    wrapper->setMaxIKSolutions(2);         // 最多保留 2 个 IK 解
    wrapper->setMinSolutionDistance(1.0);  // 解之间的最小关节空间距离
    //wrapper->setIKFrame(hand_frame);
    wrapper->properties().configureInitFrom(mtc::Stage::PARENT, { "eef", "group" });
    wrapper->properties().configureInitFrom(mtc::Stage::INTERFACE, { "target_pose" });
    place->insert(std::move(wrapper));

    // ---- 7.7.4 张开手爪 (Open Hand) ----
    // 放置之前先张开手爪，释放物体
    auto stage_open_hand =
        std::make_unique<mtc::stages::MoveTo>("open hand", interpolation_planner);
    stage_open_hand->setGroup(hand_group_name);
    stage_open_hand->setGoal("open");
    place->insert(std::move(stage_open_hand));

    // ---- 7.7.5 恢复碰撞检测 (Forbid Collision) ----
    // 放置完成后，恢复手爪与物体之间的碰撞检测。
    // 将 allowCollisions 的第三个参数设为 false 表示禁止碰撞。
    auto stage_forbid_collision =
        std::make_unique<mtc::stages::ModifyPlanningScene>("forbid collision (hand,object)");
    stage_forbid_collision->allowCollisions(
        "object",
        task.getRobotModel()
            ->getJointModelGroup(hand_group_name)
            ->getLinkModelNamesWithCollisionGeometry(),
        false);  // false = 禁止碰撞
    place->insert(std::move(stage_forbid_collision));

    // ---- 7.7.6 解除附着 (Detach Object) ----
    // 将物体从手爪上解除附着，使物体重新成为独立的场景对象
    auto stage_detach_object = std::make_unique<mtc::stages::ModifyPlanningScene>("detach object");
    stage_detach_object->detachObject("object", hand_frame);
    place->insert(std::move(stage_detach_object));

    // ---- 7.7.7 后退 (Retreat) ----
    // 放置完成后，沿世界坐标系 X 轴负方向后退 0.1~0.15m，远离物体
    auto stage_retreat =
        std::make_unique<mtc::stages::MoveRelative>("retreat", cartesian_planner);
    stage_retreat->properties().configureInitFrom(mtc::Stage::PARENT, { "group" });
    stage_retreat->setMinMaxDistance(0.1, 0.15);
    stage_retreat->setIKFrame(hand_frame);
    stage_retreat->properties().set("marker_ns", "retreat");

    // 定义后退方向：沿世界坐标系 X 轴负方向（向后退出）
    geometry_msgs::msg::Vector3Stamped retreat_vec;
    retreat_vec.header.frame_id = "world";
    retreat_vec.vector.x = -0.5;
    stage_retreat->setDirection(retreat_vec);
    place->insert(std::move(stage_retreat));

    // 将整个放置子容器添加到任务流水线中
    task.add(std::move(place));
  }

  // ---- 7.8 返回初始位姿 (Return Home) ----
  // 所有操作完成后，将机械臂移动到 "ready" 预定义姿态。
  // 这是一个安全收尾操作，确保机器人回到已知的安全位置。
  auto stage_return_home =
      std::make_unique<mtc::stages::MoveTo>("return home", interpolation_planner);
  stage_return_home->properties().configureInitFrom(mtc::Stage::PARENT, { "group" });
  stage_return_home->setGoal("ready");
  task.add(std::move(stage_return_home));

  // 返回构建完成的任务对象
  return task;
}

// ============================================================================
// 模块 8: 主函数 (Main Function)
// ============================================================================
// 程序入口：初始化 ROS 2，创建节点，设置规划场景，执行任务，最后清理退出。
//
// 使用多线程执行器的原因：
//   MTC 任务执行期间需要同时处理多个异步操作（如 MoveIt 服务调用、
//   TF 坐标变换监听等），多线程执行器允许这些操作并行处理。

int main(int argc, char** argv)
{
  // ---- 8.1 ROS 2 初始化 ----
  rclcpp::init(argc, argv);

  // ---- 8.2 配置节点选项 ----
  // 自动从参数覆盖文件（YAML）中声明参数，方便运行时调参
  rclcpp::NodeOptions options;
  options.automatically_declare_parameters_from_overrides(true);

  // ---- 8.3 创建 MTC 任务节点 ----
  auto mtc_task_node = std::make_shared<MTCTaskNode>(options);

  // ---- 8.4 启动多线程执行器 ----
  // 在独立线程中运行执行器，使主线程可以同步地进行场景设置和任务执行
  rclcpp::executors::MultiThreadedExecutor executor;
  auto spin_thread = std::make_unique<std::thread>([&executor, &mtc_task_node]() {
    executor.add_node(mtc_task_node->getNodeBaseInterface());   // 将节点加入执行器
    executor.spin();                                            // 开始事件循环（阻塞）
    executor.remove_node(mtc_task_node->getNodeBaseInterface()); // 清理节点
  });

  // ---- 8.5 设置规划场景 ----
  // 向 MoveIt 场景中添加碰撞对象（圆柱体），必须在任务规划之前完成
  mtc_task_node->setupPlanningScene();

  // ---- 8.6 执行 pick-and-place 任务 ----
  // 构建 -> 初始化 -> 规划 -> 执行
  mtc_task_node->doTask();

  // ---- 8.7 等待执行器线程结束并清理 ----
  spin_thread->join();       // 等待 ROS 线程完成
  rclcpp::shutdown();        // 关闭 ROS 2 客户端库
  return 0;
}
