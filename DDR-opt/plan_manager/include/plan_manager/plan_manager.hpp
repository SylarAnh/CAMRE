// #ifndef _PLAN_MANAGER_HPP_
// #define _PLAN_MANAGER_HPP_

// #include "plan_env_compare/sdf_map.h"
// #include "visualizer/visualizer.hpp"
// #include "front_end/jps_planner/jps_planner.h"
// #include "geometry_msgs/PoseStamped.h"
// #include "back_end/optimizer.h"
// #include "tf/tf.h"
// #include "tf/transform_datatypes.h"
// #include "carstatemsgs/CarState.h"
// #include "carstatemsgs/Polynome.h"
// #include "std_msgs/Bool.h"
// #include "star_convex_handle.h"

// #include <thread>
// #include <mutex>
// #include <set>
// #include <cmath>
// #include <limits>
// #include <memory>
// #include <string>
// #include <vector>
// #include <sstream>
// #include <iomanip>
// #include <stdexcept>

// #include <nav_msgs/Odometry.h>
// #include <std_msgs/Float32MultiArray.h>
// #include <sensor_msgs/PointCloud2.h>
// #include <tf/transform_listener.h>
// #include <std_msgs/Float64.h>

// #include <tf2_ros/buffer.h>
// #include <tf2_ros/transform_listener.h>

// enum StateMachine{
//   INIT,
//   IDLE,
//   PLANNING,
//   REPLAN,
//   GOINGTOGOAL,
//   EMERGENCY_STOP,
// };

// class PlanManager
// {
//   private:
//     ros::NodeHandle nh_;

//     std::string name_space;
//     std::shared_ptr<SDFmap> sdfmap_;
//     std::shared_ptr<Visualizer> visualizer_;
//     std::shared_ptr<MSPlanner> msplanner_;
//     std::shared_ptr<JPS::JPSPlanner> jps_planner_;

//     ros::Subscriber goal_sub_;
//     ros::Subscriber current_state_sub_, current_vel_sub_;
//     ros::Subscriber sub_target_temp_, sub_graph_emergency_;
//     ros::Subscriber edges_sub_;
//     ros::Subscriber sub_weights_;
//     ros::Subscriber current_state_pose_sub_;
//     ros::Timer main_thread_timer_;
//     ros::Publisher cmd_pub_;
//     ros::Publisher mpc_polynome_pub_;
//     ros::Publisher emergency_stop_pub_;
//     ros::Publisher solving_failed_pub_;
//     ros::Publisher traj_feasibility_pub_;
//     ros::Publisher scale_down_param_pub_, graph_emergency_param_pub_;

//     ros::Publisher record_pub_;

//     ros::Time current_time_;
//     Eigen::Vector3d current_state_XYTheta_;
//     Eigen::Vector3d current_state_VAJ_;
//     Eigen::Vector3d current_state_OAJ_;

//     double plan_start_time_;
//     Eigen::Vector3d plan_start_state_XYTheta;
//     Eigen::Vector3d plan_start_state_VAJ;
//     Eigen::Vector3d plan_start_state_OAJ;

//     Eigen::Vector3d goal_state_;

//     ros::Time Traj_start_time_;
//     double Traj_total_time_;

//     ros::Time loop_start_time_;

//     bool have_geometry_ = false;
//     bool have_graph_ = false;
//     bool have_goal_ = false;
//     bool has_target_type_ = false;
//     bool target_type_ = false;
//     bool graph_emergency_ = false;

//     bool if_fix_final_ = false;
//     Eigen::Vector3d final_state_ = Eigen::Vector3d::Zero();

//     double replan_time_ = 10000.0;
//     double max_replan_time_ = 1.0;

//     double predicted_traj_start_time_ = -1.0;

//     StateMachine state_machine_ = StateMachine::INIT;

//     std::string robot_ns_;
//     int robot_index_ = 0;
//     mutable std::mutex mtx_;
//     std::vector<int> neighbors_;
//     std::vector<float> weights_;
//     int num_robots_ = 0;
//     double los_margin_, alpha_, sd_threshold_;
//     std::vector<Eigen::Vector2d> other_robots_pose_by_id_;
//     std::vector<bool> has_other_pose_by_id_;
//     std::vector<ros::Subscriber> subs_other_robots_pose_by_id_;

//     std::vector<Eigen::Vector2d> connected_robots_pose_by_id_;
//     std::vector<bool> has_connected_robots_pose_by_id_;
//     std::vector<std::vector<Eigen::Vector2d>> connected_robots_convexhull_by_id_;
//     std::vector<bool> has_connected_convexhulls_by_id_;
//     std::vector<ros::Subscriber> subs_connected_robots_pose_by_id_;
//     std::vector<ros::Subscriber> subs_connected_convexhulls_by_id_;

//     std::shared_ptr<star_convex_handle::StarConvexHandler> scp_;
//     int emerge_stop_counts = 0;
//     int stop_countdown_ = 0;
//     bool emergency_pub_state_ = false; // 可选：避免重复publish
//     int los_stop_countdown_{0};        // remaining stop rounds
//     bool los_stop_active_{false};      // last published state (optional)
//     int los_stop_rounds_{5};          // or rosparam

//   private:
//     int parseRobotIndex(const std::string& ns) {
//       // 优先从最后一个 "robot_" 后提取数字，避免 robot_ns_[7] 越界
//       std::size_t pos = ns.rfind("robot_");
//       if (pos == std::string::npos) {
//         ROS_WARN("Failed to parse robot index from namespace: %s", ns.c_str());
//         return 0;
//       }
//       pos += 6; // skip "robot_"
//       std::size_t end = pos;
//       while (end < ns.size() && std::isdigit(static_cast<unsigned char>(ns[end]))) {
//         ++end;
//       }
//       if (end == pos) {
//         ROS_WARN("Failed to parse robot index digits from namespace: %s", ns.c_str());
//         return 0;
//       }
//       try {
//         return std::stoi(ns.substr(pos, end - pos));
//       } catch (...) {
//         ROS_WARN("Exception when parsing robot index from namespace: %s", ns.c_str());
//         return 0;
//       }
//     }

//   public:
//     PlanManager(ros::NodeHandle nh){
//       nh_ = nh;
//       scp_ = std::make_shared<star_convex_handle::StarConvexHandler>(nh_);
//       nh_.param("num_robots", num_robots_, 0);
//       nh_.param("los_margin", los_margin_, 1.5);
//       nh_.param("alpha", alpha_, 0.25);
//       nh_.param("sd_threshold", sd_threshold_, 0.6);

//       other_robots_pose_by_id_.assign(num_robots_ + 1, Eigen::Vector2d::Zero());
//       has_other_pose_by_id_.assign(num_robots_ + 1, false);
//       subs_other_robots_pose_by_id_.resize(num_robots_ + 1);

//       connected_robots_pose_by_id_.assign(num_robots_ + 1, Eigen::Vector2d::Zero());
//       has_connected_robots_pose_by_id_.assign(num_robots_ + 1, false);
//       connected_robots_convexhull_by_id_.resize(num_robots_ + 1);
//       has_connected_convexhulls_by_id_.assign(num_robots_ + 1, false);
//       subs_connected_robots_pose_by_id_.resize(num_robots_ + 1);
//       subs_connected_convexhulls_by_id_.resize(num_robots_ + 1);

//       sdfmap_ = std::make_shared<SDFmap>(nh);
//       visualizer_ = std::make_shared<Visualizer>(nh);
//       msplanner_ = std::make_shared<MSPlanner>(Config(ros::NodeHandle("~")), nh_, sdfmap_);
//       jps_planner_ = std::make_shared<JPS::JPSPlanner>(sdfmap_, nh_);

//       robot_ns_ = ros::names::parentNamespace(nh_.getNamespace());
//       robot_index_ = parseRobotIndex(robot_ns_);

//       goal_sub_ = nh_.subscribe<geometry_msgs::PoseStamped>(robot_ns_ + "/move_base_simple/goal", 1, &PlanManager::goal_callback, this);
//       current_state_sub_ = nh_.subscribe<nav_msgs::Odometry>(robot_ns_ + "/lidar/odometry_gt", 10, &PlanManager::GeometryCallbackPose, this);
//       sub_target_temp_ = nh_.subscribe<std_msgs::Bool>(robot_ns_ + "/target_type", 10, &PlanManager::CallbackTT, this);
//       sub_graph_emergency_ = nh_.subscribe<std_msgs::Bool>("/graph_emergency", 10, &PlanManager::CallbackGraphEmergency, this);

//       for (int id = 1; id <= num_robots_; ++id) {
//         if (id == robot_index_) continue;
//         subs_other_robots_pose_by_id_[id] = nh_.subscribe<nav_msgs::Odometry>(
//           "/robot_" + std::to_string(id) + "/lidar/odometry_gt", 1,
//           boost::bind(&PlanManager::otherrobotsCb, this, _1, id)
//         );
//       }

//       edges_sub_ = nh_.subscribe<std_msgs::Float32MultiArray>("/mst_graph/edges", 1, &PlanManager::edgesCb, this);

//       main_thread_timer_ = nh_.createTimer(ros::Duration(0.001), &PlanManager::MainThread, this);
//       cmd_pub_ = nh_.advertise<carstatemsgs::CarState>(robot_ns_ + "/simulation/PoseSub", 1);
//       emergency_stop_pub_ = nh_.advertise<std_msgs::Bool>(robot_ns_ + "/planner/emergency_stop", 1);
//       solving_failed_pub_ = nh_.advertise<std_msgs::Bool>(robot_ns_ + "/planner/solving_failed", 1);
//       traj_feasibility_pub_ = nh_.advertise<std_msgs::Bool>(robot_ns_ + "/planner/traj_feasibility", 1);

//       record_pub_ = nh_.advertise<visualization_msgs::Marker>(robot_ns_ + "/planner/calculator_time", 1);

//       scale_down_param_pub_ = nh_.advertise<std_msgs::Float64>(robot_ns_ + "/scale_down_pram", 1);
//       graph_emergency_param_pub_ = nh_.advertise<std_msgs::Bool>("/graph_emergency", 1);
//       mpc_polynome_pub_ = nh_.advertise<carstatemsgs::Polynome>(robot_ns_ + "/traj", 1);

//       nh_.param<bool>("if_fix_final", if_fix_final_, false);
//       if (if_fix_final_) {
//         nh_.param<double>("final_x", final_state_(0), 0.0);
//         nh_.param<double>("final_y", final_state_(1), 0.0);
//         nh_.param<double>("final_yaw", final_state_(2), 0.0);
//       }

//       nh_.param<double>("replan_time", replan_time_, 10000.0);
//       nh_.param<double>("max_replan_time", max_replan_time_, 1.0);

//       state_machine_ = StateMachine::IDLE;
//       loop_start_time_ = ros::Time::now();
//     }

//     ~PlanManager() = default;

//     void printStateMachine(){
//       if(state_machine_ == INIT) ROS_INFO("state_machine_ == INIT");
//       if(state_machine_ == IDLE) ROS_INFO("state_machine_ == IDLE");
//       if(state_machine_ == PLANNING) ROS_INFO("state_machine_ == PLANNING");
//       if(state_machine_ == REPLAN) ROS_INFO("state_machine_ == REPLAN");
//     }

//     // void GeometryCallback(const carstatemsgs::CarState::ConstPtr &msg){
//     //   have_geometry_ = true;
//     //   current_state_XYTheta_ << msg->x, msg->y, msg->yaw;
//     //   current_state_VAJ_ << msg->v, msg->a, msg->js;
//     //   current_state_OAJ_ << msg->omega, msg->alpha, msg->jyaw;
//     //   current_time_ = msg->Header.stamp;
//     // }

//     // void GeometryCallback(const nav_msgs::Odometry::ConstPtr &msg){
//     //   have_geometry_ = true;
//     //   current_state_XYTheta_ << msg->pose.pose.position.x, msg->pose.pose.position.y, tf::getYaw(msg->pose.pose.orientation);
//     //   current_state_VAJ_ << 0.0, 0.0, 0.0;
//     //   current_state_OAJ_ << 0.0, 0.0, 0.0;
//     //   current_time_ = msg->header.stamp;
//     // }

//     void GeometryCallbackPose(const nav_msgs::Odometry::ConstPtr &msg){
//       static tf2_ros::Buffer tf_buffer;
//       static tf2_ros::TransformListener tf_listener(tf_buffer);
//       try
//       {
//         geometry_msgs::TransformStamped transformStamped;
//         transformStamped = tf_buffer.lookupTransform("map", msg->child_frame_id, msg->header.stamp);
//         const double x = transformStamped.transform.translation.x;
//         const double y = transformStamped.transform.translation.y;
//         const double yaw = tf::getYaw(transformStamped.transform.rotation);

//         {
//           std::lock_guard<std::mutex> lock(mtx_);
//           have_geometry_ = true;
//           current_state_XYTheta_ << x, y, yaw;
//           current_state_VAJ_ << msg->twist.twist.linear.x, 0.0, 0.0;
//           current_state_OAJ_ << msg->twist.twist.angular.z, 0.0, 0.0;
//           current_time_ = ros::Time::now();
//         }
//       }
//       catch (const tf::TransformException& ex)
//       {
//         ROS_WARN_THROTTLE(1.0, "TF lookup failed: %s", ex.what());
//       }
//     }

//     // void VelocityCallbackPose(const nav_msgs::Odometry::ConstPtr &msg){
//     //   current_state_VAJ_ << msg->twist.twist.linear.x, 0.0, 0.0;
//     //   current_state_OAJ_ << msg->twist.twist.angular.z, 0.0, 0.0;
//     // }

//     void CallbackTT(const std_msgs::Bool::ConstPtr &msg) {
//       std::lock_guard<std::mutex> lock(mtx_);
//       has_target_type_ = true;
//       target_type_ = msg->data;
//     }

//     void CallbackGraphEmergency(const std_msgs::Bool::ConstPtr &msg) {
//       std::lock_guard<std::mutex> lock(mtx_);
//       graph_emergency_ = msg->data;
//     }

//     void otherrobotsCb(const nav_msgs::Odometry::ConstPtr &msg, int robot_id) {
//       if (robot_id < 1 || robot_id > num_robots_) return;

//       static tf2_ros::Buffer tf_buffer;
//       static tf2_ros::TransformListener tf_listener(tf_buffer);
//       try
//       {
//         geometry_msgs::TransformStamped transformStamped;
//         transformStamped = tf_buffer.lookupTransform("map", msg->child_frame_id, msg->header.stamp, ros::Duration(0.1));
//         const double x = transformStamped.transform.translation.x;
//         const double y = transformStamped.transform.translation.y;

//         std::lock_guard<std::mutex> lock(mtx_);
//         have_geometry_ = true;
//         other_robots_pose_by_id_[robot_id] = Eigen::Vector2d(x, y);
//         has_other_pose_by_id_[robot_id] = true;
//       }
//       catch (const tf::TransformException& ex)
//       {
//         ROS_WARN_THROTTLE(1.0, "TF lookup failed: %s", ex.what());
//       }
//     }

//     void connectedrobotsCb(const nav_msgs::Odometry::ConstPtr &msg, int robot_id) {
//       if (robot_id < 1 || robot_id > num_robots_) return;

//       static tf2_ros::Buffer tf_buffer;
//       static tf2_ros::TransformListener tf_listener(tf_buffer);
//       try
//       {
//         geometry_msgs::TransformStamped transformStamped;
//         transformStamped = tf_buffer.lookupTransform("map", msg->child_frame_id, msg->header.stamp, ros::Duration(0.1));
//         const double x = transformStamped.transform.translation.x;
//         const double y = transformStamped.transform.translation.y;
//         const double yaw = tf::getYaw(transformStamped.transform.rotation);
//         (void)yaw;

//         std::lock_guard<std::mutex> lock(mtx_);
//         have_geometry_ = true;
//         connected_robots_pose_by_id_[robot_id] = Eigen::Vector2d(x, y);
//         has_connected_robots_pose_by_id_[robot_id] = true;
//       //   ROS_INFO_THROTTLE(0.2, "pose: x=%.3f y=%.3f yaw=%.3f(rad)", x, y, yaw);
//       }
//       catch (const tf::TransformException& ex)
//       {
//         ROS_WARN_THROTTLE(1.0, "TF lookup failed: %s", ex.what());
//       }
//     }

//     void connectedconvexhullsCb(const std_msgs::Float32MultiArray::ConstPtr &msg, int robot_id) {
//       if (robot_id < 1 || robot_id > num_robots_) return;
//       if (!allOhterPosesReady()) return;

//       const auto& data = msg->data;
//       if (data.size() % 2 != 0)
//       {
//         ROS_WARN("StarConvexHandler: data size not even, ignore.");
//         return;
//       }

//       std::vector<Eigen::Vector2d> tmp;
//       tmp.reserve(data.size()/2);
//       for (size_t i = 0; i < data.size(); i += 2)
//       {
//         if (!std::isfinite(data[i]) || !std::isfinite(data[i + 1])) {
//           ROS_WARN("StarConvexHandler: convex hull contains non-finite value, ignore.");
//           return;
//         }
//         tmp.emplace_back(static_cast<double>(data[i]),
//                          static_cast<double>(data[i + 1]));
//       }

//       {
//         std::lock_guard<std::mutex> lock(mtx_);
//         connected_robots_convexhull_by_id_[robot_id] = std::move(tmp);
//         has_connected_convexhulls_by_id_[robot_id] = true;
//       }
//     }

//     bool allOhterPosesReady() const {
//       std::lock_guard<std::mutex> lock(mtx_);
//       for (int id = 1; id <= num_robots_; ++id) {
//         if (id == robot_index_) continue;
//         if (id < 1 || id >= static_cast<int>(has_other_pose_by_id_.size())) return false;
//         if (!has_other_pose_by_id_[id]) return false;
//       }
//       return true;
//     }

//     bool allConnectedPosesReady() const {
//       std::lock_guard<std::mutex> lock(mtx_);
//       for (int nb : neighbors_) {
//         if (nb < 1 || nb >= static_cast<int>(has_connected_robots_pose_by_id_.size())) return false;
//         if (!has_connected_robots_pose_by_id_[nb]) return false;
//       }
//       return true;
//     }

//     bool allConnectedConvexHullsReady() const {
//       std::lock_guard<std::mutex> lock(mtx_);
//       for (int nb : neighbors_) {
//         if (nb < 1 || nb >= static_cast<int>(has_connected_convexhulls_by_id_.size())) return false;
//         if (!has_connected_convexhulls_by_id_[nb]) return false;
//       }
//       return true;
//     }

//     void edgesCb(const std_msgs::Float32MultiArrayConstPtr& msg) {
//       if (msg->data.size() % 3 != 0 || robot_ns_.empty()) {
//         ROS_WARN_THROTTLE(1.0, "edges array size invalid (%zu), ignore", msg->data.size());
//         return;
//       }

//       std::vector<int> new_neighbors;
//       std::vector<float> new_weights;

//       for (size_t i = 0; i < msg->data.size(); i += 3) {
//         const float uf = msg->data[i];
//         const float vf = msg->data[i + 1];
//         const float w  = msg->data[i + 2];

//         if (!std::isfinite(uf) || !std::isfinite(vf) || !std::isfinite(w)) {
//           ROS_WARN_THROTTLE(1.0, "Non-finite edge data detected, ignore.");
//           continue;
//         }

//         int u = static_cast<int>(uf);
//         int v = static_cast<int>(vf);

//         if (u < 1 || u > num_robots_ || v < 1 || v > num_robots_) {
//           ROS_WARN_THROTTLE(1.0, "Invalid edge id: (%d, %d), num_robots=%d", u, v, num_robots_);
//           continue;
//         }

//         if (u == robot_index_) {
//           new_neighbors.push_back(v);
//           new_weights.push_back(w);
//         }
//         else if (v == robot_index_) {
//           new_neighbors.push_back(u);
//           new_weights.push_back(w);
//         }
//       }

//       std::set<int> old_set;
//       std::set<int> new_set(new_neighbors.begin(), new_neighbors.end());

//       {
//         std::lock_guard<std::mutex> lock(mtx_);
//         have_graph_ = true;
//         old_set = std::set<int>(neighbors_.begin(), neighbors_.end());

//         for (int id : old_set) {
//           if (new_set.count(id)) continue;
//           if (id < 1 || id > num_robots_) continue;

//           subs_connected_robots_pose_by_id_[id].shutdown();
//           subs_connected_convexhulls_by_id_[id].shutdown();
//           has_connected_robots_pose_by_id_[id] = false;
//           has_connected_convexhulls_by_id_[id] = false;
//           connected_robots_pose_by_id_[id] = Eigen::Vector2d::Zero();
//           connected_robots_convexhull_by_id_[id].clear();
//         }

//         for (int id : new_set) {
//           if (old_set.count(id)) continue;
//           if (id < 1 || id > num_robots_) continue;

//           subs_connected_robots_pose_by_id_[id] = nh_.subscribe<nav_msgs::Odometry>(
//             "/robot_" + std::to_string(id) + "/lidar/odometry_gt", 1,
//             boost::bind(&PlanManager::connectedrobotsCb, this, _1, id)
//           );
//           subs_connected_convexhulls_by_id_[id] = nh_.subscribe<std_msgs::Float32MultiArray>(
//             "/robot_" + std::to_string(id) + "/vertices_convexhull", 1,
//             boost::bind(&PlanManager::connectedconvexhullsCb, this, _1, id)
//           );
//           has_connected_robots_pose_by_id_[id] = false;
//           has_connected_convexhulls_by_id_[id] = false;
//           connected_robots_pose_by_id_[id] = Eigen::Vector2d::Zero();
//           connected_robots_convexhull_by_id_[id].clear();
//         }

//         neighbors_ = std::move(new_neighbors);
//         weights_ = std::move(new_weights);
//       }

//       // std::ostringstream oss;
//       // oss << "robot " << robot_ns_ << " neighbors: ";
//       // bool first = true;
//       // for (int nb : neighbors_) {
//       //     if (!first) oss << ", ";
//       //     oss << nb;
//       //     first = false;
//       // }
//       // ROS_INFO_STREAM_THROTTLE(1.0, oss.str());
//     }

//     std::vector<int> getNeighbors() const {
//       std::lock_guard<std::mutex> lock(mtx_);
//       return std::vector<int>(neighbors_.begin(), neighbors_.end());
//     }

//     std::vector<float> getWeights() const {
//       std::lock_guard<std::mutex> lock(mtx_);
//       return weights_;
//     }

//     void goal_callback(const geometry_msgs::PoseStamped::ConstPtr &msg){
//       // Ignore the given goal at runtime, commenting out this check may cause unexpected bugs
//       // Especially when there is no re-planning
//       // if(state_machine_ != StateMachine::IDLE){
//       //   ROS_ERROR("Haven't reached the goal yet!!");
//       //   return;
//       // }
//       ROS_INFO("\n\n\n\n\n\n\n\n");
//       ROS_INFO("---------------------------------------------------------------");
//       ROS_INFO("---------------------------------------------------------------");

//       ROS_INFO("get goal!");

//       {
//         std::lock_guard<std::mutex> lock(mtx_);
//         state_machine_ = StateMachine::IDLE;
//         have_goal_ = true;
//         goal_state_ << msg->pose.position.x, msg->pose.position.y, tf::getYaw(msg->pose.orientation);
//         if(if_fix_final_) goal_state_ = final_state_;
//       }

//       ROS_INFO_STREAM("goal state: " << goal_state_.transpose());

//       ROS_INFO("---------------------------------------------------------------");
//       ROS_INFO("---------------------------------------------------------------");
//       ROS_INFO("\n\n\n\n\n\n\n\n");
//     }

//     bool CheckCollisionWithRobots() {
//       std::lock_guard<std::mutex> lock(mtx_);
//       for (int id = 1; id <= num_robots_; ++id) {
//         if (id == robot_index_) continue;
//         if (id < 1 || id >= static_cast<int>(has_other_pose_by_id_.size())) continue;
//         if (!has_other_pose_by_id_[id]) continue;
//         if (hypot(current_state_XYTheta_.x() - other_robots_pose_by_id_[id].x(),
//                   current_state_XYTheta_.y() - other_robots_pose_by_id_[id].y()) < 1.0) {
//           return true;
//         }
//       }
//       return false;
//     }

//     void MainThread(const ros::TimerEvent& event){
//       (void)event;

//       bool have_geometry_local = false;
//       bool have_goal_local = false;
//       bool target_type_local = false;
//       bool graph_emergency_local = false;
//       StateMachine state_machine_local = StateMachine::INIT;
//       Eigen::Vector3d current_state_XYTheta_local = Eigen::Vector3d::Zero();
//       Eigen::Vector3d current_state_VAJ_local = Eigen::Vector3d::Zero();
//       Eigen::Vector3d current_state_OAJ_local = Eigen::Vector3d::Zero();
//       Eigen::Vector3d goal_state_local = Eigen::Vector3d::Zero();

//       std::vector<int> neighbors_local;
//       std::vector<Eigen::Vector2d> connected_robots_poses_;
//       std::vector<std::vector<Eigen::Vector2d>> connected_robots_convexhull_;
//       std::vector<Eigen::Vector2d> other_robots_poses_;

//       {
//         std::lock_guard<std::mutex> lock(mtx_);

//         have_geometry_local = have_geometry_;
//         have_goal_local = have_goal_;
//         target_type_local = target_type_;
//         graph_emergency_local = graph_emergency_;
//         state_machine_local = state_machine_;
//         current_state_XYTheta_local = current_state_XYTheta_;
//         current_state_VAJ_local = current_state_VAJ_;
//         current_state_OAJ_local = current_state_OAJ_;
//         goal_state_local = goal_state_;

//         if(!have_geometry_local || !have_goal_local) return;

//         for (int id = 1; id <= num_robots_; ++id) {
//           if (id == robot_index_) continue;
//           if (id < 1 || id >= static_cast<int>(has_other_pose_by_id_.size())) return;
//           if (!has_other_pose_by_id_[id]) return;
//         }

//         for (int nb : neighbors_) {
//           if (nb < 1 || nb > num_robots_) return;
//           if (nb >= static_cast<int>(has_connected_robots_pose_by_id_.size())) return;
//           if (nb >= static_cast<int>(has_connected_convexhulls_by_id_.size())) return;
//           if (!has_connected_robots_pose_by_id_[nb]) return;
//           if (!has_connected_convexhulls_by_id_[nb]) return;
//         }

//         neighbors_local = neighbors_;

//         connected_robots_poses_.reserve(neighbors_local.size());
//         connected_robots_convexhull_.reserve(neighbors_local.size());
//         for (int id : neighbors_local) {
//           connected_robots_poses_.push_back(connected_robots_pose_by_id_[id]);
//           connected_robots_convexhull_.push_back(connected_robots_convexhull_by_id_[id]);
//         }

//         other_robots_poses_.reserve(std::max(0, num_robots_ - 1));
//         for (int id = 1; id <= num_robots_; ++id) {
//           if (id == robot_index_) continue;
//           other_robots_poses_.push_back(other_robots_pose_by_id_[id]);
//         }
//       }

//       // collision check
//       if(have_geometry_local){
//         if(sdfmap_->getDistanceReal(Eigen::Vector2d(current_state_XYTheta_local.x(), current_state_XYTheta_local.y())) < 0.0) {
//           std_msgs::Bool emergency_stop;
//           emergency_stop.data = true;
//           emergency_stop_pub_.publish(emergency_stop);

//           {
//             std::lock_guard<std::mutex> lock(mtx_);
//             state_machine_ = EMERGENCY_STOP;
//           }

//           ROS_INFO_STREAM(robot_ns_ + "'s current_state_XYTheta_: " << current_state_XYTheta_local.transpose());
//           ROS_INFO_STREAM("Dis: " << sdfmap_->getDistanceReal(Eigen::Vector2d(current_state_XYTheta_local.x(), current_state_XYTheta_local.y())));
//           ROS_ERROR("EMERGENCY_STOP!!! Too close to obstacle!!!");
//           return;
//         }
//         // if(CheckCollisionWithRobots()){
//         //   std_msgs::Bool emergency_stop;
//         //   emergency_stop.data = true;
//         //   emergency_stop_pub_.publish(emergency_stop);
//         //   state_machine_ = EMERGENCY_STOP;
//         //   ROS_INFO_STREAM(robot_ns_ + "'s current_state_XYTheta_: " << current_state_XYTheta_.transpose());
//         //   ROS_ERROR("EMERGENCY_STOP!!! Too close to the other robots!!!");
//         //   return;
//         // }
//         // if(hypot(goal_state_(0)-current_state_XYTheta_(0), goal_state_(1)-current_state_XYTheta_(1)) < 0.3){
//         //   std_msgs::Bool emergency_stop;
//         //   emergency_stop.data = true;
//         //   emergency_stop_pub_.publish(emergency_stop);
//         //   state_machine_ = EMERGENCY_STOP;
//         //   ROS_INFO_STREAM(robot_ns_ + "'s current_state_XYTheta_: " << current_state_XYTheta_.transpose());
//         //   ROS_ERROR("Too close to the goal!!! No need to replan!!!");
//         //   return;
//         // }
//       }

//       if(state_machine_local == StateMachine::IDLE ||
//           ((state_machine_local == StateMachine::PLANNING || state_machine_local == StateMachine::REPLAN)
//             && (ros::Time::now() - loop_start_time_).toSec() > replan_time_)) {

//         loop_start_time_ = ros::Time::now();
//         double current = loop_start_time_.toSec();

//         // start new plan
//         if(state_machine_local == StateMachine::IDLE){
//           {
//             std::lock_guard<std::mutex> lock(mtx_);
//             state_machine_ = StateMachine::PLANNING;
//           }
//           plan_start_time_ = -1;
//           predicted_traj_start_time_ = -1;
//           plan_start_state_XYTheta = current_state_XYTheta_local;
//           plan_start_state_VAJ = current_state_VAJ_local;
//           plan_start_state_OAJ = current_state_OAJ_local;
//         }
//         // Use predicted distance for replanning in planning state
//         else if(state_machine_local == StateMachine::PLANNING || state_machine_local == StateMachine::REPLAN){

//           if(((current_state_XYTheta_local - goal_state_local).head(2).squaredNorm()
//               + fmod(fabs((plan_start_state_XYTheta - goal_state_local)[2]), 2.0 * M_PI) * 0.02 < 1.0) ||
//              msplanner_->final_traj_.getTotalDuration() < max_replan_time_){
//             std::lock_guard<std::mutex> lock(mtx_);
//             state_machine_ = StateMachine::GOINGTOGOAL;
//             return;
//           }

//           {
//             std::lock_guard<std::mutex> lock(mtx_);
//             state_machine_ = StateMachine::REPLAN;
//           }

//           predicted_traj_start_time_ = current + max_replan_time_ - plan_start_time_;
//           msplanner_->get_the_predicted_state(predicted_traj_start_time_, plan_start_state_XYTheta, plan_start_state_VAJ, plan_start_state_OAJ);
//         }

//         ROS_INFO("\033[32;40m \n\n\n\n\n-------------------------------------start new plan------------------------------------------ \033[0m");

//         visualizer_->finalnodePub(plan_start_state_XYTheta, goal_state_local);
//         ROS_INFO("init_state_: %.10f  %.10f  %.10f", plan_start_state_XYTheta(0), plan_start_state_XYTheta(1), plan_start_state_XYTheta(2));
//         ROS_INFO("goal_state_: %.10f  %.10f  %.10f", goal_state_local(0), goal_state_local(1), goal_state_local(2));
//         std::cout << "<arg name=\"start_x_\" value=\"" << plan_start_state_XYTheta(0) << "\"/>" << std::endl;
//         std::cout << "<arg name=\"start_y_\" value=\"" << plan_start_state_XYTheta(1) << "\"/>" << std::endl;
//         std::cout << "<arg name=\"start_yaw_\" value=\"" << plan_start_state_XYTheta(2) << "\"/>" << std::endl;
//         std::cout << "<arg name=\"final_x_\" value=\"" << goal_state_local(0) << "\"/>" << std::endl;
//         std::cout << "<arg name=\"final_y_\" value=\"" << goal_state_local(1) << "\"/>" << std::endl;
//         std::cout << "<arg name=\"final_yaw_\" value=\"" << goal_state_local(2) << "\"/>" << std::endl;

//         std::cout << "plan_start_state_VAJ: " << plan_start_state_VAJ.transpose() << std::endl;
//         std::cout << "plan_start_state_OAJ: " << plan_start_state_OAJ.transpose() << std::endl;

//         ROS_INFO("<arg name=\"start_x_\" value=\"%f\"/>", plan_start_state_XYTheta(0));
//         ROS_INFO("<arg name=\"start_y_\" value=\"%f\"/>", plan_start_state_XYTheta(1));
//         ROS_INFO("<arg name=\"start_yaw_\" value=\"%f\"/>", plan_start_state_XYTheta(2));
//         ROS_INFO("<arg name=\"final_x_\" value=\"%f\"/>", goal_state_local(0));
//         ROS_INFO("<arg name=\"final_y_\" value=\"%f\"/>", goal_state_local(1));
//         ROS_INFO("<arg name=\"final_yaw_\" value=\"%f\"/>", goal_state_local(2));

//         ROS_INFO_STREAM("plan_start_state_VAJ: " << plan_start_state_VAJ.transpose());
//         ROS_INFO_STREAM("plan_start_state_OAJ: " << plan_start_state_OAJ.transpose());

//         // front end
//         ros::Time astar_start_time = ros::Time::now();
//         if(!findJPSRoad()){
//           {
//             std::lock_guard<std::mutex> lock(mtx_);
//             state_machine_ = EMERGENCY_STOP;
//           }
//           ROS_ERROR("EMERGENCY_STOP!!! can not find astar road !!!");
//           return;
//         }
//         ROS_INFO("\033[41;37m all of front end time:%f \033[0m", (ros::Time::now() - astar_start_time).toSec());

//         // optimizer
//         double scale_down_param = 1.0;
//         std_msgs::Float64 msg;
//         std::vector<Eigen::Vector3d> scp_info(connected_robots_poses_.size());
//         for (int i = 0; i < static_cast<int>(connected_robots_poses_.size()); i++) {
//           scp_info[i] = scp_->starConvexConstraint(
//             {current_state_XYTheta_local.x(), current_state_XYTheta_local.y()},
//             connected_robots_poses_[i],
//             connected_robots_convexhull_[i],
//             false);
//           ROS_INFO("%s: Cost: %f, gradient: (%f, %f)",
//                    robot_ns_.c_str(), scp_info[i][0], scp_info[i][1], scp_info[i][2]);
//         }

//         double min_los = std::numeric_limits<double>::infinity();
//         if (target_type_local) {
//           for (int i = 0; i < static_cast<int>(connected_robots_poses_.size()); i++) {
//             auto temp_los = scp_info[i][0];
//             temp_los = (0.0 - temp_los);
//             if (temp_los < min_los) {
//               min_los = temp_los;
//             }
//           }
//         const int STOP_ROUNDS = 10;

//         // 1) trigger latch
//         if (((min_los + 2.5 <= los_margin_) || graph_emergency_) && stop_countdown_ == 0) {
//             stop_countdown_ = STOP_ROUNDS;
//         }

//         // 2) if latched -> keep stopping
//         if (stop_countdown_ > 0) {
//             {
//                 std::lock_guard<std::mutex> lock(mtx_);
//                 state_machine_ = EMERGENCY_STOP;
//             }

//             std_msgs::Bool emergency_stop;
//             emergency_stop.data = true;
//             emergency_stop_pub_.publish(emergency_stop);

//             ROS_ERROR("EMERGENCY_STOP!!! %s min_los=%.3f (th=%.3f) stop_countdown=%d",
//                       robot_ns_.c_str(), min_los+2.5, los_margin_, stop_countdown_);

//             stop_countdown_--;
//             return;
//         }

//         // 3) release (publish false once if you want)
//         {
//             std_msgs::Bool emergency_stop;
//             emergency_stop.data = false;
//             emergency_stop_pub_.publish(emergency_stop);
//         }
//           if (min_los + 2.5 <= 6.0) {
//             scale_down_param = 1 - exp(-alpha_ * min_los);
//             scale_down_param = std::max(sd_threshold_, scale_down_param);
//           }
//           else {
//             scale_down_param = 1.0;
//           }
//           ROS_INFO("Scale down param: %f", scale_down_param);
//         }
//         else {
//           for (int i = 0; i < static_cast<int>(connected_robots_poses_.size()); i++) {
//             auto temp_los = scp_info[i][0];
//             temp_los = (0.0 - temp_los);
//             if (temp_los < min_los) {
//               min_los = temp_los;
//             }
//           }
//           // --- latch trigger: if min_los below margin, start/refresh countdown ---
//           if (min_los + 2.5 <= (los_margin_)) {
//             // 触发一次就锁 10 轮；如果你想“持续低于阈值就一直续命”，用 max() 保持不变
//             // los_stop_countdown_ = std::max(los_stop_countdown_, los_stop_rounds_);
//             los_stop_countdown_ = los_stop_rounds_;
//           }
          
//           // --- while countdown > 0: keep emergency true ---
//           if (los_stop_countdown_ > 0) {
//             std_msgs::Bool solving_failed;
//             solving_failed.data = true;
//             emergency_stop_pub_.publish(solving_failed);
//             ROS_ERROR("EMERGENCY_STOP!!! %s min_los=%.3f (th=%.3f) stop_countdown=%d",
//                       robot_ns_.c_str(), min_los+2.5, los_margin_, stop_countdown_);
//             solving_failed_pub_.publish(solving_failed);
//             graph_emergency_param_pub_.publish(solving_failed);

//             // 如果你还想保留 emerge_stop_counts 做日志/统计，可以这样写：
//             emerge_stop_counts = los_stop_rounds_ - los_stop_countdown_ + 1;

//             los_stop_countdown_--;
//           } else {
//             // countdown finished -> release (publish false once is better, but simplest is always publish)
//             std_msgs::Bool solving_failed;
//             solving_failed.data = false;
//             emergency_stop_pub_.publish(solving_failed);
//             solving_failed_pub_.publish(solving_failed);
//             graph_emergency_param_pub_.publish(solving_failed);
//             emerge_stop_counts = 0;
//           }
//         }

//         msg.data = scale_down_param;
//         scale_down_param_pub_.publish(msg);
//         msplanner_->set_scale_down_param(scale_down_param);
//         msplanner_->set_other_robots_states(other_robots_poses_);
//         msplanner_->set_connected_robots_states(connected_robots_poses_);
//         msplanner_->set_connected_robots_convexhulls(connected_robots_convexhull_);
//         msplanner_->set_connected_robots_scps(scp_info);

//         bool result = msplanner_->minco_plan(jps_planner_->flat_traj_);
//         std_msgs::Bool solving_failed;
//         if(!result){
//           {
//             std::lock_guard<std::mutex> lock(mtx_);
//             state_machine_ = EMERGENCY_STOP;
//           }
//           ROS_ERROR("EMERGENCY_STOP! Fail to find a feasible solution!!!");
//           std_msgs::Bool emergency_stop;
//           emergency_stop.data = true;
//           emergency_stop_pub_.publish(emergency_stop);
//           return;
//         }
//         else {
//           if (target_type_local) {
//             solving_failed.data = false;
//             solving_failed_pub_.publish(solving_failed);
//           }
//         }
//         // else if (result && !CheckTrajFeasibility()) {
//         //   ROS_ERROR("Trajectory intersects with the obs! Infeasible Traj!");
//         //   std_msgs::Bool infeasible_traj;
//         //   infeasible_traj.data = true;
//         //   traj_feasibility_pub_.publish(infeasible_traj);
//         //   return;
//         // }

//         ROS_INFO("\033[43;32m all of plan time:%f \033[0m", (ros::Time::now().toSec() - current));

//         // visualization
//         msplanner_->mincoPathPub(msplanner_->final_traj_, plan_start_state_XYTheta, visualizer_->mincoPathPath);
//         msplanner_->mincoPointPub(msplanner_->final_traj_, plan_start_state_XYTheta, visualizer_->mincoPointMarker, Eigen::Vector3d(239, 41, 41));

//         // for replan
//         if(plan_start_time_ < 0){
//           Traj_start_time_ = ros::Time::now();
//           plan_start_time_ = Traj_start_time_.toSec();
//         }
//         else{
//           plan_start_time_ = current + max_replan_time_;
//           Traj_start_time_ = ros::Time(plan_start_time_);
//         }

//         MPCPathPub(plan_start_time_);
//         Traj_total_time_ = msplanner_->final_traj_.getTotalDuration();
//       }

//       if((ros::Time::now() - Traj_start_time_).toSec() >= Traj_total_time_){
//         std::lock_guard<std::mutex> lock(mtx_);
//         state_machine_ = StateMachine::IDLE;
//         have_goal_ = false;
//       }
//     }

//     bool findJPSRoad(){
//       jps_planner_->set_scale_down_param(msplanner_->get_scale_down_param());
//       ros::Time current = ros::Time::now();
//       Eigen::Vector3d start_state;
//       std::vector<Eigen::Vector3d> start_path;
//       std::vector<Eigen::Vector3d> start_path_both_end;
//       bool if_forward = true;

//       if(plan_start_time_ > 0){
//         start_path = msplanner_->get_the_predicted_state_and_path(
//           predicted_traj_start_time_,
//           predicted_traj_start_time_ + jps_planner_->jps_truncation_time_,
//           plan_start_state_XYTheta,
//           start_state,
//           if_forward);

//         u_int start_path_size = start_path.size();
//         u_int start_path_i = 0;
//         for(; start_path_i < start_path_size; start_path_i++){
//           if(!jps_planner_->JPS_check_if_collision(start_path[start_path_i].head(2)))
//             break;
//         }

//         if (start_path.empty()) {
//           start_state = plan_start_state_XYTheta;
//         }
//         else if(start_path_i == 0){
//           start_state = plan_start_state_XYTheta;
//           start_path_both_end.push_back(start_path.front());
//           start_path_both_end.push_back(start_state);
//         }
//         else if(start_path_i < start_path_size){
//           start_path = std::vector<Eigen::Vector3d>(start_path.begin(), start_path.begin() + start_path_i);
//           start_state = start_path.back();
//           start_path_both_end.push_back(start_path.front());
//           start_path_both_end.push_back(start_state);
//         }
//         else{
//           start_path_both_end.push_back(start_path.front());
//           start_path_both_end.push_back(start_state);
//         }
//       }
//       else{
//         start_state = plan_start_state_XYTheta;
//       }

//       // start_state = plan_start_state_XYTheta;
//       jps_planner_->plan(start_state, goal_state_);
//       jps_planner_->getKinoNodeWithStartPath(start_path, if_forward, plan_start_state_VAJ, plan_start_state_OAJ);

//       visualization_msgs::Marker marker;
//       marker.header.frame_id = "map";
//       marker.header.stamp = ros::Time::now();
//       marker.ns = "jps_planner";
//       marker.id = 0;
//       marker.type = visualization_msgs::Marker::TEXT_VIEW_FACING;
//       marker.action = visualization_msgs::Marker::ADD;
//       marker.pose.position.x = 11;
//       marker.pose.position.y = 8;
//       marker.pose.position.z = 0;
//       marker.pose.orientation.x = 0.0;
//       marker.pose.orientation.y = 0.0;
//       marker.pose.orientation.z = 0.0;
//       marker.pose.orientation.w = 1.0;
//       marker.scale.z = 0.5;
//       marker.color.a = 1.0; // Don't forget to set the alpha!
//       marker.color.r = 0.0;
//       marker.color.g = 0.0;
//       marker.color.b = 0.0;
//       double search_time = (ros::Time::now() - current).toSec() * 1000.0;
//       std::ostringstream out;
//       out << std::fixed << "JPS: \n" << std::setprecision(2) << search_time << " ms";
//       marker.text = out.str();
//       record_pub_.publish(marker);

//       ROS_INFO("\033[40;36m jps_planner_ search time:%lf  \033[0m", (ros::Time::now() - current).toSec());
//       return true;
//     }

//     void MPCPathPub(const double& traj_start_time){
//       (void)traj_start_time;

//       Eigen::MatrixXd initstate = msplanner_->get_current_iniState();
//       Eigen::MatrixXd finState = msplanner_->get_current_finState();
//       Eigen::MatrixXd finalInnerpoints = msplanner_->get_current_Innerpoints();
//       Eigen::VectorXd finalpieceTime = msplanner_->get_current_finalpieceTime();
//       Eigen::Vector3d iniStateXYTheta = msplanner_->get_current_iniStateXYTheta();

//       carstatemsgs::Polynome polynome;
//       polynome.header.frame_id = "map";
//       polynome.header.stamp = ros::Time::now();
//       polynome.init_p.x = initstate.col(0).x();
//       polynome.init_p.y = initstate.col(0).y();
//       polynome.init_v.x = initstate.col(1).x();
//       polynome.init_v.y = initstate.col(1).y();
//       polynome.init_a.x = initstate.col(2).x();
//       polynome.init_a.y = initstate.col(2).y();
//       polynome.tail_p.x = finState.col(0).x();
//       polynome.tail_p.y = finState.col(0).y();
//       polynome.tail_v.x = finState.col(1).x();
//       polynome.tail_v.y = finState.col(1).y();
//       polynome.tail_a.x = finState.col(2).x();
//       polynome.tail_a.y = finState.col(2).y();

//       if(plan_start_time_ < 0) polynome.traj_start_time = ros::Time::now();
//       else polynome.traj_start_time = ros::Time(plan_start_time_);

//       for(u_int i = 0; i < finalInnerpoints.cols(); i++){
//         geometry_msgs::Vector3 point;
//         point.x = finalInnerpoints.col(i).x();
//         point.y = finalInnerpoints.col(i).y();
//         point.z = 0.0;
//         polynome.innerpoints.push_back(point);
//       }
//       for(u_int i = 0; i < finalpieceTime.size(); i++){
//         polynome.t_pts.push_back(finalpieceTime[i]);
//       }
//       polynome.start_position.x = iniStateXYTheta.x();
//       polynome.start_position.y = iniStateXYTheta.y();
//       polynome.start_position.z = iniStateXYTheta.z();

//       if(!msplanner_->if_standard_diff_){
//         polynome.ICR.x = msplanner_->ICR_.x();
//         polynome.ICR.y = msplanner_->ICR_.y();
//         polynome.ICR.z = msplanner_->ICR_.z();
//       }

//       mpc_polynome_pub_.publish(polynome);
//     }

//     // bool CheckTrajFeasibility(){
//     //   Eigen::MatrixXd initstate = msplanner_->get_current_iniState();
//     //   Eigen::MatrixXd finState = msplanner_->get_current_finState();
//     //   Eigen::MatrixXd finalInnerpoints = msplanner_->get_current_Innerpoints();
//     //   Eigen::Vector3d iniStateXYTheta = msplanner_->get_current_iniStateXYTheta();

//     //   auto sx = initstate.col(0).x();
//     //   auto sy = initstate.col(0).y();
//     //   auto ex = finState.col(0).x();
//     //   auto ey = finState.col(0).y();
//     //   if (sdfmap_->getDistanceReal({sx, sy}) < 0.0 || sdfmap_->getDistanceReal({ex, ey}) < 0.0) return false;
//     //   for(u_int i=0; i<finalInnerpoints.cols(); i++){
//     //     if(sdfmap_->getDistanceReal({finalInnerpoints.col(i).x(), finalInnerpoints.col(i).y()}) < 0.0) return false;
//     //   }
//     //   return true;
//     // }

// };

// #endif

#ifndef _PLAN_MANAGER_HPP_
#define _PLAN_MANAGER_HPP_

#include "plan_env_compare/sdf_map.h"
#include "visualizer/visualizer.hpp"
#include "front_end/jps_planner/jps_planner.h"
#include "geometry_msgs/PoseStamped.h"
#include "back_end/optimizer.h"
#include "tf/tf.h"
#include "tf/transform_datatypes.h"
#include "carstatemsgs/CarState.h"
#include "carstatemsgs/Polynome.h"
#include "std_msgs/Bool.h"
#include "star_convex_handle.h"

#include <thread>
#include <mutex>
#include <set>
#include <cmath>
#include <limits>
#include <memory>
#include <string>
#include <vector>
#include <sstream>
#include <iomanip>
#include <stdexcept>

#include <nav_msgs/Odometry.h>
#include <std_msgs/Float32MultiArray.h>
#include <sensor_msgs/PointCloud2.h>
#include <tf/transform_listener.h>
#include <std_msgs/Float64.h>

#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>

enum StateMachine{
  INIT,
  IDLE,
  PLANNING,
  REPLAN,
  GOINGTOGOAL,
  EMERGENCY_STOP,
};

class PlanManager
{
  private:
    ros::NodeHandle nh_;

    std::string name_space;
    std::shared_ptr<SDFmap> sdfmap_;
    std::shared_ptr<Visualizer> visualizer_;
    std::shared_ptr<MSPlanner> msplanner_;
    std::shared_ptr<JPS::JPSPlanner> jps_planner_;

    ros::Subscriber goal_sub_;
    ros::Subscriber current_state_sub_, current_vel_sub_;
    ros::Subscriber sub_target_temp_, sub_graph_emergency_;
    ros::Subscriber edges_sub_;
    ros::Subscriber sub_weights_;
    ros::Subscriber current_state_pose_sub_;
    ros::Timer main_thread_timer_;
    ros::Publisher cmd_pub_;
    ros::Publisher mpc_polynome_pub_;
    ros::Publisher emergency_stop_pub_;
    ros::Publisher solving_failed_pub_;
    ros::Publisher traj_feasibility_pub_;
    ros::Publisher scale_down_param_pub_, graph_emergency_param_pub_;

    ros::Publisher record_pub_;

    ros::Time current_time_;
    Eigen::Vector3d current_state_XYTheta_;
    Eigen::Vector3d current_state_VAJ_;
    Eigen::Vector3d current_state_OAJ_;

    double plan_start_time_;
    Eigen::Vector3d plan_start_state_XYTheta;
    Eigen::Vector3d plan_start_state_VAJ;
    Eigen::Vector3d plan_start_state_OAJ;

    Eigen::Vector3d goal_state_;

    ros::Time Traj_start_time_;
    // 显式初始化:(F0) 的 GOINGTOGOAL 出口会读它,不能依赖"进不到那里"这种非局部前提。
    double Traj_total_time_{0.0};

    ros::Time loop_start_time_;

    bool have_geometry_ = false;
    bool have_graph_ = false;
    bool have_goal_ = false;
    // [FIX-10] 目标重发去重。上游以 ~10Hz 重发几乎不变的目标,而 goal_callback 无条件把
    // 状态机砸回 IDLE,IDLE 分支又置 plan_start_time_=-1,于是 findJPSRoad 走 else 分支、
    // 整条旧轨迹被丢弃、从当前实测速度重新起步。每条 T≈6.6s 的轨迹只执行不到 1% 就被打断,
    // 机器人永远停在梯形曲线的加速段开头 —— 这就是"目标在前面却爬不动"的机制。
    // 目标点变化小于阈值时只更新数值,不复位状态机,让 REPLAN 分支得以正常延续轨迹。
    double goal_dedup_dis_{0.05};    // m
    double goal_dedup_yaw_{0.05};    // rad
    bool   goal_dedup_enable_{true};
    long   dbg_goal_total_{0};
    long   dbg_goal_dedup_{0};
    long   dbg_goal_reset_{0};
    bool has_target_type_ = false;
    bool target_type_ = false;
    bool graph_emergency_ = false;

    bool if_fix_final_ = false;
    Eigen::Vector3d final_state_ = Eigen::Vector3d::Zero();

    double replan_time_ = 10000.0;
    double max_replan_time_ = 1.0;

    double predicted_traj_start_time_ = -1.0;

    StateMachine state_machine_ = StateMachine::INIT;

    std::string robot_ns_;
    int robot_index_ = 0;
    mutable std::mutex mtx_;
    std::vector<int> neighbors_;
    std::vector<float> weights_;
    int num_robots_ = 0;
    double los_margin_, sd_threshold_;
    // 减速斜坡的两个端点(裸 min_los,与 [scale_down] 日志打印的 min_los 同一把尺子)。
    // 想"更早开始减速"就调大 los_slow_start_。原 alpha_ 已不参与减速曲线,一并删除。
    double los_slow_start_{4.0};
    double los_slow_stop_{1.0};
    std::vector<Eigen::Vector2d> other_robots_pose_by_id_;
    std::vector<bool> has_other_pose_by_id_;
    std::vector<ros::Subscriber> subs_other_robots_pose_by_id_;

    std::vector<Eigen::Vector2d> connected_robots_pose_by_id_;
    std::vector<bool> has_connected_robots_pose_by_id_;
    std::vector<std::vector<Eigen::Vector2d>> connected_robots_convexhull_by_id_;
    std::vector<bool> has_connected_convexhulls_by_id_;
    std::vector<ros::Subscriber> subs_connected_robots_pose_by_id_;
    std::vector<ros::Subscriber> subs_connected_convexhulls_by_id_;

    std::shared_ptr<star_convex_handle::StarConvexHandler> scp_;

    // ===== LoS emergency-stop latch (FIXED) =====
    // 目标：一旦触发，强制停 STOP_ROUNDS 轮，并在这 STOP_ROUNDS 内持续 publish emergency_stop=true
    // 不把 state_machine_ 切到 EMERGENCY_STOP（否则你那段逻辑后续 tick 进不来，倒计时卡死）
    int los_stop_countdown_{0};         // remaining stop rounds
    bool los_stop_active_{false};       // last published emergency_stop state
    int los_stop_rounds_{10};           // default stop rounds (can param)
    double los_bias_{3.5};              // 你现在用的 +2.5 偏置

    // GREEN 距任一邻居的欧氏距离超过此值 -> too_far_from_neighbors -> scale_down=0.25。
    // 原为硬编码 2.5。注意这是纯欧氏距离,和星凸可见性度量 min_los 是两个独立的量:
    // 机器人可以深在星凸区内(min_los 很大、可见性健康)却仍被这个阈值砍速,这正是
    // "离 LOS 边界很远却原地旋转"的来源。配 safeIrDis=1.5 只剩 1 m 宽的自由带。
    double too_far_dis_{2.5};
    // too_far 命中时的降速系数(原硬编码 0.25)。因为 optimizer 只缩放 max_vel_ 而不缩放
    // max_omega_,这个系数越小,最优解越偏向"少走多转",即原地旋转。
    double too_far_scale_{0.25};
    // 目标方向"正在靠近邻居"的判定余量(cos 值)。>0 留一点余量,避免几乎垂直于
    // 连线方向(closing≈0)时在砍速/不砍速之间来回颠簸。0.1 约对应 84 度以内。
     // 为 true 时:超距但目标方向正在缩小该距离 -> 免除砍速。
    // 现在的判据只看距离标量,机器人朝邻居靠近时也照砍,会形成
    // "砍速 -> 靠近更慢 -> 继续超阈值 -> 继续砍速" 的自我维持,把自己拖在阈值外。
 
  private:
    int parseRobotIndex(const std::string& ns) {
      std::size_t pos = ns.rfind("robot_");
      if (pos == std::string::npos) {
        ROS_WARN("Failed to parse robot index from namespace: %s", ns.c_str());
        return 0;
      }
      pos += 6;
      std::size_t end = pos;
      while (end < ns.size() && std::isdigit(static_cast<unsigned char>(ns[end]))) ++end;
      if (end == pos) {
        ROS_WARN("Failed to parse robot index digits from namespace: %s", ns.c_str());
        return 0;
      }
      try {
        return std::stoi(ns.substr(pos, end - pos));
      } catch (...) {
        ROS_WARN("Exception when parsing robot index from namespace: %s", ns.c_str());
        return 0;
      }
    }

  public:
    PlanManager(ros::NodeHandle nh){
      nh_ = nh;
      scp_ = std::make_shared<star_convex_handle::StarConvexHandler>(nh_);

      nh_.param("num_robots", num_robots_, 0);
      nh_.param("los_margin", los_margin_, 1.5);
      nh_.param("sd_threshold", sd_threshold_, 0.6);

      // LoS stop params (optional)
      nh_.param("goal_dedup_dis", goal_dedup_dis_, 0.05);
      nh_.param("goal_dedup_yaw", goal_dedup_yaw_, 0.05);
      nh_.param("goal_dedup_enable", goal_dedup_enable_, true);
      nh_.param("los_slow_start", los_slow_start_, 4.0);
      nh_.param("los_slow_stop",  los_slow_stop_,  1.0);
      nh_.param("los_stop_rounds", los_stop_rounds_, 10);
      nh_.param("los_bias", los_bias_, 3.5);
      nh_.param("too_far_dis", too_far_dis_, 2.5);
      nh_.param("too_far_scale", too_far_scale_, 0.25);

      other_robots_pose_by_id_.assign(num_robots_ + 1, Eigen::Vector2d::Zero());
      has_other_pose_by_id_.assign(num_robots_ + 1, false);
      subs_other_robots_pose_by_id_.resize(num_robots_ + 1);

      connected_robots_pose_by_id_.assign(num_robots_ + 1, Eigen::Vector2d::Zero());
      has_connected_robots_pose_by_id_.assign(num_robots_ + 1, false);
      connected_robots_convexhull_by_id_.resize(num_robots_ + 1);
      has_connected_convexhulls_by_id_.assign(num_robots_ + 1, false);
      subs_connected_robots_pose_by_id_.resize(num_robots_ + 1);
      subs_connected_convexhulls_by_id_.resize(num_robots_ + 1);

      sdfmap_ = std::make_shared<SDFmap>(nh);
      visualizer_ = std::make_shared<Visualizer>(nh);
      msplanner_ = std::make_shared<MSPlanner>(Config(ros::NodeHandle("~")), nh_, sdfmap_);
      jps_planner_ = std::make_shared<JPS::JPSPlanner>(sdfmap_, nh_);

      robot_ns_ = ros::names::parentNamespace(nh_.getNamespace());
      robot_index_ = parseRobotIndex(robot_ns_);

      goal_sub_ = nh_.subscribe<geometry_msgs::PoseStamped>(
        robot_ns_ + "/move_base_simple/goal", 1, &PlanManager::goal_callback, this);
      current_state_sub_ = nh_.subscribe<nav_msgs::Odometry>(
          robot_ns_ + "/lidar/odometry_gt", 10, &PlanManager::GeometryCallbackPose, this);
      sub_target_temp_ = nh_.subscribe<std_msgs::Bool>(
          robot_ns_ + "/target_type", 10, &PlanManager::CallbackTT, this);
      sub_graph_emergency_ = nh_.subscribe<std_msgs::Bool>(
          "/graph_emergency", 10, &PlanManager::CallbackGraphEmergency, this);

      for (int id = 1; id <= num_robots_; ++id)
      {
        if (id == robot_index_)
          continue;
        subs_other_robots_pose_by_id_[id] = nh_.subscribe<nav_msgs::Odometry>(
            "/robot_" + std::to_string(id) + "/lidar/odometry_gt", 1,
            boost::bind(&PlanManager::otherrobotsCb, this, _1, id));
      }

      edges_sub_ = nh_.subscribe<std_msgs::Float32MultiArray>(
        "/mst_graph/edges", 1, &PlanManager::edgesCb, this);

      main_thread_timer_ = nh_.createTimer(
        ros::Duration(0.001), &PlanManager::MainThread, this);

      cmd_pub_ = nh_.advertise<carstatemsgs::CarState>(robot_ns_ + "/simulation/PoseSub", 1);
      emergency_stop_pub_ = nh_.advertise<std_msgs::Bool>(robot_ns_ + "/planner/emergency_stop", 1);
      solving_failed_pub_ = nh_.advertise<std_msgs::Bool>(robot_ns_ + "/planner/solving_failed", 1);
      traj_feasibility_pub_ = nh_.advertise<std_msgs::Bool>(robot_ns_ + "/planner/traj_feasibility", 1);

      record_pub_ = nh_.advertise<visualization_msgs::Marker>(robot_ns_ + "/planner/calculator_time", 1);

      scale_down_param_pub_ = nh_.advertise<std_msgs::Float64>(robot_ns_ + "/scale_down_pram", 1);
      graph_emergency_param_pub_ = nh_.advertise<std_msgs::Bool>("/graph_emergency", 1);
      mpc_polynome_pub_ = nh_.advertise<carstatemsgs::Polynome>(robot_ns_ + "/traj", 1);

      nh_.param<bool>("if_fix_final", if_fix_final_, false);
      if (if_fix_final_) {
        nh_.param<double>("final_x", final_state_(0), 0.0);
        nh_.param<double>("final_y", final_state_(1), 0.0);
        nh_.param<double>("final_yaw", final_state_(2), 0.0);
      }

      nh_.param<double>("replan_time", replan_time_, 10000.0);
      nh_.param<double>("max_replan_time", max_replan_time_, 1.0);

      state_machine_ = StateMachine::IDLE;
      loop_start_time_ = ros::Time::now();
    }

    ~PlanManager() = default;

    void CallbackTT(const std_msgs::Bool::ConstPtr &msg) {
      std::lock_guard<std::mutex> lock(mtx_);
      has_target_type_ = true;
      target_type_ = msg->data;
    }

    void CallbackGraphEmergency(const std_msgs::Bool::ConstPtr &msg) {
      std::lock_guard<std::mutex> lock(mtx_);
      graph_emergency_ = msg->data;
    }

    // Look up "map" -> base_frame, preferring the exact message stamp and falling back to the
    // latest available transform.
    //
    // lidar/odometry_gt runs at ~800 Hz (p3d plugin updateRate 1000) and the matching TF is
    // broadcast by pubRegScan from that same odom stream, but in a separate process. This
    // callback therefore often reaches the lookup before pubRegScan has published the TF for
    // the very stamp we are holding, and an exact-stamp lookup throws ExtrapolationException
    // ("0.001s into the future"). Dropping the frame in that case leaves have_geometry_ /
    // has_*_by_id_ unset, which makes other_ready flicker and intermittently disables the
    // inter-robot avoidance and LoS terms downstream. Falling back to the latest available
    // transform costs ~1 TF interval of staleness (~1 mm at 0.7 m/s) and keeps the frame.
    bool lookupBaseTransform(tf2_ros::Buffer &buf,
                             const std::string &base_frame,
                             const ros::Time &stamp,
                             geometry_msgs::TransformStamped &out)
    {
      try
      {
        out = buf.lookupTransform("map", base_frame, stamp);
        return true;
      }
      catch (const tf2::TransformException &)
      {
        // Exact stamp unavailable (usually extrapolation into the future); try latest below.
      }

      try
      {
        out = buf.lookupTransform("map", base_frame, ros::Time(0));
        return true;
      }
      catch (const tf2::TransformException &ex)
      {
        ROS_WARN_THROTTLE(1.0, "TF lookup failed for %s (exact stamp and latest): %s",
                          base_frame.c_str(), ex.what());
        return false;
      }
    }

    void GeometryCallbackPose(const nav_msgs::Odometry::ConstPtr &msg){
      static tf2_ros::Buffer tf_buffer;
      static tf2_ros::TransformListener tf_listener(tf_buffer);

      geometry_msgs::TransformStamped transformStamped;
      // odom 的 child_frame_id 是裸名 "base_link"，TF 树里只有带前缀的 robot_N/base_link。
      const std::string base_frame = "robot_" + std::to_string(robot_index_) + "/base_link";
      if (!lookupBaseTransform(tf_buffer, base_frame, msg->header.stamp, transformStamped))
        return;

      const double x = transformStamped.transform.translation.x;
      const double y = transformStamped.transform.translation.y;
      const double yaw = tf::getYaw(transformStamped.transform.rotation);

      {
        std::lock_guard<std::mutex> lock(mtx_);
        have_geometry_ = true;
        current_state_XYTheta_ << x, y, yaw;
        // [FIX-11] odometry_gt 由 libgazebo_ros_p3d.so 发布,其 <frameName> 是 map,
        // 所以 twist.linear 是【世界系】速度向量 (vx_world, vy_world),不是车体系的
        // (v_forward, 0)。原来只取 linear.x 等于把世界 x 轴投影当成纵向速度:机器人
        // 朝向偏离世界 x 轴时 startV 就凭空缩水(朝 ±y 走时趋近 0),下游
        // jps_planner.cpp:399 的 fabs() 又把符号错误一起掩盖掉。
        // 投影到车体纵轴才是真纵向速度,且符号天然正确(倒车为负)。
        const double v_body = msg->twist.twist.linear.x * cos(yaw) +
                              msg->twist.twist.linear.y * sin(yaw);
        current_state_VAJ_ << v_body, 0.0, 0.0;
        current_state_OAJ_ << msg->twist.twist.angular.z, 0.0, 0.0;
        current_time_ = ros::Time::now();
      }

      // [FIX-11] 有效性判据:用 TF 位置差分算出一个与 twist 完全无关的参照速度 v_fd,
      // 再和两种取法比。生效的样子 ——
      //   |v_body| 贴近 v_fd(误差小),而 |v_raw| 明显偏小(尤其 |cos(yaw)| 小的时候);
      //   err_body 应远小于 err_raw。若两者一样,说明 p3d 其实发的是车体系,本修改无用。
      {
        static double last_x = 0.0, last_y = 0.0, last_t = -1.0;
        const double t_now = msg->header.stamp.toSec();
        const double v_raw = msg->twist.twist.linear.x;
        const double v_body = v_raw * cos(yaw) + msg->twist.twist.linear.y * sin(yaw);
        if (last_t > 0.0) {
          const double dt = t_now - last_t;
          // 只在正常步长上比对,跨过暂停/跳变的样本没有意义。
          if (dt > 1e-3 && dt < 0.5) {
            const double v_fd = std::hypot(x - last_x, y - last_y) / dt;
            ROS_WARN_THROTTLE(0.5,
                "[FIX-11][ODOM-V] %s yaw=%.3f cos=%.3f v_raw=%.4f v_body=%.4f "
                "v_fd=%.4f err_raw=%.4f err_body=%.4f better=%d",
                robot_ns_.c_str(), yaw, cos(yaw), v_raw, v_body, v_fd,
                fabs(fabs(v_raw) - v_fd), fabs(fabs(v_body) - v_fd),
                (int)(fabs(fabs(v_body) - v_fd) < fabs(fabs(v_raw) - v_fd)));
          }
        }
        last_x = x; last_y = y; last_t = t_now;
      }
    }

    void otherrobotsCb(const nav_msgs::Odometry::ConstPtr &msg, int robot_id) {
      if (robot_id < 1 || robot_id > num_robots_) return;

      static tf2_ros::Buffer tf_buffer;
      static tf2_ros::TransformListener tf_listener(tf_buffer);

      geometry_msgs::TransformStamped transformStamped;
      // odom 的 child_frame_id 是裸名 "base_link"，按 robot_id 拼出带前缀的源帧。
      const std::string base_frame = "robot_" + std::to_string(robot_id) + "/base_link";
      if (!lookupBaseTransform(tf_buffer, base_frame, msg->header.stamp, transformStamped))
        return;

      const double x = transformStamped.transform.translation.x;
      const double y = transformStamped.transform.translation.y;

      std::lock_guard<std::mutex> lock(mtx_);
      have_geometry_ = true;
      other_robots_pose_by_id_[robot_id] = Eigen::Vector2d(x, y);
      has_other_pose_by_id_[robot_id] = true;
    }

    void connectedrobotsCb(const nav_msgs::Odometry::ConstPtr &msg, int robot_id) {
      if (robot_id < 1 || robot_id > num_robots_) return;

      static tf2_ros::Buffer tf_buffer;
      static tf2_ros::TransformListener tf_listener(tf_buffer);

      geometry_msgs::TransformStamped transformStamped;
      // odom 的 child_frame_id 是裸名 "base_link"，按 robot_id 拼出带前缀的源帧。
      const std::string base_frame = "robot_" + std::to_string(robot_id) + "/base_link";
      if (!lookupBaseTransform(tf_buffer, base_frame, msg->header.stamp, transformStamped))
        return;

      const double x = transformStamped.transform.translation.x;
      const double y = transformStamped.transform.translation.y;

      std::lock_guard<std::mutex> lock(mtx_);
      have_geometry_ = true;
      connected_robots_pose_by_id_[robot_id] = Eigen::Vector2d(x, y);
      has_connected_robots_pose_by_id_[robot_id] = true;
    }

    void connectedconvexhullsCb(const std_msgs::Float32MultiArray::ConstPtr &msg, int robot_id) {
      if (robot_id < 1 || robot_id > num_robots_) return;
      if (!allOhterPosesReady()) return;

      const auto& data = msg->data;
      if (data.size() % 2 != 0)
      {
        ROS_WARN("StarConvexHandler: data size not even, ignore.");
        return;
      }

      std::vector<Eigen::Vector2d> tmp;
      tmp.reserve(data.size()/2);
      for (size_t i = 0; i < data.size(); i += 2)
      {
        if (!std::isfinite(data[i]) || !std::isfinite(data[i + 1])) {
          ROS_WARN("StarConvexHandler: convex hull contains non-finite value, ignore.");
          return;
        }
        tmp.emplace_back(static_cast<double>(data[i]),
                         static_cast<double>(data[i + 1]));
      }

      {
        std::lock_guard<std::mutex> lock(mtx_);
        connected_robots_convexhull_by_id_[robot_id] = std::move(tmp);
        has_connected_convexhulls_by_id_[robot_id] = true;
      }
    }

    bool allOhterPosesReady() const {
      std::lock_guard<std::mutex> lock(mtx_);
      for (int id = 1; id <= num_robots_; ++id) {
        if (id == robot_index_) continue;
        if (id < 1 || id >= static_cast<int>(has_other_pose_by_id_.size())) return false;
        if (!has_other_pose_by_id_[id]) return false;
      }
      return true;
    }

    void edgesCb(const std_msgs::Float32MultiArrayConstPtr& msg) {
      if (msg->data.size() % 3 != 0 || robot_ns_.empty()) {
        ROS_WARN_THROTTLE(1.0, "edges array size invalid (%zu), ignore", msg->data.size());
        return;
      }

      std::vector<int> new_neighbors;
      std::vector<float> new_weights;

      for (size_t i = 0; i < msg->data.size(); i += 3) {
        const float uf = msg->data[i];
        const float vf = msg->data[i + 1];
        const float w  = msg->data[i + 2];

        if (!std::isfinite(uf) || !std::isfinite(vf) || !std::isfinite(w)) {
          ROS_WARN_THROTTLE(1.0, "Non-finite edge data detected, ignore.");
          continue;
        }

        int u = static_cast<int>(uf);
        int v = static_cast<int>(vf);

        if (u < 1 || u > num_robots_ || v < 1 || v > num_robots_) {
          ROS_WARN_THROTTLE(1.0, "Invalid edge id: (%d, %d), num_robots=%d", u, v, num_robots_);
          continue;
        }

        if (u == robot_index_) {
          new_neighbors.push_back(v);
          new_weights.push_back(w);
        }
        else if (v == robot_index_) {
          new_neighbors.push_back(u);
          new_weights.push_back(w);
        }
      }

      std::set<int> old_set;
      std::set<int> new_set(new_neighbors.begin(), new_neighbors.end());

      {
        std::lock_guard<std::mutex> lock(mtx_);
        have_graph_ = true;
        old_set = std::set<int>(neighbors_.begin(), neighbors_.end());

        for (int id : old_set) {
          if (new_set.count(id)) continue;
          if (id < 1 || id > num_robots_) continue;

          subs_connected_robots_pose_by_id_[id].shutdown();
          subs_connected_convexhulls_by_id_[id].shutdown();
          has_connected_robots_pose_by_id_[id] = false;
          has_connected_convexhulls_by_id_[id] = false;
          connected_robots_pose_by_id_[id] = Eigen::Vector2d::Zero();
          connected_robots_convexhull_by_id_[id].clear();
        }

        for (int id : new_set) {
          if (old_set.count(id)) continue;
          if (id < 1 || id > num_robots_) continue;

          subs_connected_robots_pose_by_id_[id] = nh_.subscribe<nav_msgs::Odometry>(
              "/robot_" + std::to_string(id) + "/lidar/odometry_gt", 1,
              boost::bind(&PlanManager::connectedrobotsCb, this, _1, id));
          subs_connected_convexhulls_by_id_[id] = nh_.subscribe<std_msgs::Float32MultiArray>(
            "/robot_" + std::to_string(id) + "/vertices_convexhull", 1,
            boost::bind(&PlanManager::connectedconvexhullsCb, this, _1, id)
          );
          has_connected_robots_pose_by_id_[id] = false;
          has_connected_convexhulls_by_id_[id] = false;
          connected_robots_pose_by_id_[id] = Eigen::Vector2d::Zero();
          connected_robots_convexhull_by_id_[id].clear();
        }

        neighbors_ = std::move(new_neighbors);
        weights_ = std::move(new_weights);
      }
    }

    void goal_callback(const geometry_msgs::PoseStamped::ConstPtr &msg){
      ROS_INFO("\n\n\n\n\n\n\n\n");
      ROS_INFO("---------------------------------------------------------------");
      ROS_INFO("---------------------------------------------------------------");
      ROS_INFO("get goal!");

      // [FIX-10] 见成员声明处的推导。目标几乎没变就别复位状态机。
      bool dedup = false;
      double goal_move = 0.0, goal_dyaw = 0.0;
      double traj_done_pct = -1.0;
      {
        std::lock_guard<std::mutex> lock(mtx_);
        Eigen::Vector3d new_goal;
        new_goal << msg->pose.position.x, msg->pose.position.y, tf::getYaw(msg->pose.orientation);
        if(if_fix_final_) new_goal = final_state_;

        goal_move = (new_goal.head(2) - goal_state_.head(2)).norm();
        goal_dyaw = fabs(atan2(sin(new_goal.z() - goal_state_.z()),
                               cos(new_goal.z() - goal_state_.z())));
        // 只有"已经有目标且状态机在正常推进"时才有轨迹可延续;INIT/EMERGENCY_STOP 仍需正常复位。
        const bool can_continue = have_goal_ &&
            (state_machine_ == StateMachine::PLANNING ||
             state_machine_ == StateMachine::REPLAN   ||
             state_machine_ == StateMachine::GOINGTOGOAL);
        dedup = goal_dedup_enable_ && can_continue &&
                (goal_move <= goal_dedup_dis_) && (goal_dyaw <= goal_dedup_yaw_);

        if (Traj_total_time_ > 1e-6)
          traj_done_pct = 100.0 * (ros::Time::now() - Traj_start_time_).toSec() / Traj_total_time_;

        goal_state_ = new_goal;
        have_goal_ = true;
        if (!dedup) state_machine_ = StateMachine::IDLE;

        ++dbg_goal_total_;
        if (dedup) ++dbg_goal_dedup_; else ++dbg_goal_reset_;
      }

      // 证明去重是否生效:dedup=1 表示保住了旧轨迹;traj_done_pct 是被打断时旧轨迹已执行的百分比,
      // 修复前这个数在 reset 上应该极小(<1%),修复后 reset 次数应大幅下降。
      ROS_WARN("[FIX-10][GOAL] %s dedup=%d move=%.4f dyaw=%.4f (th=%.3f/%.3f) sm=%d "
               "traj_done=%.1f%% total=%ld dedup_cnt=%ld reset_cnt=%ld",
               robot_ns_.c_str(), (int)dedup, goal_move, goal_dyaw,
               goal_dedup_dis_, goal_dedup_yaw_, (int)state_machine_,
               traj_done_pct, dbg_goal_total_, dbg_goal_dedup_, dbg_goal_reset_);

      ROS_INFO_STREAM("goal state: " << goal_state_.transpose());
      ROS_INFO("---------------------------------------------------------------");
      ROS_INFO("---------------------------------------------------------------");
      ROS_INFO("\n\n\n\n\n\n\n\n");
    }

    // ======================= REPLACE THIS WHOLE FUNCTION =======================
    void MainThread(const ros::TimerEvent& event){
      (void)event;

      // -------------------- local snapshots --------------------
      bool have_geometry_local = false;
      bool have_goal_local = false;
      bool target_type_local = false;
      bool graph_emergency_local = false;
      StateMachine state_machine_local = StateMachine::INIT;

      Eigen::Vector3d current_state_XYTheta_local = Eigen::Vector3d::Zero();
      Eigen::Vector3d current_state_VAJ_local     = Eigen::Vector3d::Zero();
      Eigen::Vector3d current_state_OAJ_local     = Eigen::Vector3d::Zero();
      Eigen::Vector3d goal_state_local            = Eigen::Vector3d::Zero();

      std::vector<int> neighbors_local;
      std::vector<Eigen::Vector2d> connected_robots_poses_;
      std::vector<std::vector<Eigen::Vector2d>> connected_robots_convexhull_;
      std::vector<Eigen::Vector2d> other_robots_poses_;

      // -------------------- (A0) ALWAYS keep latched stop alive, even if data not ready --------------------
      // Key idea: once triggered, we must keep publishing emergency_stop=true for los_stop_rounds_ ticks,
      // regardless of readiness checks below (poses/hulls/graph/goal etc.)
      {
        std::lock_guard<std::mutex> lock(mtx_);
        if (los_stop_countdown_ > 0) {
          std_msgs::Bool emergency_stop;
          emergency_stop.data = true;
          emergency_stop_pub_.publish(emergency_stop);

          // keep EMERGENCY_STOP optional (you can comment this if it affects other modules)
          state_machine_ = EMERGENCY_STOP;

          ROS_ERROR_THROTTLE(0.2,
            "EMERGENCY_STOP(LATCH-KEEPALIVE) %s countdown=%d",
            robot_ns_.c_str(), los_stop_countdown_);

          los_stop_countdown_--;
          los_stop_active_ = true;
          return;
        }
      }

      // -------------------- (A1) READ SNAPSHOT (minimal) --------------------
      {
        std::lock_guard<std::mutex> lock(mtx_);
        have_geometry_local   = have_geometry_;
        have_goal_local       = have_goal_;
        target_type_local     = target_type_;
        graph_emergency_local = graph_emergency_;
        state_machine_local   = state_machine_;

        current_state_XYTheta_local = current_state_XYTheta_;
        current_state_VAJ_local     = current_state_VAJ_;
        current_state_OAJ_local     = current_state_OAJ_;
        goal_state_local            = goal_state_;
      }

      // -------------------- (A2) GRAPH EMERGENCY: trigger latch even if other data not ready --------------------
      // This guarantees: if /graph_emergency is true, robot WILL stop for los_stop_rounds_ ticks.
      if (graph_emergency_local) {
        {
          std::lock_guard<std::mutex> lock(mtx_);
          if (los_stop_countdown_ == 0) {
            los_stop_countdown_ = std::max(1, los_stop_rounds_);
            ROS_ERROR("\033[41;37m[GRAPH-EMG STOP TRIGGER] %s rounds=%d\033[0m",
                      robot_ns_.c_str(), los_stop_countdown_);
          }
          // Immediately publish stop this tick
          std_msgs::Bool emergency_stop;
          emergency_stop.data = true;
          emergency_stop_pub_.publish(emergency_stop);
          state_machine_ = EMERGENCY_STOP;
          los_stop_countdown_--;
          los_stop_active_ = true;
        }
        return;
      }

      // -------------------- (A3) If we don't even have pose/goal, do nothing (but latch already handled above) --------------------
      if(!have_geometry_local || !have_goal_local) {
        // if previously stopped, release once (optional)
        if (los_stop_active_) {
          std_msgs::Bool emergency_stop;
          emergency_stop.data = false;
          emergency_stop_pub_.publish(emergency_stop);
          los_stop_active_ = false;
          ROS_WARN_THROTTLE(0.5, "[STOP RELEASE due to missing geometry/goal] %s", robot_ns_.c_str());
        }
        return;
      }

      // -------------------- (B) COLLECT REQUIRED DATA (with diagnostics instead of silent return) --------------------
      bool other_ready = true;
      bool neighbors_ready = true;

      {
        std::lock_guard<std::mutex> lock(mtx_);

        // other robots poses must be ready
        for (int id = 1; id <= num_robots_; ++id) {
          if (id == robot_index_) continue;
          if (id < 1 || id >= static_cast<int>(has_other_pose_by_id_.size()) || !has_other_pose_by_id_[id]) {
            other_ready = false;
            ROS_WARN_THROTTLE(1.0, "[WAIT] %s missing other pose id=%d", robot_ns_.c_str(), id);
            break;
          }
        }

        // neighbors pose + hull must be ready (based on current neighbors_)
        for (int nb : neighbors_) {
          if (nb < 1 || nb > num_robots_) { neighbors_ready = false; break; }
          if (nb >= static_cast<int>(has_connected_robots_pose_by_id_.size()) ||
              nb >= static_cast<int>(has_connected_convexhulls_by_id_.size()) ||
              !has_connected_robots_pose_by_id_[nb] ||
              !has_connected_convexhulls_by_id_[nb]) {
            neighbors_ready = false;
            ROS_WARN_THROTTLE(1.0, "[WAIT] %s missing connected pose/hull nb=%d", robot_ns_.c_str(), nb);
            break;
          }
        }

        // If not ready, we cannot compute LoS; we still proceed to collision stop + planning gating.
        // But we will NOT silently return without logs anymore.
        // NOTE: keep BOTH datasets behind the same gate. Filling connected_robots_poses_ when
        // other_ready is false activates the SCP connectivity term in optimizer.cpp, whose
        // gradient is knowingly inconsistent with its cost (pow(pena,3) vs pena') at
        // collision_weight=10000 -- the solver then fails to produce a feasible trajectory and
        // the robot stops moving entirely.
        if (other_ready && neighbors_ready) {
          neighbors_local = neighbors_;

          connected_robots_poses_.reserve(neighbors_local.size());
          connected_robots_convexhull_.reserve(neighbors_local.size());
          for (int id : neighbors_local) {
            connected_robots_poses_.push_back(connected_robots_pose_by_id_[id]);
            connected_robots_convexhull_.push_back(connected_robots_convexhull_by_id_[id]);
          }

          other_robots_poses_.reserve(std::max(0, num_robots_ - 1));
          for (int id = 1; id <= num_robots_; ++id) {
            if (id == robot_index_) continue;
            other_robots_poses_.push_back(other_robots_pose_by_id_[id]);
          }
        }
      }

      // -------------------- (C) HARD COLLISION STOP (kept) --------------------
      if (sdfmap_->getDistanceReal(Eigen::Vector2d(current_state_XYTheta_local.x(),
                                                  current_state_XYTheta_local.y())) < 0.0) {
        std_msgs::Bool emergency_stop;
        emergency_stop.data = true;
        emergency_stop_pub_.publish(emergency_stop);

        {
          std::lock_guard<std::mutex> lock(mtx_);
          state_machine_ = EMERGENCY_STOP;
        }

        ROS_ERROR("EMERGENCY_STOP!!! %s Too close to obstacle!!! dist=%.3f",
                  robot_ns_.c_str(),
                  sdfmap_->getDistanceReal(Eigen::Vector2d(current_state_XYTheta_local.x(),
                                                          current_state_XYTheta_local.y())));
        return;
      }

      // -------------------- (D) LoS STOP (only when neighbors data ready) --------------------
      // If data not ready, we skip LoS check this tick (but latch + graph_emg already handled).
      std::vector<Eigen::Vector3d> scp_info;
      double min_los = std::numeric_limits<double>::infinity();
      bool los_computed = false;
      bool too_far_from_neighbors = false;
      // DIAG-5: 与 too_far_from_neighbors 同作用域,供后面 scale_down 处打印实际距离。
      double too_far_dis_hit = 0.0;
      int    too_far_nb = -1;
      if (neighbors_ready) {
        // assign(), not resize(): Eigen::Vector3d is not zero-initialized by resize(), and the
        // early break below leaves the tail elements untouched. They are still fed to the
        // optimizer via set_connected_robots_scps(), so they must be well-defined.
        scp_info.assign(connected_robots_poses_.size(), Eigen::Vector3d::Zero());
        int scp_valid = 0;
        for (int i = 0; i < static_cast<int>(connected_robots_poses_.size()); i++) {
          scp_info[i] = scp_->starConvexConstraint(
            {current_state_XYTheta_local.x(), current_state_XYTheta_local.y()},
            connected_robots_poses_[i],
            connected_robots_convexhull_[i],
            false);
          scp_valid = i + 1;
          const double nb_dis = hypot(
              current_state_XYTheta_local.x() - connected_robots_poses_[i][0],
              current_state_XYTheta_local.y() - connected_robots_poses_[i][1]);
          if (nb_dis > too_far_dis_)
          {
            too_far_from_neighbors = true;
            too_far_dis_hit = nb_dis;
            too_far_nb = (i < static_cast<int>(neighbors_local.size())) ? neighbors_local[i] : i;

            break;
          }
        }

        // Only the entries actually computed above take part in min_los.
        for (int i = 0; i < scp_valid; ++i)
        {
          const double temp_los = -scp_info[i][0];
          if (temp_los < min_los) min_los = temp_los;
        }
        los_computed = (scp_valid > 0);

        // 星凸约束(论文式 11)的实测结论,已由一次 1,052,830 样本的全量测量得到,诊断代码已删:
        //   scp_info[i][0] = J = 1 - d_max,优化器里 costSCPset_[i] > 0.0 才计入代价。
        //   实测 J_max 恒在 -3.4 ~ -6.7,cost_active / grad_active / deadband 全程为 0 ——
        //   当前机间间距下邻居位置与凸包传给了优化器,但对轨迹的影响严格为零。
        //   另注:star_convex_handle.cpp:206 的梯度判据是 (J_raw > 1.0),与代价的 J > 0 不一致,
        //   0 < J <= 1 这一段"有惩罚无梯度";实测该区间从未出现,故未改动那个判据。

        const bool los_violate = ((min_los + los_bias_) <= los_margin_);

        if (los_violate && target_type_local) {
          {
            std::lock_guard<std::mutex> lock(mtx_);
            if (los_stop_countdown_ == 0) {
              los_stop_countdown_ = std::max(1, los_stop_rounds_);
              ROS_ERROR("\033[41;37m[LoS STOP TRIGGER] %s min_los=%.3f(+%.2f=%.3f) th=%.3f rounds=%d\033[0m",
                        robot_ns_.c_str(), min_los, los_bias_, min_los + los_bias_, los_margin_, los_stop_countdown_);
            }

            std_msgs::Bool emergency_stop;
            emergency_stop.data = true;
            emergency_stop_pub_.publish(emergency_stop);
            state_machine_ = EMERGENCY_STOP;

            los_stop_countdown_--;
            los_stop_active_ = true;
          }
          return;
        }
      } else {
        // Data not ready: don't compute LoS; optional conservative action:
        // If you want "more conservative", uncomment next 3 lines:
        // std_msgs::Bool emergency_stop; emergency_stop.data = true;
        // emergency_stop_pub_.publish(emergency_stop);
        // return;
      }

      // -------------------- (E) Release emergency_stop if previously active (publish false once) --------------------
      if (los_stop_active_) {
        std_msgs::Bool emergency_stop;
        emergency_stop.data = false;
        emergency_stop_pub_.publish(emergency_stop);
        los_stop_active_ = false;

        ROS_WARN_THROTTLE(0.5,
          "[STOP RELEASE] %s (los_computed=%d min_los=%.3f(+%.2f=%.3f) th=%.3f)",
          robot_ns_.c_str(),
          (int)los_computed, min_los, los_bias_, min_los + los_bias_, los_margin_);
      }

      // -------------------- (F0) GOINGTOGOAL 出口 --------------------
      // GOINGTOGOAL 曾是吸收态:1811 那里设置它之后紧跟 return,而 (F) 的准入条件只接受
      // IDLE/PLANNING/REPLAN,末尾 (G) 的 FINISH CHECK 又在 (F) 的 if 块内部 —— 于是一旦
      // 进入,除了新目标触发 goal_callback 砸回 IDLE,没有任何路径能出来。跟随者(ORANGE)
      // 目标只有十几厘米,每轮都立刻 near_goal 命中进此态,轨迹刚起步就不再重规划,
      // 表现为"移动非常缓慢"。这里补上出口:旧轨迹跑完就回 IDLE,允许重新规划。
      if (state_machine_local == StateMachine::GOINGTOGOAL) {
        const double traj_elapsed = (ros::Time::now() - Traj_start_time_).toSec();
        if (traj_elapsed >= Traj_total_time_) {
          std::lock_guard<std::mutex> lock(mtx_);
          state_machine_ = StateMachine::IDLE;
          have_goal_ = false;
          ROS_WARN("[FIX-5][GOINGTOGOAL] %s EXIT -> IDLE (traj done: %.3f >= %.3f) "
                   "target_type=%d", robot_ns_.c_str(), traj_elapsed, Traj_total_time_,
                   (int)target_type_local);
        } else {
          ROS_WARN_THROTTLE(1.0, "[FIX-5][GOINGTOGOAL] %s waiting traj to finish "
                            "(%.3f / %.3f) target_type=%d", robot_ns_.c_str(), traj_elapsed,
                            Traj_total_time_, (int)target_type_local);
        }
        return;
      }

      // -------------------- (F) PLANNING / REPLANNING (same structure) --------------------
      // DIAG-4: 状态机每 tick 的落点。GOINGTOGOAL 不在下面的准入条件里,进入即 return,
      // 所以 (G) FINISH CHECK 执行不到 —— 出口现在由上面 (F0) 的 FIX-5 提供。
      // 这条留着:它是判断"卡死在状态机还是卡死在优化器/MPC"的唯一入口。
      ROS_WARN_THROTTLE(1.0, "[DIAG-4][SM] %s state=%d (0=INIT 1=IDLE 2=PLANNING 3=REPLAN "
                        "4=GOINGTOGOAL 5=EMERGENCY_STOP) target_type=%d have_goal=%d "
                        "will_plan=%d",
                        robot_ns_.c_str(), (int)state_machine_local, (int)target_type_local,
                        (int)have_goal_local,
                        (int)(state_machine_local == StateMachine::IDLE ||
                              ((state_machine_local == StateMachine::PLANNING ||
                                state_machine_local == StateMachine::REPLAN) &&
                               (ros::Time::now() - loop_start_time_).toSec() > replan_time_)));
      if(state_machine_local == StateMachine::IDLE ||
        ((state_machine_local == StateMachine::PLANNING || state_machine_local == StateMachine::REPLAN) &&
          (ros::Time::now() - loop_start_time_).toSec() > replan_time_)) {

        loop_start_time_ = ros::Time::now();
        double current = loop_start_time_.toSec();

        // start new plan
        if(state_machine_local == StateMachine::IDLE){
          {
            std::lock_guard<std::mutex> lock(mtx_);
            state_machine_ = StateMachine::PLANNING;
          }
          plan_start_time_ = -1;
          predicted_traj_start_time_ = -1;
          plan_start_state_XYTheta = current_state_XYTheta_local;
          plan_start_state_VAJ     = current_state_VAJ_local;
          plan_start_state_OAJ     = current_state_OAJ_local;
        }
        else if(state_machine_local == StateMachine::PLANNING || state_machine_local == StateMachine::REPLAN){

          const double goal_dist2 = (current_state_XYTheta_local - goal_state_local).head(2).squaredNorm();
          const double yaw_term = fmod(fabs((plan_start_state_XYTheta - goal_state_local)[2]), 2.0 * M_PI) * 0.02;
          const double traj_left = msplanner_->final_traj_.getTotalDuration();
          if((goal_dist2 + yaw_term < 1.0) || traj_left < max_replan_time_){
            std::lock_guard<std::mutex> lock(mtx_);
            state_machine_ = StateMachine::GOINGTOGOAL;
            // 实测 17807/17807 次全部是 near_goal=1 traj_short=0,即从来只由"离目标够近"
            // 触发,traj_short 那条分支一次没走过。降为限频 WARN,只保留异常情况的可见性。
            ROS_WARN_THROTTLE(1.0,
                      "[DIAG-4][GOINGTOGOAL] %s ENTER: near_goal=%d (dist=%.3f sum=%.3f<1.0) "
                      "traj_short=%d (traj_left=%.3f) target_type=%d",
                      robot_ns_.c_str(), (int)(goal_dist2 + yaw_term < 1.0), sqrt(goal_dist2),
                      goal_dist2 + yaw_term, (int)(traj_left < max_replan_time_), traj_left,
                      (int)target_type_local);
            return;
          }

          {
            std::lock_guard<std::mutex> lock(mtx_);
            state_machine_ = StateMachine::REPLAN;
          }

          predicted_traj_start_time_ = current + max_replan_time_ - plan_start_time_;
          msplanner_->get_the_predicted_state(predicted_traj_start_time_,
                                              plan_start_state_XYTheta,
                                              plan_start_state_VAJ,
                                              plan_start_state_OAJ);
        }

        // front end
        ros::Time astar_start_time = ros::Time::now();
        if(!findJPSRoad()){
          {
            std::lock_guard<std::mutex> lock(mtx_);
            state_machine_ = EMERGENCY_STOP;
          }
          ROS_ERROR("EMERGENCY_STOP!!! %s can not find astar road !!!", robot_ns_.c_str());
          std_msgs::Bool emergency_stop;
          emergency_stop.data = true;
          emergency_stop_pub_.publish(emergency_stop);
          return;
        }
        ROS_INFO("\033[41;37m all of front end time:%f \033[0m", (ros::Time::now() - astar_start_time).toSec());

        // -------------------- scale_down (ONLY for target_type_local) --------------------
        double scale_down_param = 1.0;

        // 只有当 target_type_local==true 才进行缩放；否则(ORANGE)保持 1.0
        if (target_type_local) {
          if (too_far_from_neighbors) {
            // 这条日志原文是 "EMERGENCY STOP!",但这里既不发 emergency_stop、也不切状态机、
            // 也不 return —— 实际后果只是把速度砍到 too_far_scale_。措辞会误导排查方向,改准确。
            // 曾经这里有个"目标方向正在靠近邻居就免除砍速"的分支(too_far_dir_aware)。
            // 实测 886/886 次全部 approaching=0 exempt=0,一次都没生效:GREEN 的目标本身就
            // 朝未探索区、天然背离跟随者,closing 几乎恒为负,该分支对 GREEN 结构上不可达。
            // 已删除,行为等价。
            scale_down_param = too_far_scale_;
            ROS_ERROR_THROTTLE(0.5,
                      "[DIAG-5][TOO-FAR] %s dis=%.3f > thresh=%.3f (nb=%d) -> scale=%.3f "
                      "(NOT an emergency stop, only a speed cap) min_los=%.3f",
                      robot_ns_.c_str(), too_far_dis_hit, too_far_dis_, too_far_nb,
                      scale_down_param, min_los);
          }
          else if (los_computed) {
            // 减速曲线。原实现是 scale = max(sd_threshold, 1 - exp(-alpha*min_los)),
            // alpha=1.2 时它饱和得极快:min_los=2 已经 0.909、min_los=3 已经 0.973,
            // 只有 min_los<1 才有可感知的减速 —— 这正是"很靠近凸包边界才开始减速"的原因。
            // 而且指数形式只在无穷远渐近到 1,没有任何 min_los 值代表"安全,可以全速",
            // 所以 alpha 根本不是一个"阈值",调它无法表达"从哪里开始减速"。
            //
            // 改成显式两点线性斜坡,阈值就是一个可直接调大的数:
            //   min_los >= los_slow_start_      -> 1.0            (全速)
            //   min_los <= los_slow_stop_       -> sd_threshold_  (地板)
            //   两者之间                        -> 线性插值
            if (min_los >= los_slow_start_) {
              scale_down_param = 1.0;
            } else if (min_los <= los_slow_stop_) {
              scale_down_param = sd_threshold_;
            } else {
              const double span = std::max(1e-6, los_slow_start_ - los_slow_stop_);
              const double u = (min_los - los_slow_stop_) / span;   // 0..1
              scale_down_param = sd_threshold_ + u * (1.0 - sd_threshold_);
            }
            // 极端危险时强制到 0.05(只对 GREEN 生效)。注意这条用的是 min_los + los_bias_,
            // 与上面斜坡用的裸 min_los 不是同一把尺子 —— los_bias_(3.5) 只加在停车/危险判据上,
            // 从来没进减速曲线。保留原语义,但这个不一致是已知的,调阈值时按裸 min_los 调。
            if (min_los + los_bias_ <= 1.0) {
              scale_down_param = 0.05;
            }
          } 
          else {
            // GREEN 但 LoS 不可用：别乱缩放
            scale_down_param = 1.0;
          }
        } else {
          // ORANGE: 强制不缩放
          scale_down_param = 1.0;
        }

        std_msgs::Float64 msg;
        msg.data = scale_down_param;
        scale_down_param_pub_.publish(msg);
        msplanner_->set_scale_down_param(scale_down_param);

        ROS_INFO_THROTTLE(0.2,
          "[scale_down] %s target_type=%d los_ok=%d min_los=%.3f ramp=[%.2f,%.2f] floor=%.2f "
          "bias=%.2f margin=%.2f -> scale=%.3f",
          robot_ns_.c_str(),
          (int)target_type_local,
          (int)los_computed,
          min_los,
          los_slow_stop_, los_slow_start_, sd_threshold_,
          los_bias_,
          los_margin_,
          scale_down_param);

        if (other_ready) {
          msplanner_->set_other_robots_states(other_robots_poses_);
        }
        if (neighbors_ready) {
          msplanner_->set_connected_robots_states(connected_robots_poses_);
          msplanner_->set_connected_robots_convexhulls(connected_robots_convexhull_);
          msplanner_->set_connected_robots_scps(scp_info);
        }

        bool result = msplanner_->minco_plan(jps_planner_->flat_traj_);
        std_msgs::Bool solving_failed;

        // if(!result && target_type_local){
        //   // {
        //   //   std::lock_guard<std::mutex> lock(mtx_);
        //   //   state_machine_ = EMERGENCY_STOP;
        //   // }
        //   ROS_ERROR("EMERGENCY_STOP! %s Fail to find a feasible solution!!!", robot_ns_.c_str());
        //   std_msgs::Bool emergency_stop;
        //   emergency_stop.data = true;
        //   emergency_stop_pub_.publish(emergency_stop);
        //   return;
        // } 
        // else {
        //   if (target_type_local) {
        //     solving_failed.data = false;
        //     solving_failed_pub_.publish(solving_failed);
        //   }
        // }

        ROS_INFO("Scale down param: %f", scale_down_param);

        // [FIX-9] 证明 scale 同时作用在 v 和 omega 上。
        // 只缩 max_vel_ 时 v/omega 允许比 = max_vel*scale/max_omega,随 scale 线性下降,
        // 转弯相对直行变便宜,最优解退化为原地打转。同乘之后该比值恒等于 max_vel/max_omega。
        // v_omega_ratio 若随 scale 变化即说明还有未缩放的角速度口径。
        // peak_v/peak_omega 取自实际解出的轨迹,用来验证优化器真的守了缩放后的上限。
        if (result) {
          double peak_v = 0.0, peak_omega = 0.0;
          const double dur = msplanner_->final_traj_.getTotalDuration();
          for (int k = 0; k <= 40; ++k) {
            const Eigen::VectorXd dsig = msplanner_->final_traj_.getVel(dur * k / 40.0);
            peak_omega = std::max(peak_omega, fabs(dsig(0)));
            peak_v     = std::max(peak_v,     fabs(dsig(1)));
          }
          const double cap_v = msplanner_->get_max_vel()   * scale_down_param;
          const double cap_w = msplanner_->get_max_omega() * scale_down_param;
          ROS_WARN("[FIX-9][VW-SCALE] %s scale=%.3f cap_v=%.3f cap_omega=%.3f "
                   "v_omega_ratio=%.4f (baseline=%.4f) peak_v=%.3f peak_omega=%.3f "
                   "v_over=%d omega_over=%d",
                   robot_ns_.c_str(), scale_down_param, cap_v, cap_w,
                   (cap_w > 1e-9 ? cap_v / cap_w : -1.0),
                   msplanner_->get_max_vel() / msplanner_->get_max_omega(),
                   peak_v, peak_omega,
                   (int)(peak_v > cap_v * 1.05), (int)(peak_omega > cap_w * 1.05));
        }
        ROS_INFO("\033[43;32m all of plan time:%f \033[0m", (ros::Time::now().toSec() - current));

        // visualization
        msplanner_->mincoPathPub(msplanner_->final_traj_, plan_start_state_XYTheta, visualizer_->mincoPathPath);
        msplanner_->mincoPointPub(msplanner_->final_traj_, plan_start_state_XYTheta, visualizer_->mincoPointMarker, Eigen::Vector3d(239, 41, 41));

        // for replan
        if(plan_start_time_ < 0){
          Traj_start_time_ = ros::Time::now();
          plan_start_time_ = Traj_start_time_.toSec();
        } else {
          plan_start_time_ = current + max_replan_time_;
          Traj_start_time_ = ros::Time(plan_start_time_);
        }

        MPCPathPub(plan_start_time_);
        Traj_total_time_ = msplanner_->final_traj_.getTotalDuration();
      }

      // -------------------- (G) FINISH CHECK --------------------
      if((ros::Time::now() - Traj_start_time_).toSec() >= Traj_total_time_){
        std::lock_guard<std::mutex> lock(mtx_);
        state_machine_ = StateMachine::IDLE;
        have_goal_ = false;
      }
    }
    // ======================= END REPLACE =======================

    // ======= unchanged below (except formatting) =======

    bool findJPSRoad(){
      jps_planner_->set_scale_down_param(msplanner_->get_scale_down_param());
      ros::Time current = ros::Time::now();
      Eigen::Vector3d start_state;
      std::vector<Eigen::Vector3d> start_path;
      std::vector<Eigen::Vector3d> start_path_both_end;
      bool if_forward = true;

      if(plan_start_time_ > 0){
        start_path = msplanner_->get_the_predicted_state_and_path(
          predicted_traj_start_time_,
          predicted_traj_start_time_ + jps_planner_->jps_truncation_time_,
          plan_start_state_XYTheta,
          start_state,
          if_forward);

        u_int start_path_size = start_path.size();
        u_int start_path_i = 0;
        for(; start_path_i < start_path_size; start_path_i++){
          if(!jps_planner_->JPS_check_if_collision(start_path[start_path_i].head(2)))
            break;
        }

        if (start_path.empty()) {
          start_state = plan_start_state_XYTheta;
        }
        else if(start_path_i == 0){
          start_state = plan_start_state_XYTheta;
          start_path_both_end.push_back(start_path.front());
          start_path_both_end.push_back(start_state);
        }
        else if(start_path_i < start_path_size){
          start_path = std::vector<Eigen::Vector3d>(start_path.begin(), start_path.begin() + start_path_i);
          start_state = start_path.back();
          start_path_both_end.push_back(start_path.front());
          start_path_both_end.push_back(start_state);
        }
        else{
          start_path_both_end.push_back(start_path.front());
          start_path_both_end.push_back(start_state);
        }
      }
      else{
        start_state = plan_start_state_XYTheta;
      }

      jps_planner_->plan(start_state, goal_state_);
      jps_planner_->getKinoNodeWithStartPath(start_path, if_forward, plan_start_state_VAJ, plan_start_state_OAJ);

      visualization_msgs::Marker marker;
      marker.header.frame_id = "map";
      marker.header.stamp = ros::Time::now();
      marker.ns = "jps_planner";
      marker.id = 0;
      marker.type = visualization_msgs::Marker::TEXT_VIEW_FACING;
      marker.action = visualization_msgs::Marker::ADD;
      marker.pose.position.x = 11;
      marker.pose.position.y = 8;
      marker.pose.position.z = 0;
      marker.pose.orientation.w = 1.0;
      marker.scale.z = 0.5;
      marker.color.a = 1.0;
      marker.color.r = 0.0;
      marker.color.g = 0.0;
      marker.color.b = 0.0;
      double search_time = (ros::Time::now() - current).toSec() * 1000.0;
      std::ostringstream out;
      out << std::fixed << "JPS: \n" << std::setprecision(2) << search_time << " ms";
      marker.text = out.str();
      record_pub_.publish(marker);

      ROS_INFO("\033[40;36m jps_planner_ search time:%lf  \033[0m", (ros::Time::now() - current).toSec());
      return true;
    }

    void MPCPathPub(const double& traj_start_time){
      (void)traj_start_time;

      Eigen::MatrixXd initstate = msplanner_->get_current_iniState();
      Eigen::MatrixXd finState = msplanner_->get_current_finState();
      Eigen::MatrixXd finalInnerpoints = msplanner_->get_current_Innerpoints();
      Eigen::VectorXd finalpieceTime = msplanner_->get_current_finalpieceTime();
      Eigen::Vector3d iniStateXYTheta = msplanner_->get_current_iniStateXYTheta();

      carstatemsgs::Polynome polynome;
      polynome.header.frame_id = "map";
      polynome.header.stamp = ros::Time::now();
      polynome.init_p.x = initstate.col(0).x();
      polynome.init_p.y = initstate.col(0).y();
      polynome.init_v.x = initstate.col(1).x();
      polynome.init_v.y = initstate.col(1).y();
      polynome.init_a.x = initstate.col(2).x();
      polynome.init_a.y = initstate.col(2).y();
      polynome.tail_p.x = finState.col(0).x();
      polynome.tail_p.y = finState.col(0).y();
      polynome.tail_v.x = finState.col(1).x();
      polynome.tail_v.y = finState.col(1).y();
      polynome.tail_a.x = finState.col(2).x();
      polynome.tail_a.y = finState.col(2).y();

      if(plan_start_time_ < 0) polynome.traj_start_time = ros::Time::now();
      else polynome.traj_start_time = ros::Time(plan_start_time_);

      for(u_int i = 0; i < finalInnerpoints.cols(); i++){
        geometry_msgs::Vector3 point;
        point.x = finalInnerpoints.col(i).x();
        point.y = finalInnerpoints.col(i).y();
        point.z = 0.0;
        polynome.innerpoints.push_back(point);
      }
      for(u_int i = 0; i < finalpieceTime.size(); i++){
        polynome.t_pts.push_back(finalpieceTime[i]);
      }
      polynome.start_position.x = iniStateXYTheta.x();
      polynome.start_position.y = iniStateXYTheta.y();
      polynome.start_position.z = iniStateXYTheta.z();

      if(!msplanner_->if_standard_diff_){
        polynome.ICR.x = msplanner_->ICR_.x();
        polynome.ICR.y = msplanner_->ICR_.y();
        polynome.ICR.z = msplanner_->ICR_.z();
      }

      mpc_polynome_pub_.publish(polynome);
    }
};

#endif