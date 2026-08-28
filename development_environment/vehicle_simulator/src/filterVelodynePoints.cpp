#include <ros/ros.h>
#include <sensor_msgs/PointCloud2.h>
#include <sensor_msgs/point_cloud2_iterator.h>

#include <nav_msgs/Odometry.h>
#include <geometry_msgs/TransformStamped.h>
#include <tf2_msgs/TFMessage.h>
#include <tf/transform_datatypes.h>

#include <pcl_ros/transforms.h>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
#include <pcl_conversions/pcl_conversions.h>

#include <boost/bind.hpp>
#include <map>
#include <mutex>
#include <string>
#include <vector>

// 发布器
ros::Publisher pubFilterScan;

std::string name_space;                 // e.g. "robot_1" (无前导斜杠)
std::string self_map_frame;             // e.g. "robot_1/map"
std::vector<std::string> robot_names;   // ["robot_1/", "robot_2/", ...]
int robot_number;
double distance_threshold = 0.7;

// 最新一帧的变换/位姿缓存。各机器人独立部署、无共享 world，因此跨 map 关系
// 只能通过话题获得。这里只保留"最新值"——滤波本身带距离阈值，对时间同步不敏感。
// ros::spin() 单线程，回调串行；mutex 仅为清晰与未来多线程留出余量。
std::mutex data_mutex;
// child_frame_id ("robot_N/odom") -> T(robot_N/map <- robot_N/odom)
std::map<std::string, tf::Transform> map_to_odom_;
// peer map frame ("robot_N/map") -> T(peer/map <- self/map) 即话题原始方向
std::map<std::string, tf::Transform> map_to_map_;
// peer 前缀 ("robot_N/") -> 该机器人在自身 odom 系下的最新位置
std::map<std::string, tf::Vector3> peer_pos_odom_;

// 所有机器人往同一话题广播自己的 map->odom，用 child_frame_id 区分。
void mapToOdomCallback(const geometry_msgs::TransformStamped::ConstPtr& msg) {
  tf::Transform t;
  tf::transformMsgToTF(msg->transform, t);
  std::lock_guard<std::mutex> lock(data_mutex);
  map_to_odom_[msg->child_frame_id] = t;  // child = robot_N/odom
}

// 单话题携带所有 peer 的 map<->map 变换。约定方向 T(peer/map <- self/map)：
//   frame_id = peer/map, child_frame_id = self/map。
// 只保留 child 指向本机 map 的条目，按 peer map frame (frame_id) 索引。
void mapToMapCallback(const tf2_msgs::TFMessage::ConstPtr& msg) {
  std::lock_guard<std::mutex> lock(data_mutex);
  for (const auto& ts : msg->transforms) {
    if (ts.child_frame_id != self_map_frame) continue;
    tf::Transform t;
    tf::transformMsgToTF(ts.transform, t);
    map_to_map_[ts.header.frame_id] = t;  // T(peer/map <- self/map)
  }
}

// 每个 peer 自身 odom 系下的位姿 (odometry_gt, frame_id = robot_N/odom)。
void peerOdomCallback(const nav_msgs::Odometry::ConstPtr& msg,
                      const std::string& peer_prefix) {
  const auto& p = msg->pose.pose.position;
  std::lock_guard<std::mutex> lock(data_mutex);
  peer_pos_odom_[peer_prefix] = tf::Vector3(p.x, p.y, p.z);
}

// 把每个 peer 解析到"本机 map 系"下的 2D 位置，供距离滤波使用。
// 链路:  P_self_map = T(self/map <- peer/map) * T(peer/map <- peer/odom) * P_peer_odom
//   - T(peer/map <- peer/odom):  map_to_odom_[peer/odom]
//   - T(self/map <- peer/map)  :  map_to_map_[peer/map] 的逆 (话题存的是 peer<-self)
//   - P_peer_odom              :  peer_pos_odom_[peer/]
// 三者任一缺失则跳过该 peer (宁可不滤也不要错滤)。
std::vector<std::pair<float, float>> computePeerPositionsInSelfMap() {
  std::vector<std::pair<float, float>> positions;
  std::lock_guard<std::mutex> lock(data_mutex);
  for (const auto& peer : robot_names) {
    if (peer == name_space + "/") continue;  // 跳过自己
    const std::string peer_map = peer + "map";
    const std::string peer_odom = peer + "odom";

    auto it_pos = peer_pos_odom_.find(peer);
    auto it_m2o = map_to_odom_.find(peer_odom);
    auto it_m2m = map_to_map_.find(peer_map);
    if (it_pos == peer_pos_odom_.end() || it_m2o == map_to_odom_.end() ||
        it_m2m == map_to_map_.end()) {
      ROS_WARN_THROTTLE(2.0,
          "filter: missing tf/odom for %s (pos:%d m2o:%d m2m:%d), skip",
          peer.c_str(), it_pos != peer_pos_odom_.end(),
          it_m2o != map_to_odom_.end(), it_m2m != map_to_map_.end());
      continue;
    }
    // peer/odom -> peer/map
    tf::Vector3 in_peer_map = it_m2o->second * it_pos->second;
    // peer/map -> self/map  (话题存 peer<-self, 取逆得 self<-peer)
    tf::Vector3 in_self_map = it_m2m->second.inverse() * in_peer_map;
    positions.push_back({static_cast<float>(in_self_map.x()),
                         static_cast<float>(in_self_map.y())});
  }
  return positions;
}

// 回调函数
void pointCloudCallback(const sensor_msgs::PointCloud2ConstPtr& input)
{
  // 输入点云已在本机 map 系下 (frame_id = self_map_frame)。
  pcl::PointCloud<pcl::PointXYZI> cloud;
  pcl::fromROSMsg(*input, cloud);

  const std::vector<std::pair<float, float>> otherPositions =
      computePeerPositionsInSelfMap();

  // 过滤掉靠近任何其他机器人的点
  pcl::PointCloud<pcl::PointXYZI> cloud_filtered;
  cloud_filtered.reserve(cloud.points.size());
  for (const auto& point : cloud.points)
  {
    bool keep_point = true;
    for (const auto& pos : otherPositions)
    {
      const double dx = point.x - pos.first;
      const double dy = point.y - pos.second;
      if (std::sqrt(dx * dx + dy * dy) < distance_threshold)
      {
        keep_point = false;
        break;
      }
    }
    if (keep_point)
    {
      cloud_filtered.push_back(point);
    }
  }

  // 转回 PointCloud2 并发布 (沿用输入 header, frame 不变)
  sensor_msgs::PointCloud2 output;
  pcl::toROSMsg(cloud_filtered, output);
  output.header = input->header;
  pubFilterScan.publish(output);
}

int main(int argc, char** argv)
{
  ros::init(argc, argv, "filter_pointcloud2");
  ros::NodeHandle nh;
  ros::NodeHandle nh_private("~");

  name_space = nh_private.param("name_space", std::string("robot_1"));
  // 去掉可能的前导斜杠，统一成 "robot_N"
  if (!name_space.empty() && name_space.front() == '/') name_space.erase(0, 1);
  self_map_frame = name_space + "/odom";

  distance_threshold = nh_private.param("distance_threshold", 0.7);
  ROS_INFO("filter_velodyne_points ns=%s distance_threshold=%.3f",
           name_space.c_str(), distance_threshold);

  robot_number = nh.param("/robot_number", 2);
  printf("\033[91m Get robot_number is %d\033[0m\n", robot_number);
  for (int i = 0; i < robot_number; i++) {
    robot_names.push_back("robot_" + std::to_string(i + 1) + "/");
  }

  // 可配置话题名 (默认全局, 由 launch 决定具体来源)
  const std::string map_to_odom_topic =
      nh_private.param("map_to_odom_topic", std::string("/map_to_odom"));
  const std::string map_to_map_topic =
      nh_private.param("map_to_map_topic", std::string("/map_to_map"));

  // 订阅原始点云 (本机 map 系)
  ros::Subscriber subRawScan =
      nh.subscribe("un_filtered_registered_scan", 1, pointCloudCallback);

  // 所有机器人共用的 map->odom 广播 (child_frame_id 区分)
  ros::Subscriber subMapToOdom =
      nh.subscribe(map_to_odom_topic, 50, mapToOdomCallback);

  // 机器人间 map<->map 变换 (单话题, 含所有 peer)
  ros::Subscriber subMapToMap =
      nh.subscribe(map_to_map_topic, 10, mapToMapCallback);

  // 每个 peer 的里程计 (其自身 odom 系)
  std::vector<ros::Subscriber> peer_odom_subs;
  for (const auto& peer : robot_names) {
    if (peer == name_space + "/") continue;
    const std::string topic = "/" + peer + "lidar/odometry_gt";
    peer_odom_subs.push_back(nh.subscribe<nav_msgs::Odometry>(
        topic, 5, boost::bind(peerOdomCallback, _1, peer)));
    ROS_INFO("filter: subscribe peer odom %s", topic.c_str());
  }

  // 发布过滤后的点云
  pubFilterScan = nh.advertise<sensor_msgs::PointCloud2>("registered_scan", 1);

  ros::spin();
  return 0;
}
