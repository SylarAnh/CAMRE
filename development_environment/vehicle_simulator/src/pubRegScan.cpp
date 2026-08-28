#include <stdlib.h>

#include <algorithm>
#include <atomic>
#include <condition_variable>
#include <deque>
#include <iomanip>
#include <iostream>
#include <limits>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <vector>
#include <unordered_map>

#include <cmath>

#include <nav_msgs/Odometry.h>
#include <geometry_msgs/PoseStamped.h>
#include <ros/ros.h>
#include <sensor_msgs/LaserScan.h>
#include <sensor_msgs/PointCloud2.h>
#include <tf/transform_datatypes.h>
#include <tf/transform_broadcaster.h>
#include <tf/transform_listener.h>

#include <pcl/filters/filter.h>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
#include <pcl_conversions/pcl_conversions.h>

#include <backward_ros/backward.hpp>

using namespace std;

const int systemDelay = 5;
int systemInitCount = 0;
bool systemInited = false;

struct GtOdomSample {
  double t;
  float x;
  float y;
  float z;
  float qx;
  float qy;
  float qz;
  float qw;
};

struct ScanSample {
  double t;
  sensor_msgs::PointCloud2 cloud;
};

struct MatchedSample {
  sensor_msgs::PointCloud2 cloud;
  GtOdomSample odom;
};

const size_t gtQueueMaxSize = 20000;
const size_t scanQueueMaxSize = 2000;
const size_t matchedQueueMaxSize = 2000;
const double gtMatchTolerance = 0.0025;
const double otherRobotMatchWarnDt = 0.05;

std::deque<GtOdomSample> gtOdomQueue;
std::deque<ScanSample> scanQueue;
std::deque<MatchedSample> matchedQueue;

std::mutex matchedQueueMutex;
std::condition_variable matchedQueueCv;
std::atomic<bool> stopMatchedWorker(false);

std::mutex otherRobotOdomMutex;
std::unordered_map<std::string, std::deque<GtOdomSample>> otherRobotOdomQueues;

pcl::PointCloud<pcl::PointXYZI>::Ptr cloudData(new pcl::PointCloud<pcl::PointXYZI>());
std::vector<int> scanInd;

ros::Publisher *pubUnfilteredCloudPointer = nullptr;
ros::Publisher pubRegisteredScan;
ros::Publisher pubFilteredScan;
ros::Publisher pubVehicleOdom;
ros::Publisher pubLidarPose;
std::unique_ptr<tf::TransformBroadcaster> odomTfBroadcaster;
std::unique_ptr<tf::TransformListener> odomTfListener;
backward::SignalHandling backwardSignalHandling;
std::string robotNamespace = "robot_1";
std::vector<std::string> robotNames;
std::vector<ros::Subscriber> otherRobotOdomSubscribers;
int robotNumber = 2;
double distanceThreshold = 0.6; // 用邻居机器人的半径来过滤点云
// 邻居机器人遮挡的扇区：false(默认) 报 2*range_max 哨兵值，表示"其后未知"；
// true 则用两侧有效回波线性插值补上（旧行为，保留备用）。
bool interpolateOtherRobotGaps = false;
ros::Time lastTfStamp(0);
bool haveChildToBodyTf = false;
std::string cachedBodyFrame;
std::string cachedChildFrame;
tf::Transform cachedChildToBodyTf;

std::string stripLeadingSlash(const std::string& frame)
{
  if (!frame.empty() && frame.front() == '/')
  {
    return frame.substr(1);
  }
  return frame;
}

std::string qualifyFrame(const std::string& frame)
{
  std::string qualified = stripLeadingSlash(frame);
  if (qualified.empty() || qualified.find('/') != std::string::npos || robotNamespace.empty())
  {
    return qualified;
  }
  return robotNamespace + "/" + qualified;
}

std::string baseFrameForBody(const std::string& bodyFrame)
{
  std::string baseFrame = stripLeadingSlash(bodyFrame);
  if (baseFrame.empty())
  {
    return baseFrame;
  }

  const size_t pos = baseFrame.find_last_of('/');
  if (pos == std::string::npos)
  {
    return "base_link";
  }
  return baseFrame.substr(0, pos + 1) + "base_link";
}

std::string baseFrameForOdom(const std::string &bodyFrame)
{
  std::string baseFrame = stripLeadingSlash(bodyFrame);
  if (baseFrame.empty())
  {
    return baseFrame;
  }

  const size_t pos = baseFrame.find_last_of('/');
  if (pos == std::string::npos)
  {
    return "odom";
  }
  return baseFrame.substr(0, pos + 1) + "odom";
}

std::string replaceLastFrameName(const std::string& frame, const std::string& newName)
{
  const size_t pos = frame.find_last_of('/');
  if (pos == std::string::npos)
  {
    return newName;
  }
  return frame.substr(0, pos + 1) + newName;
}

void publishBaseTfFromOdom(const nav_msgs::Odometry::ConstPtr& odomIn)
{
  const ros::Time& stamp = odomIn->header.stamp;
  if (stamp <= lastTfStamp)
  {
    return;
  }

  std::string bodyFrame = qualifyFrame(odomIn->child_frame_id);
  std::string childFrame = baseFrameForBody(bodyFrame);
  std::string parentFrame = baseFrameForOdom(bodyFrame);
  if (bodyFrame == childFrame)
  {
    bodyFrame = replaceLastFrameName(bodyFrame, "velodyne_link");
  }

  if (bodyFrame.empty() || childFrame.empty())
  {
    ROS_WARN_THROTTLE(1.0, "Odometry message must provide child_frame_id, got '%s'",
                      odomIn->child_frame_id.c_str());
    return;
  }

  if (!haveChildToBodyTf || bodyFrame != cachedBodyFrame || childFrame != cachedChildFrame)
  {
    tf::StampedTransform childToBody;
    try
    {
      odomTfListener->lookupTransform(childFrame, bodyFrame, ros::Time(0), childToBody);
    }
    catch (const tf::TransformException& ex)
    {
      ROS_WARN_THROTTLE(1.0, "Waiting for TF %s -> %s: %s",
                        childFrame.c_str(), bodyFrame.c_str(), ex.what());
      return;
    }

    cachedChildToBodyTf = childToBody;
    cachedBodyFrame = bodyFrame;
    cachedChildFrame = childFrame;
    haveChildToBodyTf = true;
    ROS_INFO("Cached odom TF extrinsic: parent=%s, body=%s, child=%s",
             parentFrame.c_str(), bodyFrame.c_str(), childFrame.c_str());
  }

  const auto& pose = odomIn->pose.pose;
  tf::Transform parentToBody(
      tf::Quaternion(pose.orientation.x, pose.orientation.y, pose.orientation.z, pose.orientation.w),
      tf::Vector3(pose.position.x, pose.position.y, pose.position.z));
  const tf::Transform parentToChild = parentToBody * cachedChildToBodyTf.inverse();

  odomTfBroadcaster->sendTransform(tf::StampedTransform(parentToChild, stamp, parentFrame, childFrame));
  lastTfStamp = stamp;
}

void otherRobotOdomHandler(const nav_msgs::Odometry::ConstPtr &odomIn, const std::string &robotName)
{
  GtOdomSample sample;
  sample.t = odomIn->header.stamp.toSec();
  sample.x = odomIn->pose.pose.position.x;
  sample.y = odomIn->pose.pose.position.y;
  sample.z = odomIn->pose.pose.position.z;
  sample.qx = odomIn->pose.pose.orientation.x;
  sample.qy = odomIn->pose.pose.orientation.y;
  sample.qz = odomIn->pose.pose.orientation.z;
  sample.qw = odomIn->pose.pose.orientation.w;

  std::lock_guard<std::mutex> lock(otherRobotOdomMutex);
  std::deque<GtOdomSample> &queue = otherRobotOdomQueues[robotName];
  // 允许乱序到达，保持队列按时间递增以便二分查找。
  if (!queue.empty() && sample.t < queue.back().t)
  {
    const auto pos = std::lower_bound(queue.begin(), queue.end(), sample.t,
                                      [](const GtOdomSample &lhs, double t)
                                      { return lhs.t < t; });
    queue.insert(pos, sample);
  }
  else
  {
    queue.push_back(sample);
  }

  while (queue.size() > gtQueueMaxSize)
  {
    queue.pop_front();
  }
}

tf::Transform makeMapToRobotTransform(const GtOdomSample &odomSample)
{
  tf::Quaternion q_robot(
      odomSample.qx,
      odomSample.qy,
      odomSample.qz,
      odomSample.qw);
  tf::Transform robotToMap(
      q_robot,
      tf::Vector3(odomSample.x, odomSample.y, odomSample.z));
  return robotToMap.inverse();
}

// 在每个邻居机器人的位姿时间窗里取时间戳最接近 targetTime 的一帧，
// 转换到当前机器人体系下，返回 (x, y) 列表用于过滤动态点。
std::vector<std::pair<float, float>> collectOtherRobotPositions(double targetTime,
                                                                const tf::Transform &mapToRobot)
{
  std::vector<std::pair<float, float>> otherPositions;

  std::lock_guard<std::mutex> lock(otherRobotOdomMutex);
  for (const auto &otherRobot : otherRobotOdomQueues)
  {
    const std::deque<GtOdomSample> &queue = otherRobot.second;
    if (queue.empty())
    {
      continue;
    }

    auto it = std::lower_bound(queue.begin(), queue.end(), targetTime,
                               [](const GtOdomSample &lhs, double t)
                               { return lhs.t < t; });
    if (it == queue.end())
    {
      it = std::prev(queue.end());
    }
    else if (it != queue.begin())
    {
      const auto prevIt = std::prev(it);
      if (std::abs(prevIt->t - targetTime) <= std::abs(it->t - targetTime))
      {
        it = prevIt;
      }
    }

    const GtOdomSample &otherOdom = *it;
    const double dt = std::abs(otherOdom.t - targetTime);
    if (dt > otherRobotMatchWarnDt)
    {
      ROS_WARN_THROTTLE(2.0, "Nearest odom of %s is %.3fs away from cloud stamp %.3f",
                        otherRobot.first.c_str(), dt, targetTime);
    }

    tf::Quaternion q_other(
        otherOdom.qx,
        otherOdom.qy,
        otherOdom.qz,
        otherOdom.qw);
    tf::Transform otherToMap(
        q_other,
        tf::Vector3(otherOdom.x, otherOdom.y, otherOdom.z));
    const tf::Vector3 relative = mapToRobot * otherToMap.getOrigin();
    otherPositions.emplace_back(relative.getX(), relative.getY());
  }

  return otherPositions;
}

sensor_msgs::LaserScan buildFilteredScanFromRegisteredCloud(const sensor_msgs::PointCloud2 &registeredScan,
                                                            const GtOdomSample &odomSample,
                                                            const std::vector<std::pair<float, float>> &otherPositions)
{
  const int scanSamples = 720;
  const float scanAngleMin = -static_cast<float>(M_PI);
  const float scanAngleMax = static_cast<float>(M_PI);
  const float scanAngleIncrement = (scanAngleMax - scanAngleMin) / static_cast<float>(scanSamples - 1);
  const float scanRangeMin = 0.10f;
  const float scanRangeMax = 30.0f;
  const float scanHeightMargin = 0.30f;

  const float threshold_self_hit = 0.3f;
  const float threshold_other_hit = static_cast<float>(distanceThreshold);
  const float fallback_range = 2.0f * scanRangeMax;

  pcl::PointCloud<pcl::PointXYZI> cloud;
  pcl::fromROSMsg(registeredScan, cloud);

  const tf::Transform mapToRobot = makeMapToRobotTransform(odomSample);

  sensor_msgs::LaserScan filteredScan;
  filteredScan.header = registeredScan.header;
  filteredScan.header.frame_id = robotNamespace + "/velodyne_link";
  filteredScan.angle_min = scanAngleMin;
  filteredScan.angle_max = scanAngleMax;
  filteredScan.angle_increment = scanAngleIncrement;
  filteredScan.time_increment = 0.0;
  filteredScan.scan_time = 0.0;
  filteredScan.range_min = scanRangeMin;
  filteredScan.range_max = scanRangeMax;
  filteredScan.ranges.assign(scanSamples, std::numeric_limits<float>::infinity());
  filteredScan.intensities.assign(scanSamples, 0.0f);

  std::vector<float> angles(scanSamples, 0.0f);
  std::vector<float> xs(scanSamples, 0.0f);
  std::vector<float> ys(scanSamples, 0.0f);
  std::vector<bool> is_finite(scanSamples, false);
  std::vector<bool> is_self_hit(scanSamples, false);
  std::vector<bool> is_other_hit(scanSamples, false);

  auto cross2d = [](float ax, float ay, float bx, float by)
  {
    return ax * by - ay * bx;
  };

  for (const auto &point : cloud.points)
  {
    const tf::Vector3 pointRobot = mapToRobot * tf::Vector3(point.x, point.y, point.z);
    if (std::abs(pointRobot.getZ()) > scanHeightMargin)
    {
      continue;
    }

    const float x = static_cast<float>(pointRobot.getX());
    const float y = static_cast<float>(pointRobot.getY());
    const float range = std::sqrt(x * x + y * y);
    if (range < scanRangeMin || range > scanRangeMax)
    {
      continue;
    }

    float angle = std::atan2(y, x);
    if (angle < scanAngleMin || angle > scanAngleMax)
    {
      continue;
    }

    int index = static_cast<int>(std::round((angle - scanAngleMin) / scanAngleIncrement));
    if (index < 0 || index >= scanSamples)
    {
      continue;
    }

    if (range < filteredScan.ranges[index])
    {
      filteredScan.ranges[index] = range;
      filteredScan.intensities[index] = 0.0f;
      angles[index] = angle;
      xs[index] = x;
      ys[index] = y;
      is_finite[index] = true;
    }
  }

  for (int i = 0; i < scanSamples; ++i)
  {
    if (!is_finite[i])
    {
      continue;
    }

    const float x = xs[i];
    const float y = ys[i];
    if (std::pow(x, 2) + std::pow(y, 2) < std::pow(threshold_self_hit, 2))
    {
      is_self_hit[i] = true;
      continue;
    }

    for (const auto &otherPos : otherPositions)
    {
      if (std::pow(otherPos.first - x, 2) + std::pow(otherPos.second - y, 2) < std::pow(threshold_other_hit, 2))
      {
        is_other_hit[i] = true;
        break;
      }
    }
  }

  for (int i = 0; i < scanSamples; ++i)
  {
    if (!is_finite[i])
    {
      continue;
    }

    if (is_self_hit[i])
    {
      filteredScan.ranges[i] = fallback_range;
      continue;
    }

    if (!is_other_hit[i])
    {
      continue;
    }

    // A beam blocked by a neighbour robot carries NO information about what lies
    // behind it, so report the "occluded" sentinel (2*range_max) instead of
    // guessing a range. Consumers must treat everything past it as unknown.
    //
    // This keeps the two no-return cases distinguishable:
    //   2*range_max -> blocked by a robot body; space beyond it is UNKNOWN.
    //   infinity     -> the beam saw nothing; the whole ray is known to be empty.
    // Collapsing both to infinity would let a consumer that clears free space
    // along "empty" rays wrongly clear the cone hidden behind a robot.
    // Matches the convention already decoded by cure_planner (scan_filter.cpp,
    // pub_flipped_convexhull.cpp).
    //
    // Interpolating the neighbour's shadow from its two flanking returns is kept
    // available via interpolateOtherRobotGaps (off by default): it fabricates a
    // surface that was never observed, which is only reasonable when the
    // occluded gap is known to be narrow and backed by a wall.
    if (!interpolateOtherRobotGaps)
    {
      filteredScan.ranges[i] = fallback_range;
      continue;
    }

    int left_idx = -1;
    int right_idx = -1;

    for (int step = 1; step < scanSamples; ++step)
    {
      const int idx = (i + scanSamples - step) % scanSamples;
      if (is_finite[idx] && !is_self_hit[idx] && !is_other_hit[idx])
      {
        left_idx = idx;
        break;
      }
    }

    for (int step = 1; step < scanSamples; ++step)
    {
      const int idx = (i + step) % scanSamples;
      if (is_finite[idx] && !is_self_hit[idx] && !is_other_hit[idx])
      {
        right_idx = idx;
        break;
      }
    }

    if (left_idx < 0 || right_idx < 0)
    {
      filteredScan.ranges[i] = fallback_range;
      continue;
    }

    const float plx = xs[left_idx];
    const float ply = ys[left_idx];
    const float prx = xs[right_idx];
    const float pry = ys[right_idx];
    const float vx = prx - plx;
    const float vy = pry - ply;

    const float dirx = std::cos(angles[i]);
    const float diry = std::sin(angles[i]);
    const float denom = cross2d(dirx, diry, vx, vy);
    if (std::abs(denom) < 1e-6f)
    {
      filteredScan.ranges[i] = fallback_range;
      continue;
    }

    const float t = cross2d(plx, ply, vx, vy) / denom;
    filteredScan.ranges[i] = (t > 0.0f) ? t : fallback_range;
  }

  return filteredScan;
}

sensor_msgs::PointCloud2 buildFilteredRegisteredCloud(const sensor_msgs::PointCloud2 &registeredScan,
                                                      const GtOdomSample &odomSample,
                                                      const std::vector<std::pair<float, float>> &otherPositions)
{
  const float threshold_self_hit = 0.3f;
  const float threshold_other_hit = static_cast<float>(distanceThreshold);

  pcl::PointCloud<pcl::PointXYZI> cloud;
  pcl::fromROSMsg(registeredScan, cloud);

  const tf::Transform mapToRobot = makeMapToRobotTransform(odomSample);

  pcl::PointCloud<pcl::PointXYZI> filteredCloud;
  for (const auto &point : cloud.points)
  {
    const tf::Vector3 pointRobot = mapToRobot * tf::Vector3(point.x, point.y, point.z);
    const float x = static_cast<float>(pointRobot.getX());
    const float y = static_cast<float>(pointRobot.getY());

    bool hitRobot = false;
    if (std::pow(x, 2) + std::pow(y, 2) < std::pow(threshold_self_hit, 2))
    {
      hitRobot = true;
    }
    else
    {
      for (const auto &otherPos : otherPositions)
      {
        if (std::pow(otherPos.first - x, 2) + std::pow(otherPos.second - y, 2) < std::pow(threshold_other_hit, 2))
        {
          hitRobot = true;
          break;
        }
      }
    }

    if (!hitRobot)
    {
      filteredCloud.push_back(point);
    }
  }

  sensor_msgs::PointCloud2 filteredRegisteredScan;
  pcl::toROSMsg(filteredCloud, filteredRegisteredScan);
  filteredRegisteredScan.header = registeredScan.header;
  return filteredRegisteredScan;
}

void publishRegisteredScan(const sensor_msgs::PointCloud2 &cloudIn, const GtOdomSample &odomSample)
{
  tf::Quaternion q_gt(
      odomSample.qx,
      odomSample.qy,
      odomSample.qz,
      odomSample.qw);
  tf::Matrix3x3 rot_gt(q_gt);

  cloudData->clear();
  pcl::fromROSMsg(cloudIn, *cloudData);
  pcl::removeNaNFromPointCloud(*cloudData, *cloudData, scanInd);

  const int scanDataSize = static_cast<int>(cloudData->points.size());
  for (int i = 0; i < scanDataSize; i++)
  {
    tf::Vector3 p_local(cloudData->points[i].x, cloudData->points[i].y, cloudData->points[i].z);
    tf::Vector3 p_map = rot_gt * p_local;

    cloudData->points[i].x = p_map.getX() + odomSample.x;
    cloudData->points[i].y = p_map.getY() + odomSample.y;
    cloudData->points[i].z = p_map.getZ() + odomSample.z;
  }

  sensor_msgs::PointCloud2 cloudData2;
  pcl::toROSMsg(*cloudData, cloudData2);
  cloudData2.header.stamp = ros::Time(odomSample.t);
  cloudData2.header.frame_id = robotNamespace + "/odom";
  pubUnfilteredCloudPointer->publish(cloudData2);

  // 按当前点云的时间戳在时间窗内取最近的邻居位姿，避免用最新位姿过滤旧点云。
  const tf::Transform mapToRobot = makeMapToRobotTransform(odomSample);
  const std::vector<std::pair<float, float>> otherPositions =
      collectOtherRobotPositions(odomSample.t, mapToRobot);

  const sensor_msgs::PointCloud2 filteredRegisteredScan =
      buildFilteredRegisteredCloud(cloudData2, odomSample, otherPositions);
  pubRegisteredScan.publish(filteredRegisteredScan);

  const sensor_msgs::LaserScan filteredScan =
      buildFilteredScanFromRegisteredCloud(cloudData2, odomSample, otherPositions);
  pubFilteredScan.publish(filteredScan);
}

void processMatchedQueue()
{
  std::deque<MatchedSample> localQueue;
  {
    std::lock_guard<std::mutex> lock(matchedQueueMutex);
    localQueue.swap(matchedQueue);
  }

  while (!localQueue.empty())
  {
    publishRegisteredScan(localQueue.front().cloud, localQueue.front().odom);
    localQueue.pop_front();
  }
}

void matchedQueueWorker()
{
  while (ros::ok() && !stopMatchedWorker.load())
  {
    std::unique_lock<std::mutex> lock(matchedQueueMutex);
    matchedQueueCv.wait(lock, [] {
      return stopMatchedWorker.load() || !matchedQueue.empty();
    });

    if (stopMatchedWorker.load() || !ros::ok())
    {
      break;
    }

    lock.unlock();
    processMatchedQueue();
  }
}

void enqueueMatchedSample(const sensor_msgs::PointCloud2 &cloudIn, const GtOdomSample &odomSample)
{
  MatchedSample matched;
  matched.cloud = cloudIn;
  matched.odom = odomSample;

  {
    std::lock_guard<std::mutex> lock(matchedQueueMutex);
    matchedQueue.push_back(matched);
    while (matchedQueue.size() > matchedQueueMaxSize)
    {
      std::cout << "!!! Warning(matcher): matched queue overflow, dropping oldest pair." << std::endl;
      matchedQueue.pop_front();
    }
  }

  matchedQueueCv.notify_one();
}

void tryMatchAndEnqueuePairs(const char* triggerTag)
{
  while (!scanQueue.empty() && !gtOdomQueue.empty())
  {
    const double scanTime = scanQueue.front().t;
    const double odomTime = gtOdomQueue.front().t;

    if (scanTime + gtMatchTolerance < odomTime)
    {
      // std::cout << "!!! Warning(" << triggerTag << "): drop stale scan. scanTime: "
      //           << std::fixed << std::setprecision(3)
      //           << scanTime << ", odomTime: " << odomTime
      //           << ", dt: " << (odomTime - scanTime) << std::endl;
      scanQueue.pop_front();
      continue;
    }

    if (odomTime + gtMatchTolerance < scanTime)
    {
      gtOdomQueue.pop_front();
      continue;
    }

    double bestDt = std::abs(odomTime - scanTime);
    GtOdomSample bestOdom = gtOdomQueue.front();
    gtOdomQueue.pop_front();

    while (!gtOdomQueue.empty())
    {
      const double dt = std::abs(gtOdomQueue.front().t - scanTime);
      if (dt < bestDt)
      {
        bestDt = dt;
        bestOdom = gtOdomQueue.front();
        gtOdomQueue.pop_front();
      }
      else
      {
        break;
      }
    }

    enqueueMatchedSample(scanQueue.front().cloud, bestOdom);
    scanQueue.pop_front();
  }
}

void odomGtHandler(const nav_msgs::Odometry::ConstPtr& odomIn)
{
  publishBaseTfFromOdom(odomIn);

  GtOdomSample sample;
  sample.t = odomIn->header.stamp.toSec();
  sample.x = odomIn->pose.pose.position.x;
  sample.y = odomIn->pose.pose.position.y;
  sample.z = odomIn->pose.pose.position.z;
  sample.qx = odomIn->pose.pose.orientation.x;
  sample.qy = odomIn->pose.pose.orientation.y;
  sample.qz = odomIn->pose.pose.orientation.z;
  sample.qw = odomIn->pose.pose.orientation.w;

  gtOdomQueue.push_back(sample);
  while (gtOdomQueue.size() > gtQueueMaxSize)
  {
    gtOdomQueue.pop_front();
  }

  // Keep compatibility with downstream nodes expecting state_estimation.
  // pubVehicleOdom.publish(*odomIn);

  // 这里应该差一个外参，现在先假设lidar和odom_base_link在同一坐标系下
  nav_msgs::Odometry lidarPose;
  lidarPose.header = odomIn->header;
  lidarPose.pose = odomIn->pose;
  pubLidarPose.publish(lidarPose);

  tryMatchAndEnqueuePairs("odomGtHandler");
}

void scanHandler(const sensor_msgs::PointCloud2::ConstPtr &cloudIn)
{
  if (!systemInited)
  {
    systemInitCount++;
    if (systemInitCount > systemDelay)
    {
      systemInited = true;
    }
    return;
  }

  ScanSample sample;
  sample.t = cloudIn->header.stamp.toSec();
  sample.cloud = *cloudIn;

  scanQueue.push_back(sample);
  while (scanQueue.size() > scanQueueMaxSize)
  {
    std::cout << "!!! Warning(scanHandler): scan queue overflow, dropping oldest scan." << std::endl;
    scanQueue.pop_front();
  }

  tryMatchAndEnqueuePairs("scanHandler");
}

int main(int argc, char** argv)
{
  ros::init(argc, argv, "pioneerSimulator");
  ros::NodeHandle nh;
  ros::NodeHandle nhPrivate("~");

  nhPrivate.getParam("name_space", robotNamespace);
  robotNamespace = stripLeadingSlash(robotNamespace);

  distanceThreshold = nhPrivate.param("distance_threshold", 0.6);
  interpolateOtherRobotGaps = nhPrivate.param("interpolate_other_robot_gaps", false);
  robotNumber = nh.param("/robot_number", 2);
  ROS_INFO("pub_registered_scan distance_threshold: %.3f", distanceThreshold);
  for (int i = 0; i < robotNumber; i++)
  {
    robotNames.push_back("robot_" + std::to_string(i + 1) + "/");
  }

  for (const auto &otherName : robotNames)
  {
    if (otherName == robotNamespace + "/")
    {
      continue;
    }

    const std::string topic = "/" + otherName + "lidar/odometry_gt";
    otherRobotOdomSubscribers.emplace_back(
        nh.subscribe<nav_msgs::Odometry>(topic, 1000,
                                         [otherName](const nav_msgs::Odometry::ConstPtr &odomIn)
                                         {
                                           otherRobotOdomHandler(odomIn, otherName);
                                         }));
    ROS_INFO("Subscribed other robot odom: %s", topic.c_str());
  }

  odomTfBroadcaster.reset(new tf::TransformBroadcaster());
  odomTfListener.reset(new tf::TransformListener());

  ros::Subscriber subScan = nh.subscribe<sensor_msgs::PointCloud2>("velodyne_points", 2, scanHandler);
  ros::Subscriber subOdomGt = nh.subscribe<nav_msgs::Odometry>("lidar/odometry_gt", 1000, odomGtHandler);

  pubVehicleOdom = nh.advertise<nav_msgs::Odometry>("state_estimation", 5);
  pubLidarPose = nh.advertise<nav_msgs::Odometry>("lidar_pose", 5);
  ros::Publisher pubUnfilteredCloud = nh.advertise<sensor_msgs::PointCloud2>("un_filtered_registered_scan", 2);
  pubRegisteredScan = nh.advertise<sensor_msgs::PointCloud2>("registered_scan", 1);
  pubFilteredScan = nh.advertise<sensor_msgs::LaserScan>("filtered_scan", 1);
  pubUnfilteredCloudPointer = &pubUnfilteredCloud;

  printf("\nSimulation started. namespace: %s\n\n", robotNamespace.c_str());

  std::thread matchedQueueThread(matchedQueueWorker);
  ros::spin();

  stopMatchedWorker.store(true);
  matchedQueueCv.notify_all();
  if (matchedQueueThread.joinable())
  {
    matchedQueueThread.join();
  }

  return 0;
}
