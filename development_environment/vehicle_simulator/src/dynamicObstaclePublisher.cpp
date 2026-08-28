#include <algorithm>
#include <cmath>
#include <mutex>
#include <string>
#include <unordered_map>
#include <vector>

#include <geometry_msgs/Quaternion.h>
#include <nav_msgs/Odometry.h>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
#include <pcl_conversions/pcl_conversions.h>
#include <ros/ros.h>
#include <sensor_msgs/PointCloud2.h>

struct RobotState
{
  bool received = false;
  double stamp = 0.0;
  double x = 0.0;
  double y = 0.0;
  double z = 0.0;
  double yaw = 0.0;
  double vx = 0.0;
  double vy = 0.0;
};

std::mutex stateMutex;
std::unordered_map<std::string, RobotState> robotStates;

std::string stripLeadingSlash(const std::string& value)
{
  if (!value.empty() && value.front() == '/')
  {
    return value.substr(1);
  }
  return value;
}

double getYawFromQuaternion(const geometry_msgs::Quaternion& q)
{
  const double sinYaw = 2.0 * (q.w * q.z + q.x * q.y);
  const double cosYaw = 1.0 - 2.0 * (q.y * q.y + q.z * q.z);
  return std::atan2(sinYaw, cosYaw);
}

void odomHandler(const nav_msgs::Odometry::ConstPtr& odom, const std::string& robotName)
{
  const double stamp = odom->header.stamp.isZero() ? ros::Time::now().toSec() : odom->header.stamp.toSec();
  const double x = odom->pose.pose.position.x;
  const double y = odom->pose.pose.position.y;
  const double z = odom->pose.pose.position.z;
  const double yaw = getYawFromQuaternion(odom->pose.pose.orientation);

  std::lock_guard<std::mutex> lock(stateMutex);
  RobotState& state = robotStates[robotName];
  if (state.received)
  {
    const double dt = stamp - state.stamp;
    if (dt > 1e-3 && dt < 1.0)
    {
      state.vx = (x - state.x) / dt;
      state.vy = (y - state.y) / dt;
    }
  }

  state.received = true;
  state.stamp = stamp;
  state.x = x;
  state.y = y;
  state.z = z;
  state.yaw = yaw;
}

void addFootprintPoints(pcl::PointCloud<pcl::PointXYZI>& cloud,
                        const double cx,
                        const double cy,
                        const double cz,
                        const double yaw,
                        const double length,
                        const double width,
                        const double resolution)
{
  const int lengthSteps = std::max(1, static_cast<int>(std::ceil(length / resolution)));
  const int widthSteps = std::max(1, static_cast<int>(std::ceil(width / resolution)));
  const double halfLength = 0.5 * length;
  const double halfWidth = 0.5 * width;
  const double cosYaw = std::cos(yaw);
  const double sinYaw = std::sin(yaw);

  for (int ix = 0; ix <= lengthSteps; ++ix)
  {
    const double localX = -halfLength + length * static_cast<double>(ix) / static_cast<double>(lengthSteps);
    for (int iy = 0; iy <= widthSteps; ++iy)
    {
      const double localY = -halfWidth + width * static_cast<double>(iy) / static_cast<double>(widthSteps);

      pcl::PointXYZI point;
      point.x = static_cast<float>(cx + cosYaw * localX - sinYaw * localY);
      point.y = static_cast<float>(cy + sinYaw * localX + cosYaw * localY);
      point.z = static_cast<float>(cz);
      point.intensity = 200.0f;
      cloud.push_back(point);
    }
  }
}

int main(int argc, char** argv)
{
  ros::init(argc, argv, "dynamic_obstacle_publisher");
  ros::NodeHandle nh;
  ros::NodeHandle nhPrivate("~");

  std::string nameSpace = nhPrivate.param<std::string>("name_space", "robot_1");
  nameSpace = stripLeadingSlash(nameSpace);

  const int robotNumber = nh.param("/robot_number", 1);
  const double publishRate = nhPrivate.param("publish_rate", 20.0);
  const double vehicleLength = std::max(0.01, nhPrivate.param("vehicleLength", 1.0));
  const double vehicleWidth = std::max(0.01, nhPrivate.param("vehicleWidth", 0.7));
  const double sampleResolution = std::max(0.01, nhPrivate.param("sample_resolution", 0.20));
  const double predictionHorizon = nhPrivate.param("prediction_horizon", 1.0);
  const double predictionStep = nhPrivate.param("prediction_step", 0.20);
  const double maxPredictionSpeed = nhPrivate.param("max_prediction_speed", 1.0);
  const double odomTimeout = nhPrivate.param("odom_timeout", 0.5);
  const double obstacleZOffset = nhPrivate.param("obstacle_z_offset", 0.0);

  ROS_INFO("dynamic_obstacle_publisher(%s): vehicle footprint %.3fm x %.3fm, sample_resolution %.3fm",
           nameSpace.c_str(), vehicleLength, vehicleWidth, sampleResolution);

  std::vector<ros::Subscriber> odomSubscribers;
  for (int i = 0; i < robotNumber; ++i)
  {
    const std::string robotName = "robot_" + std::to_string(i + 1);
    if (robotName == nameSpace)
    {
      continue;
    }

    const std::string topic = "/" + robotName + "/lidar/odometry_gt";
    odomSubscribers.push_back(
        nh.subscribe<nav_msgs::Odometry>(topic, 5,
                                         [robotName](const nav_msgs::Odometry::ConstPtr& odom)
                                         {
                                           odomHandler(odom, robotName);
                                         }));
    ROS_INFO("dynamic_obstacle_publisher(%s): subscribed %s", nameSpace.c_str(), topic.c_str());
  }

  ros::Publisher obstaclePublisher = nh.advertise<sensor_msgs::PointCloud2>("added_obstacles", 1);
  ros::Rate rate(publishRate);

  while (ros::ok())
  {
    ros::spinOnce();

    std::vector<RobotState> states;
    const double now = ros::Time::now().toSec();
    {
      std::lock_guard<std::mutex> lock(stateMutex);
      for (const auto& entry : robotStates)
      {
        const RobotState& state = entry.second;
        if (!state.received || (now > 0.0 && now - state.stamp > odomTimeout))
        {
          continue;
        }
        states.push_back(state);
      }
    }

    pcl::PointCloud<pcl::PointXYZI> obstacles;
    obstacles.reserve(states.size() * 500);

    const int predictionCount =
        predictionStep > 1e-3 ? std::max(0, static_cast<int>(std::ceil(predictionHorizon / predictionStep))) : 0;
    for (RobotState state : states)
    {
      const double speed = std::sqrt(state.vx * state.vx + state.vy * state.vy);
      if (speed > maxPredictionSpeed && speed > 1e-6)
      {
        const double scale = maxPredictionSpeed / speed;
        state.vx *= scale;
        state.vy *= scale;
      }

      for (int step = 0; step <= predictionCount; ++step)
      {
        const double t = predictionStep * step;
        const double cx = state.x + state.vx * t;
        const double cy = state.y + state.vy * t;
        addFootprintPoints(obstacles, cx, cy, state.z + obstacleZOffset, state.yaw,
                           vehicleLength, vehicleWidth, sampleResolution);
      }
    }

    sensor_msgs::PointCloud2 obstacleMsg;
    pcl::toROSMsg(obstacles, obstacleMsg);
    obstacleMsg.header.stamp = ros::Time::now();
    obstacleMsg.header.frame_id = nameSpace + "/odom";
    obstaclePublisher.publish(obstacleMsg);

    rate.sleep();
  }

  return 0;
}
