#include <algorithm>
#include <math.h>
#include <time.h>
#include <stdio.h>
#include <stdlib.h>
#include <string>
#include <ros/ros.h>

#include <message_filters/subscriber.h>
#include <message_filters/synchronizer.h>
#include <message_filters/sync_policies/approximate_time.h>

#include <std_msgs/Int8.h>
#include <std_msgs/Float32.h>
#include <nav_msgs/Path.h>
#include <nav_msgs/Odometry.h>
#include <geometry_msgs/PointStamped.h>
#include <geometry_msgs/TwistStamped.h>
#include <sensor_msgs/Imu.h>
#include <sensor_msgs/PointCloud2.h>

#include <tf/transform_datatypes.h>
#include <tf/transform_broadcaster.h>

#include <pcl_conversions/pcl_conversions.h>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
#include <pcl/filters/voxel_grid.h>
#include <pcl/kdtree/kdtree_flann.h>

using namespace std;

const double PI = 3.1415926;

double sensorOffsetX = 0;
double sensorOffsetY = 0;
int pubSkipNum = 1;
int pubSkipCount = 0;
bool twoWayDrive = true;
double lookAheadDis = 0.5;
double yawRateGain = 7.5;
double stopYawRateGain = 7.5;
double maxYawRate = 45.0;
double maxSpeed = 1.0;
double maxAccel = 1.0;
double switchTimeThre = 1.0;
double dirDiffThre = 0.1;
double stopDisThre = 0.2;
double slowDwnDisThre = 1.0;
bool useInclRateToSlow = false;
double inclRateThre = 120.0;
double slowRate1 = 0.25;
double slowRate2 = 0.5;
double slowTime1 = 2.0;
double slowTime2 = 2.0;
bool useInclToStop = false;
double inclThre = 45.0;
double stopTime = 5.0;
bool noRotAtStop = false;
bool noRotAtGoal = true;
double defaultSpeed = 1.0;
bool useTrendLimit = true;
double trendVectorTimeout = 1.0;
double trendDeadZone = 0.05;       // |new_direction| <= this: no influence on the controller
double trendHardMag = 1.0;         // |new_direction| >= this: trend fully saturates (opposed motion -> 0)
double trendMagPower = 2.0;        // exponent on normalized magnitude (small mag -> ~0 influence)
double trendOppositionPower = 2.0; // exponent on opposition (how strongly motion opposes trend)

float speedScale = 0;
int safetyStop = 0;

float vehicleX = 0;
float vehicleY = 0;
float vehicleZ = 0;
float vehicleRoll = 0;
float vehiclePitch = 0;
float vehicleYaw = 0;

float vehicleXRec = 0;
float vehicleYRec = 0;
float vehicleZRec = 0;
float vehicleRollRec = 0;
float vehiclePitchRec = 0;
float vehicleYawRec = 0;

float vehicleYawRate = 0;
float vehicleSpeed = 0;

double odomTime = 0;
double newDirectionTime = -1.0;
double slowInitTime = 0;
double stopInitTime = false;
int pathPointID = 0;
bool pathInit = false;
bool navFwd = true;
double switchTime = 0;

string name_space = "robot_1";

nav_msgs::Path path;

float newDirectionX = 0;
float newDirectionY = 0;
string newDirectionFrame;

void odomHandler(const nav_msgs::Odometry::ConstPtr& odomIn)
{
  odomTime = odomIn->header.stamp.toSec();

  double roll, pitch, yaw;
  geometry_msgs::Quaternion geoQuat = odomIn->pose.pose.orientation;
  tf::Matrix3x3(tf::Quaternion(geoQuat.x, geoQuat.y, geoQuat.z, geoQuat.w)).getRPY(roll, pitch, yaw);

  vehicleRoll = roll;
  vehiclePitch = pitch;
  vehicleYaw = yaw;
  vehicleX = odomIn->pose.pose.position.x - cos(yaw) * sensorOffsetX + sin(yaw) * sensorOffsetY;
  vehicleY = odomIn->pose.pose.position.y - sin(yaw) * sensorOffsetX - cos(yaw) * sensorOffsetY;
  vehicleZ = odomIn->pose.pose.position.z;

  if ((fabs(roll) > inclThre * PI / 180.0 || fabs(pitch) > inclThre * PI / 180.0) && useInclToStop) {
    stopInitTime = odomIn->header.stamp.toSec();
  }

  if ((fabs(odomIn->twist.twist.angular.x) > inclRateThre * PI / 180.0 || fabs(odomIn->twist.twist.angular.y) > inclRateThre * PI / 180.0) && useInclRateToSlow) {
    slowInitTime = odomIn->header.stamp.toSec();
  }
}

void pathHandler(const nav_msgs::Path::ConstPtr& pathIn)
{
  int pathSize = pathIn->poses.size();
  path.poses.resize(pathSize);
  for (int i = 0; i < pathSize; i++) {
    path.poses[i].pose.position.x = pathIn->poses[i].pose.position.x;
    path.poses[i].pose.position.y = pathIn->poses[i].pose.position.y;
    path.poses[i].pose.position.z = pathIn->poses[i].pose.position.z;
  }

  vehicleXRec = vehicleX;
  vehicleYRec = vehicleY;
  vehicleZRec = vehicleZ;
  vehicleRollRec = vehicleRoll;
  vehiclePitchRec = vehiclePitch;
  vehicleYawRec = vehicleYaw;

  pathPointID = 0;
  pathInit = true;
}

void newDirectionHandler(const geometry_msgs::PointStamped::ConstPtr& direction)
{
  newDirectionX = direction->point.x;
  newDirectionY = direction->point.y;
  // direction->point.z (connectivity edge weight) is intentionally ignored here:
  // the controller modulates purely on |new_direction|, aligned with the planner.
  newDirectionFrame = direction->header.frame_id;

  const float directionMag = sqrt(newDirectionX * newDirectionX + newDirectionY * newDirectionY);
  if (directionMag > trendDeadZone) {
    newDirectionTime = ros::Time::now().toSec();
  } else {
    newDirectionTime = -1.0;
  }
}

void speedHandler(const std_msgs::Float32::ConstPtr& speed)
{
  speedScale = speed->data / maxSpeed;

  if (speedScale < 0) speedScale = 0;
  else if (speedScale > 1.0) speedScale = 1.0;
}

void stopHandler(const std_msgs::Int8::ConstPtr& stop)
{
  safetyStop = stop->data;
}

// Magnitude-driven scaling of the velocity command, mirroring the planner and based on the
// normalized inner product between the commanded motion and the trend direction:
//   |new_direction| <= trendDeadZone   -> 1.0 (dead zone, no influence)
//   otherwise: opposition = max(0, -alignment), where alignment is the clamped dot product of
//   the motion unit vector (body +x, reversed when backing up) and the trend unit vector.
//     scale = 1 - magWeight * opposition^trendOppositionPower
//   magWeight ramps ~0 near the dead zone and saturates to 1 at/after trendHardMag, so a small
//   magnitude has almost no effect (nonlinear). Motion that has ANY component toward the trend
//   (alignment >= 0) is always fully allowed (scale = 1). The "hard" zero-out emerges naturally
//   only when the magnitude is large AND the motion is (near) exactly opposite to the trend.
// The factor is applied to BOTH linear and angular velocity so the trajectory shape is preserved.
double trendVelocityScale(double linearSpeed)
{
  if (std::abs(linearSpeed) < 0.05)
  {
    return 1.0;
  }

  if (!useTrendLimit || newDirectionTime < 0) {
    return 1.0;
  }

  const double now = ros::Time::now().toSec();
  if (now - newDirectionTime > trendVectorTimeout) {
    return 1.0;
  }

  float directionXBody = newDirectionX;
  float directionYBody = newDirectionY;
  if (newDirectionFrame.find("base_link") == string::npos) {
    directionXBody = newDirectionX * cos(vehicleYaw) + newDirectionY * sin(vehicleYaw);
    directionYBody = -newDirectionX * sin(vehicleYaw) + newDirectionY * cos(vehicleYaw);
  }

  const double directionMag =
      sqrt(directionXBody * directionXBody + directionYBody * directionYBody);

  // Dead zone: trend too weak to interfere with normal tracking.
  if (directionMag <= trendDeadZone) {
    return 1.0;
  }

  // Normalized inner product of motion (body +x, reversed when backing up) and the trend.
  // alignment >= 0  -> motion goes toward the trend, fully allowed (opposition = 0).
  // alignment <  0  -> motion has an opposing component, slowed.
  const double motionSign = linearSpeed < 0.0 ? -1.0 : 1.0;
  const double alignment =
      std::min(std::max(motionSign * directionXBody / directionMag, -1.0), 1.0);
  const double opposition = std::max(0.0, -alignment); // 0 aligned .. 1 exactly opposite

  // Magnitude weight: ~0 near the dead zone, saturates to 1 at/after trendHardMag. The exponent
  // makes a small magnitude have almost no effect, giving a smooth nonlinear ramp; at/after the
  // hard magnitude a fully opposed motion (opposition = 1) drives the scale to 0.
  const double magNorm =
      std::min(std::max((directionMag - trendDeadZone) / (trendHardMag - trendDeadZone), 0.0), 1.0);
  const double magWeight = pow(magNorm, trendMagPower);
  const double oppositionEffect = pow(opposition, trendOppositionPower);
  const double scale = 1.0 - magWeight * oppositionEffect;

  return std::min(std::max(scale, 0.0), 1.0);
}

int main(int argc, char** argv)
{
  ros::init(argc, argv, "pathFollower");
  ros::NodeHandle nh;
  ros::NodeHandle nhPrivate = ros::NodeHandle("~");

  nhPrivate.getParam("sensorOffsetX", sensorOffsetX);
  nhPrivate.getParam("sensorOffsetY", sensorOffsetY);
  nhPrivate.getParam("pubSkipNum", pubSkipNum);
  nhPrivate.getParam("twoWayDrive", twoWayDrive);
  nhPrivate.getParam("lookAheadDis", lookAheadDis);
  nhPrivate.getParam("yawRateGain", yawRateGain);
  nhPrivate.getParam("stopYawRateGain", stopYawRateGain);
  nhPrivate.getParam("maxYawRate", maxYawRate);
  nhPrivate.getParam("maxSpeed", maxSpeed);
  nhPrivate.getParam("maxAccel", maxAccel);
  nhPrivate.getParam("switchTimeThre", switchTimeThre);
  nhPrivate.getParam("dirDiffThre", dirDiffThre);
  nhPrivate.getParam("stopDisThre", stopDisThre);
  nhPrivate.getParam("slowDwnDisThre", slowDwnDisThre);
  nhPrivate.getParam("useInclRateToSlow", useInclRateToSlow);
  nhPrivate.getParam("inclRateThre", inclRateThre);
  nhPrivate.getParam("slowRate1", slowRate1);
  nhPrivate.getParam("slowRate2", slowRate2);
  nhPrivate.getParam("slowTime1", slowTime1);
  nhPrivate.getParam("slowTime2", slowTime2);
  nhPrivate.getParam("useInclToStop", useInclToStop);
  nhPrivate.getParam("inclThre", inclThre);
  nhPrivate.getParam("stopTime", stopTime);
  nhPrivate.getParam("noRotAtStop", noRotAtStop);
  nhPrivate.getParam("noRotAtGoal", noRotAtGoal);
  nhPrivate.getParam("defaultSpeed", defaultSpeed);
  nhPrivate.getParam("useTrendLimit", useTrendLimit);
  nhPrivate.getParam("trendVectorTimeout", trendVectorTimeout);
  nhPrivate.getParam("trendDeadZone", trendDeadZone);
  nhPrivate.getParam("trendHardMag", trendHardMag);
  nhPrivate.getParam("trendMagPower", trendMagPower);
  nhPrivate.getParam("trendOppositionPower", trendOppositionPower);

  nhPrivate.getParam("name_space", name_space);

  ros::Subscriber subOdom = nh.subscribe<nav_msgs::Odometry> ("lidar/odometry_gt", 5, odomHandler);

  ros::Subscriber subPath = nh.subscribe<nav_msgs::Path> ("path", 5, pathHandler);

  ros::Subscriber subNewDirection = nh.subscribe<geometry_msgs::PointStamped> ("new_direction", 5, newDirectionHandler);

  ros::Subscriber subSpeed = nh.subscribe<std_msgs::Float32> ("speed", 5, speedHandler);

  ros::Subscriber subStop = nh.subscribe<std_msgs::Int8> ("stop", 5, stopHandler);

  ros::Publisher pubSpeed = nh.advertise<geometry_msgs::Twist> ("cmd_vel", 5);

  // geometry_msgs::TwistStamped cmd_vel;
  geometry_msgs::Twist cmd_vel;
  // cmd_vel.header.frame_id = name_space + "/base_link";

  speedScale = defaultSpeed / maxSpeed;

  if (speedScale < 0) speedScale = 0;
  else if (speedScale > 1.0) speedScale = 1.0;

  ros::Rate rate(100);
  bool status = ros::ok();
  while (status) {
    ros::spinOnce();

    if (pathInit) {
      float vehicleXRel = cos(vehicleYawRec) * (vehicleX - vehicleXRec) 
                        + sin(vehicleYawRec) * (vehicleY - vehicleYRec);
      float vehicleYRel = -sin(vehicleYawRec) * (vehicleX - vehicleXRec) 
                        + cos(vehicleYawRec) * (vehicleY - vehicleYRec);

      int pathSize = path.poses.size();
      float endDisX = path.poses[pathSize - 1].pose.position.x - vehicleXRel;
      float endDisY = path.poses[pathSize - 1].pose.position.y - vehicleYRel;
      float endDis = sqrt(endDisX * endDisX + endDisY * endDisY);

      float disX, disY, dis;
      while (pathPointID < pathSize - 1) {
        disX = path.poses[pathPointID].pose.position.x - vehicleXRel;
        disY = path.poses[pathPointID].pose.position.y - vehicleYRel;
        dis = sqrt(disX * disX + disY * disY);
        if (dis < lookAheadDis) {
          pathPointID++;
        } else {
          break;
        }
      }

      disX = path.poses[pathPointID].pose.position.x - vehicleXRel;
      disY = path.poses[pathPointID].pose.position.y - vehicleYRel;
      dis = sqrt(disX * disX + disY * disY);
      float pathDir = atan2(disY, disX);

      float dirDiff = vehicleYaw - vehicleYawRec - pathDir;
      if (dirDiff > PI) dirDiff -= 2 * PI;
      else if (dirDiff < -PI) dirDiff += 2 * PI;
      if (dirDiff > PI) dirDiff -= 2 * PI;
      else if (dirDiff < -PI) dirDiff += 2 * PI;

      if (twoWayDrive) {
        double time = ros::Time::now().toSec();
        if (fabs(dirDiff) > PI / 2 && navFwd && time - switchTime > switchTimeThre) {
          navFwd = false;
          switchTime = time;
        } else if (fabs(dirDiff) < PI / 2 && !navFwd && time - switchTime > switchTimeThre) {
          navFwd = true;
          switchTime = time;
        }
      }

      float targetSpeed = maxSpeed * speedScale;
      if (!navFwd) {
        dirDiff += PI;
        if (dirDiff > PI) dirDiff -= 2 * PI;
        targetSpeed *= -1;
      }

      if (fabs(vehicleSpeed) < 2.0 * maxAccel / 100.0) vehicleYawRate = -stopYawRateGain * dirDiff;
      else vehicleYawRate = -yawRateGain * dirDiff;

      if (vehicleYawRate > maxYawRate * PI / 180.0) vehicleYawRate = maxYawRate * PI / 180.0;
      else if (vehicleYawRate < -maxYawRate * PI / 180.0) vehicleYawRate = -maxYawRate * PI / 180.0;

      if (pathSize <= 1 || (dis < stopDisThre && noRotAtGoal)) {
        vehicleYawRate = 0;
      }

      if (pathSize <= 1) {
        targetSpeed = 0;
      } else if (endDis / slowDwnDisThre < speedScale) {
        targetSpeed *= endDis / slowDwnDisThre;
      }

      float limitedSpeed = targetSpeed;
      if (odomTime < slowInitTime + slowTime1 && slowInitTime > 0) limitedSpeed *= slowRate1;
      else if (odomTime < slowInitTime + slowTime1 + slowTime2 && slowInitTime > 0) limitedSpeed *= slowRate2;

      if (fabs(dirDiff) < dirDiffThre && dis > stopDisThre) {
        if (vehicleSpeed < limitedSpeed) vehicleSpeed += maxAccel / 100.0;
        else if (vehicleSpeed > limitedSpeed) vehicleSpeed -= maxAccel / 100.0;
      } else {
        if (vehicleSpeed > 0) vehicleSpeed -= maxAccel / 100.0;
        else if (vehicleSpeed < 0) vehicleSpeed += maxAccel / 100.0;
      }

      if (odomTime < stopInitTime + stopTime && stopInitTime > 0) {
        vehicleSpeed = 0;
        vehicleYawRate = 0;
      }

      if (safetyStop >= 1) vehicleSpeed = 0;
      if (safetyStop >= 2) vehicleYawRate = 0;

      pubSkipCount--;
      if (pubSkipCount < 0) {
        // cmd_vel.header.stamp = ros::Time().fromSec(odomTime);
        double linearSpeedCmd = vehicleSpeed;
        double yawRateCmd = vehicleYawRate;

        if (fabs(linearSpeedCmd) <= maxAccel / 75.0) linearSpeedCmd = 0;
        const double trendScale = trendVelocityScale(linearSpeedCmd);
        linearSpeedCmd *= trendScale;
        yawRateCmd *= trendScale;

        if (trendScale < 1.0 - 1e-6) {
          ROS_WARN_THROTTLE(0.2,
                            "[pathFollower] trend limit: scale=%.3f  linear %.3f->%.3f  yawRate %.3f->%.3f",
                            trendScale, vehicleSpeed, linearSpeedCmd, vehicleYawRate, yawRateCmd);
        }
        cmd_vel.linear.x = linearSpeedCmd;
        cmd_vel.angular.z = yawRateCmd;
        pubSpeed.publish(cmd_vel);

        pubSkipCount = pubSkipNum;
      }
    }

    status = ros::ok();
    rate.sleep();
  }

  return 0;
}
