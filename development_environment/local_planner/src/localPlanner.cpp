#include <math.h>
#include <time.h>
#include <stdio.h>
#include <stdlib.h>
#include <ros/ros.h>

#include <message_filters/subscriber.h>
#include <message_filters/synchronizer.h>
#include <message_filters/sync_policies/approximate_time.h>

#include <std_msgs/Bool.h>
#include <std_msgs/Float32.h>
#include <nav_msgs/Path.h>
#include <nav_msgs/Odometry.h>
#include <geometry_msgs/PointStamped.h>
#include <geometry_msgs/PolygonStamped.h>
#include <geometry_msgs/Twist.h>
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

static float normalizeDeg(float a)
{
  while (a <= -180.0f)
    a += 360.0f;
  while (a > 180.0f)
    a -= 360.0f;
  return a;
}

#define PLOTPATHSET 1

string pathFolder;
double vehicleLength = 0.6;
double vehicleWidth = 0.6;
double sensorOffsetX = 0;
double sensorOffsetY = 0;
bool twoWayDrive = true;
double laserVoxelSize = 0.05;
double terrainVoxelSize = 0.2;
bool useTerrainAnalysis = false;
bool checkObstacle = true;
bool checkRotObstacle = false;
double adjacentRange = 3.5;
double obstacleHeightThre = 0.2;
double groundHeightThre = 0.1;
double costHeightThre = 0.1;
double costScore = 0.02;
bool useCost = false;
const int laserCloudStackNum = 1;
int laserCloudCount = 0;
int pointPerPathThre = 2;
double minRelZ = -0.5;
double maxRelZ = 0.25;
double maxSpeed = 1.0;
double dirWeight = 0.0055;
double dirThre = 90.0;
double pathScale = 1.0;
double minPathScale = 0.75;
double pathScaleStep = 0.25;
bool pathScaleBySpeed = true;
double minPathRange = 1.0;
double pathRangeStep = 0.5;
bool pathRangeBySpeed = true;
bool pathCropByGoal = true;
double defaultSpeed = 1.0;
double stopDisThre = 0.5;
double goalClearRange = 0.5;
double goalX = 0;
double goalY = 0;
bool hasGoal = false;
bool goalReached = true;

float speedScale = 0;
float goalDir = 0;

const int pathNum = 343;
const int groupNum = 7;
float gridVoxelSize = 0.02;
float searchRadius = 0.45;
float gridVoxelOffsetX = 3.2;
float gridVoxelOffsetY = 4.5;
const int gridVoxelNumX = 161;
const int gridVoxelNumY = 451;
const int gridVoxelNum = gridVoxelNumX * gridVoxelNumY;

string name_space = "robot_1";

pcl::PointCloud<pcl::PointXYZI>::Ptr laserCloud(new pcl::PointCloud<pcl::PointXYZI>());
pcl::PointCloud<pcl::PointXYZI>::Ptr laserCloudCrop(new pcl::PointCloud<pcl::PointXYZI>());
pcl::PointCloud<pcl::PointXYZI>::Ptr laserCloudDwz(new pcl::PointCloud<pcl::PointXYZI>());
pcl::PointCloud<pcl::PointXYZI>::Ptr terrainCloud(new pcl::PointCloud<pcl::PointXYZI>());
pcl::PointCloud<pcl::PointXYZI>::Ptr terrainCloudCrop(new pcl::PointCloud<pcl::PointXYZI>());
pcl::PointCloud<pcl::PointXYZI>::Ptr terrainCloudDwz(new pcl::PointCloud<pcl::PointXYZI>());
pcl::PointCloud<pcl::PointXYZI>::Ptr laserCloudStack[laserCloudStackNum];
pcl::PointCloud<pcl::PointXYZI>::Ptr plannerCloud(new pcl::PointCloud<pcl::PointXYZI>());
pcl::PointCloud<pcl::PointXYZI>::Ptr plannerCloudCrop(new pcl::PointCloud<pcl::PointXYZI>());
pcl::PointCloud<pcl::PointXYZI>::Ptr boundaryCloud(new pcl::PointCloud<pcl::PointXYZI>());
pcl::PointCloud<pcl::PointXYZI>::Ptr addedObstacles(new pcl::PointCloud<pcl::PointXYZI>());
pcl::PointCloud<pcl::PointXYZ>::Ptr startPaths[groupNum];
#if PLOTPATHSET == 1
pcl::PointCloud<pcl::PointXYZI>::Ptr paths[pathNum];
pcl::PointCloud<pcl::PointXYZI>::Ptr freePaths(new pcl::PointCloud<pcl::PointXYZI>());
#endif

int pathList[pathNum] = {0};
float endDirPathList[pathNum] = {0};
int clearPathList[36 * pathNum] = {0};
float pathPenaltyList[36 * pathNum] = {0};
float clearPathPerGroupScore[36 * groupNum] = {0};
std::vector<int> correspondences[gridVoxelNum];

bool newLaserCloud = false;
bool newTerrainCloud = false;

double odomTime = 0;
double trendVectorTime = -1.0;

float vehicleRoll = 0, vehiclePitch = 0, vehicleYaw = 0;
float vehicleX = 0, vehicleY = 0, vehicleZ = 0;
float trendVectorX = 0;
float trendVectorY = 0;
string trendVectorFrame;

// Inertia proxy: odometry has no velocity output yet, so we use the last cycle's
// velocity command (cmd_vel.linear.x) to know whether the vehicle is moving
// forward or backward, and bias the no-trend direction weighting accordingly.
double lastCmdLinearX = 0.0;
double lastCmdTime = -1.0;
double cmdVelTimeout = 1.0;        // seconds; older command is treated as no inertia
double cmdVelDeadZone = 0.02;      // |linear.x| below this: treated as not moving (keep symmetric)
bool useInertiaWhenNoTrend = true; // gate the opposite-motion half when a fresh command exists
double inertiaOppositeW = 0.0;     // weight kept for paths opposing current motion (0 = fully reject)

double trendVectorTimeout = 1.0;
double trendDeadZone = 0.05;     // below this magnitude: influence = 0 (no interference with normal planning)
double trendHardMag = 1.0;       // above this magnitude: influence = 1 (trend becomes a hard constraint)
double trendHardAngleThre = 90.0;
bool debugPlannerState = false;
bool debugClearPathList = true;
double debugClearPathListThrottle = 0.5;


pcl::VoxelGrid<pcl::PointXYZI> laserDwzFilter, terrainDwzFilter;

void odometryHandler(const nav_msgs::Odometry::ConstPtr& odom)
{
  odomTime = odom->header.stamp.toSec();

  double roll, pitch, yaw;
  geometry_msgs::Quaternion geoQuat = odom->pose.pose.orientation;
  tf::Matrix3x3(tf::Quaternion(geoQuat.x, geoQuat.y, geoQuat.z, geoQuat.w)).getRPY(roll, pitch, yaw);

  vehicleRoll = roll;
  vehiclePitch = pitch;
  vehicleYaw = yaw;
  vehicleX = odom->pose.pose.position.x - cos(yaw) * sensorOffsetX + sin(yaw) * sensorOffsetY;
  vehicleY = odom->pose.pose.position.y - sin(yaw) * sensorOffsetX - cos(yaw) * sensorOffsetY;
  vehicleZ = odom->pose.pose.position.z;
}

void laserCloudHandler(const sensor_msgs::PointCloud2ConstPtr& laserCloud2)
{
  if (!useTerrainAnalysis) {
    laserCloud->clear();
    pcl::fromROSMsg(*laserCloud2, *laserCloud);

    pcl::PointXYZI point;
    laserCloudCrop->clear();
    int laserCloudSize = laserCloud->points.size();
    for (int i = 0; i < laserCloudSize; i++) {
      point = laserCloud->points[i];

      float pointX = point.x;
      float pointY = point.y;
      float pointZ = point.z;

      float dis = sqrt((pointX - vehicleX) * (pointX - vehicleX) + (pointY - vehicleY) * (pointY - vehicleY));
      if (dis < adjacentRange) {
        point.x = pointX;
        point.y = pointY;
        point.z = pointZ;
        laserCloudCrop->push_back(point);
      }
    }

    laserCloudDwz->clear();
    laserDwzFilter.setInputCloud(laserCloudCrop);
    laserDwzFilter.filter(*laserCloudDwz);

    newLaserCloud = true;
  }
}

void terrainCloudHandler(const sensor_msgs::PointCloud2ConstPtr& terrainCloud2)
{
  if (useTerrainAnalysis) {
    terrainCloud->clear();
    pcl::fromROSMsg(*terrainCloud2, *terrainCloud);

    pcl::PointXYZI point;
    terrainCloudCrop->clear();
    int terrainCloudSize = terrainCloud->points.size();
    for (int i = 0; i < terrainCloudSize; i++) {
      point = terrainCloud->points[i];

      float pointX = point.x;
      float pointY = point.y;
      float pointZ = point.z;

      float dis = sqrt((pointX - vehicleX) * (pointX - vehicleX) + (pointY - vehicleY) * (pointY - vehicleY));
      if (dis < adjacentRange && (point.intensity > obstacleHeightThre || useCost)) {
        point.x = pointX;
        point.y = pointY;
        point.z = pointZ;
        terrainCloudCrop->push_back(point);
      }
    }

    terrainCloudDwz->clear();
    terrainDwzFilter.setInputCloud(terrainCloudCrop);
    terrainDwzFilter.filter(*terrainCloudDwz);

    newTerrainCloud = true;
  }
}

void goalHandler(const geometry_msgs::PointStamped::ConstPtr& goal)
{
  goalX = goal->point.x;
  goalY = goal->point.y;
  float relativeGoalX = goalX - vehicleX;
  float relativeGoalY = goalY - vehicleY;

  if (sqrt(relativeGoalX * relativeGoalX + relativeGoalY * relativeGoalY) <= stopDisThre || 
    goal->point.z < -10.0)
  { // 收到当前位置目标点，认为目标已达成，等待新的目标点
    hasGoal = false;
    goalReached = true;
    std::cout << "Clear old target..." << std::endl;
  }
  else
  {
    hasGoal = true;
    goalReached = false;
  }
}

void trendVectorHandler(const geometry_msgs::PointStamped::ConstPtr& trend)
{
  trendVectorX = trend->point.x;
  trendVectorY = trend->point.y;
  trendVectorFrame = trend->header.frame_id;

  float trendMag = sqrt(trendVectorX * trendVectorX + trendVectorY * trendVectorY);
  if (trendMag > trendDeadZone)
  {
    trendVectorTime = ros::Time::now().toSec();
  }
  else
  {
    trendVectorTime = -1.0;
  }
}

void speedHandler(const std_msgs::Float32::ConstPtr& speed)
{
  speedScale = speed->data / maxSpeed;

  if (speedScale < 0) speedScale = 0;
  else if (speedScale > 1.0) speedScale = 1.0;
}

void boundaryHandler(const geometry_msgs::PolygonStamped::ConstPtr& boundary)
{
  boundaryCloud->clear();
  pcl::PointXYZI point, point1, point2;
  int boundarySize = boundary->polygon.points.size();

  if (boundarySize >= 1) {
    point2.x = boundary->polygon.points[0].x;
    point2.y = boundary->polygon.points[0].y;
    point2.z = boundary->polygon.points[0].z;
  }

  for (int i = 0; i < boundarySize; i++) {
    point1 = point2;

    point2.x = boundary->polygon.points[i].x;
    point2.y = boundary->polygon.points[i].y;
    point2.z = boundary->polygon.points[i].z;

    if (point1.z == point2.z) {
      float disX = point1.x - point2.x;
      float disY = point1.y - point2.y;
      float dis = sqrt(disX * disX + disY * disY);

      int pointNum = int(dis / terrainVoxelSize) + 1;
      for (int pointID = 0; pointID < pointNum; pointID++) {
        point.x = float(pointID) / float(pointNum) * point1.x + (1.0 - float(pointID) / float(pointNum)) * point2.x;
        point.y = float(pointID) / float(pointNum) * point1.y + (1.0 - float(pointID) / float(pointNum)) * point2.y;
        point.z = 0;
        point.intensity = 100.0;

        for (int j = 0; j < pointPerPathThre; j++) {
          boundaryCloud->push_back(point);
        }
      }
    }
  }
}

void addedObstaclesHandler(const sensor_msgs::PointCloud2ConstPtr& addedObstacles2)
{
  addedObstacles->clear();
  pcl::fromROSMsg(*addedObstacles2, *addedObstacles);

  int addedObstaclesSize = addedObstacles->points.size();
  for (int i = 0; i < addedObstaclesSize; i++) {
    addedObstacles->points[i].intensity = 200.0;
  }
}

void checkObstacleHandler(const std_msgs::Bool::ConstPtr& checkObs)
{
  checkObstacle = checkObs->data;
}

// Captures the previous-cycle velocity command as an inertia proxy (no odom velocity yet).
void cmdVelHandler(const geometry_msgs::Twist::ConstPtr& cmd)
{
  lastCmdLinearX = cmd->linear.x;
  lastCmdTime = ros::Time::now().toSec();
}

int readPlyHeader(FILE *filePtr)
{
  char str[50];
  int val, pointNum;
  string strCur, strLast;
  while (strCur != "end_header") {
    val = fscanf(filePtr, "%s", str);
    if (val != 1) {
      printf ("\nError reading input files, exit.\n\n");
      exit(1);
    }

    strLast = strCur;
    strCur = string(str);

    if (strCur == "vertex" && strLast == "element") {
      val = fscanf(filePtr, "%d", &pointNum);
      if (val != 1) {
        printf ("\nError reading input files, exit.\n\n");
        exit(1);
      }
    }
  }

  return pointNum;
}

void readStartPaths()
{
  string fileName = pathFolder + "/startPaths.ply";

  FILE *filePtr = fopen(fileName.c_str(), "r");
  if (filePtr == NULL) {
    printf ("\nCannot read input files, exit.\n\n");
    exit(1);
  }

  int pointNum = readPlyHeader(filePtr);

  pcl::PointXYZ point;
  int val1, val2, val3, val4, groupID;
  for (int i = 0; i < pointNum; i++) {
    val1 = fscanf(filePtr, "%f", &point.x);
    val2 = fscanf(filePtr, "%f", &point.y);
    val3 = fscanf(filePtr, "%f", &point.z);
    val4 = fscanf(filePtr, "%d", &groupID);

    if (val1 != 1 || val2 != 1 || val3 != 1 || val4 != 1) {
      printf ("\nError reading input files, exit.\n\n");
        exit(1);
    }

    if (groupID >= 0 && groupID < groupNum) {
      startPaths[groupID]->push_back(point);
    }
  }

  fclose(filePtr);
}

#if PLOTPATHSET == 1
void readPaths()
{
  string fileName = pathFolder + "/paths.ply";

  FILE *filePtr = fopen(fileName.c_str(), "r");
  if (filePtr == NULL) {
    printf ("\nCannot read input files, exit.\n\n");
    exit(1);
  }

  int pointNum = readPlyHeader(filePtr);

  pcl::PointXYZI point;
  int pointSkipNum = 30;
  int pointSkipCount = 0;
  int val1, val2, val3, val4, val5, pathID;
  for (int i = 0; i < pointNum; i++) {
    val1 = fscanf(filePtr, "%f", &point.x);
    val2 = fscanf(filePtr, "%f", &point.y);
    val3 = fscanf(filePtr, "%f", &point.z);
    val4 = fscanf(filePtr, "%d", &pathID);
    val5 = fscanf(filePtr, "%f", &point.intensity);

    if (val1 != 1 || val2 != 1 || val3 != 1 || val4 != 1 || val5 != 1) {
      printf ("\nError reading input files, exit.\n\n");
        exit(1);
    }

    if (pathID >= 0 && pathID < pathNum) {
      pointSkipCount++;
      if (pointSkipCount > pointSkipNum) {
        paths[pathID]->push_back(point);
        pointSkipCount = 0;
      }
    }
  }

  fclose(filePtr);
}
#endif

void readPathList()
{
  string fileName = pathFolder + "/pathList.ply";

  FILE *filePtr = fopen(fileName.c_str(), "r");
  if (filePtr == NULL) {
    printf ("\nCannot read input files, exit.\n\n");
    exit(1);
  }

  if (pathNum != readPlyHeader(filePtr)) {
    printf ("\nIncorrect path number, exit.\n\n");
    exit(1);
  }

  int val1, val2, val3, val4, val5, pathID, groupID;
  float endX, endY, endZ;
  for (int i = 0; i < pathNum; i++) {
    val1 = fscanf(filePtr, "%f", &endX);
    val2 = fscanf(filePtr, "%f", &endY);
    val3 = fscanf(filePtr, "%f", &endZ);
    val4 = fscanf(filePtr, "%d", &pathID);
    val5 = fscanf(filePtr, "%d", &groupID);

    if (val1 != 1 || val2 != 1 || val3 != 1 || val4 != 1 || val5 != 1) {
      printf ("\nError reading input files, exit.\n\n");
        exit(1);
    }

    if (pathID >= 0 && pathID < pathNum && groupID >= 0 && groupID < groupNum) {
      pathList[pathID] = groupID;
      endDirPathList[pathID] = normalizeDeg(atan2(endY, endX) * 180.0 / PI);
    }
  }

  fclose(filePtr);
}

void readCorrespondences()
{
  string fileName = pathFolder + "/correspondences.txt";

  FILE *filePtr = fopen(fileName.c_str(), "r");
  if (filePtr == NULL) {
    printf ("\nCannot read input files, exit.\n\n");
    exit(1);
  }

  int val1, gridVoxelID, pathID;
  for (int i = 0; i < gridVoxelNum; i++) {
    val1 = fscanf(filePtr, "%d", &gridVoxelID);
    if (val1 != 1) {
      printf ("\nError reading input files, exit.\n\n");
        exit(1);
    }

    while (1) {
      val1 = fscanf(filePtr, "%d", &pathID);
      if (val1 != 1) {
        printf ("\nError reading input files, exit.\n\n");
          exit(1);
      }

      if (pathID != -1) {
        if (gridVoxelID >= 0 && gridVoxelID < gridVoxelNum && pathID >= 0 && pathID < pathNum) {
          correspondences[gridVoxelID].push_back(pathID);
        }
      } else {
        break;
      }
    }
  }

  fclose(filePtr);
}

int main(int argc, char** argv)
{
  ros::init(argc, argv, "localPlanner");
  ros::NodeHandle nh;
  ros::NodeHandle nhPrivate = ros::NodeHandle("~");

  nhPrivate.getParam("pathFolder", pathFolder);
  nhPrivate.getParam("vehicleLength", vehicleLength);
  nhPrivate.getParam("vehicleWidth", vehicleWidth);
  nhPrivate.getParam("sensorOffsetX", sensorOffsetX);
  nhPrivate.getParam("sensorOffsetY", sensorOffsetY);
  nhPrivate.getParam("twoWayDrive", twoWayDrive);
  nhPrivate.getParam("laserVoxelSize", laserVoxelSize);
  nhPrivate.getParam("terrainVoxelSize", terrainVoxelSize);
  nhPrivate.getParam("useTerrainAnalysis", useTerrainAnalysis);
  nhPrivate.getParam("checkObstacle", checkObstacle);
  nhPrivate.getParam("checkRotObstacle", checkRotObstacle);
  nhPrivate.getParam("adjacentRange", adjacentRange);
  nhPrivate.getParam("obstacleHeightThre", obstacleHeightThre);
  nhPrivate.getParam("groundHeightThre", groundHeightThre);
  nhPrivate.getParam("costHeightThre", costHeightThre);
  nhPrivate.getParam("costScore", costScore);
  nhPrivate.getParam("useCost", useCost);
  nhPrivate.getParam("pointPerPathThre", pointPerPathThre);
  nhPrivate.getParam("minRelZ", minRelZ);
  nhPrivate.getParam("maxRelZ", maxRelZ);
  nhPrivate.getParam("maxSpeed", maxSpeed);
  nhPrivate.getParam("dirWeight", dirWeight);
  nhPrivate.getParam("dirThre", dirThre);
  nhPrivate.getParam("pathScale", pathScale);
  nhPrivate.getParam("minPathScale", minPathScale);
  nhPrivate.getParam("pathScaleStep", pathScaleStep);
  nhPrivate.getParam("pathScaleBySpeed", pathScaleBySpeed);
  nhPrivate.getParam("minPathRange", minPathRange);
  nhPrivate.getParam("pathRangeStep", pathRangeStep);
  nhPrivate.getParam("pathRangeBySpeed", pathRangeBySpeed);
  nhPrivate.getParam("pathCropByGoal", pathCropByGoal);
  nhPrivate.getParam("defaultSpeed", defaultSpeed);
  nhPrivate.getParam("stopDisThre", stopDisThre);
  nhPrivate.getParam("goalClearRange", goalClearRange);
  nhPrivate.getParam("trendVectorTimeout", trendVectorTimeout);
  nhPrivate.getParam("trendDeadZone", trendDeadZone);
  nhPrivate.getParam("trendHardMag", trendHardMag);
  nhPrivate.getParam("trendHardAngleThre", trendHardAngleThre);
  nhPrivate.getParam("debugPlannerState", debugPlannerState);
  nhPrivate.getParam("debugClearPathList", debugClearPathList);
  nhPrivate.getParam("debugClearPathListThrottle", debugClearPathListThrottle);
  nhPrivate.getParam("cmdVelTimeout", cmdVelTimeout);
  nhPrivate.getParam("cmdVelDeadZone", cmdVelDeadZone);
  nhPrivate.getParam("useInertiaWhenNoTrend", useInertiaWhenNoTrend);
  nhPrivate.getParam("inertiaOppositeW", inertiaOppositeW);

  nhPrivate.getParam("name_space", name_space);

  ros::Subscriber subOdometry = nh.subscribe<nav_msgs::Odometry>
                                ("lidar/odometry_gt", 5, odometryHandler);

  ros::Subscriber subLaserCloud = nh.subscribe<sensor_msgs::PointCloud2>
                                  ("un_filtered_registered_scan", 5, laserCloudHandler);

  ros::Subscriber subTerrainCloud = nh.subscribe<sensor_msgs::PointCloud2>
                                    ("terrain_map", 5, terrainCloudHandler);

  ros::Subscriber subGoal = nh.subscribe<geometry_msgs::PointStamped> ("way_point", 5, goalHandler);

  ros::Subscriber subTrendVector = nh.subscribe<geometry_msgs::PointStamped> ("new_direction", 5, trendVectorHandler);

  ros::Subscriber subSpeed = nh.subscribe<std_msgs::Float32> ("speed", 5, speedHandler);

  ros::Subscriber subBoundary = nh.subscribe<geometry_msgs::PolygonStamped> ("navigation_boundary", 5, boundaryHandler);

  ros::Subscriber subAddedObstacles = nh.subscribe<sensor_msgs::PointCloud2> ("added_obstacles", 5, addedObstaclesHandler);

  ros::Subscriber subCheckObstacle = nh.subscribe<std_msgs::Bool> ("check_obstacle", 5, checkObstacleHandler);

  ros::Subscriber subCmdVel = nh.subscribe<geometry_msgs::Twist> ("cmd_vel", 5, cmdVelHandler);

  ros::Publisher pubPath = nh.advertise<nav_msgs::Path> ("path", 5);
  nav_msgs::Path path;

  #if PLOTPATHSET == 1
  ros::Publisher pubFreePaths = nh.advertise<sensor_msgs::PointCloud2> ("free_paths", 2);
  #endif

  //ros::Publisher pubLaserCloud = nh.advertise<sensor_msgs::PointCloud2> ("/stacked_scans", 2);

  printf ("\nReading path files.\n");

  speedScale = defaultSpeed / maxSpeed;

  if (speedScale < 0) speedScale = 0;
  else if (speedScale > 1.0) speedScale = 1.0;

  for (int i = 0; i < laserCloudStackNum; i++) {
    laserCloudStack[i].reset(new pcl::PointCloud<pcl::PointXYZI>());
  }
  for (int i = 0; i < groupNum; i++) {
    startPaths[i].reset(new pcl::PointCloud<pcl::PointXYZ>());
  }
  #if PLOTPATHSET == 1
  for (int i = 0; i < pathNum; i++) {
    paths[i].reset(new pcl::PointCloud<pcl::PointXYZI>());
  }
  #endif
  for (int i = 0; i < gridVoxelNum; i++) {
    correspondences[i].resize(0);
  }

  laserDwzFilter.setLeafSize(laserVoxelSize, laserVoxelSize, laserVoxelSize);
  terrainDwzFilter.setLeafSize(terrainVoxelSize, terrainVoxelSize, terrainVoxelSize);

  readStartPaths();
  #if PLOTPATHSET == 1
  readPaths();
  #endif
  readPathList();
  readCorrespondences();

  printf ("\nInitialization complete.\n\n");

  ros::Rate rate(100);
  bool status = ros::ok();
  while (status) {
    ros::spinOnce();

    if (newLaserCloud || newTerrainCloud) {
      if (newLaserCloud) {
        newLaserCloud = false;

        laserCloudStack[laserCloudCount]->clear();
        *laserCloudStack[laserCloudCount] = *laserCloudDwz;
        laserCloudCount = (laserCloudCount + 1) % laserCloudStackNum;

        plannerCloud->clear();
        for (int i = 0; i < laserCloudStackNum; i++) {
          *plannerCloud += *laserCloudStack[i];
        }
      }

      if (newTerrainCloud) {
        newTerrainCloud = false;

        plannerCloud->clear();
        *plannerCloud = *terrainCloudDwz;
      }

      float sinVehicleYaw = sin(vehicleYaw);
      float cosVehicleYaw = cos(vehicleYaw);

      pcl::PointXYZI point;
      plannerCloudCrop->clear();
      int plannerCloudSize = plannerCloud->points.size();
      for (int i = 0; i < plannerCloudSize; i++) {
        float pointX1 = plannerCloud->points[i].x - vehicleX;
        float pointY1 = plannerCloud->points[i].y - vehicleY;
        float pointZ1 = plannerCloud->points[i].z - vehicleZ;

        point.x = pointX1 * cosVehicleYaw + pointY1 * sinVehicleYaw;
        point.y = -pointX1 * sinVehicleYaw + pointY1 * cosVehicleYaw;
        point.z = pointZ1;
        point.intensity = plannerCloud->points[i].intensity;

        float dis = sqrt(point.x * point.x + point.y * point.y);
        if (dis < adjacentRange && ((point.z > minRelZ && point.z < maxRelZ) || useTerrainAnalysis)) {
          plannerCloudCrop->push_back(point);
        }
      }

      int boundaryCloudSize = boundaryCloud->points.size();
      for (int i = 0; i < boundaryCloudSize; i++) {
        point.x = ((boundaryCloud->points[i].x - vehicleX) * cosVehicleYaw 
                + (boundaryCloud->points[i].y - vehicleY) * sinVehicleYaw);
        point.y = (-(boundaryCloud->points[i].x - vehicleX) * sinVehicleYaw 
                + (boundaryCloud->points[i].y - vehicleY) * cosVehicleYaw);
        point.z = boundaryCloud->points[i].z;
        point.intensity = boundaryCloud->points[i].intensity;

        float dis = sqrt(point.x * point.x + point.y * point.y);
        if (dis < adjacentRange) {
          plannerCloudCrop->push_back(point);
        }
      }

      int addedObstaclesSize = addedObstacles->points.size();
      for (int i = 0; i < addedObstaclesSize; i++) {
        point.x = ((addedObstacles->points[i].x - vehicleX) * cosVehicleYaw 
                + (addedObstacles->points[i].y - vehicleY) * sinVehicleYaw);
        point.y = (-(addedObstacles->points[i].x - vehicleX) * sinVehicleYaw 
                + (addedObstacles->points[i].y - vehicleY) * cosVehicleYaw);
        point.z = addedObstacles->points[i].z;
        point.intensity = addedObstacles->points[i].intensity;

        float dis = sqrt(point.x * point.x + point.y * point.y);
        if (dis < adjacentRange) {
          plannerCloudCrop->push_back(point);
        }
      }

      float relativeGoalDis = adjacentRange;

      bool hasValidTrendInput = false;
      double trendAge = -1.0;
      if (trendVectorTime >= 0 && ros::Time::now().toSec() - trendVectorTime <= trendVectorTimeout)
      {
        hasValidTrendInput = true;
        trendAge = ros::Time::now().toSec() - trendVectorTime;
      }
      else
      {
        trendAge = -1;
      }

      if (!((hasGoal && !goalReached) || hasValidTrendInput))
      { // 自动模式，目标到达也没有有效的趋势输入，发布停止路径
        if (debugPlannerState) {
          ROS_WARN_THROTTLE(1.0,
                            "[localPlanner dbg] planner gated: no active goal and no fresh trend input, publish stop path.");
        }
        path.poses.resize(1);
        path.poses[0].pose.position.x = 0;
        path.poses[0].pose.position.y = 0;
        path.poses[0].pose.position.z = 0;

        path.header.stamp = ros::Time().fromSec(odomTime);
        path.header.frame_id = name_space + "/base_link";
        pubPath.publish(path);

        freePaths->clear();
        sensor_msgs::PointCloud2 freePaths2;
        pcl::toROSMsg(*freePaths, freePaths2);
        freePaths2.header.stamp = ros::Time().fromSec(odomTime);
        freePaths2.header.frame_id = name_space + "/base_link";
        pubFreePaths.publish(freePaths2);

        status = ros::ok();
        rate.sleep();
        continue;
      }

      // --- Compute trend direction/influence once (constant across scale/range iterations) ---
      // Influence curve:  mag < deadZone        => 0   (no interference with normal planning)
      //                   deadZone..saturation   => linear ramp 0..1
      //                   mag > saturation       => 1   (trend near-absolute dominant)
      float trendInfluence = 0.0;
      float trendDir = 0.0;
      float trendMag = 0.0;
      bool useTrendHardConstraint = false;
      if (hasValidTrendInput)
      {
        float trendXBody = trendVectorX;
        float trendYBody = trendVectorY;
        if (trendVectorFrame.find("base_link") == string::npos)
        {
          trendXBody = trendVectorX * cosVehicleYaw + trendVectorY * sinVehicleYaw;
          trendYBody = -trendVectorX * sinVehicleYaw + trendVectorY * cosVehicleYaw;
        }
        trendMag = sqrt(trendXBody * trendXBody + trendYBody * trendYBody);
        trendDir = normalizeDeg(atan2(trendYBody, trendXBody) * 180.0 / PI);
        // Dead-zone + saturation influence curve
        if (!hasGoal || goalReached)
        {
          trendInfluence = 1.0;
        }
        else if (trendMag <= trendDeadZone)
        {
          trendInfluence = 0.0;
        }
        else if (trendHardMag > trendDeadZone)
        {
          trendInfluence = (trendMag - trendDeadZone) / (trendHardMag - trendDeadZone);
          if (trendInfluence > 1.0)
          {
            trendInfluence = 1.0;
            useTrendHardConstraint = true;
          }
        }
        else
        {
          trendInfluence = 1.0; // degenerate: deadZone >= saturation, always saturate
        }
      }

      if (hasGoal && !goalReached && !useTrendHardConstraint)
      { // 计算目标点在局部坐标系下位置和方向
        float relativeGoalX = ((goalX - vehicleX) * cosVehicleYaw + (goalY - vehicleY) * sinVehicleYaw);
        float relativeGoalY = (-(goalX - vehicleX) * sinVehicleYaw + (goalY - vehicleY) * cosVehicleYaw);

        relativeGoalDis = sqrt(relativeGoalX * relativeGoalX + relativeGoalY * relativeGoalY);
        if (relativeGoalDis <= stopDisThre)
        {
          hasGoal = false;
          goalReached = true;
        }
        else
        {
          goalDir = atan2(relativeGoalY, relativeGoalX) * 180 / PI;

          if (!twoWayDrive)
          { // 单向驾驶：限制目标方向在[-90, 90]范围内
            if (goalDir > 90.0)
              goalDir = 90.0;
            else if (goalDir < -90.0)
              goalDir = -90.0;
          }
        }
      }
      else if (!hasValidTrendInput)
        relativeGoalDis = 0;

      // planningDir: when trend is weak, follow goal; when strong, blend toward trend.
      // At trendInfluence=1.0, planningDir = trendDir (trend fully dominates).
      float planningDir = goalDir;
      if ((!hasGoal || goalReached) && hasValidTrendInput)
      {
        // No active goal: trend dictates direction entirely
        planningDir = trendDir;
      }
      else if (hasGoal && !goalReached && hasValidTrendInput)
      {
        // Active goal + valid trend: blend planningDir toward trendDir by trendInfluence.
        // This ensures high influence pulls the dirThre window toward the trend direction,
        // preventing trend-aligned paths from being filtered out by the dirThre gate.
        float targetDir = goalDir;
        float blendDiff = normalizeDeg(trendDir - targetDir);
        planningDir = targetDir + trendInfluence * blendDiff;
        planningDir = normalizeDeg(planningDir);
      }
      if (debugPlannerState)
      {
        ROS_INFO_THROTTLE(0.1, "[localPlanner dbg] hasGoal=%d relativeGoalDis=% .1f planningDir=%.1f trendDir=%.1f trendInfluence=%.2f hasValidTrendInput=%d useTrendHardConstraint=%d", hasGoal, relativeGoalDis, planningDir, trendDir, trendInfluence, hasValidTrendInput, useTrendHardConstraint);
      }

      if (debugPlannerState)
      {
        ROS_INFO_THROTTLE(1.0, "[localPlanner dbg] planning: planningDir=%.1f trendInfluence=%.2f trendMag=%.2f", planningDir, trendInfluence, trendMag);
      }

      // --- Anti-deadlock: try with hard constraint first, then retry without if no path found ---
      bool pathFound = false;
      int positiveScoreCountLast = 0;
      // Path scale: optionally scale by speed, then clamp to the minimum.
      float defPathScale = pathScale;
      if (pathScaleBySpeed)
        pathScale = defPathScale * speedScale;
      if (pathScale < minPathScale)
        pathScale = minPathScale;

      // Path range: optionally shrink by speed (never growing past adjacentRange).
      float pathRange = adjacentRange;
      if (pathRangeBySpeed)
        pathRange = std::min(adjacentRange * speedScale, adjacentRange);

      // Shrink the search range to 1/3 when there is no active goal to pursue
      // (no goal or already reached) or when the trend hard constraint is engaged.
      if (!hasGoal || goalReached || useTrendHardConstraint)
        pathRange /= 2.0;
      while (ros::ok() && pathScale >= minPathScale && pathRange >= minPathRange)
      {
        for (int i = 0; i < 36 * pathNum; i++)
        {
          clearPathList[i] = 0;
          pathPenaltyList[i] = 0;
        }
        for (int i = 0; i < 36 * groupNum; i++)
        {
          clearPathPerGroupScore[i] = 0;
        }

        float minObsAngCW = -180.0;
        float minObsAngCCW = 180.0;
        float diameter = sqrt(vehicleLength / 2.0 * vehicleLength / 2.0 + vehicleWidth / 2.0 * vehicleWidth / 2.0);
        float angOffset = atan2(vehicleWidth, vehicleLength) * 180.0 / PI;
        int plannerCloudCropSize = plannerCloudCrop->points.size();
        for (int i = 0; i < plannerCloudCropSize; i++) {
          float x = plannerCloudCrop->points[i].x / pathScale;
          float y = plannerCloudCrop->points[i].y / pathScale;
          float h = plannerCloudCrop->points[i].intensity;
          float dis = sqrt(x * x + y * y);

          if (dis < pathRange / pathScale && (dis <= (relativeGoalDis + goalClearRange) / pathScale || !pathCropByGoal) && checkObstacle) {
            for (int rotDir = 0; rotDir < 36; rotDir++) {
              float rotAng = (10.0 * rotDir - 180.0) * PI / 180;

              float x2 = cos(rotAng) * x + sin(rotAng) * y;
              float y2 = -sin(rotAng) * x + cos(rotAng) * y;

              float scaleY = x2 / gridVoxelOffsetX + searchRadius / gridVoxelOffsetY * (gridVoxelOffsetX - x2) / gridVoxelOffsetX;

              int indX = int((gridVoxelOffsetX + gridVoxelSize / 2 - x2) / gridVoxelSize);
              int indY = int((gridVoxelOffsetY + gridVoxelSize / 2 - y2 / scaleY) / gridVoxelSize);
              if (indX >= 0 && indX < gridVoxelNumX && indY >= 0 && indY < gridVoxelNumY) {
                int ind = gridVoxelNumY * indX + indY;
                int blockedPathByVoxelNum = correspondences[ind].size();
                for (int j = 0; j < blockedPathByVoxelNum; j++) {
                  if (h > obstacleHeightThre || !useTerrainAnalysis) {
                    clearPathList[pathNum * rotDir + correspondences[ind][j]]++;
                  } else {
                    if (pathPenaltyList[pathNum * rotDir + correspondences[ind][j]] < h && h > groundHeightThre) {
                      pathPenaltyList[pathNum * rotDir + correspondences[ind][j]] = h;
                    }
                  }
                }
              }
            }
          }

          if (dis < diameter / pathScale && (fabs(x) > vehicleLength / pathScale / 2.0 || fabs(y) > vehicleWidth / pathScale / 2.0) &&
              (h > obstacleHeightThre || !useTerrainAnalysis) && checkRotObstacle)
          {
            float angObs = atan2(y, x) * 180.0 / PI;
            if (angObs > 0) {
              if (minObsAngCCW > angObs - angOffset) minObsAngCCW = angObs - angOffset;
              if (minObsAngCW < angObs + angOffset - 180.0) minObsAngCW = angObs + angOffset - 180.0;
            } else {
              if (minObsAngCW < angObs + angOffset) minObsAngCW = angObs + angOffset;
              if (minObsAngCCW > 180.0 + angObs - angOffset) minObsAngCCW = 180.0 + angObs - angOffset;
            }
          }
        }

        if (minObsAngCW > 0) minObsAngCW = 0;
        if (minObsAngCCW < 0) minObsAngCCW = 0;

        // Hard constraint: reject paths that go opposite to the trend direction.
        // Uses normalized trendInfluence (not raw trendMag) and a configurable angle threshold.
        auto isOppositeTrendPath = [&](int rotDir)
        {
          if (!useTrendHardConstraint && hasGoal && !goalReached)
          {
            return false;
          }

          float candidateDir = normalizeDeg(10.0f * rotDir - 180.0f);
          float diff = fabs(normalizeDeg(trendDir - candidateDir));
          return diff > trendHardAngleThre;
        };

        int positiveScoreCount = 0;

        // Inertia bias (used only when there is no valid trend input): infer the current
        // motion direction from the last velocity command (odom has no velocity yet) and
        // suppress the opposite half of the path set, so a vehicle driving forward keeps
        // choosing forward paths and a reversing vehicle keeps reversing.
        bool inertiaValid = useInertiaWhenNoTrend && !hasValidTrendInput &&
                            lastCmdTime >= 0 && ros::Time::now().toSec() - lastCmdTime <= cmdVelTimeout &&
                            fabs(lastCmdLinearX) > cmdVelDeadZone;
        bool inertiaForward = inertiaValid && lastCmdLinearX > 0;
        bool inertiaBackward = inertiaValid && lastCmdLinearX < 0;

        for (int i = 0; i < 36 * pathNum; i++) {
          int rotDir = int(i / pathNum);
          float angDiff = fabs(planningDir - (10.0 * rotDir - 180.0));
          if (angDiff > 180.0) {
            angDiff = 360.0 - angDiff;
          }

          if (angDiff > dirThre && hasGoal && !goalReached)
          {
            clearPathList[i] += pointPerPathThre; // effectively filter out this path by marking it as fully blocked
            continue;
          }

          if (clearPathList[i] < pointPerPathThre) {
            if (isOppositeTrendPath(rotDir))
            {
              clearPathList[i] += pointPerPathThre; // effectively filter out this path by marking it as fully blocked
              continue;
            }

            float penaltyScore = 1.0 - pathPenaltyList[i] / costHeightThre;
            if (penaltyScore < costScore) penaltyScore = costScore;

            float dirDiff = fabs(normalizeDeg(goalDir - (endDirPathList[i % pathNum] + (10.0f * rotDir - 180.0f)))); // 目标点方向

            // 方向倾向是当前机器人的方向，因此直接对路径起始方向而不是终点方向打分，同时也不需要考虑路径旋转对方向的影响
            float trendDirDiff = dirDiff;
            if (trendInfluence > 1e-3) {
              trendDirDiff = fabs(normalizeDeg(trendDir - (10.0f * rotDir - 180.0f)));
            }

            float rotDirW = 1.0;
            if (!hasValidTrendInput)
            {
              if (rotDir < 18)
                rotDirW = (fabs(rotDir - 9) + 1) / 6.0;
              else
                rotDirW = (fabs(rotDir - 27) + 1) / 6.0;
              rotDirW = fmin(pow(rotDirW, 4), 1.0);

              // Apply inertia: a path's start direction is (10*rotDir - 180) deg in body
              // frame. Forward half = |dir| < 90 (rotDir in (9,27)); the rest is backward.
              // Keep the half matching current motion, suppress the opposing half.
              if (inertiaValid)
              {
                bool forwardPath = (rotDir > 9 && rotDir < 27);
                if ((inertiaForward && !forwardPath) || (inertiaBackward && forwardPath))
                {
                  rotDirW *= inertiaOppositeW;
                }
              }
            }
            float goalHeadingScore = hasGoal && !goalReached ? 1 - sqrt(sqrt(dirWeight * dirDiff)) : 1;
            float trendHeadingScore = hasValidTrendInput ? 1 - sqrt(sqrt(dirWeight * trendDirDiff)) : 1;
            float headingScore = (1.0 - trendInfluence) * goalHeadingScore + trendInfluence * trendHeadingScore;
            float score = headingScore * rotDirW * penaltyScore;
            if (score > 0) {
              positiveScoreCount++;
              int groupScoreID = groupNum * rotDir + pathList[i % pathNum];
              if (hasValidTrendInput) {
                if (clearPathPerGroupScore[groupScoreID] < score) {
                  clearPathPerGroupScore[groupScoreID] = score;
                }
              } else {
                clearPathPerGroupScore[groupScoreID] += score;
              }
            }
            else
            {
              clearPathList[i] += pointPerPathThre; // effectively filter out this path by marking it as fully blocked
            }
          }
        }

        positiveScoreCountLast = positiveScoreCount;

        float maxScore = 0;
        int selectedGroupID = -1;
        for (int i = 0; i < 36 * groupNum; i++) {
          int rotDir = int(i / groupNum);
          float rotAng = (10.0 * rotDir - 180.0) * PI / 180;
          float rotDeg = 10.0 * rotDir;
          if (rotDeg > 180.0) rotDeg -= 360.0;
          if (maxScore < clearPathPerGroupScore[i] && ((rotAng * 180.0 / PI > minObsAngCW && rotAng * 180.0 / PI < minObsAngCCW) ||
                                                       (rotDeg > minObsAngCW && rotDeg < minObsAngCCW && twoWayDrive) || !checkRotObstacle))
          {
            maxScore = clearPathPerGroupScore[i];
            selectedGroupID = i;
          }
        }

        if (selectedGroupID >= 0) {
          int rotDir = int(selectedGroupID / groupNum);
          float rotAng = (10.0 * rotDir - 180.0) * PI / 180;

          selectedGroupID = selectedGroupID % groupNum;
          int selectedPathLength = startPaths[selectedGroupID]->points.size();
          path.poses.resize(selectedPathLength);
          for (int i = 0; i < selectedPathLength; i++) {
            float x = startPaths[selectedGroupID]->points[i].x;
            float y = startPaths[selectedGroupID]->points[i].y;
            float z = startPaths[selectedGroupID]->points[i].z;
            float dis = sqrt(x * x + y * y);

            if (dis <= pathRange / pathScale && dis <= relativeGoalDis / pathScale) {
              path.poses[i].pose.position.x = pathScale * (cos(rotAng) * x - sin(rotAng) * y);
              path.poses[i].pose.position.y = pathScale * (sin(rotAng) * x + cos(rotAng) * y);
              path.poses[i].pose.position.z = pathScale * z;
            } else {
              path.poses.resize(i);
              break;
            }
          }

          path.header.stamp = ros::Time().fromSec(odomTime);
          path.header.frame_id = name_space + "/base_link";
          pubPath.publish(path);

          freePaths->clear();
          for (int i = 0; i < 36 * pathNum; i++) {
            int rotDir = int(i / pathNum);
            float rotAng = (10.0 * rotDir - 180.0) * PI / 180;
            float rotDeg = 10.0 * rotDir;
            if (rotDeg > 180.0) rotDeg -= 360.0;
            if (!((rotAng * 180.0 / PI > minObsAngCW && rotAng * 180.0 / PI < minObsAngCCW) ||
                  (rotDeg > minObsAngCW && rotDeg < minObsAngCCW && twoWayDrive) || !checkRotObstacle))
            {
              continue;
            }

            if (clearPathList[i] < pointPerPathThre)
            {
              int freePathLength = paths[i % pathNum]->points.size();
              for (int j = 0; j < freePathLength; j++) {
                point = paths[i % pathNum]->points[j];

                float x = point.x;
                float y = point.y;
                float z = point.z;

                float dis = sqrt(x * x + y * y);
                if (dis <= pathRange / pathScale && (dis <= (relativeGoalDis + goalClearRange) / pathScale || !pathCropByGoal)) {
                  point.x = pathScale * (cos(rotAng) * x - sin(rotAng) * y);
                  point.y = pathScale * (sin(rotAng) * x + cos(rotAng) * y);
                  point.z = pathScale * z;
                  point.intensity = clearPathPerGroupScore[groupNum * rotDir + pathList[i % pathNum]];

                  freePaths->push_back(point);
                }
              }
            }
          }

          sensor_msgs::PointCloud2 freePaths2;
          pcl::toROSMsg(*freePaths, freePaths2);
          freePaths2.header.stamp = ros::Time().fromSec(odomTime);
          freePaths2.header.frame_id = name_space + "/base_link";
          pubFreePaths.publish(freePaths2);
        }

        if (selectedGroupID < 0) {
          if (pathScale >= minPathScale + pathScaleStep) {
            pathScale -= pathScaleStep;
            pathRange = adjacentRange * pathScale / defPathScale;
          } else {
            pathRange -= pathRangeStep;
          }
        } else {
          pathFound = true;
          break;
        }
      }
      pathScale = defPathScale;

      if (!pathFound) {
        if (debugPlannerState) {
          ROS_WARN_THROTTLE(1.0,
                            "[localPlanner dbg] planning failed: no feasible path. positiveScoreCount=%d", positiveScoreCountLast);
        }
        path.poses.resize(1);
        path.poses[0].pose.position.x = 0;
        path.poses[0].pose.position.y = 0;
        path.poses[0].pose.position.z = 0;

        path.header.stamp = ros::Time().fromSec(odomTime);
        path.header.frame_id = name_space + "/base_link";
        pubPath.publish(path);

        #if PLOTPATHSET == 1
        freePaths->clear();
        sensor_msgs::PointCloud2 freePaths2;
        pcl::toROSMsg(*freePaths, freePaths2);
        freePaths2.header.stamp = ros::Time().fromSec(odomTime);
        freePaths2.header.frame_id = name_space + "/base_link";
        pubFreePaths.publish(freePaths2);
        #endif
      }

      /*sensor_msgs::PointCloud2 plannerCloud2;
      pcl::toROSMsg(*plannerCloudCrop, plannerCloud2);
      plannerCloud2.header.stamp = ros::Time().fromSec(odomTime);
      plannerCloud2.header.frame_id = "vehicle";
      pubLaserCloud.publish(plannerCloud2);*/
    }

    status = ros::ok();
    rate.sleep();
  }

  return 0;
}
