/**
 * @file deterministic_mapping.cpp
 * @brief Deterministic occupancy mapping for simulation with ground-truth odometry.
 *
 * Replaces gmapping. In the simulator the pose is exact (lidar/odometry_gt), so there
 * is no reason to run a particle-filter SLAM that re-optimises the pose by scan matching
 * (which drifts on symmetric geometry and made /robot_N/map skew while moving even though
 * filtered_scan was correct). This node simply ray-casts filtered_scan into a fixed grid
 * using the TF pose (= map -> odom(identity) -> base_link(GT) -> velodyne_link(URDF)).
 *
 * Output: nav_msgs/OccupancyGrid on /<ns>/map, frame_id = <ns>/map, with origin/resolution
 * matched to merge_map's merged_map so the existing deterministic stitching keeps working.
 *
 * @date 2026-06-20
 */
#include <ros/ros.h>
#include <nav_msgs/OccupancyGrid.h>
#include <sensor_msgs/LaserScan.h>

#include <tf/transform_listener.h>
#include <tf/message_filter.h>
#include <message_filters/subscriber.h>
#include <boost/bind.hpp>

#include <cmath>
#include <limits>
#include <string>
#include <vector>

// -------------------------
// Globals
// -------------------------
static std::string name_space;   // e.g. "robot_1"
static std::string map_frame;    // e.g. "robot_1/map"

static ros::Publisher map_pub;

static tf::TransformListener* listener_ptr = nullptr;
static message_filters::Subscriber<sensor_msgs::LaserScan>* scan_sub_ptr = nullptr;
static tf::MessageFilter<sensor_msgs::LaserScan>* scan_tf_filter_ptr = nullptr;

// Grid params (defaults aligned with merge_map::initMergedMap)
static double resolution = 0.1;
static double origin_x   = -20.0;
static double origin_y   = -20.0;
static int    grid_w     = 400;
static int    grid_h     = 400;

// Sensing params
static double max_use_range  = 15.0;   // beams beyond this are treated as "no return"
static double min_use_range  = 0.10;
static double publish_period = 0.2;    // seconds

// Log-odds params
static double l_occ   =  0.85;   // hit update   (~p 0.70)
static double l_free  = -0.40;   // miss update  (~p 0.40)
static double l_min   = -2.0;
static double l_max   =  3.5;
static double l_occ_thresh  =  0.0;    // > => occupied (100)
static double l_free_thresh =  0.0;    // < => free (0); == handled below

// Log-odds storage. NaN marks "never observed" -> output -1 (unknown).
static std::vector<float> logodds;

static inline int idx(int gx, int gy) { return gx + gy * grid_w; }
static inline bool inGrid(int gx, int gy) {
    return (gx >= 0 && gx < grid_w && gy >= 0 && gy < grid_h);
}
static inline int worldToCellX(double wx) {
    return (int)std::floor((wx - origin_x) / resolution);
}
static inline int worldToCellY(double wy) {
    return (int)std::floor((wy - origin_y) / resolution);
}

static inline void updateCell(int gx, int gy, double delta) {
    if (!inGrid(gx, gy)) return;
    float& l = logodds[idx(gx, gy)];
    if (std::isnan(l)) l = 0.0f;
    l = (float)std::max(l_min, std::min(l_max, (double)l + delta));
}

// Bresenham from (x0,y0) to (x1,y1): apply free update to every traversed cell
// EXCLUDING the endpoint (the endpoint is handled separately as hit or free).
static void rayFree(int x0, int y0, int x1, int y1) {
    int dx = std::abs(x1 - x0);
    int dy = std::abs(y1 - y0);
    int sx = (x0 < x1) ? 1 : -1;
    int sy = (y0 < y1) ? 1 : -1;
    int err = dx - dy;

    int x = x0, y = y0;
    while (true) {
        if (x == x1 && y == y1) break;   // stop before endpoint
        updateCell(x, y, l_free);
        int e2 = 2 * err;
        if (e2 > -dy) { err -= dy; x += sx; }
        if (e2 <  dx) { err += dx; y += sy; }
    }
}

// -------------------------
// Scan callback
// -------------------------
static void scanCallback(const sensor_msgs::LaserScan::ConstPtr& scan) {
    // Sensor pose in map frame at the scan time (= ground truth via TF chain).
    tf::StampedTransform tf_ms;
    try {
        listener_ptr->lookupTransform(map_frame, scan->header.frame_id,
                                      scan->header.stamp, tf_ms);
    } catch (tf::TransformException& ex) {
        // Fall back to latest available TF if exact-time lookup fails.
        try {
            listener_ptr->lookupTransform(map_frame, scan->header.frame_id,
                                          ros::Time(0), tf_ms);
        } catch (tf::TransformException& ex2) {
            ROS_WARN_THROTTLE(1.0, "[det_map] TF %s <- %s failed: %s",
                              map_frame.c_str(), scan->header.frame_id.c_str(), ex2.what());
            return;
        }
    }

    const tf::Vector3 s_origin = tf_ms.getOrigin();
    const int s_gx = worldToCellX(s_origin.getX());
    const int s_gy = worldToCellY(s_origin.getY());

    const size_t n = scan->ranges.size();
    for (size_t i = 0; i < n; ++i) {
        const float r = scan->ranges[i];
        const float ang = scan->angle_min + (float)i * scan->angle_increment;

        bool is_hit;
        double use_r;
        if (!std::isfinite(r) || r > max_use_range) {
            // No return (or robot-masked beam set to 2*range_max): free out to max range.
            is_hit = false;
            use_r  = max_use_range;
        } else if (r < min_use_range) {
            continue;
        } else {
            is_hit = true;
            use_r  = r;
        }

        // Endpoint in sensor frame, then into map frame (keep z from sensor height; planar grid).
        const tf::Vector3 p_sensor(use_r * std::cos(ang), use_r * std::sin(ang), 0.0);
        const tf::Vector3 p_map = tf_ms * p_sensor;

        const int e_gx = worldToCellX(p_map.getX());
        const int e_gy = worldToCellY(p_map.getY());

        rayFree(s_gx, s_gy, e_gx, e_gy);
        if (is_hit) {
            updateCell(e_gx, e_gy, l_occ);
        } else {
            updateCell(e_gx, e_gy, l_free);
        }
    }
}

// -------------------------
// Publish timer
// -------------------------
static void publishMap(const ros::TimerEvent&) {
    nav_msgs::OccupancyGrid grid;
    grid.header.stamp = ros::Time::now();
    grid.header.frame_id = map_frame;
    grid.info.resolution = resolution;
    grid.info.width  = grid_w;
    grid.info.height = grid_h;
    grid.info.origin.position.x = origin_x;
    grid.info.origin.position.y = origin_y;
    grid.info.origin.position.z = 0.0;
    grid.info.origin.orientation.w = 1.0;

    grid.data.resize((size_t)grid_w * grid_h);
    for (size_t k = 0; k < logodds.size(); ++k) {
        const float l = logodds[k];
        if (std::isnan(l)) {
            grid.data[k] = -1;                    // unknown
        } else if (l > l_occ_thresh) {
            grid.data[k] = 100;                   // occupied
        } else if (l < l_free_thresh) {
            grid.data[k] = 0;                     // free
        } else {
            grid.data[k] = -1;                    // observed but indeterminate
        }
    }
    map_pub.publish(grid);
}

// -------------------------
// Main
// -------------------------
int main(int argc, char** argv) {
    ros::init(argc, argv, "deterministic_mapping");
    ros::NodeHandle nh;
    ros::NodeHandle pnh("~");

    pnh.param<std::string>("namespace", name_space, std::string("robot_1"));
    pnh.param<std::string>("map_frame", map_frame, name_space + "/map");

    pnh.param("resolution", resolution, 0.1);
    pnh.param("origin_x",   origin_x,   -20.0);
    pnh.param("origin_y",   origin_y,   -20.0);
    pnh.param("width",      grid_w,     400);
    pnh.param("height",     grid_h,     400);

    pnh.param("max_use_range", max_use_range, 15.0);
    pnh.param("min_use_range", min_use_range, 0.10);
    pnh.param("publish_period", publish_period, 0.2);

    pnh.param("l_occ",  l_occ,  0.85);
    pnh.param("l_free", l_free, -0.40);
    pnh.param("l_min",  l_min,  -2.0);
    pnh.param("l_max",  l_max,   3.5);
    pnh.param("l_occ_thresh",  l_occ_thresh,  0.0);
    pnh.param("l_free_thresh", l_free_thresh, 0.0);

    logodds.assign((size_t)grid_w * grid_h, std::numeric_limits<float>::quiet_NaN());

    ROS_INFO("[det_map] ns=%s map_frame=%s grid=%dx%d res=%.3f origin=(%.1f,%.1f) max_range=%.1f",
             name_space.c_str(), map_frame.c_str(), grid_w, grid_h, resolution,
             origin_x, origin_y, max_use_range);

    listener_ptr = new tf::TransformListener;

    // Only run the callback once the TF map_frame <- scan_frame is available.
    scan_sub_ptr = new message_filters::Subscriber<sensor_msgs::LaserScan>(nh, "filtered_scan", 10);
    scan_tf_filter_ptr = new tf::MessageFilter<sensor_msgs::LaserScan>(
        *scan_sub_ptr, *listener_ptr, map_frame, 10);
    scan_tf_filter_ptr->registerCallback(boost::bind(scanCallback, _1));

    map_pub = nh.advertise<nav_msgs::OccupancyGrid>("map", 1, /*latch=*/true);

    ros::Timer timer = nh.createTimer(ros::Duration(publish_period), publishMap);

    ros::spin();

    delete scan_tf_filter_ptr; scan_tf_filter_ptr = nullptr;
    delete scan_sub_ptr;       scan_sub_ptr = nullptr;
    delete listener_ptr;       listener_ptr = nullptr;
    return 0;
}
