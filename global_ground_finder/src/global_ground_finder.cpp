/*
 * Implementation of global map-based ground normal finder
 * Based on ground_finder.cpp by Carolin Bösch
 * Adapted for lio_sphere node, providing a global map
 */

#include "global_ground_finder.h"
#include <chrono>
#include <tf2/LinearMath/Quaternion.h>
#include <tf2/LinearMath/Matrix3x3.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.h>
#include <ros/package.h>
#include <fstream>
#include <iomanip>
#include <ctime>
#include <pcl/filters/crop_box.h>

GlobalGroundFinder::GlobalGroundFinder(ros::NodeHandle &nh, ros::NodeHandle &pnh, PlaneSegm plane_algorithm)
    : nh(nh), pnh(pnh),
      plane_algorithm_(plane_algorithm),
      map_received_(false),
      pose_received_(false),
      count_success_(0),
      count_fail_(0),
      count_valid_planes_(0),
      count_invalid_planes_(0),
      validation_time_us_(0),
      last_inlier_count_(0),
      last_local_cloud_size_(0),
      last_roll_(0.0),
      last_pitch_(0.0),
      last_search_radius_(0.0),
      last_snapshot_version_(0)
{
    // Initialize point cloud and kdtree
    global_map_.reset(new pcl::PointCloud<PointType>);
    kdtree_.reset(new pcl::KdTreeFLANN<PointType>);

    n_ = {0.0, 0.0, 1.0};

    // normal computation params
    pnh.param<bool>("quiet", quiet_, false);
    pnh.param<bool>("debug", debug_, false);
    pnh.param<bool>("enable_scoring", enable_scoring_, true);
    pnh.param<double>("sphere_radius", sphere_radius_, 0.145);       // fixed sphere radius [m]
    pnh.param<double>("extraction_radius", extraction_radius_, 1.0); // default local cloud extraction radius [m]
    pnh.param<bool>("use_adaptive_extraction_radius", use_adaptive_extraction_radius_, false);
    pnh.param<double>("extraction_height", extraction_height_, 0.5);        // height limit for local cloud extraction [m]
    pnh.param<double>("min_points_for_plane", min_points_for_plane_, 50.0); // minimum points required for plane fitting, otherwise fallback to history window
    pnh.param<double>("wall_threshold", wall_threshold_, 0.707);            // cos(45°)
    pnh.param<double>("score_threshold", score_threshold_, 0.4);            // minimum score to accept normal, otherwise fallback to history window
    pnh.param<double>("min_score_window", min_score_window_, 0.5);          // minimum score in history window to consider fallback normal
    pnh.param<double>("weight_visibility", weight_visibility_, 0.65);       // weight for visibility score in combined scoring
    pnh.param<double>("weight_inlier_ratio", weight_inlier_ratio_, 0.35);   // weight for inlier ratio score in combined scoring
    pnh.param<double>("min_inliers", min_inliers_, 50.0);                   // minimum inliers required to compute a normal and score it
    pnh.param<double>("inlier_scale", inlier_scale_, 0.5);                  // normalization scale for inlier ratio in scoring: higher = stricter threshold for inlier_score=1.0; if inlier ratio higher than inlier_scale then inlier_score=1.0
    pnh.param<int>("max_iterations_plane_detection", max_iterations_plane_detection_, 3);

    // Point distribution validation parameters (improved wall rejection)
    // TODO:adapt max components since they now use much smaller local clouds"!!
    pnh.param<bool>("enable_eigenvalue_validation", enable_eigenvalue_validation_, false);
    pnh.param<double>("eigenvalue_ratio_threshold", eigenvalue_ratio_threshold_, 0.1);    // threshold for λ3/(λ1+λ2) - smaller -> stricter -> rejects more non planar structures
    pnh.param<double>("max_eigenvector_z_component_", max_eigenvector_z_component_, 0.1); // max z-component of v1, v2 eigenvectors to ensure xy-plane spread -- smaller means stricter
    pnh.param<bool>("enable_plane_angle_validation", enable_plane_angle_validation_, true);
    pnh.param<bool>("enable_z_mean_validation", enable_z_mean_validation_, false);
    pnh.param<double>("max_z_deviation", max_z_deviation_, 0.2); // max deviation from robot Z [m]
    pnh.param<bool>("enable_convex_hull_validation", enable_convex_hull_validation_, false);
    pnh.param<double>("max_hull_distance", max_hull_distance_, 1.0); // maximum 3D distance from robot to hull center [m]

    // Smoothing params
    pnh.param<bool>("enable_normal_smoothing", enable_normal_smoothing_, true);
    pnh.param<double>("normal_smoothing_alpha", normal_smoothing_alpha_, 0.1);
    pnh.param<bool>("use_gaussian_smoothing", use_gaussian_smoothing_, false);
    pnh.param<double>("smoothing_cutoff_freq", smoothing_cutoff_freq_, 2.0);
    pnh.param<double>("update_rate", update_rate_, 20.0);
    have_smoothed_normal_ = false;

    // cropbox params (applied before kdtree is built)
    pnh.param<double>("crop_radius", crop_radius_, 2.0); // +-5m horizontal
    pnh.param<double>("crop_height", crop_height_, 1.0); // +-3m vertical

    if (use_gaussian_smoothing_)
    {
        float dt = 1.0f / static_cast<float>(update_rate_);
        double sigma = (sqrt(2.0 * log(2))) / (2.0 * M_PI * smoothing_cutoff_freq_); // nominator ensures signal gain of -3dB at cutoff freq. -> see ipynb
        size_t win_size = 6.0f * sigma / dt;
        win_size = win_size % 2 == 0 ? win_size + 1 : win_size;
        gaussian_kernel_.reset(new SmoothedGaussian3D(win_size, sigma, dt));
        ROS_INFO("[GGF] created gaussian kernel smoothing with \n window size: %ld, sigma: %.4f s, dt: %.4f s, cutoff freq: %.4f Hz, update_rate: %.4f Hz", win_size, sigma, dt, smoothing_cutoff_freq_, update_rate_);
    }

    std::string filename;
    pnh.param<std::string>("file", filename, "default");
    write2file = (filename != "default");

    if (write2file)
    {
        std::string alg_prefix;
        switch (plane_algorithm_)
        {
        case PCA:
            alg_prefix = "pca";
            break;
        case RANSAC:
            alg_prefix = "ransac";
            break;
        case RHT:
            alg_prefix = "rht";
            break;
        case RHT2:
            alg_prefix = "rht2";
            break;
        }

        std::string package_path = ros::package::getPath("global_ground_finder");
        log_file_path_ = package_path + "/data/" + alg_prefix + "/" + filename + ".csv";

        log_file_.open(log_file_path_, std::ios::out | std::ios::trunc);
        if (log_file_.is_open())
        {
            log_file_ << "timestamp,nx,ny,nz,qx,qy,qz,roll,pitch,pub_vis_score,pub_inlier_score,pub_combined_score,curr_vis_score,curr_inlier_score,curr_combined_score,inlier_count,subcloud_size,inlier_ratio,using_fallback,search_radius\n";
            log_file_.flush();
            ROS_INFO("[GGF] Logging to file: %s", log_file_path_.c_str());

            published_normals_path_ = log_file_path_;
            const std::size_t dot_pos = published_normals_path_.find_last_of('.');
            if (dot_pos != std::string::npos)
            {
                published_normals_path_.insert(dot_pos, "_published_normals");
            }
            else
            {
                published_normals_path_ += "_published_normals.csv";
            }

            published_normals_log.open(published_normals_path_, std::ios::out | std::ios::trunc);
            if (published_normals_log.is_open())
            {
                published_normals_log << "timestamp,normal_type,nx,ny,nz,px,py,pz,roll,pitch,pub_vis_score,pub_inlier_score,pub_combined_score,curr_vis_score,curr_inlier_score,curr_combined_score,inlier_count,subcloud_size,inlier_ratio,using_fallback,search_radius\n";
                published_normals_log.flush();
                ROS_INFO("[GGF] Published normals log: %s", published_normals_path_.c_str());
            }
            else
            {
                ROS_ERROR("[GGF] Failed to open published normals log: %s", published_normals_path_.c_str());
            }
        }
        else
        {
            ROS_ERROR("[GGF] Failed to open log file: %s", log_file_path_.c_str());
            write2file = false;
        }
    }
    else
    {
        ROS_INFO("[GGF] File logging disabled (use 'file' parameter to enable)");
    }

    pnh.param<std::string>("trigger_topic", trigger_topic_, "/all_pose_out"); // Estimator trigger from LIO

    pnh.param<bool>("publish_shared_map_debug", publish_shared_map_debug_, false);
    pnh.param<bool>("debug_publish", debug_publish_, false);
    pnh.param<std::string>("shared_map_debug_topic", shared_map_debug_topic_, "/global_ground_finder/shared_map_out");

    std::string cropped_map_topic;
    pnh.param<std::string>("cropped_map_debug_topic", cropped_map_topic, std::string("/global_ground_finder/cropped_map"));

    tf_listener = std::make_shared<tf2_ros::TransformListener>(tf_buffer);

    // sub_map = nh.subscribe("/map_out", 10, &GlobalGroundFinder::mapCallback, this);
    sub_trigger = nh.subscribe(trigger_topic_, 10, &GlobalGroundFinder::triggerCallback, this);
    // sub_pose = nh.subscribe("/lkf/pose", 10, &GlobalGroundFinder::poseCallback, this);

    pub_local_cloud = nh.advertise<sensor_msgs::PointCloud2>("/global_ground_finder/local_cloud", 1);
    pub_inliers = nh.advertise<sensor_msgs::PointCloud2>("/global_ground_finder/inliers", 1);
    pub_rejected_inliers = nh.advertise<sensor_msgs::PointCloud2>("/global_ground_finder/rejected_inliers", 1);
    pub_n = nh.advertise<ground_finder_msgs::ScoredNormalStamped>("/global_ground_finder/normal", 1);
    pub_n_pandar = nh.advertise<ground_finder_msgs::ScoredNormalStamped>("/global_ground_finder/normal_pandar", 1);
    pub_scored_n = nh.advertise<ground_finder_msgs::ScoredNormalStamped>("/global_ground_finder/scored_normal", 1);
    pub_smoothed_n = nh.advertise<ground_finder_msgs::ScoredNormalStamped>("/global_ground_finder/smoothed_normal", 1);
    pub_smoothed_n_pandar = nh.advertise<ground_finder_msgs::ScoredNormalStamped>("/global_ground_finder/smoothed_normal_pandar", 1);
    pub_smoothed_scored_n = nh.advertise<ground_finder_msgs::ScoredNormalStamped>("/global_ground_finder/smoothed_scored_normal", 1);
    pub_n_marker = nh.advertise<visualization_msgs::Marker>("/global_ground_finder/normal_marker", 1);
    pub_hull_center = nh.advertise<visualization_msgs::Marker>("/global_ground_finder/hull_center", 1);
    pub_shared_map_debug = nh.advertise<sensor_msgs::PointCloud2>(shared_map_debug_topic_, 1);
    pub_cropped_map_debug = nh.advertise<sensor_msgs::PointCloud2>(cropped_map_topic, 1);
    pub_scored_n_pandar = nh.advertise<ground_finder_msgs::ScoredNormalStamped>("/global_ground_finder/scored_normal_pandar", 1);
    pub_smoothed_scored_n_pandar = nh.advertise<ground_finder_msgs::ScoredNormalStamped>("/global_ground_finder/smoothed_scored_normal_pandar", 1);

    initMarker();

    ROS_INFO("[GGF] Global Ground Finder initialized");
    ROS_INFO("  [GGF] Extraction radius: %.3f m", extraction_radius_);
    ROS_INFO("  [GGF] Adaptive extraction radius: %s (sphere radius: %.3f m)",
             use_adaptive_extraction_radius_ ? "enabled" : "disabled",
             sphere_radius_);
    ROS_INFO("  [GGF] Debug traces: %s", debug_ ? "enabled" : "disabled");
    ROS_INFO("  [GGF] Extraction height: %.3f m", extraction_height_);
    ROS_INFO("  [GGF] Enable scoring: %s", enable_scoring_ ? "true" : "false");
    ROS_INFO("  [GGF] Publish shared map debug: %s on %s",
             publish_shared_map_debug_ ? "true" : "false",
             shared_map_debug_topic_.c_str());
    ROS_INFO("  [GGF] Enable smoothing: %s (%s)",
             enable_normal_smoothing_ ? "true" : "false",
             use_gaussian_smoothing_ ? "Gaussian" : "EMA");
    ROS_INFO("  [GGF] Eigenvalue validation: %s (threshold: %.4f)",
             enable_eigenvalue_validation_ ? "enabled" : "disabled",
             eigenvalue_ratio_threshold_);
    ROS_INFO("  [GGF] Plane angle validation: %s (threshold: %.1f deg)",
             enable_plane_angle_validation_ ? "enabled" : "disabled",
             std::acos(wall_threshold_) * 180.0 / M_PI);
    ROS_INFO("  [GGF] Z-mean validation: %s (max deviation: %.2f m)",
             enable_z_mean_validation_ ? "enabled" : "disabled",
             max_z_deviation_);
    ROS_INFO("  [GGF] Convex hull validation: %s (max distance: %.2f m)",
             enable_convex_hull_validation_ ? "enabled" : "disabled",
             max_hull_distance_);
}

GlobalGroundFinder::~GlobalGroundFinder()
{
    if (log_file_.is_open())
    {
        log_file_.close();
        ROS_INFO("[GGF] Closed log file: %s", log_file_path_.c_str());
    }
    if (published_normals_log.is_open())
    {
        published_normals_log.close();
        ROS_INFO("[GGF] Closed published normals log: %s", published_normals_path_.c_str());
    }
    ROS_INFO("[GGF] Global Ground Finder shutting down");
    ROS_INFO("  [GGF] Success: %d, Failures: %d", count_success_, count_fail_);
    ROS_INFO("  [GGF] Valid planes: %d, Invalid planes: %d", count_valid_planes_, count_invalid_planes_);
}

void GlobalGroundFinder::initMarker()
{
    normal_marker_.type = visualization_msgs::Marker::ARROW;
    normal_marker_.action = visualization_msgs::Marker::ADD;
    normal_marker_.pose.orientation.w = 1.0;
    normal_marker_.scale.x = 0.02;
    normal_marker_.scale.y = 0.06;
    normal_marker_.scale.z = 0.06;
    normal_marker_.color.a = 1.0;
    normal_marker_.color.r = 0.0;
    normal_marker_.color.g = 1.0;
    normal_marker_.color.b = 0.0;
    normal_marker_.header.frame_id = "map_lio";
}

// old callback which calculated normal as soon as new registered point cloud arrives but now via memory sharing of global map
/*
void GlobalGroundFinder::mapCallback(const sensor_msgs::PointCloud2ConstPtr &msg)
{
    if (!quiet_)
    {
        ROS_INFO("Received global map: %d points", msg->width * msg->height);
    }

    // Convert to PCL
    pcl::fromROSMsg(*msg, *global_map_);

    if (global_map_->points.size() < min_points_for_plane_)
    {
        ROS_WARN("Global map too small (%zu points)", global_map_->points.size());
        return;
    }

    auto start = std::chrono::high_resolution_clock::now();
    kdtree_->setInputCloud(global_map_);
    auto end = std::chrono::high_resolution_clock::now();
    auto duration = std::chrono::duration_cast<std::chrono::milliseconds>(end - start).count();

    map_received_ = true;
    map_timestamp_ = msg->header.stamp;

    if (!quiet_)
    {
        ROS_INFO("Built KdTree in %ld ms", duration);
    }

    if (pose_received_)
    {
        // always block on processing
        std::lock_guard<std::mutex> lock(processing_mutex_);
        processAtCurrentPose();
    }
}
    */

void GlobalGroundFinder::triggerCallback(const state_estimator_msgs::EstimatorConstPtr &msg)
{
    if (!msg)
    {
        return;
    }

    geometry_msgs::PoseStamped latest_pose = msg->pose;
    if (latest_pose.header.stamp.isZero())
    {
        latest_pose.header.stamp = msg->header.stamp;
    }
    if (latest_pose.header.frame_id.empty())
    {
        latest_pose.header.frame_id = msg->header.frame_id;
    }

    // Use newest pose from registered path as query pose.
    {
        std::lock_guard<std::mutex> lock(pose_mutex_);
        current_pose_ = latest_pose;
        pose_received_ = true;
    }

    if (publish_shared_map_debug_)
    {
        auto start_debug = std::chrono::high_resolution_clock::now();
        publishSharedMapDebug(latest_pose.header.stamp);
        auto end_debug = std::chrono::high_resolution_clock::now();
        auto debug_time_us = std::chrono::duration_cast<std::chrono::microseconds>(end_debug - start_debug).count();
        if (debug_time_us > 100000) // Log if > 100ms
        {
            ROS_WARN("[GGF] publishSharedMapDebug took %.3f ms", debug_time_us / 1000.0);
        }
    }

    // process on scan cadence while avoiding callback pile-up
    auto start_lock = std::chrono::high_resolution_clock::now();
    std::unique_lock<std::mutex> lock(processing_mutex_, std::try_to_lock);
    auto end_lock = std::chrono::high_resolution_clock::now();

    // ROS_INFO("owning lock: %s", lock.owns_lock() ? "true" : "false");
    if (lock.owns_lock())
    {
        processAtCurrentPose();
    }
    else
    {
        static int skip_count = 0;
        skip_count++;
        if (skip_count % 10 == 0)
        {
            ROS_WARN("[GGF] try_to_lock pose failed, skipping processAtCurrentPose (skip count: %d)", skip_count);
        }
    }
}

void GlobalGroundFinder::publishSharedMapDebug(const ros::Time &trigger_stamp)
{

    const auto handle = lio_gf_nodelet_manager::SharedIKDTree::instance().snapshot();
    if (!handle.payload_type.empty() && handle.payload_type != typeid(pcl::PointCloud<PointType>).name())
    {
        ROS_WARN_THROTTLE(1.0, "[GGF] Cannot publish shared debug map: payload type mismatch (%s)", handle.payload_type.c_str());
        return;
    }
    const auto shared_map = lio_gf_nodelet_manager::SharedIKDTree::castPayload<pcl::PointCloud<PointType>>(handle);

    if (!shared_map || shared_map->points.empty())
    {
        ROS_WARN_THROTTLE(1.0, "[GGF] Cannot publish shared debug map: snapshot is missing or empty");
        return;
    }

    sensor_msgs::PointCloud2 map_msg;
    pcl::toROSMsg(*shared_map, map_msg);
    map_msg.header.frame_id = handle.frame_id;
    // ROS_INFO("Frame: %s, publishing shared map debug with %zu points", map_msg.header.frame_id.c_str(), shared_map->points.size());
    map_msg.header.stamp = handle.stamp.isZero() ? trigger_stamp : handle.stamp;
    pub_shared_map_debug.publish(map_msg);
}

void GlobalGroundFinder::publishRejectedInliers(const pcl::PointCloud<PointType>::Ptr &rejected_cloud)
{
    if (!debug_publish_ || !rejected_cloud || rejected_cloud->points.empty())
    {
        return;
    }

    sensor_msgs::PointCloud2 rejected_msg;
    pcl::toROSMsg(*rejected_cloud, rejected_msg);
    rejected_msg.header.stamp = ros::Time::now();

    {
        std::lock_guard<std::mutex> lock(pose_mutex_);
        if (!current_pose_.header.frame_id.empty())
        {
            rejected_msg.header.frame_id = current_pose_.header.frame_id;
            if (!current_pose_.header.stamp.isZero())
            {
                rejected_msg.header.stamp = current_pose_.header.stamp;
            }
        }
        else
        {
            rejected_msg.header.frame_id = "map_lio";
        }
    }

    pub_rejected_inliers.publish(rejected_msg);
}

// cur not used and sub commented out
void GlobalGroundFinder::poseCallback(const geometry_msgs::PoseStampedConstPtr &msg)
{
    // Update current pose with protection
    {
        std::lock_guard<std::mutex> lock(pose_mutex_);
        current_pose_ = *msg; // pose arrives in pandar_frame currently but i need it in map_lio //TODO: check frames
        pose_received_ = true;
    }

    // Processing is triggered by scan callback so this callback remains lightweight.
}

geometry_msgs::PoseStamped GlobalGroundFinder::getRobotCenterPose(const geometry_msgs::PoseStamped &pose_frame)
{
    geometry_msgs::PoseStamped center_pose;
    center_pose.header = pose_frame.header;

    try
    {
        // Lookup transform that maps points from center_frame into the pose_frame's frame
        geometry_msgs::TransformStamped t = tf_buffer.lookupTransform(pose_frame.header.frame_id, "center", ros::Time(0));

        center_pose.pose.position.x = t.transform.translation.x;
        center_pose.pose.position.y = t.transform.translation.y;
        center_pose.pose.position.z = t.transform.translation.z;
        center_pose.pose.orientation = t.transform.rotation;

        return center_pose;
    }
    catch (tf2::TransformException &ex)
    {
        ROS_WARN_THROTTLE(1.0, "[GGF] Failed to lookup center_frame transform: %s. Falling back to provided pose.", ex.what());
        center_pose.pose = pose_frame.pose;
        return center_pose;
    }
}

void GlobalGroundFinder::processAtCurrentPose()
{
    auto start_total = std::chrono::high_resolution_clock::now();
    long long extraction_time_us = 0;
    long long plane_fit_time_us = 0;
    long long post_fit_time_us = 0;
    long long smoothing_time_us = 0;
    validation_time_us_ = 0;

    // Lazy-initialize CSV logging parameters and file (read ROS params once)
    if (!timing_csv_initialized_)
    {
        timing_csv_initialized_ = true;
        bool enabled = false;
        std::string path;
        if (!pnh.getParam("timing_csv_enabled", enabled))
            ros::param::param<bool>("/global_ground_finder/timing_csv_enabled", enabled, true);
        if (!pnh.getParam("timing_csv_file", path))
            ros::param::param<std::string>("/global_ground_finder/timing_csv_file", path, std::string(""));

        timing_csv_enabled_ = enabled;

        if (!path.empty() && path.front() != '/')
        {
            path = ros::package::getPath("global_ground_finder") + "/data/" + path;
        }

        timing_csv_path_ = path;

        if (timing_csv_enabled_ && !timing_csv_path_.empty())
        {
            std::string algo_name = "RANSAC";
            switch (plane_algorithm_)
            {
            case PCA:
                algo_name = "PCA";
                break;
            case RANSAC:
                algo_name = "RANSAC";
                break;
            case RHT:
                algo_name = "RHT";
                break;
            case RHT2:
                algo_name = "RHT2";
                break;
            }

            std::time_t now = std::time(nullptr);
            std::tm now_tm;
            localtime_r(&now, &now_tm);

            char timestamp[32];
            std::strftime(timestamp, sizeof(timestamp), "%Y%m%d_%H%M%S", &now_tm);

            const std::string suffix = std::string("_") + algo_name + "_" + timestamp;
            const std::size_t slash_pos = timing_csv_path_.find_last_of("/");
            const std::size_t dot_pos = timing_csv_path_.find_last_of('.');

            if (dot_pos != std::string::npos &&
                (slash_pos == std::string::npos || dot_pos > slash_pos))
            {
                timing_csv_path_.insert(dot_pos, suffix);
            }
            else
            {
                timing_csv_path_ += suffix + ".csv";
            }
        }

        if (timing_csv_enabled_ && !timing_csv_path_.empty())
        {
            std::lock_guard<std::mutex> lock(timing_csv_mutex_);
            timing_csv_file_.open(timing_csv_path_, std::ios::out | std::ios::app);
            if (timing_csv_file_.is_open())
            {
                timing_csv_file_.seekp(0, std::ios::end);
                if (timing_csv_file_.tellp() == 0)
                {
                    timing_csv_file_ << "timestamp,extraction_ms,plane_fit_ms,validation_ms,post_fit_ms,smoothing_ms,total_ms\n";
                    timing_csv_file_.flush();
                    timing_csv_header_written_ = true;
                }
                ROS_INFO("[GGF] Timing CSV logging enabled: %s", timing_csv_path_.c_str());
            }
            else
            {
                ROS_ERROR("[GGF] Failed to open timing CSV file: %s", timing_csv_path_.c_str());
                timing_csv_enabled_ = false;
            }
        }
    }

    // Copy for thread safety
    geometry_msgs::PoseStamped pose_copy;
    {
        std::lock_guard<std::mutex> lock(pose_mutex_);
        pose_copy = current_pose_;
    }

    if (debug_)
    {
        ROS_INFO("[GGF] processAtCurrentPose stamp=%.6f frame=%s pos=[%.3f %.3f %.3f]",
                 pose_copy.header.stamp.toSec(),
                 pose_copy.header.frame_id.c_str(),
                 pose_copy.pose.position.x,
                 pose_copy.pose.position.y,
                 pose_copy.pose.position.z);
    }

    const std::vector<double> fallback_normal = (count_success_ > 0) ? n_ : std::vector<double>{0.0, 0.0, 1.0};

    std::vector<double> normal = fallback_normal;
    size_t inlier_count = 0;
    pcl::PointCloud<PointType>::Ptr local_cloud(new pcl::PointCloud<PointType>);
    pcl::PointCloud<PointType>::Ptr inlier_cloud(new pcl::PointCloud<PointType>);
    bool have_plane = false;

    std::vector<double> search_radii;
    if (use_adaptive_extraction_radius_)
    {
        const double base_radius = sphere_radius_ > 0.0 ? sphere_radius_ : extraction_radius_;
        search_radii = {base_radius / 3.0, base_radius, 2.0 * base_radius};
    }
    else
    {
        search_radii = {extraction_radius_}; // non-adaptive: use configured extraction_radius (default 1.0 m)
    }

    for (size_t attempt = 0; attempt < search_radii.size(); ++attempt)
    {
        const double search_radius = search_radii[attempt];
        last_search_radius_ = search_radius;

        local_cloud->clear();
        inlier_cloud->clear();

        auto start_extract = std::chrono::high_resolution_clock::now();

        if (debug_)
        {
            ROS_INFO("[GGF] extraction attempt %zu/%zu radius=%.3f m",
                     attempt + 1,
                     search_radii.size(),
                     search_radius);
        }

        const bool extracted = extractLocalCloud(pose_copy, search_radius, local_cloud);
        auto end_extract = std::chrono::high_resolution_clock::now();
        extraction_time_us += std::chrono::duration_cast<std::chrono::microseconds>(end_extract - start_extract).count();

        if (!extracted)
        {
            if (!quiet_)
            {
                ROS_WARN("[GGF] Failed to extract local cloud with radius %.3f m", search_radius);
            }
            continue;
        }

        last_local_cloud_size_ = local_cloud->points.size();

        if (debug_)
        {
            ROS_INFO("[GGF] extracted local cloud size=%zu (min_points_for_plane=%.0f)",
                     local_cloud->points.size(), min_points_for_plane_);
        }

        std::vector<double> candidate_normal;
        auto start_plane_fit = std::chrono::high_resolution_clock::now();
        const bool plane_ok = fitGroundPlane(local_cloud, candidate_normal, inlier_count, inlier_cloud);
        auto end_plane_fit = std::chrono::high_resolution_clock::now();
        plane_fit_time_us += std::chrono::duration_cast<std::chrono::microseconds>(end_plane_fit - start_plane_fit).count();

        if (!plane_ok)
        {
            if (!quiet_)
            {
                ROS_WARN("[GGF] Failed to fit ground plane with radius %.3f m", search_radius);
            }
            continue;
        }

        normal = candidate_normal;
        have_plane = true;
        if (debug_)
        {
            ROS_INFO("[GGF] plane fit success radius=%.3f m normal=[%.4f %.4f %.4f] inliers=%zu",
                     search_radius, normal[0], normal[1], normal[2], inlier_count);
        }
        break;
    }

    auto start_post_fit = std::chrono::high_resolution_clock::now();

    if (!have_plane)
    {
        count_fail_++;
        last_inlier_count_ = 0;

        if (!quiet_)
        {
            ROS_WARN("[GGF] All extraction/plane-fit attempts failed. Publishing fallback normal [%.1f, %.1f, %.1f]",
                     normal[0], normal[1], normal[2]);
        }
        if (debug_)
        {
            ROS_INFO("[GGF] fallback source=%s fail_count=%d",
                     (count_success_ > 0) ? "last_valid_normal" : "startup_default_down",
                     count_fail_);
        }
    }
    else
    {
        last_inlier_count_ = inlier_count;

        sensor_msgs::PointCloud2 local_msg;
        pcl::toROSMsg(*local_cloud, local_msg);
        local_msg.header.stamp = pose_copy.header.stamp;
        local_msg.header.frame_id = pose_copy.header.frame_id;
        pub_local_cloud.publish(local_msg);

        sensor_msgs::PointCloud2 inliers_msg;
        pcl::toROSMsg(*inlier_cloud, inliers_msg);
        inliers_msg.header.stamp = pose_copy.header.stamp;
        inliers_msg.header.frame_id = pose_copy.header.frame_id;
        pub_inliers.publish(inliers_msg);
    }

    double vis_score = 1.0;
    double inlier_score = 1.0;
    double combined_score = 1.0;

    if (enable_scoring_ && have_plane)
    {
        auto scores = compute_scores(pose_copy, inlier_count, local_cloud->points.size());
        vis_score = scores.first;
        inlier_score = scores.second;
        combined_score = combine_scores(vis_score, inlier_score);
        if (debug_)
        {
            ROS_INFO("[GGF] scores vis=%.4f inlier=%.4f combined=%.4f (score_threshold=%.4f)",
                     vis_score, inlier_score, combined_score, score_threshold_);
        }
    }
    else if (!have_plane)
    {
        vis_score = 0.0;
        inlier_score = 0.0;
        combined_score = 0.0;
    }

    auto end_post_fit = std::chrono::high_resolution_clock::now();
    post_fit_time_us += std::chrono::duration_cast<std::chrono::microseconds>(end_post_fit - start_post_fit).count();

    ground_finder_msgs::ScoredNormalStamped scored_msg;
    scored_msg.header = pose_copy.header; // use pose timestamp for scored normal
    scored_msg.normal.x = normal[0];
    scored_msg.normal.y = normal[1];
    scored_msg.normal.z = normal[2];
    scored_msg.visibility_score = vis_score;
    scored_msg.inlier_score = inlier_score;
    scored_msg.combined_score = combined_score;

    // Add to sliding window
    if (enable_scoring_ && have_plane)
    {
        scored_window_.push_back(scored_msg);
        if (scored_window_.size() > MAX_WINDOW_SIZE)
        {
            scored_window_.pop_front();
        }
    }

    // Check for fallback
    bool using_fallback = false;
    if (enable_scoring_ && have_plane && combined_score < score_threshold_)
    {
        ground_finder_msgs::ScoredNormalStamped fallback_msg;
        std::vector<double> fallback_normal;

        if (find_fallback_normal(combined_score, fallback_normal, fallback_msg))
        {
            normal = fallback_normal;
            scored_msg = fallback_msg;
            using_fallback = true;
            if (!quiet_)
            {
                ROS_WARN("[GGF] Using fallback normal (score: %.3f)", fallback_msg.combined_score);
            }
            if (debug_)
            {
                ROS_INFO("[GGF] score-based fallback applied normal=[%.4f %.4f %.4f]",
                         normal[0], normal[1], normal[2]);
            }
        }
        else
        {
            if (!quiet_)
            {
                ROS_WARN("[GGF] No suitable fallback found");
            }
            if (debug_)
            {
                ROS_INFO("[GGF] score-based fallback unavailable, keeping current normal");
            }
        }
    }

    auto log_published_normal = [&](const char *normal_type,
                                    const geometry_msgs::Vector3Stamped &normal_msg,
                                    double pub_vis_score,
                                    double pub_inlier_score,
                                    double pub_combined_score,
                                    double curr_vis,
                                    double curr_inlier,
                                    double curr_combined)
    {
        if (!published_normals_log.is_open())
        {
            return;
        }

        const double inlier_ratio = (local_cloud->points.size() > 0)
                                        ? static_cast<double>(inlier_count) / static_cast<double>(local_cloud->points.size())
                                        : 0.0;

        published_normals_log << std::fixed << std::setprecision(9) << pose_copy.header.stamp.toSec() << ","
                              << normal_type << ","
                              << std::setprecision(6) << normal_msg.vector.x << ","
                              << normal_msg.vector.y << ","
                              << normal_msg.vector.z << ","
                      << pose_copy.pose.position.x << ","
                      << pose_copy.pose.position.y << ","
                      << pose_copy.pose.position.z << ","
                              << last_roll_ * 180.0 / M_PI << ","
                              << last_pitch_ * 180.0 / M_PI << ","
                              << std::setprecision(4) << pub_vis_score << ","
                              << pub_inlier_score << ","
                              << pub_combined_score << ","
                              << curr_vis << ","
                              << curr_inlier << ","
                              << curr_combined << ","
                              << inlier_count << ","
                              << local_cloud->points.size() << ","
                              << std::setprecision(6) << inlier_ratio << ","
                              << (using_fallback ? 1 : 0) << ","
                              << last_search_radius_ << "\n";
        published_normals_log.flush();
    };

    if (write2file)
    {
        log_results(pose_copy.header.stamp,
                    normal,
                    pose_copy.pose,
                    scored_msg.visibility_score,
                    scored_msg.inlier_score,
                    scored_msg.combined_score,
                    vis_score,
                    inlier_score,
                    combined_score,
                    inlier_count,
                    local_cloud->points.size(),
                    using_fallback);
    }

    // Publish stuff
    geometry_msgs::Vector3Stamped n_msg;
    n_msg.header = pose_copy.header;
    n_msg.vector.x = normal[0];
    n_msg.vector.y = normal[1];
    n_msg.vector.z = normal[2];

    ground_finder_msgs::ScoredNormalStamped raw_normal_as_gf_msg;
    raw_normal_as_gf_msg.header = n_msg.header;
    raw_normal_as_gf_msg.normal.x = n_msg.vector.x;
    raw_normal_as_gf_msg.normal.y = n_msg.vector.y;
    raw_normal_as_gf_msg.normal.z = n_msg.vector.z;

    pub_n.publish(raw_normal_as_gf_msg);
    log_published_normal("raw", n_msg, vis_score, inlier_score, combined_score, vis_score, inlier_score, combined_score);

    // --- raw normal in pandar_frame ---
    ground_finder_msgs::ScoredNormalStamped raw_normal_as_gf_msg_pandar;
    raw_normal_as_gf_msg_pandar.header.stamp = raw_normal_as_gf_msg.header.stamp;
    raw_normal_as_gf_msg_pandar.header.frame_id = "pandar_frame";

    try
    {
        geometry_msgs::TransformStamped t_map_lio_to_pandar_raw =
            tf_buffer.lookupTransform("pandar_frame", n_msg.header.frame_id, ros::Time(0));

        geometry_msgs::Vector3Stamped normal_pandar_raw;
        tf2::doTransform(n_msg, normal_pandar_raw, t_map_lio_to_pandar_raw); // n_msg is in map_lio frame
        raw_normal_as_gf_msg_pandar.normal = normal_pandar_raw.vector;
    }
    catch (tf2::TransformException &ex)
    {
        ROS_WARN("[GGF] Transforming raw normal to pandar_frame failed: %s", ex.what());
        raw_normal_as_gf_msg_pandar.normal.x = n_[0];
        raw_normal_as_gf_msg_pandar.normal.y = n_[1];
        raw_normal_as_gf_msg_pandar.normal.z = n_[2];
    }

    pub_n_pandar.publish(raw_normal_as_gf_msg_pandar);

    pub_scored_n.publish(scored_msg);
    geometry_msgs::Vector3Stamped scored_n_msg;
    scored_n_msg.header = scored_msg.header;
    scored_n_msg.vector = scored_msg.normal;
    log_published_normal("scored", scored_n_msg, scored_msg.visibility_score, scored_msg.inlier_score, scored_msg.combined_score, vis_score, inlier_score, combined_score);


    ground_finder_msgs::ScoredNormalStamped scored_msg_pandar;
    scored_msg_pandar.header.stamp = scored_msg.header.stamp;
    scored_msg_pandar.header.frame_id = "pandar_frame";
    scored_msg_pandar.visibility_score = scored_msg.visibility_score;
    scored_msg_pandar.inlier_score = scored_msg.inlier_score;
    scored_msg_pandar.combined_score = scored_msg.combined_score;

    geometry_msgs::TransformStamped t_map_lio_to_pandar;
    try
    {
        t_map_lio_to_pandar = tf_buffer.lookupTransform("pandar_frame", scored_msg.header.frame_id, ros::Time(0));
        geometry_msgs::Vector3Stamped normal_map_lio;
        normal_map_lio.header = scored_msg.header;
        normal_map_lio.vector = scored_msg.normal;

        geometry_msgs::Vector3Stamped normal_pandar;
        tf2::doTransform(normal_map_lio, normal_pandar, t_map_lio_to_pandar);
        scored_msg_pandar.normal = normal_pandar.vector; // now holds scored normal in pandar frame
    }
    catch (tf2::TransformException &ex)
    {
        ROS_WARN("[GGF] Transforming scored normal to pandar_frame failed: %s", ex.what());

        // Use n from algos as fallback if transform fails -> skip scoring and sliding_window fallback
        scored_msg_pandar.normal.x = n_[0];
        scored_msg_pandar.normal.y = n_[1];
        scored_msg_pandar.normal.z = n_[2];
    }

    pub_scored_n_pandar.publish(scored_msg_pandar);

    auto start_smoothing = std::chrono::high_resolution_clock::now();

    if (enable_normal_smoothing_)
    {
        // Smooth raw normal
        geometry_msgs::Vector3Stamped smoothed_raw_n;
        if (use_gaussian_smoothing_)
        {
            smoothed_raw_n = gaussian_smoothing(n_msg);
        }
        else
        {
            smoothed_raw_n = ema_smoothing(n_msg);
        }
        smoothed_raw_n.header.stamp = n_msg.header.stamp;
        smoothed_raw_n.header.frame_id = n_msg.header.frame_id;

        ground_finder_msgs::ScoredNormalStamped smoothed_raw_n_gf;
        smoothed_raw_n_gf.header = smoothed_raw_n.header;
        smoothed_raw_n_gf.normal.x = smoothed_raw_n.vector.x;
        smoothed_raw_n_gf.normal.y = smoothed_raw_n.vector.y;
        smoothed_raw_n_gf.normal.z = smoothed_raw_n.vector.z;

        pub_smoothed_n.publish(smoothed_raw_n_gf);
        log_published_normal("smoothed_raw", smoothed_raw_n, vis_score, inlier_score, combined_score, vis_score, inlier_score, combined_score);


        // --- smoothed raw normal in pandar_frame ---
        ground_finder_msgs::ScoredNormalStamped smoothed_raw_n_gf_pandar;
        smoothed_raw_n_gf_pandar.header.stamp = smoothed_raw_n.header.stamp;
        smoothed_raw_n_gf_pandar.header.frame_id = "pandar_frame";
        // scores left at default (0.0)
            
        try
        {
            geometry_msgs::TransformStamped t_map_lio_to_pandar_smoothed_raw =
                tf_buffer.lookupTransform("pandar_frame", smoothed_raw_n.header.frame_id, ros::Time(0));
        
            geometry_msgs::Vector3Stamped transformed_smoothed_raw;
            tf2::doTransform(smoothed_raw_n, transformed_smoothed_raw, t_map_lio_to_pandar_smoothed_raw);
            smoothed_raw_n_gf_pandar.normal = transformed_smoothed_raw.vector;
        }
        catch (tf2::TransformException &ex)
        {
            ROS_WARN("[GGF] Transforming smoothed raw normal to pandar_frame failed: %s", ex.what());
            smoothed_raw_n_gf_pandar.normal.x = n_[0];
            smoothed_raw_n_gf_pandar.normal.y = n_[1];
            smoothed_raw_n_gf_pandar.normal.z = n_[2];
        }
        
        pub_smoothed_n_pandar.publish(smoothed_raw_n_gf_pandar);


        // Smoothed scored normal
        geometry_msgs::Vector3Stamped scored_n_stamped;
        scored_n_stamped.header = scored_msg.header;
        scored_n_stamped.vector = scored_msg.normal;

        // overwrite scored_n_stamped with smoothed values
        if (use_gaussian_smoothing_ == false)
        {
            scored_n_stamped = ema_smoothing(scored_n_stamped);
        }
        else
        {
            scored_n_stamped = gaussian_smoothing(scored_n_stamped);
        }

        // Wrap smoothed Vector3Stamped into ScoredNormalStamped Msg for publishing
        ground_finder_msgs::ScoredNormalStamped smoothed_scored_msg;
        smoothed_scored_msg.header = scored_n_stamped.header;
        smoothed_scored_msg.normal = scored_n_stamped.vector;
        smoothed_scored_msg.visibility_score = scored_msg.visibility_score;
        smoothed_scored_msg.inlier_score = scored_msg.inlier_score;
        smoothed_scored_msg.combined_score = scored_msg.combined_score;
        smoothed_scored_msg.header.stamp = scored_msg.header.stamp;
        smoothed_scored_msg.header.frame_id = scored_msg.header.frame_id;

        pub_smoothed_scored_n.publish(smoothed_scored_msg);
        log_published_normal("smoothed_scored", scored_n_stamped, smoothed_scored_msg.visibility_score, smoothed_scored_msg.inlier_score, smoothed_scored_msg.combined_score, vis_score, inlier_score, combined_score);

        // Transform and publish smoothed & scored normal in local pandar_frame
        ground_finder_msgs::ScoredNormalStamped smoothed_scored_msg_pandar;
        smoothed_scored_msg_pandar.header.stamp = smoothed_scored_msg.header.stamp;
        smoothed_scored_msg_pandar.header.frame_id = "pandar_frame";
        smoothed_scored_msg_pandar.visibility_score = smoothed_scored_msg.visibility_score;
        smoothed_scored_msg_pandar.inlier_score = smoothed_scored_msg.inlier_score;
        smoothed_scored_msg_pandar.combined_score = smoothed_scored_msg.combined_score;

        geometry_msgs::TransformStamped t_map_lio_to_pandar;
        try
        {
            t_map_lio_to_pandar = tf_buffer.lookupTransform("pandar_frame", smoothed_scored_msg.header.frame_id, ros::Time(0));
            geometry_msgs::Vector3Stamped normal_map_lio;
            normal_map_lio.header = smoothed_scored_msg.header;
            normal_map_lio.vector = smoothed_scored_msg.normal;

            geometry_msgs::Vector3Stamped normal_pandar;
            tf2::doTransform(normal_map_lio, normal_pandar, t_map_lio_to_pandar);
            smoothed_scored_msg_pandar.normal = normal_pandar.vector; // now holds smoothed & scored normal in pandar frame
        }
        catch (tf2::TransformException &ex)
        {
            ROS_WARN("[GGF] Failed to transform smoothed scored normal to pandar_frame: %s", ex.what());
            // Use n from algos as fallback if transform fails -> skip scoring and sliding_window fallback
            smoothed_scored_msg_pandar.normal.x = n_[0];
            smoothed_scored_msg_pandar.normal.y = n_[1];
            smoothed_scored_msg_pandar.normal.z = n_[2];
        }
        pub_smoothed_scored_n_pandar.publish(smoothed_scored_msg_pandar);
    }

    auto end_smoothing = std::chrono::high_resolution_clock::now();
    smoothing_time_us += std::chrono::duration_cast<std::chrono::microseconds>(end_smoothing - start_smoothing).count();

    publish_normal_marker(normal, pose_copy.header.stamp);

    // internal state uodating
    if (have_plane)
    {
        n_ = normal;
        count_success_++;
    }

    auto end_total = std::chrono::high_resolution_clock::now();
    auto total_time_us = std::chrono::duration_cast<std::chrono::microseconds>(end_total - start_total).count();

    auto start_publish = std::chrono::high_resolution_clock::now();

    if (!quiet_)
    {
        ROS_INFO("[GGF] Ground normal timing total=%.3f ms extraction=%.3f ms plane_fit=%.3f ms validation=%.3f ms post_fit=%.2f ms smoothing=%.2f ms",
                 total_time_us / 1000.0,
                 extraction_time_us / 1000.0,
                 plane_fit_time_us / 1000.0,
                 validation_time_us_ / 1000.0,
                 post_fit_time_us / 1000.0,
                 smoothing_time_us / 1000.0);
        ROS_INFO("[GGF] Ground normal result: [%.3f, %.3f, %.3f], inliers: %zu/%zu",
                 normal[0], normal[1], normal[2], inlier_count, local_cloud->points.size());
    }

    auto end_publish = std::chrono::high_resolution_clock::now();
    auto publish_time_us = std::chrono::duration_cast<std::chrono::microseconds>(end_publish - start_publish).count();

    // Append CSV row if enabled
    auto start_csv = std::chrono::high_resolution_clock::now();
    if (timing_csv_enabled_)
    {
        std::lock_guard<std::mutex> lock(timing_csv_mutex_);
        if (timing_csv_file_.is_open())
        {
            double total_ms = static_cast<double>(total_time_us) / 1000.0;
            double ts;
            if (!pose_copy.header.stamp.isZero())
                ts = pose_copy.header.stamp.toSec();
            else
                ts = ros::Time::now().toSec();

            timing_csv_file_ << std::fixed << std::setprecision(4) << ts << ","
                             << (extraction_time_us / 1000.0) << ","
                             << (plane_fit_time_us / 1000.0) << ","
                             << (validation_time_us_ / 1000.0) << ","
                             << (post_fit_time_us / 1000.0) << ","
                             << (smoothing_time_us / 1000.0) << ","
                             << total_ms << "\n";
            timing_csv_file_.flush();
        }
    }
    auto end_csv = std::chrono::high_resolution_clock::now();
    auto csv_time_us = std::chrono::duration_cast<std::chrono::microseconds>(end_csv - start_csv).count();

    if (!quiet_)
    {
        ROS_INFO("[GGF] Post-processing timing: logging=%.3f ms csv=%.3f ms",
                 publish_time_us / 1000.0,
                 csv_time_us / 1000.0);
    }
}

/*  ------------------------------------------
    Functions called in processAtCurrentPose()
    ------------------------------------------
*/
bool GlobalGroundFinder::extractLocalCloud(const geometry_msgs::PoseStamped &pose,
                                           double search_radius,
                                           pcl::PointCloud<PointType>::Ptr &local_cloud)
{
    PointType query_point; // TOOD:check in which frame i am
    query_point.x = pose.pose.position.x;
    query_point.y = pose.pose.position.y;
    query_point.z = pose.pose.position.z;

    // ROS_INFO("Extracting local cloud around query point: [%.2f, %.2f, %.2f]", query_point.x, query_point.y, query_point.z);

    // Access immutable shared map snapshot and refresh local KdTree
    const auto handle = lio_gf_nodelet_manager::SharedIKDTree::instance().snapshot();
    if (!handle.payload_type.empty() && handle.payload_type != typeid(pcl::PointCloud<PointType>).name())
    {
        // ROS_WARN_THROTTLE(0.5, "Shared snapshot payload type mismatch (%s)", handle.payload_type.c_str());
        return false;
    }
    const auto shared_map = lio_gf_nodelet_manager::SharedIKDTree::castPayload<pcl::PointCloud<PointType>>(handle);
    if (shared_map && !shared_map->points.empty())
    {
        if (handle.version != last_snapshot_version_)
        {
            if (handle.point_count != 0 && handle.point_count != shared_map->points.size())
            {
                ROS_WARN("[GGF] SNAPCHK GGF metadata mismatch: handle.point_count=%lu shared_map_size=%zu",
                         static_cast<unsigned long>(handle.point_count),
                         shared_map->points.size());
            }

            // CropBox um aktuelle Pose — nur relevante Region in den KD-Tree laden
            const float cx = static_cast<float>(pose.pose.position.x);
            const float cy = static_cast<float>(pose.pose.position.y);
            const float cz = static_cast<float>(pose.pose.position.z);

            pcl::CropBox<PointType> crop;
            crop.setInputCloud(boost::shared_ptr<const pcl::PointCloud<PointType>>(shared_map.get(), [](const pcl::PointCloud<PointType> *) {})); // no op delete at the end (Does nothing but avoids error)
            crop.setMin(Eigen::Vector4f(cx - crop_radius_, cy - crop_radius_, cz - crop_height_, 1.0f));
            crop.setMax(Eigen::Vector4f(cx + crop_radius_, cy + crop_radius_, cz + crop_height_, 1.0f));
            crop.filter(*global_map_);

            global_map_->width = global_map_->points.size();
            global_map_->height = 1;
            global_map_->is_dense = true;
            kdtree_->setInputCloud(global_map_);
            map_received_ = true;
            map_timestamp_ = handle.stamp;
            last_snapshot_version_ = handle.version;

            if (publish_shared_map_debug_)
            {
                sensor_msgs::PointCloud2 cropped_msg;
                pcl::toROSMsg(*global_map_, cropped_msg);
                cropped_msg.header.frame_id = handle.frame_id;
                cropped_msg.header.stamp = handle.stamp.isZero() ? pose.header.stamp : handle.stamp;
                pub_cropped_map_debug.publish(cropped_msg);
            }

            if (debug_)
            {
                ROS_INFO("[GGF] CropBox rebuild: %zu/%lu points (crop_radius=%.1f m, version=%lu)",
                         global_map_->points.size(),
                         static_cast<unsigned long>(handle.point_count),
                         crop_radius_,
                         static_cast<unsigned long>(handle.version));
            }
        }
    }

    // Search in radius around current pose from local KdTree
    std::vector<int> indices;
    std::vector<float> distances;

    if (map_received_ && kdtree_->radiusSearch(query_point, search_radius, indices, distances) > 0)
    {
        if (debug_)
        {
            ROS_INFO("[GGF] radiusSearch hit_count=%zu radius=%.3f m", indices.size(), search_radius);
        }
        if (!pose.header.frame_id.empty())
        {
            const auto handle_check = lio_gf_nodelet_manager::SharedIKDTree::instance().snapshot();
            if (!handle_check.frame_id.empty() && handle_check.frame_id != pose.header.frame_id)
            {
                ROS_WARN_THROTTLE(1.0,
                                  "[GGF] Frame mismatch: pose frame=%s, map frame=%s. Local cloud may be inconsistent.",
                                  pose.header.frame_id.c_str(),
                                  handle_check.frame_id.c_str());
            }
        }

        local_cloud->points.reserve(indices.size());
        for (size_t i = 0; i < indices.size(); ++i)
        {
            const auto &pt = global_map_->points[indices[i]];
            if (!pcl::isFinite(pt)) // drop invalid pts
            {
                continue;
            }
            const double height_diff = std::abs(pt.z - query_point.z); // vertical dist to curr pose's z component
            if (height_diff <= extraction_height_)                     // only keep the points within +- 0.5m vertically
            {
                local_cloud->points.push_back(pt); // add to local cloud if within height threshold
            }
        }

        local_cloud->width = local_cloud->points.size();
        local_cloud->height = 1;
        local_cloud->is_dense = true;
        if (local_cloud->points.size() < min_points_for_plane_)
        {
            if (debug_)
            {
                ROS_WARN("[GGF] Failed to extract local cloud with radius %.3f m: only %zu points after height filter, need at least %.0f",
                         search_radius,
                         local_cloud->points.size(),
                         min_points_for_plane_);
            }
            return false;
        }
        return true;
    }

    // Fallback: use latest /map_out cloud when shared tree is not available.
    if (!map_received_ || global_map_->points.size() == 0)
    {
        if (debug_)
        {
            ROS_WARN("[GGF] Failed to extract local cloud with radius %.3f m: no global map available", search_radius);
        }
        return false;
    }

    if (kdtree_->radiusSearch(query_point, search_radius, indices, distances) == 0)
    {
        if (debug_)
        {
            ROS_WARN("[GGF] Failed to extract local cloud with radius %.3f m: radius search returned no points", search_radius);
        }
        return false;
    }

    // Filter by height relative to curr z
    local_cloud->points.reserve(indices.size());
    for (size_t i = 0; i < indices.size(); ++i)
    {
        const auto &pt = global_map_->points[indices[i]];
        if (!pcl::isFinite(pt)) // drop invalid pts
        {
            continue;
        }
        double height_diff = std::abs(pt.z - query_point.z); // vertical dist to curr pose's z component

        if (height_diff <= extraction_height_) // only keep the points within +- 0.5m vertically
        {
            local_cloud->points.push_back(pt);
        }
    }

    local_cloud->width = local_cloud->points.size();
    local_cloud->height = 1; // tells pcl it's "unorganized" so no rows/column structure like camera data
    local_cloud->is_dense = true;

    if (local_cloud->points.size() < min_points_for_plane_)
    {
        if (debug_)
        {
            ROS_WARN("[GGF] Failed to extract local cloud with radius %.3f m: only %zu points after height filter, need at least %.0f",
                     search_radius,
                     local_cloud->points.size(),
                     min_points_for_plane_);
        }
        return false;
    }

    return true;
}

bool GlobalGroundFinder::fitGroundPlane(const pcl::PointCloud<PointType>::Ptr &local_cloud,
                                        std::vector<double> &normal,
                                        size_t &inlier_count,
                                        pcl::PointCloud<PointType>::Ptr &inlier_cloud)
{
    if (!local_cloud || local_cloud->points.size() < 3)
    {
        if (!quiet_)
        {
            ROS_ERROR("[GGF] Invalid cloud for plane fitting: nullptr=%s, size=%zu",
                      !local_cloud ? "true" : "false",
                      local_cloud ? local_cloud->points.size() : 0);
        }
        return false;
    }

    bool success = false;
    normal.clear();
    normal.resize(3, 0.0);
    if (!inlier_cloud)
    {
        inlier_cloud.reset(new pcl::PointCloud<PointType>);
    }
    inlier_cloud->clear();

    switch (plane_algorithm_)
    {
    case PCA:
        success = fitPlanePCA(local_cloud, normal, inlier_cloud);
        inlier_count = local_cloud->points.size(); // (PCA uses all points)
        break;
    case RANSAC:
        success = fitPlaneRANSAC(local_cloud, normal, inlier_count, inlier_cloud);
        break;
    case RHT:
        success = fitPlaneRHT(local_cloud, normal, inlier_count, inlier_cloud);
        break;
    case RHT2:
        success = fitPlaneRHT2(local_cloud, normal, inlier_count, inlier_cloud);
        break;
    }

    if (!success)
    {
        if (!quiet_)
        {
            ROS_WARN("[GGF] Plane fitting failed with algorithm=%d", plane_algorithm_);
        }
        return false;
    }

    // Validate normal is not NaN or zero
    if (normal.size() != 3 ||
        std::isnan(normal[0]) || std::isnan(normal[1]) || std::isnan(normal[2]) ||
        (std::abs(normal[0]) < 1e-9 && std::abs(normal[1]) < 1e-9 && std::abs(normal[2]) < 1e-9))
    {
        ROS_ERROR("[GGF] Invalid normal computed: [%.6f, %.6f, %.6f]", normal[0], normal[1], normal[2]);
        return false;
    }

    return true;
}

bool GlobalGroundFinder::fitPlanePCA(const pcl::PointCloud<PointType>::Ptr &cloud,
                                     std::vector<double> &normal,
                                     pcl::PointCloud<PointType>::Ptr &inlier_cloud)
{
    if (!cloud || cloud->points.size() < 3)
    {
        ROS_ERROR("[GGF] PCA: Invalid cloud: nullptr=%s, size=%zu",
                  !cloud ? "true" : "false",
                  cloud ? cloud->points.size() : 0);
        return false;
    }

    try
    {
        pcl::PCA<PointType> pca;
        pca.setInputCloud(cloud);
        Eigen::Matrix3f eigen_vecs = pca.getEigenVectors();
        Eigen::Vector3f eigen_vals = pca.getEigenValues();

        // Validate eigen vectors are valid (not NaN, not infinite)
        for (int i = 0; i < 3; ++i)
        {
            for (int j = 0; j < 3; ++j)
            {
                if (std::isnan(eigen_vecs(i, j)) || std::isinf(eigen_vecs(i, j)))
                {
                    ROS_ERROR("[GGF] PCA: Invalid eigen vector at [%d,%d]: %f", i, j, eigen_vecs(i, j));
                    return false;
                }
            }
        }

        // Normal is smallest eigenvector (3rd column)
        normal.clear();
        normal.resize(3);
        normal[0] = eigen_vecs(0, 2);
        normal[1] = eigen_vecs(1, 2);
        normal[2] = eigen_vecs(2, 2);

        if (!inlier_cloud)
        {
            inlier_cloud.reset(new pcl::PointCloud<PointType>);
        }
        *inlier_cloud = *cloud;

        // ROS_DEBUG("[GGF] PCA: Computed normal [%.6f, %.6f, %.6f]", normal[0], normal[1], normal[2]);

        // Validate ground plane (not wall / ceiling, good point distribution, reasonable Z values)
        return validateGroundNormal(normal, inlier_cloud, current_pose_.pose.position.z,
                                    eigen_vals(0), eigen_vals(1), eigen_vals(2),
                                    eigen_vecs(2, 0), eigen_vecs(2, 1));
    }
    catch (const std::exception &e)
    {
        ROS_ERROR("[GGF] PCA failed with exception: %s", e.what());
        return false;
    }
    catch (...)
    {
        ROS_ERROR("[GGF] PCA failed with unknown exception");
        return false;
    }
}

bool GlobalGroundFinder::fitPlaneRANSAC(const pcl::PointCloud<PointType>::Ptr &cloud,
                                        std::vector<double> &normal,
                                        size_t &inlier_count,
                                        pcl::PointCloud<PointType>::Ptr &inlier_cloud)
{
    if (cloud->points.size() < 3)
    {
        return false;
    }

    pcl::PointCloud<PointType>::Ptr cloud_work(new pcl::PointCloud<PointType>(*cloud));

    for (int iter = 0; iter < max_iterations_plane_detection_; ++iter)
    {
        try
        {
            const size_t input_size = cloud_work->points.size();
            const auto iter_start = std::chrono::high_resolution_clock::now();

            // RANSAC
            pcl::SampleConsensusModelPlane<PointType>::Ptr model(
                new pcl::SampleConsensusModelPlane<PointType>(cloud_work));
            pcl::RandomSampleConsensus<PointType> ransac(model);
            ransac.setDistanceThreshold(0.02); // cm threshold
            // ransac.setMaxIterations(500); // TODO
            const auto start_compute = std::chrono::high_resolution_clock::now();
            ransac.computeModel();
            const auto end_compute = std::chrono::high_resolution_clock::now();

            std::vector<int> inliers;
            ransac.getInliers(inliers);
            const auto end_get_inliers = std::chrono::high_resolution_clock::now();

            if (inliers.size() < 3)
            {
                if (debug_)
                {
                    const double compute_ms = std::chrono::duration_cast<std::chrono::microseconds>(end_compute - start_compute).count() / 1000.0;
                    const double get_inliers_ms = std::chrono::duration_cast<std::chrono::microseconds>(end_get_inliers - end_compute).count() / 1000.0;
                    const double total_ms = std::chrono::duration_cast<std::chrono::microseconds>(end_get_inliers - iter_start).count() / 1000.0;
                    ROS_INFO("[GGF] RANSAC iter=%d size=%zu compute=%.3f ms get_inliers=%.3f ms total=%.3f ms (insufficient inliers=%zu)",
                             iter,
                             input_size,
                             compute_ms,
                             get_inliers_ms,
                             total_ms,
                             inliers.size());
                }
                return false;
            }

            // Use PCA on inliers for more stable normal
            pcl::PointIndices::Ptr inlier_indices(new pcl::PointIndices);
            inlier_indices->indices = inliers;

            pcl::PCA<PointType> pca;
            const auto start_pca = std::chrono::high_resolution_clock::now();
            pca.setInputCloud(cloud_work);
            pca.setIndices(inlier_indices);
            Eigen::Matrix3f eigen_vecs = pca.getEigenVectors(); // e.g. eigen_vecs(2,0) (row 2, col 0 - z component of v1)
            Eigen::Vector3f eigen_vals = pca.getEigenValues();  // eigen_vals(0) (largest), eigen_vals(1), eigen_vals(2) (smallest)
            const auto end_pca = std::chrono::high_resolution_clock::now();

            normal.resize(3);
            normal[0] = eigen_vecs(0, 2);
            normal[1] = eigen_vecs(1, 2);
            normal[2] = eigen_vecs(2, 2);

            inlier_count = inliers.size();

            if (!inlier_cloud)
            {
                inlier_cloud.reset(new pcl::PointCloud<PointType>);
            }
            inlier_cloud->clear();
            inlier_cloud->points.reserve(inliers.size());
            for (const int idx : inliers)
            {
                if (idx >= 0 && static_cast<size_t>(idx) < cloud_work->points.size())
                {
                    inlier_cloud->points.push_back(cloud_work->points[idx]);
                }
            }
            inlier_cloud->width = inlier_cloud->points.size();
            inlier_cloud->height = 1;
            inlier_cloud->is_dense = true;
            const auto end_copy = std::chrono::high_resolution_clock::now();

            // Check if it's ground
            bool is_last = (iter == max_iterations_plane_detection_ - 1);
            std::vector<double> test_normal = normal;
            const auto start_validate = std::chrono::high_resolution_clock::now();
            const bool valid_ground = validateGroundNormal(test_normal, inlier_cloud, current_pose_.pose.position.z,
                                                           eigen_vals(0), eigen_vals(1), eigen_vals(2),
                                                           eigen_vecs(2, 0), eigen_vecs(2, 1)); // pass z component of 1st and 2nd eigenvectors to check if planes point distribution is majorly in xy plane
            const auto end_validate = std::chrono::high_resolution_clock::now();
            if (valid_ground)
            {
                normal = test_normal;
                if (debug_)
                {
                    const double compute_ms = std::chrono::duration_cast<std::chrono::microseconds>(end_compute - start_compute).count() / 1000.0;
                    const double pca_ms = std::chrono::duration_cast<std::chrono::microseconds>(end_pca - start_pca).count() / 1000.0;
                    const double copy_ms = std::chrono::duration_cast<std::chrono::microseconds>(end_copy - end_pca).count() / 1000.0;
                    const double validate_ms = std::chrono::duration_cast<std::chrono::microseconds>(end_validate - start_validate).count() / 1000.0;
                    const double total_ms = std::chrono::duration_cast<std::chrono::microseconds>(end_validate - iter_start).count() / 1000.0;
                    ROS_INFO("[GGF] RANSAC iter=%d size=%zu inliers=%zu compute=%.3f ms pca=%.3f ms copy=%.3f ms validate=%.3f ms total=%.3f ms",
                             iter,
                             input_size,
                             inliers.size(),
                             compute_ms,
                             pca_ms,
                             copy_ms,
                             validate_ms,
                             total_ms);
                }
                return true;
            }
            else if (is_last)
            {
                if (debug_)
                {
                    const double compute_ms = std::chrono::duration_cast<std::chrono::microseconds>(end_compute - start_compute).count() / 1000.0;
                    const double pca_ms = std::chrono::duration_cast<std::chrono::microseconds>(end_pca - start_pca).count() / 1000.0;
                    const double copy_ms = std::chrono::duration_cast<std::chrono::microseconds>(end_copy - end_pca).count() / 1000.0;
                    const double validate_ms = std::chrono::duration_cast<std::chrono::microseconds>(end_validate - start_validate).count() / 1000.0;
                    const double total_ms = std::chrono::duration_cast<std::chrono::microseconds>(end_validate - iter_start).count() / 1000.0;
                    ROS_INFO("[GGF] RANSAC iter=%d size=%zu inliers=%zu compute=%.3f ms pca=%.3f ms copy=%.3f ms validate=%.3f ms total=%.3f ms (rejected)",
                             iter,
                             input_size,
                             inliers.size(),
                             compute_ms,
                             pca_ms,
                             copy_ms,
                             validate_ms,
                             total_ms);
                }
                return false;
            }

            pcl::PointCloud<PointType>::Ptr rejected_cloud(new pcl::PointCloud<PointType>);
            rejected_cloud->points.reserve(inliers.size());
            for (const int idx : inliers)
            {
                if (idx >= 0 && static_cast<size_t>(idx) < cloud_work->points.size())
                {
                    rejected_cloud->points.push_back(cloud_work->points[idx]);
                }
            }
            rejected_cloud->width = rejected_cloud->points.size();
            rejected_cloud->height = 1;
            rejected_cloud->is_dense = true;
            publishRejectedInliers(rejected_cloud);

            // Remove inliers and try again (wall removal)
            pcl::PointCloud<PointType>::Ptr cloud_filtered(new pcl::PointCloud<PointType>);
            cloud_filtered->points.reserve(cloud_work->points.size() - inliers.size());

            std::set<int> inlier_set;
            inlier_set.clear();
            for (const int idx : inliers)
            {
                if (idx >= 0 && static_cast<size_t>(idx) < cloud_work->points.size())
                {
                    inlier_set.insert(idx);
                }
            }
            for (size_t i = 0; i < cloud_work->points.size(); ++i)
            {
                if (inlier_set.find(i) == inlier_set.end())
                {
                    cloud_filtered->points.push_back(cloud_work->points[i]);
                }
            }

            cloud_work = cloud_filtered;
            cloud_work->width = cloud_work->points.size();
            cloud_work->height = 1;
            cloud_work->is_dense = true;
            if (debug_)
            {
                const auto end_retry = std::chrono::high_resolution_clock::now();
                const double compute_ms = std::chrono::duration_cast<std::chrono::microseconds>(end_compute - start_compute).count() / 1000.0;
                const double pca_ms = std::chrono::duration_cast<std::chrono::microseconds>(end_pca - start_pca).count() / 1000.0;
                const double copy_ms = std::chrono::duration_cast<std::chrono::microseconds>(end_copy - end_pca).count() / 1000.0;
                const double validate_ms = std::chrono::duration_cast<std::chrono::microseconds>(end_validate - start_validate).count() / 1000.0;
                const double retry_ms = std::chrono::duration_cast<std::chrono::microseconds>(end_retry - end_validate).count() / 1000.0;
                const double total_ms = std::chrono::duration_cast<std::chrono::microseconds>(end_retry - iter_start).count() / 1000.0;
                ROS_INFO("[GGF] RANSAC iter=%d size=%zu inliers=%zu compute=%.3f ms pca=%.3f ms copy=%.3f ms validate=%.3f ms retry=%.3f ms total=%.3f ms",
                         iter,
                         input_size,
                         inliers.size(),
                         compute_ms,
                         pca_ms,
                         copy_ms,
                         validate_ms,
                         retry_ms,
                         total_ms);
            }

            if (cloud_work->points.size() < 3)
            {
                return false;
            }
        }
        catch (...)
        {
            ROS_ERROR("[GGF] exception in fitPlaneRANSAC");
            return false;
        }
    }

    return false;
}

bool GlobalGroundFinder::fitPlaneRHT(const pcl::PointCloud<PointType>::Ptr &cloud,
                                     std::vector<double> &normal,
                                     size_t &inlier_count,
                                     pcl::PointCloud<PointType>::Ptr &inlier_cloud)
{
    if (cloud->points.size() < 3)
    {
        return false;
    }

    // Accumulator parameters
    int rhoNum = static_cast<int>(extraction_radius_) + 1;
    int phiNum = 180;
    int thetaNum = 360;
    int rhoMax = 1500;
    int accumulatorMax = 20;

    Accumulator acc(rhoNum, phiNum, thetaNum, rhoMax, accumulatorMax);
    double minDist = 1.5;
    double maxDist = 50.0;

    pcl::PointCloud<PointType>::Ptr cloud_work(new pcl::PointCloud<PointType>(*cloud));

    for (int iter = 0; iter < max_iterations_plane_detection_; ++iter)
    {
        std::vector<double> n = {0.0, 0.0, 0.0};
        Hough hough(cloud_work, &acc, minDist, maxDist);
        double rho = hough.RHT(n);

        bool last_iteration = (iter == max_iterations_plane_detection_ - 1);

        if (rho != -1)
        {
            // Found a plane candidate, extract inliers first
            std::vector<double> test_normal = n;

            // Extract inlier points before validation
            inlier_count = 0;
            if (!inlier_cloud)
            {
                inlier_cloud.reset(new pcl::PointCloud<PointType>);
            }
            inlier_cloud->clear();
            inlier_cloud->points.reserve(cloud_work->points.size());
            for (size_t i = 0; i < cloud_work->points.size(); ++i)
            {
                const PointType &p = cloud_work->points[i];
                double distance = std::abs(p.x * test_normal[0] + p.y * test_normal[1] + p.z * test_normal[2] - rho);
                if (distance <= 0.05) // 5cm threshold
                {
                    inlier_count++;
                    inlier_cloud->points.push_back(p);
                }
            }
            inlier_cloud->width = inlier_cloud->points.size();
            inlier_cloud->height = 1;
            inlier_cloud->is_dense = true;

            const bool valid_ground = validateGroundNormal(test_normal, inlier_cloud, current_pose_.pose.position.z); // no eigenvalues/vecs for RHT since no PCA step, so pass 0.0 and 0.0 for those params
            if (valid_ground)
            {
                normal = test_normal;
                return true;
            }
            else if (last_iteration)
            {
                return false;
            }

            pcl::PointCloud<PointType>::Ptr rejected_cloud(new pcl::PointCloud<PointType>);

            // Remove inliers (wall) and try again
            pcl::PointCloud<PointType>::Ptr cloud_filtered(new pcl::PointCloud<PointType>);
            for (size_t i = 0; i < cloud_work->points.size(); ++i)
            {
                const PointType &p = cloud_work->points[i];
                double distance = std::abs(p.x * n[0] + p.y * n[1] + p.z * n[2] - rho);
                if (distance > 0.05)
                {
                    cloud_filtered->points.push_back(p);
                }
                else
                {
                    rejected_cloud->points.push_back(p);
                }
            }

            rejected_cloud->width = rejected_cloud->points.size();
            rejected_cloud->height = 1;
            rejected_cloud->is_dense = true;
            publishRejectedInliers(rejected_cloud);

            cloud_work = cloud_filtered;
            cloud_work->width = cloud_work->points.size();
            cloud_work->height = 1;

            if (cloud_work->points.size() < 3)
            {
                return false;
            }
        }
        else if (last_iteration)
        {
            return false;
        }
    }

    return false;
}

bool GlobalGroundFinder::fitPlaneRHT2(const pcl::PointCloud<PointType>::Ptr &cloud,
                                      std::vector<double> &normal,
                                      size_t &inlier_count,
                                      pcl::PointCloud<PointType>::Ptr &inlier_cloud)
{
    if (cloud->points.size() < 3)
    {
        return false;
    }

    // Accumulator parameters (lower accumulatorMax for rougher plane)
    int rhoNum = static_cast<int>(extraction_radius_) + 1;
    int phiNum = 180;
    int thetaNum = 360;
    int rhoMax = 1500;
    int accumulatorMax = 2;

    Accumulator acc(rhoNum, phiNum, thetaNum, rhoMax, accumulatorMax);
    double minDist = 1.5;
    double maxDist = 50.0;

    pcl::PointCloud<PointType>::Ptr cloud_work(new pcl::PointCloud<PointType>(*cloud));

    for (int iter = 0; iter < max_iterations_plane_detection_; ++iter)
    {
        std::vector<double> temp_n = {0.0, 0.0, 0.0};
        Hough hough(cloud_work, &acc, minDist, maxDist);
        double rho = hough.RHT(temp_n);

        bool last_iteration = (iter == max_iterations_plane_detection_ - 1);

        if (rho != -1)
        {
            // Find inliers of rough plane
            std::vector<int> inliers;
            for (size_t i = 0; i < cloud_work->points.size(); ++i)
            {
                const PointType &p = cloud_work->points[i];
                double distance = std::abs(p.x * temp_n[0] + p.y * temp_n[1] + p.z * temp_n[2] - rho);
                if (distance <= 0.05)
                {
                    inliers.push_back(i);
                }
            }

            if (inliers.size() >= 3)
            {
                try
                {
                    // Refine with PCA on inliers
                    pcl::PointIndices::Ptr inlier_indices(new pcl::PointIndices);
                    inlier_indices->indices = inliers;

                    pcl::PCA<PointType> pca;
                    pca.setInputCloud(cloud_work);
                    pca.setIndices(inlier_indices);
                    Eigen::Matrix3f eigen_vecs = pca.getEigenVectors();
                    Eigen::Vector3f eigen_vals = pca.getEigenValues();

                    std::vector<double> n(3);
                    n[0] = eigen_vecs(0, 2);
                    n[1] = eigen_vecs(1, 2);
                    n[2] = eigen_vecs(2, 2);

                    inlier_count = inliers.size();
                    if (!inlier_cloud)
                    {
                        inlier_cloud.reset(new pcl::PointCloud<PointType>);
                    }
                    inlier_cloud->clear();
                    inlier_cloud->points.reserve(inliers.size());
                    for (const int idx : inliers)
                    {
                        if (idx >= 0 && static_cast<size_t>(idx) < cloud_work->points.size())
                        {
                            inlier_cloud->points.push_back(cloud_work->points[idx]);
                        }
                    }
                    inlier_cloud->width = inlier_cloud->points.size();
                    inlier_cloud->height = 1;
                    inlier_cloud->is_dense = true;

                    // Check if it's ground
                    std::vector<double> test_normal = n;
                    const bool valid_ground = validateGroundNormal(test_normal, inlier_cloud, current_pose_.pose.position.z,
                                                                   eigen_vals(0), eigen_vals(1), eigen_vals(2),
                                                                   eigen_vecs(2, 0), eigen_vecs(2, 1)); // pass z component of 1st and 2nd eigenvectors to check if planes point distribution is majorly in xy plane
                    if (valid_ground)
                    {
                        normal = test_normal;
                        return true;
                    }
                    else if (last_iteration)
                    {
                        return false;
                    }

                    pcl::PointCloud<PointType>::Ptr rejected_cloud(new pcl::PointCloud<PointType>);
                    rejected_cloud->points.reserve(inliers.size());
                    for (const int idx : inliers)
                    {
                        if (idx >= 0 && static_cast<size_t>(idx) < cloud_work->points.size())
                        {
                            rejected_cloud->points.push_back(cloud_work->points[idx]);
                        }
                    }
                    rejected_cloud->width = rejected_cloud->points.size();
                    rejected_cloud->height = 1;
                    rejected_cloud->is_dense = true;
                    publishRejectedInliers(rejected_cloud);

                    // Remove inliers and try again
                    pcl::PointCloud<PointType>::Ptr cloud_filtered(new pcl::PointCloud<PointType>);
                    std::set<int> inlier_set(inliers.begin(), inliers.end());
                    for (size_t i = 0; i < cloud_work->points.size(); ++i)
                    {
                        if (inlier_set.find(i) == inlier_set.end())
                        {
                            cloud_filtered->points.push_back(cloud_work->points[i]);
                        }
                    }

                    cloud_work = cloud_filtered;
                    cloud_work->width = cloud_work->points.size();
                    cloud_work->height = 1;

                    if (cloud_work->points.size() < 3)
                    {
                        return false;
                    }
                }
                catch (...)
                {
                    if (last_iteration)
                    {
                        return false;
                    }
                    // Continue to next iteration
                }
            }
            else if (last_iteration)
            {
                return false;
            }
        }
        else if (last_iteration)
        {
            return false;
        }
    }

    return false;
}

bool GlobalGroundFinder::validateGroundNormal(std::vector<double> &normal,
                                              const pcl::PointCloud<PointType>::Ptr &inlier_cloud,
                                              double robot_z,
                                              float lambda1,
                                              float lambda2,
                                              float lambda3,
                                              float v1_z,
                                              float v2_z)
// lamda1 - largest eigenvalue, lambda2 - middle eigenvalue, lambda3 - smallest eigenvalue
// v1 and v2: corresponding eigenvectors of lambda1 and lambda2 -check their z components to see if they are mostly in xy plane or if they have significant z component (wall/vertical plane)
{
    struct ValidationTimer
    {
        long long &accumulator;
        std::chrono::high_resolution_clock::time_point start;

        explicit ValidationTimer(long long &acc)
            : accumulator(acc), start(std::chrono::high_resolution_clock::now())
        {
        }

        ~ValidationTimer()
        {
            accumulator += std::chrono::duration_cast<std::chrono::microseconds>(
                               std::chrono::high_resolution_clock::now() - start)
                               .count();
        }
    } timer(validation_time_us_);

    // ROS_INFO("validateGroundNormal: Called with normal=[%.3f, %.3f, %.3f]", normal[0], normal[1], normal[2]);

    // Validate normal vector before processing
    if (normal.size() != 3)
    {
        ROS_ERROR("[GGF] Normal vector has wrong size: %zu (expected 3)", normal.size());
        count_invalid_planes_++;
        return false;
    }

    // Check for NaN or infinity
    for (int i = 0; i < 3; ++i)
    {
        if (std::isnan(normal[i]) || std::isinf(normal[i]))
        {
            ROS_ERROR("[GGF] Normal contains invalid value at index %d: %f", i, normal[i]);
            count_invalid_planes_++;
            return false;
        }
    }

    // Check if vector is near zero
    double norm_sq = normal[0] * normal[0] + normal[1] * normal[1] + normal[2] * normal[2];
    if (norm_sq < 1e-12) // Avoid division by near-zero
    {
        ROS_ERROR("[GGF] Normal vector is nearly zero: norm_sq=%.2e", norm_sq);
        count_invalid_planes_++;
        return false;
    }

    normalize_vector(normal);

    // Lookup robot center pose (center_frame) expressed in current pose frame
    geometry_msgs::PoseStamped center_pose;
    {
        std::lock_guard<std::mutex> lock(pose_mutex_);
        center_pose = getRobotCenterPose(current_pose_);
    }

    // Check against down vector [0, 0, -1]
    std::vector<double> down = {0.0, 0.0, -1.0};
    double dot = dot_product(normal, down);

    // #############################################
    // ####### Angle-based validation (Caro) #######
    // #############################################

    // Check if it's a wall (perpendicular to down) - angle-based validation
    if (enable_plane_angle_validation_)
    {
        if (std::abs(dot) < wall_threshold_)
        {
            if (!quiet_)
            {
                ROS_WARN("[GGF] Rejecting plane: too vertical (dot=%.3f, threshold=%.3f)", dot, wall_threshold_);
            }
            count_invalid_planes_++;
            return false;
        }
        else if (debug_)
        {
            ROS_INFO("[GGF] angle validation passed (|dot|=%.4f threshold=%.4f)", std::abs(dot), wall_threshold_);
        }
    }

    // ###################################################
    // ####### Eigenvalue + Eigenvector validation #######
    // ###################################################

    // check for planarity + xy-plane dominance using eigenvalue ratio (point distribution is 2D) AND eigenvector z-components (spread is in xy-plane)
    if (enable_eigenvalue_validation_ && lambda1 > 0.0f && lambda2 > 0.0f && lambda3 > 0.0f &&
        v1_z != 0.0f && v2_z != 0.0f)
    {
        double eigenvalue_ratio = 0.0;
        bool eigenvalue_valid = validatePointDistributionFromEigenvalues(lambda1, lambda2, lambda3,
                                                                         eigenvalue_ratio_threshold_,
                                                                         eigenvalue_ratio);

        // Check that dominant eigenvectors don't point upward (z-dominance would indicate wall)
        float max_dominant_z = std::max(std::abs(v1_z), std::abs(v2_z));
        bool eigenvector_valid = max_dominant_z < max_eigenvector_z_component_;

        if (!eigenvalue_valid)
        {
            if (!quiet_)
            {
                ROS_WARN("[GGF] Rejecting plane: eigenvalue ratio too high (ratio=%.4f, threshold=%.4f)",
                         eigenvalue_ratio, eigenvalue_ratio_threshold_);
            }
            count_invalid_planes_++;
            return false;
        }

        if (!eigenvector_valid)
        {
            if (!quiet_)
            {
                ROS_WARN("[GGF] Rejecting plane: dominant eigenvectors not in xy-plane (max_z=%.3f, threshold=%.3f)",
                         max_dominant_z, max_eigenvector_z_component_);
            }
            count_invalid_planes_++;
            return false;
        }
        if (debug_)
        {
            ROS_INFO("[GGF] Eigen validation passed ratio=%.5f max_dom_z=%.4f",
                     eigenvalue_ratio, max_dominant_z);
        }
    }

    // ##################################
    // ####### z value validation #######
    // ##################################

    // checks inlier cloud Z coordinate consistency with robot-center Z (both in curr pose frame)
    if (enable_z_mean_validation_ && inlier_cloud && !inlier_cloud->points.empty())
    {
        double center_frame_z = center_pose.pose.position.z;
        double z_mean = 0.0;
        if (!validateZMeanDeviation(inlier_cloud, center_frame_z, max_z_deviation_, z_mean, quiet_))
        {
            if (!quiet_)
            {
                ROS_WARN("[GGF] Rejecting plane: Z-mean too far from robot-center Z-component (z_mean=%.3f, center_z=%.3f, max_dev=%.3f)",
                         z_mean, center_frame_z, max_z_deviation_);
            }
            count_invalid_planes_++;
            return false;
        }
        else if (debug_)
        {
            ROS_INFO("[GGF] z-mean validation passed z_mean=%.4f center_z=%.4f max_dev=%.4f",
                     z_mean, center_frame_z, max_z_deviation_);
        }
    }

    // ######################################
    // ####### Convex hull validation #######
    // ######################################

    // ROS_INFO("validateGroundNormal: Reaching convex hull validation section. enabled=%s, has_cloud=%s, cloud_size=%zu",
    //          enable_convex_hull_validation_ ? "true" : "false",
    //          (inlier_cloud ? "true" : "false"),
    //          (inlier_cloud ? inlier_cloud->points.size() : 0));

    if (enable_convex_hull_validation_ && inlier_cloud && !inlier_cloud->points.empty())
    {
        // ROS_INFO("  Calling validateConvexHullCenter with cloud size=%zu", inlier_cloud->points.size());

        double hull_distance = 0.0;
        geometry_msgs::Point hull_center;
        bool hull_valid = validateConvexHullCenter(inlier_cloud, center_pose.pose.position, max_hull_distance_, hull_distance, hull_center, quiet_);
        // bool hull_valid = validateConvexHullCenter(inlier_cloud, current_pose_.pose.position, max_hull_distance_, hull_distance, hull_center);

        // ROS_INFO("  validateConvexHullCenter returned: valid=%s, distance=%.3f",
        //          hull_valid ? "true" : "false", hull_distance);

        publishHullCenterMarker(hull_center, hull_valid);

        if (!hull_valid)
        {
            if (!quiet_)
            {
                ROS_WARN("[GGF] Rejecting plane: Convex hull center too far from robot (distance=%.3f m, max=%.3f m)",
                         hull_distance, max_hull_distance_);
            }
            count_invalid_planes_++;
            return false;
        }
        else if (debug_)
        {
            ROS_INFO("[GGF] hull validation passed distance=%.4f max=%.4f",
                     hull_distance, max_hull_distance_);
        }

        // ROS_INFO("  Hull validation PASSED");
    }

    // Make sure it points upwards
    if (dot > 0)
    {
        normal[0] = -normal[0];
        normal[1] = -normal[1];
        normal[2] = -normal[2];
    }

    // Plane passed all validation checks
    if (debug_)
    {
        ROS_INFO("[GGF] plane accepted normal=[%.4f %.4f %.4f]", normal[0], normal[1], normal[2]);
    }
    count_valid_planes_++;
    return true;
}

std::pair<double, double> GlobalGroundFinder::compute_scores(const geometry_msgs::PoseStamped &pose,
                                                             size_t inlier_count,
                                                             size_t local_size)
{
    double visibility_score = 1.0;

    tf2::Quaternion q;
    tf2::fromMsg(pose.pose.orientation, q);
    double roll, pitch, yaw;
    tf2::Matrix3x3(q).getRPY(roll, pitch, yaw);

    last_roll_ = roll;
    last_pitch_ = pitch;

    double roll_optim = std::abs(std::sin(2.0 * roll)); // Min at (0 and roll=+-90 deg), Max at (roll=+-45 deg)
    double roll_score = 0.1 + 0.9 * roll_optim;         // [0.1...1.0] to avoid zero visibility

    double pitch_optim = std::abs(std::sin(2.0 * pitch)); // Min at (0 and roll=+-90 deg), Max at (roll=+-45 deg)
    double pitch_score = 0.1 + 0.9 * pitch_optim;         // [0.1...1.0] to avoid zero visibility

    visibility_score = roll_score * pitch_score;

    // Inlier ratio score
    double inlier_score = 0.0;
    if (local_size > 0 && inlier_count >= min_inliers_)
    {
        double inlier_ratio = static_cast<double>(inlier_count) / static_cast<double>(local_size);
        inlier_score = std::min(std::max(inlier_ratio / inlier_scale_, 0.0), 1.0); // normalize and cap at 1.0;if ratio higher than inlier_scale then 1.0
    }

    return std::make_pair(visibility_score, inlier_score);
}

double GlobalGroundFinder::combine_scores(double vis_score, double inlier_score)
{
    return weight_visibility_ * vis_score + weight_inlier_ratio_ * inlier_score;
}

bool GlobalGroundFinder::find_fallback_normal(double current_score,
                                              std::vector<double> &fallback_normal,
                                              ground_finder_msgs::ScoredNormalStamped &fallback_msg)
{
    if (scored_window_.empty())
    {
        return false;
    }

    // Find best score in window
    auto fallback = std::max_element(scored_window_.begin(), scored_window_.end(),
                                     [](const ground_finder_msgs::ScoredNormalStamped &a,
                                        const ground_finder_msgs::ScoredNormalStamped &b)
                                     {
                                         return a.combined_score < b.combined_score;
                                     });

    if (fallback != scored_window_.end() && fallback->combined_score >= min_score_window_)
    {
        fallback_msg = *fallback;
        fallback_normal = {fallback->normal.x, fallback->normal.y, fallback->normal.z};
        return true;
    }

    return false;
}

void GlobalGroundFinder::publish_normal_marker(const std::vector<double> &normal, const ros::Time &stamp)
{
    normal_marker_.header.stamp = stamp;
    if (!current_pose_.header.frame_id.empty())
        normal_marker_.header.frame_id = current_pose_.header.frame_id;
    else
        normal_marker_.header.frame_id = "map_lio";

    // Get current pose position under lock for marker visualization
    geometry_msgs::Point start;
    {
        std::lock_guard<std::mutex> lock(pose_mutex_); // protect access to current_pose_
        start.x = current_pose_.pose.position.x;
        start.y = current_pose_.pose.position.y;
        start.z = current_pose_.pose.position.z;
    }

    geometry_msgs::Point end; // here no mutex lock needed since only dependent on start
    end.x = start.x + normal[0];
    end.y = start.y + normal[1];
    end.z = start.z + normal[2];

    normal_marker_.points.clear();
    normal_marker_.points.push_back(start);
    normal_marker_.points.push_back(end);

    pub_n_marker.publish(normal_marker_);
}

void GlobalGroundFinder::publishHullCenterMarker(const geometry_msgs::Point &hull_center, bool hull_valid)
{
    if (!quiet_)
    {
        ROS_INFO("[GGF] publishHullCenterMarker: Publishing hull center at [%.3f, %.3f, %.3f]", hull_center.x, hull_center.y, hull_center.z);
    }

    visualization_msgs::Marker hull_marker;
    hull_marker.header.stamp = ros::Time::now();

    {
        std::lock_guard<std::mutex> lock(pose_mutex_);
        if (!current_pose_.header.frame_id.empty())
            hull_marker.header.frame_id = current_pose_.header.frame_id;
        else
            hull_marker.header.frame_id = "map_lio";
    }

    hull_marker.ns = "hull_center";
    hull_marker.id = 0;
    hull_marker.type = visualization_msgs::Marker::SPHERE;
    hull_marker.action = visualization_msgs::Marker::ADD;

    hull_marker.pose.position = hull_center;
    hull_marker.pose.orientation.w = 1.0;

    // Sphere with 0.1m radius
    hull_marker.scale.x = 0.1;
    hull_marker.scale.y = 0.1;
    hull_marker.scale.z = 0.1;

    // Green for valid ground planes, red for invalid ones
    hull_marker.color.r = hull_valid ? 0.0 : 1.0;
    hull_marker.color.g = hull_valid ? 1.0 : 0.0;
    hull_marker.color.b = 0.0;
    hull_marker.color.a = 0.7;

    // hull_marker.lifetime = ros::Duration(0.5); // disappear after 500ms if not updated

    pub_hull_center.publish(hull_marker);
}
geometry_msgs::Vector3Stamped GlobalGroundFinder::ema_smoothing(const geometry_msgs::Vector3Stamped &ground_vector)
{
    // Pass-through if disabled
    if (!enable_normal_smoothing_)
    {
        return ground_vector;
    }

    geometry_msgs::Vector3Stamped n = ground_vector;
    double n_x = n.vector.x;
    double n_y = n.vector.y;
    double n_z = n.vector.z;
    double n_norm = std::sqrt(n_x * n_x + n_y * n_y + n_z * n_z);

    if (n_norm > 1e-9)
    {
        n_x /= n_norm;
        n_y /= n_norm;
        n_z /= n_norm;
    }
    else
    {
        // Incoming vector invalid -> return existing smoothed normal if present
        if (have_smoothed_normal_)
            return smoothed_normal_;
        return ground_vector;
    }

    // For first call
    if (!have_smoothed_normal_)
    {
        smoothed_normal_.vector.x = n_x;
        smoothed_normal_.vector.y = n_y;
        smoothed_normal_.vector.z = n_z;
        have_smoothed_normal_ = true;
        return smoothed_normal_;
    }

    // ema
    double a = normal_smoothing_alpha_;    // [0,1]
    double px = smoothed_normal_.vector.x; // Prev. x
    double py = smoothed_normal_.vector.y; // Prev. y
    double pz = smoothed_normal_.vector.z; // Prev. z

    double sx = a * n_x + (1.0 - a) * px; // Smoothed x
    double sy = a * n_y + (1.0 - a) * py; // Smoothed y
    double sz = a * n_z + (1.0 - a) * pz; // Smoothed z

    double s_norm = std::sqrt(sx * sx + sy * sy + sz * sz);
    if (s_norm > 1e-9) // Smoothed normal is valid
    {
        smoothed_normal_.vector.x = sx / s_norm;
        smoothed_normal_.vector.y = sy / s_norm;
        smoothed_normal_.vector.z = sz / s_norm;
    }
    else
    {
        // Fallback to normalized input ground_vector
        smoothed_normal_.vector.x = n_x;
        smoothed_normal_.vector.y = n_y;
        smoothed_normal_.vector.z = n_z;
    }

    smoothed_normal_.header = ground_vector.header;
    return smoothed_normal_;
}

geometry_msgs::Vector3Stamped GlobalGroundFinder::gaussian_smoothing(const geometry_msgs::Vector3Stamped &ground_vector)
{
    if (!use_gaussian_smoothing_ || !gaussian_kernel_)
    {
        return ground_vector;
    }

    double n_x = ground_vector.vector.x;
    double n_y = ground_vector.vector.y;
    double n_z = ground_vector.vector.z;
    double n_len = std::sqrt(n_x * n_x + n_y * n_y + n_z * n_z);

    if (n_len > 1e-9)
    {
        n_x /= n_len;
        n_y /= n_len;
        n_z /= n_len;
    }
    else
    {
        // Fallback to current smoothed_normal
        if (have_smoothed_normal_)
            return smoothed_normal_;
        return ground_vector;
    }

    auto result = gaussian_kernel_->filter(static_cast<float>(n_x),
                                           static_cast<float>(n_y),
                                           static_cast<float>(n_z));

    geometry_msgs::Vector3Stamped output;
    double o_x = result[0];
    double o_y = result[1];
    double o_z = result[2];
    double o_len = std::sqrt(o_x * o_x + o_y * o_y + o_z * o_z);

    if (o_len > 1e-9)
    {
        o_x /= o_len;
        o_y /= o_len;
        o_z /= o_len;
    }

    output.vector.x = o_x;
    output.vector.y = o_y;
    output.vector.z = o_z;

    smoothed_normal_ = output; // Internal state for fallback
    have_smoothed_normal_ = true;

    return output;
}

void GlobalGroundFinder::log_results(const ros::Time &stamp,
                                     const std::vector<double> &normal,
                                     const geometry_msgs::Pose &query_pose,
                                     double pub_vis_score,
                                     double pub_inlier_score,
                                     double pub_combined_score,
                                     double curr_vis_score,
                                     double curr_inlier_score,
                                     double curr_combined_score,
                                     size_t inlier_count,
                                     size_t subcloud_size,
                                     bool using_fallback)
{
    if (!log_file_.is_open())
    {
        return;
    }

    const double inlier_ratio = (subcloud_size > 0)
                                    ? static_cast<double>(inlier_count) / static_cast<double>(subcloud_size)
                                    : 0.0;
    const double roll_deg = last_roll_ * 180.0 / M_PI;
    const double pitch_deg = last_pitch_ * 180.0 / M_PI;

    log_file_ << std::fixed << std::setprecision(9) << stamp.toSec() << ","
              << std::setprecision(6) << normal[0] << ","
              << normal[1] << ","
              << normal[2] << ","
              << query_pose.position.x << ","
              << query_pose.position.y << ","
              << query_pose.position.z << ","
              << roll_deg << ","
              << pitch_deg << ","
              << std::setprecision(4) << pub_vis_score << ","
              << pub_inlier_score << ","
              << pub_combined_score << ","
              << curr_vis_score << ","
              << curr_inlier_score << ","
              << curr_combined_score << ","
              << inlier_count << ","
              << subcloud_size << ","
              << std::setprecision(6) << inlier_ratio << ","
              << (using_fallback ? 1 : 0) << ","
              << std::setprecision(4) << last_search_radius_ << "\n";
    log_file_.flush();
}
