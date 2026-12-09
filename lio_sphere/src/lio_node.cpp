#include "lio_node.hpp"
#include "graph_slam.hpp"
#include <lio_gf_nodelet_manager/shared_ikdtree_store.h>
#include <tbb/blocked_range.h>
#include <tbb/parallel_reduce.h>
#include <tbb/parallel_for.h>
#include <tbb/global_control.h>
#include <unordered_set>


/*-------------------
|   INITIALIZATION  |
-------------------*/

LIONode::LIONode(const ros::NodeHandle &nh, const ros::NodeHandle &pnh) : nh_(nh), pnh_(pnh), tf2_listener_(tf2_buffer_)
{
    node_start_time_ = ros::Time::now();

    // get parameters
    pnh_.param("deskewing", config_.deskewing, true);
    pnh_.param("min_range", config_.min_range, 0.5);
    pnh_.param("max_range", config_.max_range, 30.0);
    pnh_.param("vox_l_map", config_.vox_l_map, 0.35);
    pnh_.param("vox_l_gicp", config_.vox_l_gicp, 0.75);

    if (pnh_.hasParam("initial_method"))
    {
        std::string initial_method;
        pnh_.getParam("initial_method", initial_method);
        if (initial_method == "KALMAN" || initial_method == "kalman")
            config_.initial_method = InitialMethod::KALMAN;
        if (initial_method == "IMU" || initial_method == "imu")
            config_.initial_method = InitialMethod::IMU;
    }

    pnh_.param("robust_kernel", config_.robust_kernel, true);
    pnh_.param("target_NN_k", config_.target_NN_k, 5);
    pnh_.param("gicp_th_fitness", config_.gicp_th_fitness, 1e-6);
    pnh_.param("gicp_th_rmse", config_.gicp_th_rmse, 1e-6);
    pnh_.param("gicp_max_corr_dist", config_.gicp_max_corr_dist, 3.0);
    pnh_.param("gicp_max_it", config_.gicp_max_it, 20);
    pnh_.param("gicp_kernel_value", config_.gicp_kernel_value, 3.0);

    pnh_.param("adaptive_th", config_.adaptive_th, true);
    pnh_.param("initial_th", config_.initial_th, 2.0);
    pnh_.param("min_motion_th", config_.min_motion_th, 0.1);

    if (pnh_.hasParam("map_init_method"))
    {
        std::string map_init_method;
        pnh_.getParam("map_init_method", map_init_method);
        if (map_init_method == "OFF" || map_init_method == "off")
            config_.map_init_method = MapInitMethod::OFF;
        if (map_init_method == "COMBINE" || map_init_method == "combine")
            config_.map_init_method = MapInitMethod::COMBINE;
        if (map_init_method == "SLAM" || map_init_method == "slam")
            config_.map_init_method = MapInitMethod::SLAM;
    }

    pnh_.param("map_init_angle", config_.map_init_angle, 360.0);
    pnh_.param("map_init_vox_l", config_.map_init_vox_l, 0.9);

    pnh_.param("SLAM_max_it", config_.SLAM_max_it, 10);
    pnh_.param("SLAM_epsilon", config_.SLAM_epsilon, 0.01);
    pnh_.param("SLAM_max_dist2", config_.SLAM_max_dist_2, 0.4);
    pnh_.param("SLAM_min_corr", config_.SLAM_min_corr, 100);

    pnh_.param("ikd_alpha_bal", config_.ikd_alpha_bal, 0.6f);
    pnh_.param("ikd_alpha_del", config_.ikd_alpha_del, 0.5f);
    pnh_.param("ikd_downsample_l", config_.ikd_downsample_l, 0.5f);
    pnh_.param("ikd_downsample_n", config_.ikd_downsample_n, 5);

    pnh_.param("sliding_map", config_.sliding_map, true);
    pnh_.param("sliding_map_L", config_.sliding_map_L, 150.0);
    pnh_.param("sliding_map_gamma", config_.sliding_map_gamma, 1.2f);

    pnh_.param("publish_clouds", config_.publish_clouds, true);
    pnh_.param("publish_traj", config_.publish_traj, true);
    pnh_.param("publish_poses", config_.publish_poses, true);
    pnh_.param("print_runtime", config_.print_runtime, true);

    // 0 = auto (hardware concurrency, at most 8)
    pnh_.param("tbb_threads", config_.tbb_threads, 0);
    if (config_.tbb_threads <= 0)
        config_.tbb_threads = static_cast<int>(std::min(8u, std::max(1u, std::thread::hardware_concurrency())));
    tbb_limit_ = std::make_unique<tbb::global_control>(tbb::global_control::max_allowed_parallelism, config_.tbb_threads);
    pnh_.param("points_queue_size", config_.points_queue_size, 10);

    // map snapshot for the ground finder: "auto" (only while requested), "on", "off"
    std::string map_snapshot_mode;
    pnh_.param<std::string>("map_snapshot", map_snapshot_mode, "auto");
    if (map_snapshot_mode == "on" || map_snapshot_mode == "ON")
        config_.map_snapshot = SnapshotMode::ON;
    else if (map_snapshot_mode == "off" || map_snapshot_mode == "OFF")
        config_.map_snapshot = SnapshotMode::OFF;
    else
        config_.map_snapshot = SnapshotMode::AUTO;
    pnh_.param("map_snapshot_block_size", config_.map_snapshot_block_size, 10.0f);
    pnh_.param("map_snapshot_timeout", config_.map_snapshot_timeout, 2.0);
    config_.map_snapshot_block_size = std::max(config_.map_snapshot_block_size, 1.0f);

    // mutual constraints
    if (!config_.adaptive_th)
        config_.robust_kernel = false;
    // subscriptions
    pc_sub_ = nh_.subscribe("/points_in", config_.points_queue_size, &LIONode::processPoints, this, ros::TransportHints().tcpNoDelay());
    imu_sub_ = nh_.subscribe("/imu_in", 10, &LIONode::processIMU, this, ros::TransportHints().tcpNoDelay());
    pose_sub_ = nh_.subscribe("/lkf/pose", 10, &LIONode::processPose, this, ros::TransportHints().tcpNoDelay());
    // publishers
    pc_pub_ = nh_.advertise<sensor_msgs::PointCloud2>("/points_out", 5);
    pc_reg_pub_ = nh_.advertise<sensor_msgs::PointCloud2>("/only_reg_points_out", 5);
    pc_debug_pub_ = nh_.advertise<sensor_msgs::PointCloud2>("/points_debug_out", 1);
    map_pub_ = nh_.advertise<sensor_msgs::PointCloud2>("/map_out", 1);
    traj_all_pub_ = nh_.advertise<nav_msgs::Path>("/full_traj_out", 1);
    traj_all2_pub_ = nh_.advertise<nav_msgs::Path>("/full2_traj_out", 1);
    traj_reg_pub_ = nh_.advertise<nav_msgs::Path>("/only_reg_traj_out", 1);
    pose_all_pub_ = nh_.advertise<state_estimator_msgs::Estimator>("/all_pose_out", 5);
    // pose_all2_pub_ = nh_.advertise<nav_msgs::Path>("/full2_pose_out", 1);
    pose_reg_pub_ = nh_.advertise<state_estimator_msgs::Estimator>("/only_reg_pose_out", 5);
    pose_reg_stamped_pub_ = nh_.advertise<geometry_msgs::PoseStamped>("/only_reg_pose_stamped_out", 5);
    init_pose_pub_ = nh_.advertise<nav_msgs::Path>("/initial_guess", 5);
    // GICP debug clouds
    source_pc_pub_ = nh_.advertise<sensor_msgs::PointCloud2>("/gicp_source", 1);
    target_pc_pub_ = nh_.advertise<sensor_msgs::PointCloud2>("/gicp_target", 1);

    runtime_pub_ = nh_.advertise<evaluation_msgs::Runtime>("/runtimes", 5);
    error_pub_ = nh_.advertise<evaluation_msgs::Error>("/gicp_error", 5);
    treesize_pub_ = nh_.advertise<evaluation_msgs::Treesize>("/treesize", 5);
    // store static transforms
    tf_imu2lidar_ = LookupTransform(config_.lidar_frame, config_.imu_frame);
    tf_lidar2base_ = LookupTransform(config_.base_frame, config_.lidar_frame);
    // initialize data structures
    imu_buffer_.set_capacity(5000);
    ikdtree_ptr_ = KD_TREE<PointType>::Ptr(new KD_TREE<PointType>(config_.ikd_alpha_del, config_.ikd_alpha_bal, config_.ikd_downsample_l, config_.ikd_downsample_n));
    map_pc_buffer_.reserve(300);
    map_pc_eigen_buffer_.reserve(300);
    map_pose_buffer_.reserve(300);
}

/*----------------------
|  CALLBACK FUNCTIONS  |
----------------------*/

void LIONode::processPoints(const sensor_msgs::PointCloud2::ConstPtr &msg)
{
    // runtime_start
    runtime_t0 = std::chrono::high_resolution_clock::now();
    runtime_pp_t0 = std::chrono::high_resolution_clock::now();
    

    // BIG TODO: LOOKING UP IN THE TF BUFFER IS BLOCKING !!! 
    // THIS MIGHT BREAK SOME STUFF IF SCAN MATCHING IS SLOW, HANDLE IT DIFFERENTLY !!!
    if (!tf2_buffer_._frameExists(config_.lidar_frame))
    {
        return;
    }
    switch (config_.initial_method)
    {
    case KALMAN:
        if (!tf2_buffer_._frameExists(config_.kalman_odom_frame))
        {
            return;
        };
        if (!tf2_buffer_.canTransform(config_.kalman_odom_frame, config_.base_frame, msg->header.stamp))
        {
            return;
        }
        break;
    case IMU:
        if (!tf2_buffer_._frameExists(config_.imu_odom_frame))
        {
            ROS_WARN_STREAM_THROTTLE(1.0, "Hold up ! Waiting for imu odom frame " << config_.imu_odom_frame << "... (LIONode::processPoints)");
            return;
        };
        {
            std::string err_msg;
            if (!tf2_buffer_.canTransform(config_.imu_odom_frame, config_.base_frame, msg->header.stamp, ros::Duration(0.05), &err_msg))
            {
                std::string latest_err_msg;
                const bool latest_ok = tf2_buffer_.canTransform(config_.imu_odom_frame, config_.base_frame, msg->header.stamp, &latest_err_msg);
                if (!latest_ok)
                {
                    ROS_WARN_STREAM_THROTTLE(1.0,
                                             "(LIONode::processPoints): cannot transform " << config_.imu_odom_frame
                                                                                    << " -> " << config_.base_frame
                                                                                    << " at " << msg->header.stamp.toSec()
                                                                                    << " reason=" << err_msg
                                                                                    << " latest_ok=" << latest_ok
                                                                                    << " latest_reason=" << latest_err_msg);
                    return;
                }
                ROS_WARN_STREAM_THROTTLE(1.0,
                                         "(LIONode::processPoints): exact-time transform unavailable, using latest for "
                                             << config_.imu_odom_frame << " -> " << config_.base_frame
                                             << " reason=" << err_msg
                                             << " latest_reason=" << latest_err_msg);
            }
        }
        break;
    } // end switch
    
    // BIG TODO: LOOKING UP IN THE TF BUFFER IS BLOCKING !!! 
    // THIS MIGHT BREAK SOME STUFF IF SCAN MATCHING IS SLOW, HANDLE IT DIFFERENTLY !!!
    
    { // Lookup center -> LiDAR transform
        std::string err_msg;
        if (tf2_buffer_.canTransform(config_.base_frame, config_.lidar_frame, msg->header.stamp, ros::Duration(0.05), &err_msg))
        {
            tf_lidar2base_ = LookupTransform(config_.base_frame, config_.lidar_frame, msg->header.stamp);
        }
        else
        {
            std::string latest_err_msg;
            if (!tf2_buffer_.canTransform(config_.base_frame, config_.lidar_frame,  msg->header.stamp, &latest_err_msg))
            {
                ROS_WARN_THROTTLE(1.0,
                                  "(LIONode::processPoints): cannot transform %s to %s at time %.3f reason=%s latest_reason=%s",
                                  config_.lidar_frame.c_str(),
                                  config_.base_frame.c_str(),
                                  msg->header.stamp.toSec(),
                                  err_msg.c_str(),
                                  latest_err_msg.c_str());
                return;
            }

            ROS_WARN_THROTTLE(1.0,
                              "(LIONode::processPoints): Found it !! Exact-time unavailable, but using latest transform for %s -> %s\nreason=%s\nlatest_reason=%s",
                              config_.lidar_frame.c_str(),
                              config_.base_frame.c_str(),
                              err_msg.c_str(),
                              latest_err_msg.c_str());
            tf_lidar2base_ = LookupTransform(config_.base_frame, config_.lidar_frame,  msg->header.stamp);
        }
    }

    auto pc_undist = pcl::make_shared<pcl::PointCloud<PointType>>();

    if (config_.deskewing)
    {
        // Deskewing needs timestamp and ring fields -> parse as custom type
        auto pc_raw = pcl::make_shared<pcl::PointCloud<custom_type::PointXYZITR>>();
        pcl::fromROSMsg(*msg, *pc_raw);
        pc_raw->header.frame_id = config_.lidar_frame;

        auto pc_filt = pcl::make_shared<pcl::PointCloud<custom_type::PointXYZITR>>();
        pc_filt->points.reserve(pc_raw->points.size());
        pc_filt->header = pc_raw->header;
        pc_filt->is_dense = pc_raw->is_dense;
        dist_filter(pc_raw, pc_filt, config_.max_range, config_.min_range);

        pc_undist->points.reserve(pc_filt->points.size());
        pc_undist->header = pc_filt->header;
        pc_undist->is_dense = pc_filt->is_dense;

        // preprocess(pc_filt, pc_undist, msg->header.stamp.toSec());
        if (!undistort(pc_filt, pc_undist, sweep_start_imu_pose_))
        {
            return;
        }
    }
    else
    {
        // No deskewing needed -> parse directly as PointXYZ (no timestamp/ring required)
        auto pc_raw = pcl::make_shared<pcl::PointCloud<pcl::PointXYZ>>();
        pcl::fromROSMsg(*msg, *pc_raw);
        pc_raw->header.frame_id = config_.lidar_frame;

        auto pc_filt = pcl::make_shared<pcl::PointCloud<pcl::PointXYZ>>();
        pc_filt->points.reserve(pc_raw->points.size());
        pc_filt->header = pc_raw->header;
        pc_filt->is_dense = pc_raw->is_dense;
        dist_filter(pc_raw, pc_filt, config_.max_range, config_.min_range);

        pc_undist->points.reserve(pc_filt->points.size());
        pc_undist->header = pc_filt->header;
        pc_undist->is_dense = pc_filt->is_dense;

        for (size_t i = 0; i < pc_filt->points.size(); ++i)
        {
            pc_undist->push_back(pc_filt->points[i]);
        }
    }

    // voxelize points old
    auto pc_vx_map = pcl::make_shared<pcl::PointCloud<PointType>>();
    pc_vx_map->points.reserve(pc_undist->points.size());
    pc_vx_map->header = pc_undist->header;
    pc_vx_map->is_dense = pc_undist->is_dense;
    if (config_.map_init_method != OFF && !map_initialized_)
        voxelize(pc_undist, pc_vx_map, config_.map_init_vox_l);
    else
        voxelize(pc_undist, pc_vx_map, config_.vox_l_map);
    auto pc_vx_icp = pcl::make_shared<pcl::PointCloud<PointType>>();
    pc_vx_icp->points.reserve(pc_vx_map->points.size());
    pc_vx_icp->header = pc_vx_map->header;
    pc_vx_icp->is_dense = pc_vx_map->is_dense;
    voxelize(pc_vx_map, pc_vx_icp, config_.vox_l_gicp);
    runtime_pp_t1 = std::chrono::high_resolution_clock::now();
    // ROS_DEBUG_STREAM_THROTTLE(1.0, "LIO preprocessing done: undist_points=" << pc_undist->size()
    //                                                                         << " map_vox_points=" << pc_vx_map->size()
    //                                                                         << " icp_vox_points=" << pc_vx_icp->size());

    runtime_ig_t0 = std::chrono::high_resolution_clock::now();
    auto [initial_guess, pose_diff] = getInitialGuess(msg->header.stamp);
    runtime_ig_t1 = std::chrono::high_resolution_clock::now();
    // ROS_DEBUG_STREAM_THROTTLE(1.0, "LIO initial guess ready");
    if (config_.map_init_method != OFF && !map_initialized_)
    {
        // ROS_INFO_THROTTLE(1.0, "Map initialization in progress. map_init_method=%d, initialized=%d", config_.map_init_method, map_initialized_);
        build_map(pc_vx_map, initial_guess, pose_diff, msg->header.stamp);
        return;
    }
    // _______________
    // register points
    Sophus::SE3d registered_pose;

    // apply metric here
    bool reg_suc = false;
    double matching_error = 0;
    runtime_gicp_t0 = std::chrono::high_resolution_clock::now();
    reg_suc = registerPointsGICP( // the magic function
        pc_vx_icp, 
        initial_guess, 
        registered_pose, 
        config_.gicp_kernel_value, 
        config_.gicp_max_corr_dist, 
        config_.gicp_max_it, 
        matching_error
    );
    runtime_gicp_t1 = std::chrono::high_resolution_clock::now();
    if (!reg_suc)
    {
        ROS_WARN_STREAM_THROTTLE(1.0, "LIO registration failed: matching_error=" << matching_error << ", scan stamp=" << msg->header.stamp);
    }
    // else
    // {
    //     ROS_DEBUG_STREAM_THROTTLE(1.0, "LIO registration success: matching_error=" << matching_error);
    // }

    // add points to ikd tree
    if (reg_suc)
    {
        auto pc_vx_map_tf = pcl::make_shared<pcl::PointCloud<pcl::PointXYZ>>();
        pc_vx_map_tf->points.reserve(pc_vx_map->points.size());
        pc_vx_map_tf->header = pc_vx_map->header;
        pc_vx_map_tf->is_dense = pc_vx_map->is_dense;
        pcl::transformPointCloud(*pc_vx_map, *pc_vx_map_tf, registered_pose.translation(), registered_pose.unit_quaternion(), false);

        runtime_map_t0 = std::chrono::high_resolution_clock::now();
        bool tree_was_empty = false;
        {
            std::lock_guard<std::mutex> map_lock(mtx_kdtree_);
            if (ikdtree_ptr_->Root_Node == nullptr)
            {
                tree_was_empty = true;
                ikdtree_ptr_->Build(pc_vx_map_tf->points);
            }
            else
            {
                ikdtree_ptr_->Add_Points(pc_vx_map_tf->points, true);
                int delete_count = 0;
                if (config_.sliding_map)
                {
                    move_map(delete_count, registered_pose);
                }
            }
        }
        runtime_map_t1 = std::chrono::high_resolution_clock::now();
        updateMapSnapshot(pc_vx_map_tf->points, msg->header.stamp, tree_was_empty);

        {
            std::lock_guard<std::mutex> pose_lock(mtx_pose_);
            poses_.push_back(registered_pose);
        }
        // Never used!
        // const auto model_deviation = initial_guess.inverse() * registered_pose;
        // adaptive_threshold_.UpdateModelDeviation(model_deviation);
    }
    else
    {
        {
            std::lock_guard<std::mutex> pose_lock(mtx_pose_);
            poses_.push_back(registered_pose);
        }
    }

    {
        std::lock_guard<std::mutex> pose_lock(mtx_pose_);
        if (poses_.empty())
            poses_.push_back(registered_pose);
    }

    publishOdometry(msg->header.stamp);
    if (config_.publish_traj || config_.publish_poses)
        publishPosesTraj(initial_guess, registered_pose, reg_suc, msg->header.stamp);

    runtime_t1 = std::chrono::high_resolution_clock::now();
    evaluation_msgs::Runtime runtime_msg;
    runtime_msg.header.stamp = msg->header.stamp;

    runtime_msg.total = std::chrono::duration<double, std::milli>(runtime_t1 - runtime_t0).count();
    runtime_msg.pp = std::chrono::duration<double, std::milli>(runtime_pp_t1 - runtime_pp_t0).count();
    runtime_msg.ig = std::chrono::duration<double, std::milli>(runtime_ig_t1 - runtime_ig_t0).count();
    runtime_msg.gicp = std::chrono::duration<double, std::milli>(runtime_gicp_t1 - runtime_gicp_t0).count();
    runtime_msg.map = std::chrono::duration<double, std::milli>(runtime_map_t1 - runtime_map_t0).count();

    evaluation_msgs::Error error_msg;
    error_msg.header.stamp = msg->header.stamp;

    error_msg.error = matching_error;
    error_msg.reg_suc = reg_suc;

    evaluation_msgs::Treesize treesize_msg;
    treesize_msg.header.stamp = msg->header.stamp;

    int32_t points_ikd_tree = 0;
    {
        std::lock_guard<std::mutex> map_lock(mtx_kdtree_);
        if (!(ikdtree_ptr_->Root_Node == nullptr))
        {
            points_ikd_tree = ikdtree_ptr_->validnum();
        }
    }
    treesize_msg.num_points = points_ikd_tree;
    treesize_msg.reg_suc = reg_suc;

    runtime_pub_.publish(runtime_msg);
    error_pub_.publish(error_msg);
    treesize_pub_.publish(treesize_msg);
    // if (config_.print_runtime)
    // {
    //     ROS_INFO_STREAM("Runtime (ms): " << (std::chrono::duration<double, std::milli>(runtime_t1 - runtime_t0)).count());
    //     ROS_INFO_STREAM("Runtime pp (ms): " << (std::chrono::duration<double, std::milli>(runtime_pp_t1 - runtime_pp_t0)).count());
    //     ROS_INFO_STREAM("Runtime ig (ms): " << (std::chrono::duration<double, std::milli>(runtime_ig_t1 - runtime_ig_t0)).count());
    //     ROS_INFO_STREAM("Runtime gicp (ms): " << (std::chrono::duration<double, std::milli>(runtime_gicp_t1 - runtime_gicp_t0)).count());
    //     ROS_INFO_STREAM("Runtime map (ms): " << (std::chrono::duration<double, std::milli>(runtime_map_t1 - runtime_map_t0)).count());
    // }
}

void LIONode::processIMU(const state_estimator_msgs::EstimatorConstPtr &msg)
{
    imu_meas_.stamp = msg->header.stamp.toSec();
    imu_meas_.ang_vel = tf2::quatRotate(imu2lidar_rot,
                                        tf2::Vector3(
                                            msg->imu.angular_velocity.x, msg->imu.angular_velocity.y, msg->imu.angular_velocity.z));
    imu_meas_.pose = Sophus::SE3d(
        Sophus::SE3d::QuaternionType(
            msg->pose.pose.orientation.w, msg->pose.pose.orientation.x, msg->pose.pose.orientation.y, msg->pose.pose.orientation.z),
        Sophus::SE3d::Point(
            msg->pose.pose.position.x, msg->pose.pose.position.y, msg->pose.pose.position.z));
    {
        std::lock_guard<std::mutex> lock(mtx_imu_);
        imu_buffer_.push_front(this->imu_meas_);
    }
    cv_imu_stamp_.notify_all();
}

void LIONode::processPose(const geometry_msgs::PoseStamped::ConstPtr &msg) {}

void LIONode::build_map(const pcl::PointCloud<pcl::PointXYZ>::Ptr &pc_in,
                        const Sophus::SE3d &pose,
                        const Sophus::SE3d &pose_diff,
                        const ros::Time &stamp)
{
    // Integrate incremental yaw (about global Z) from the relative pose
    const Eigen::Vector3d rotvec = pose_diff.so3().log(); // axis-angle (axis * angle), |rotvec| in [0, pi]
    const double dpitch = rotvec.x();
    const double droll = rotvec.y(); // signed rotation around Z [rad]
    static int count = 0;
    // applying moving_average filter
    d_roll_.push_back(droll);
    d_pitch_.push_back(dpitch);
    //ROS_INFO_STREAM_THROTTLE(0.1, "build_map: droll=" << droll << " dpitch=" << dpitch << " map_init_started=" << map_init_started_);
    if (!map_init_started_)
    {
        ROS_INFO_STREAM_THROTTLE(1.0, "Angle detection: angle_roll_=" << angle_roll_ << " angle_pitch_=" << angle_pitch_);
        if (angle_roll_ == 0)
        {
            if (d_roll_.size() > 5)
            {
                if (d_roll_sum_ == 0)
                    d_roll_sum_ = std::accumulate(d_roll_.begin(), d_roll_.end() - 1, 0.0);
                if (std::abs(droll - d_roll_sum_ / (d_roll_.size() - 1)) > 0.01)
                    angle_roll_ += droll;
                d_roll_sum_ = d_roll_sum_ - d_roll_.front() + d_roll_.back();
                d_roll_.pop_front();
            }
        }
        else
        {
            map_init_started_ = true;
            // ROS_INFO_STREAM("Roll motion detected! angle_roll_=" << angle_roll_);
            return;
        }

        if (angle_pitch_ == 0)
        {
            if (d_pitch_.size() > 5)
            {
                if (d_pitch_sum_ == 0)
                    d_pitch_sum_ = std::accumulate(d_pitch_.begin(), d_pitch_.end() - 1, 0.0);
                if (std::abs(dpitch - d_pitch_sum_ / (d_pitch_.size() - 1)) > 0.01)
                    angle_pitch_ += dpitch;
                d_pitch_sum_ = d_pitch_sum_ - d_pitch_.front() + d_pitch_.back();
                d_pitch_.pop_front();
            }
        }
        else
        {
            map_init_started_ = true;
            // ROS_INFO_STREAM("Pitch motion detected! angle_pitch_=" << angle_pitch_);
            return;
        }
    }
    else
    {
        angle_roll_ += droll;
        angle_pitch_ += dpitch;

        map_pc_buffer_.push_back(*pc_in);
        map_pose_buffer_.push_back(pose);
        std::vector<Eigen::Vector3d> points_tf;
        const auto &latest_pc = map_pc_buffer_.back();
        points_tf.resize(latest_pc.size());
        tbb::parallel_for(tbb::blocked_range<size_t>(0, latest_pc.size(), 512),
                          [&](const tbb::blocked_range<size_t> &range)
                          {
                              for (size_t i = range.begin(); i < range.end(); ++i)
                              {
                                  points_tf[i] = pose * Eigen::Vector3d(latest_pc.points[i].x, latest_pc.points[i].y, latest_pc.points[i].z);
                              }
                          });
        map_pc_eigen_buffer_.push_back(points_tf);
    }

    // ROS_INFO_STREAM_THROTTLE(1.0, "-----Init Map Graph (" << config_.map_init_angle << " deg)-----");
    // ROS_INFO_STREAM_THROTTLE(1.0, "Roll Angle: " << angle_roll_ / M_PI * 180);
    // ROS_INFO_STREAM_THROTTLE(1.0, "Pitch Angle: " << angle_pitch_ / M_PI * 180);

    // Detect completed full turns and keep remainder in angle_
    static int full_turns_roll = 0;
    static int full_turns_pitch = 0;
    static bool init_rotated = false;
    ROS_INFO_STREAM_THROTTLE(0.2, "Checking rotation thresholds: angle_roll_=" << std::abs(angle_roll_ * 180.0 / M_PI) << " vs " << (config_.map_init_angle));
    if (std::abs(angle_roll_) >= config_.map_init_angle / 180.0 * M_PI)
    {
        const int dir = (angle_roll_ > 0.0) ? 1 : -1; // +CCW, -CW
        angle_roll_ -= dir * 2.0 * M_PI;              // keep remainder for continued integration
        ++full_turns_roll;
        init_rotated = true;
        // ROS_INFO_STREAM("Full self-rotation (roll) detected (" << (dir > 0 ? "+" : "-") << "1), total=" << full_turns_roll);
    }
    if (std::abs(angle_pitch_) >= config_.map_init_angle / 180.0 * M_PI)
    {
        const int dir = (angle_pitch_ > 0.0) ? 1 : -1; // +CCW, -CW
        angle_pitch_ -= dir * 2.0 * M_PI;              // keep remainder for continued integration
        ++full_turns_pitch;
        init_rotated = true;
        // ROS_INFO_STREAM("Full self-rotation (pitch) detected (" << (dir > 0 ? "+" : "-") << "1), total=" << full_turns_pitch);
    }
    if (init_rotated)
    {
        int size = map_pose_buffer_.size();
        int k = std::max(1, (int)std::ceil(size / 12.0));
        int i = 0;
        auto pose_it = map_pose_buffer_.begin();
        auto pc_it = map_pc_buffer_.begin();
        std::vector<std::vector<Eigen::Vector3d>> eigen_buffer_reduced;
        std::vector<pcl::PointCloud<PointType>> pc_buffer_reduced;
        std::vector<Sophus::SE3d> pose_buffer_reduced;
        for (auto it = map_pc_eigen_buffer_.begin(); it != map_pc_eigen_buffer_.end(); it++, pose_it++, pc_it++)
        {
            if (i == k)
            {
                i = 0;
            }
            else
            {
                i++;
                continue;
            }
            eigen_buffer_reduced.push_back(*it);
            pc_buffer_reduced.push_back(*pc_it);
            pose_buffer_reduced.push_back(*pose_it);
        }
        if (config_.map_init_method == SLAM)
            performGraphSLAM(eigen_buffer_reduced, pose_buffer_reduced, config_.SLAM_min_corr, config_.SLAM_max_it, config_.SLAM_epsilon, config_.SLAM_max_dist_2);

        for (size_t i = 0; i < pc_buffer_reduced.size(); i++)
        {
            pcl::transformPointCloud(pc_buffer_reduced[i], pc_buffer_reduced[i], pose_buffer_reduced[i].translation(), pose_buffer_reduced[i].unit_quaternion());
            {
                std::lock_guard<std::mutex> map_lock(mtx_kdtree_);
                if (ikdtree_ptr_->Root_Node == nullptr)
                {
                    ikdtree_ptr_->Build(pc_buffer_reduced[i].points);
                }
                else
                {
                    int num_points = ikdtree_ptr_->Add_Points(pc_buffer_reduced[i].points, true);
                    ROS_INFO_STREAM(num_points << " points added to the ikd-Tree.");
                }
            }
        }
        updateMapSnapshot(PointVector(), stamp, true);
        map_initialized_ = true;
    }
}

/*---------------------------
|   PUBLISHING FUNCTIONS    |
---------------------------*/

void LIONode::updateMapSnapshot(const PointVector &added, const ros::Time &stamp, bool force_full)
{
    using Key = MapSnapshot::Key;
    auto &store = lio_gf_nodelet_manager::SharedIKDTreeStore::instance();

    bool wanted = false;
    switch (config_.map_snapshot)
    {
    case SnapshotMode::ON:
        wanted = true;
        break;
    case SnapshotMode::AUTO:
        wanted = store.hasRecentConsumer(config_.map_snapshot_timeout);
        break;
    case SnapshotMode::OFF:
        break;
    }
    if (!wanted)
    {
        // Changes are not tracked while nobody asks, so a kept snapshot would go stale -> drop it, rebuild on demand.
        map_snapshot_.reset();
        cub_needrm_.clear();
        return;
    }

    std::lock_guard<std::mutex> map_lock(mtx_kdtree_);
    if (ikdtree_ptr_->Root_Node == nullptr)
    {
        cub_needrm_.clear();
        return;
    }

    const float bs = config_.map_snapshot_block_size;
    std::shared_ptr<MapSnapshot> next;
    if (force_full || !map_snapshot_ || map_snapshot_->blockSize() != bs)
    {
        // Full build: bucket all valid tree points into blocks
        PointVector all;
        ikdtree_ptr_->flatten(ikdtree_ptr_->Root_Node, all, NOT_RECORD);
        std::unordered_map<Key, std::shared_ptr<MapSnapshot::Block>, MapSnapshot::KeyHash> buckets;
        next = std::make_shared<MapSnapshot>(bs);
        for (const auto &pt : all)
        {
            auto &blk = buckets[next->keyOf(pt)];
            if (!blk)
                blk = std::make_shared<MapSnapshot::Block>();
            blk->push_back(pt);
        }
        for (auto &kv : buckets)
            next->setBlock(kv.first, kv.second);
    }
    else
    {
        // Incremental update: copy the block table (blocks themselves are shared) and refresh the dirty blocks
        next = std::make_shared<MapSnapshot>(*map_snapshot_);
        std::unordered_set<Key, MapSnapshot::KeyHash> dirty;
        // Downsampling in Add_Points can remove tree points within ikd_downsample_l of an added point,
        // which may lie in a neighbouring block -> mark all blocks within that margin.
        const float margin = std::max(config_.ikd_downsample_l, 0.0f) + 1e-3f;
        for (const auto &pt : added)
        {
            const Key kmin = next->keyOf(pt.x - margin, pt.y - margin, pt.z - margin);
            const Key kmax = next->keyOf(pt.x + margin, pt.y + margin, pt.z + margin);
            for (int32_t i = kmin[0]; i <= kmax[0]; ++i)
                for (int32_t j = kmin[1]; j <= kmax[1]; ++j)
                    for (int32_t k = kmin[2]; k <= kmax[2]; ++k)
                        dirty.insert(Key{{i, j, k}});
        }
        // Blocks overlapping a region deleted by the sliding map
        for (const auto &box : cub_needrm_)
        {
            for (const auto &kv : next->blocks())
            {
                const Key &key = kv.first;
                bool overlap = true;
                for (int d = 0; d < 3 && overlap; ++d)
                    overlap = box.vertex_max[d] >= key[d] * bs - 1e-3f && box.vertex_min[d] <= (key[d] + 1) * bs + 1e-3f;
                if (overlap)
                    dirty.insert(key);
            }
        }
        PointVector found;
        for (const auto &key : dirty)
        {
            BoxPointType box;
            for (int d = 0; d < 3; ++d)
            {
                box.vertex_min[d] = key[d] * bs - 1e-3f;
                box.vertex_max[d] = (key[d] + 1) * bs + 1e-3f;
            }
            found.clear();
            ikdtree_ptr_->Box_Search(box, found);
            // the search box is slightly enlarged, so keep only the points that belong to this block
            auto blk = std::make_shared<MapSnapshot::Block>();
            blk->reserve(found.size());
            for (const auto &pt : found)
                if (next->keyOf(pt) == key)
                    blk->push_back(pt);
            next->setBlock(key, std::move(blk));
        }
    }
    cub_needrm_.clear();

    store.publish<MapSnapshot>(next, stamp, config_.odom_frame, static_cast<uint64_t>(next->size()));
    map_snapshot_ = std::move(next);
}

void LIONode::publishOdometry(const ros::Time &stamp)
{
    geometry_msgs::TransformStamped transform_msg;
    transform_msg.header.stamp = stamp;
    transform_msg.header.frame_id = config_.lidar_frame;
    transform_msg.child_frame_id = config_.odom_frame;
    Sophus::SE3d pose;
    {
        std::lock_guard<std::mutex> pose_lock(mtx_pose_);
        pose = poses_.empty() ? Sophus::SE3d() : poses_.back().inverse();
    }
    transform_msg.transform = sophusToTransform(pose);
    tf2_broadcaster_.sendTransform(transform_msg);
}

void LIONode::publishPosesTraj(const Sophus::SE3d &initial_guess, const Sophus::SE3d &registered_pose, bool reg_suc, const ros::Time &stamp)
{
    geometry_msgs::PoseStamped pose_msg;
    pose_msg.header.stamp = stamp;
    pose_msg.header.frame_id = config_.odom_frame;
    if (config_.publish_traj)
    {
        if (reg_suc)
            pose_msg.pose = sophusToPose(registered_pose);
        else
            pose_msg.pose = sophusToPose(initial_guess);
        all_path_msg_.poses.push_back(pose_msg);
        // Each publish copies/serialises the whole (ever-growing) path, so skip it without listeners
        if (traj_all_pub_.getNumSubscribers() > 0)
            traj_all_pub_.publish(all_path_msg_);

        pose_msg.pose = sophusToPose(registered_pose);
        all_path2_msg_.poses.push_back(pose_msg);
        // Each publish copies/serialises the whole (ever-growing) path, so skip it without listeners
        if (traj_all2_pub_.getNumSubscribers() > 0)
            traj_all2_pub_.publish(all_path2_msg_);

        if (reg_suc)
        {
            pose_msg.pose = sophusToPose(registered_pose);
            reg_path_msg_.poses.push_back(pose_msg);
        }
        // Each publish copies/serialises the whole (ever-growing) path, so skip it without listeners
        if (traj_reg_pub_.getNumSubscribers() > 0)
            traj_reg_pub_.publish(reg_path_msg_);
    }
    if (config_.publish_poses)
    {
        state_estimator_msgs::Estimator est_msg;
        est_msg.header.stamp = stamp;
        est_msg.header.frame_id = config_.odom_frame;

        if (reg_suc)
        {
            pose_msg.pose = sophusToPose(registered_pose);
            est_msg.pose = pose_msg;
            pose_reg_pub_.publish(est_msg);

            // Dedicated trigger topic with unambiguous PoseStamped type.
            pose_reg_stamped_pub_.publish(pose_msg);
        }

        pose_msg.pose = sophusToPose(registered_pose);
        est_msg.pose = pose_msg;
        pose_all_pub_.publish(est_msg);

        pose_msg.pose = sophusToPose(initial_guess);
        nav_msgs::Path init_pose_msg;
        init_pose_msg.header.stamp = stamp;
        init_pose_msg.header.frame_id = config_.odom_frame;
        init_pose_msg.poses.push_back(pose_msg);
        init_pose_pub_.publish(init_pose_msg);
    }
}