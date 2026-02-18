/*
    FILE: dynamicDetector.cpp
    ---------------------------------
    function implementation of dynamic obstacle detector - ROS2 Humble
*/
#include <onboard_detector/dynamicDetector.h>
#include <rmw/qos_profiles.h>
#include <cmath>

using namespace std;


namespace onboardDetector{
    
    dynamicDetector::dynamicDetector() : Node("dynamic_detector_node") {
        this->ns_ = "onboard_detector";
        this->hint_ = "[onboardDetector]";
        this->initParam();
        // registerPub() and registerCallback() use shared_from_this(),
        // must be called after shared_ptr is fully constructed
    }
    
    void dynamicDetector::init() {
        this->registerPub();
        this->registerCallback();
    }

    void dynamicDetector::initParam(){
    
        this->declare_parameter(this->ns_ + "/lidar_pointcloud_topic", "/cloud_registered");
        this->lidarTopicName_ = this->get_parameter(this->ns_ + "/lidar_pointcloud_topic").as_string();
        RCLCPP_INFO(this->get_logger(), "%s: LiDAR topic: %s", this->hint_.c_str(), this->lidarTopicName_.c_str());

// body to lidar transform
    std::vector<double> lidarRange;
    this->declare_parameter(this->ns_ + "/lidar_range", std::vector<double>{5.0, 5.0, 3.0}); // x, y, z
    lidarRange = this->get_parameter(this->ns_ + "/lidar_range").as_double_array();
    if(lidarRange.size() == 3){
        this->localLidarRange_ = Eigen::Vector3d(lidarRange[0], lidarRange[1], lidarRange[2]);
    } else {
        this->localLidarRange_ = Eigen::Vector3d(5.0, 5.0, 2.0); // 默认值
        RCLCPP_WARN(this->get_logger(), "Lidar range parameter invalid, using default.");
    }

    std::vector<double> body2LidarVec;
    this->declare_parameter(this->ns_ + "/body_to_lidar", std::vector<double>(16, 0.0));
    body2LidarVec = this->get_parameter(this->ns_ + "/body_to_lidar").as_double_array();
    if (body2LidarVec.size() == 16){
    for (int i=0; i<4; ++i)
    for (int j=0; j<4; ++j)
        this->body2Lidar_(i, j) = body2LidarVec[i * 4 + j];
    } else {
        RCLCPP_ERROR(this->get_logger(), "Check body to lidar matrix!");
    }

    // LiDAR DBSCAN params
    this->declare_parameter(this->ns_ + "/lidar_DBSCAN_min_points", 10);
    this->lidarDBMinPoints_ = this->get_parameter(this->ns_ + "/lidar_DBSCAN_min_points").as_int();

    this->declare_parameter(this->ns_ + "/lidar_DBSCAN_epsilon", 0.2);
    this->lidarDBEpsilon_ = this->get_parameter(this->ns_ + "/lidar_DBSCAN_epsilon").as_double();

    this->declare_parameter(this->ns_ + "/gaussian_downsample_rate", 5);
    this->gaussianDownSampleRate_ = this->get_parameter(this->ns_ + "/gaussian_downsample_rate").as_int();

    this->declare_parameter(this->ns_ + "/downsample_threshold", 4000);
    this->downSampleThresh_ = this->get_parameter(this->ns_ + "/downsample_threshold").as_int();

    
        // localization mode
        this->declare_parameter(this->ns_ + "/localization_mode", 0);
        this->localizationMode_ = this->get_parameter(this->ns_ + "/localization_mode").as_int();
        RCLCPP_INFO(this->get_logger(), "%s: Localizaiton mode: pose (0)/odom (1). Your option: %d", 
                    this->hint_.c_str(), this->localizationMode_);

        // depth topic name
        this->declare_parameter(this->ns_ + "/depth_image_topic", "/camera/depth/image_raw");
        this->depthTopicName_ = this->get_parameter(this->ns_ + "/depth_image_topic").as_string();
        RCLCPP_INFO(this->get_logger(), "%s: Depth topic: %s", this->hint_.c_str(), this->depthTopicName_.c_str());

        // aligned depth topic name
        this->declare_parameter(this->ns_ + "/aligned_depth_image_topic", "/camera/aligned_depth_to_color/image_raw");
        this->alignedDepthTopicName_ = this->get_parameter(this->ns_ + "/aligned_depth_image_topic").as_string();
        RCLCPP_INFO(this->get_logger(), "%s: Aligned depth topic: %s", this->hint_.c_str(), this->alignedDepthTopicName_.c_str());

        if (this->localizationMode_ == 0){
            // pose topic name
            this->declare_parameter(this->ns_ + "/pose_topic", "/CERLAB/quadcopter/pose");
            this->poseTopicName_ = this->get_parameter(this->ns_ + "/pose_topic").as_string();
            RCLCPP_INFO(this->get_logger(), "%s: Pose topic: %s", this->hint_.c_str(), this->poseTopicName_.c_str());
        }

        if (this->localizationMode_ == 1 || this->localizationMode_ == 2){
            // odom topic name (mode 1: nav_msgs/Odometry, mode 2: px4_msgs/VehicleOdometry)
            std::string default_odom = (this->localizationMode_ == 2) ? "/fmu/out/vehicle_odometry" : "/CERLAB/quadcopter/odom";
            this->declare_parameter(this->ns_ + "/odom_topic", default_odom);
            this->odomTopicName_ = this->get_parameter(this->ns_ + "/odom_topic").as_string();
            RCLCPP_INFO(this->get_logger(), "%s: Odom topic (%s): %s", this->hint_.c_str(), 
                        (this->localizationMode_ == 2 ? "PX4" : "nav_msgs"), this->odomTopicName_.c_str());
        }

        std::vector<double> depthIntrinsics;
        this->declare_parameter(this->ns_ + "/depth_intrinsics", std::vector<double>{0.0, 0.0, 0.0, 0.0});
        depthIntrinsics = this->get_parameter(this->ns_ + "/depth_intrinsics").as_double_array();
        
        if (depthIntrinsics.size() != 4){
            RCLCPP_ERROR(this->get_logger(), "%s: Please check camera intrinsics!", this->hint_.c_str());
            rclcpp::shutdown();
        }
        else{
            this->fx_ = depthIntrinsics[0];
            this->fy_ = depthIntrinsics[1];
            this->cx_ = depthIntrinsics[2];
            this->cy_ = depthIntrinsics[3];
            RCLCPP_INFO(this->get_logger(), "%s: fx, fy, cx, cy: [%f, %f, %f, %f]", 
                       this->hint_.c_str(), this->fx_, this->fy_, this->cx_, this->cy_);
        }

        // depth scale factor
        this->declare_parameter(this->ns_ + "/depth_scale_factor", 1000.0);
        this->depthScale_ = this->get_parameter(this->ns_ + "/depth_scale_factor").as_double();
        RCLCPP_INFO(this->get_logger(), "%s: Depth scale factor: %f", this->hint_.c_str(), this->depthScale_);

        // depth min value
        this->declare_parameter(this->ns_ + "/depth_min_value", 0.2);
        this->depthMinValue_ = this->get_parameter(this->ns_ + "/depth_min_value").as_double();
        RCLCPP_INFO(this->get_logger(), "%s: Depth min value: %f", this->hint_.c_str(), this->depthMinValue_);

        // depth max value
        this->declare_parameter(this->ns_ + "/depth_max_value", 5.0);
        this->depthMaxValue_ = this->get_parameter(this->ns_ + "/depth_max_value").as_double();
        RCLCPP_INFO(this->get_logger(), "%s: Depth depth max value: %f", this->hint_.c_str(), this->depthMaxValue_);

        // depth filter margin
        this->declare_parameter(this->ns_ + "/depth_filter_margin", 0);
        this->depthFilterMargin_ = this->get_parameter(this->ns_ + "/depth_filter_margin").as_int();
        RCLCPP_INFO(this->get_logger(), "%s: Depth filter margin: %d", this->hint_.c_str(), this->depthFilterMargin_);

        // depth skip pixel
        this->declare_parameter(this->ns_ + "/depth_skip_pixel", 1);
        this->skipPixel_ = this->get_parameter(this->ns_ + "/depth_skip_pixel").as_int();
        RCLCPP_INFO(this->get_logger(), "%s: Depth skip pixel: %d", this->hint_.c_str(), this->skipPixel_);

        // ------------------------------------------------------------------------------------
        // depth image columns
        this->declare_parameter(this->ns_ + "/image_cols", 640);
        this->imgCols_ = this->get_parameter(this->ns_ + "/image_cols").as_int();
        RCLCPP_INFO(this->get_logger(), "%s: Depth image columns: %d", this->hint_.c_str(), this->imgCols_);

        // depth image rows
        this->declare_parameter(this->ns_ + "/image_rows", 480);
        this->imgRows_ = this->get_parameter(this->ns_ + "/image_rows").as_int();
        RCLCPP_INFO(this->get_logger(), "%s: Depth image rows: %d", this->hint_.c_str(), this->imgRows_);
        
        this->projPoints_.resize(this->imgCols_ * this->imgRows_ / (this->skipPixel_ * this->skipPixel_));
        this->pointsDepth_.resize(this->imgCols_ * this->imgRows_ / (this->skipPixel_ * this->skipPixel_));
        // ------------------------------------------------------------------------------------


        // transform matrix: body to camera
        std::vector<double> body2CamVec;
        this->declare_parameter(this->ns_ + "/body_to_camera", std::vector<double>(16, 0.0));
        body2CamVec = this->get_parameter(this->ns_ + "/body_to_camera").as_double_array();
        
        if (body2CamVec.size() != 16){
            RCLCPP_ERROR(this->get_logger(), "[dynamicDetector]: Please check body to camera matrix!");
        }
        else{
            for (int i=0; i<4; ++i){
                for (int j=0; j<4; ++j){
                    this->body2CamDepth_(i, j) = body2CamVec[i * 4 + j];
                }
            }
        }
        
        std::vector<double> colorIntrinsics;
        this->declare_parameter(this->ns_ + "/color_intrinsics", std::vector<double>{0.0, 0.0, 0.0, 0.0});
        colorIntrinsics = this->get_parameter(this->ns_ + "/color_intrinsics").as_double_array();
        
        if (colorIntrinsics.size() != 4){
            RCLCPP_ERROR(this->get_logger(), "%s: Please check camera intrinsics!", this->hint_.c_str());
            rclcpp::shutdown();
        }
        else{
            this->fxC_ = colorIntrinsics[0];
            this->fyC_ = colorIntrinsics[1];
            this->cxC_ = colorIntrinsics[2];
            this->cyC_ = colorIntrinsics[3];
            RCLCPP_INFO(this->get_logger(), "%s: fxC, fyC, cxC, cyC: [%f, %f, %f, %f]", 
                       this->hint_.c_str(), this->fxC_, this->fyC_, this->cxC_, this->cyC_);
        }

        // transform matrix: body to camera color
        std::vector<double> body2CamColorVec;
        this->declare_parameter(this->ns_ + "/body_to_camera_color", std::vector<double>(16, 0.0));
        body2CamColorVec = this->get_parameter(this->ns_ + "/body_to_camera_color").as_double_array();
        
        if (body2CamColorVec.size() != 16){
            RCLCPP_ERROR(this->get_logger(), "[dynamicDetector]: Please check body to camera color matrix!");
        }
        else{
            for (int i=0; i<4; ++i){
                for (int j=0; j<4; ++j){
                    this->body2CamColor_(i, j) = body2CamColorVec[i * 4 + j];
                }
            }
        }

        // Raycast max length
        this->declare_parameter(this->ns_ + "/raycast_max_length", 5.0);
        this->raycastMaxLength_ = this->get_parameter(this->ns_ + "/raycast_max_length").as_double();
        RCLCPP_INFO(this->get_logger(), "%s: Raycast max length: %f", this->hint_.c_str(), this->raycastMaxLength_);

        // min num of points for a voxel to be occupied in voxel filter
        this->declare_parameter(this->ns_ + "/voxel_occupied_thresh", 10.0);
        this->voxelOccThresh_ = this->get_parameter(this->ns_ + "/voxel_occupied_thresh").as_double();
        RCLCPP_INFO(this->get_logger(), "%s: min num of points for a voxel to be occupied in voxel filter is set to be: %f", 
                   this->hint_.c_str(), this->voxelOccThresh_);

        // ground height
        this->declare_parameter(this->ns_ + "/ground_height", 0.1);
        this->groundHeight_ = this->get_parameter(this->ns_ + "/ground_height").as_double();
        RCLCPP_INFO(this->get_logger(), "%s: Ground height is set to: %f", this->hint_.c_str(), this->groundHeight_);

        // roof height (upper limit for obstacle detection)
        this->declare_parameter(this->ns_ + "/roof_height", 2.0);
        this->roofHeight_ = this->get_parameter(this->ns_ + "/roof_height").as_double();
        RCLCPP_INFO(this->get_logger(), "%s: Roof height is set to: %f", this->hint_.c_str(), this->roofHeight_);

        // minimum number of points in each cluster
        this->declare_parameter(this->ns_ + "/dbscan_min_points_cluster", 18);
        this->dbMinPointsCluster_ = this->get_parameter(this->ns_ + "/dbscan_min_points_cluster").as_int();
        RCLCPP_INFO(this->get_logger(), "%s: DBSCAN Minimum point in each cluster is set to: %d", this->hint_.c_str(), this->dbMinPointsCluster_);

        // search range
        this->declare_parameter(this->ns_ + "/dbscan_search_range_epsilon", 0.3);
        this->dbEpsilon_ = this->get_parameter(this->ns_ + "/dbscan_search_range_epsilon").as_double();
        RCLCPP_INFO(this->get_logger(), "%s: DBSCAN epsilon is set to: %f", this->hint_.c_str(), this->dbEpsilon_);

        // IOU threshold
        this->declare_parameter(this->ns_ + "/filtering_BBox_IOU_threshold", 0.5);
        this->boxIOUThresh_ = this->get_parameter(this->ns_ + "/filtering_BBox_IOU_threshold").as_double();
        RCLCPP_INFO(this->get_logger(), "%s: The threshold for bounding box IOU filtering is set to: %f", this->hint_.c_str(), this->boxIOUThresh_);

        // YOLO overwrite distance
        this->declare_parameter(this->ns_ + "/yolo_overwrite_distance", 3.5);
        this->yoloOverwriteDistance_ = this->get_parameter(this->ns_ + "/yolo_overwrite_distance").as_double();
        RCLCPP_INFO(this->get_logger(), "%s: The YOLO overwrite distance is set to: %f", this->hint_.c_str(), this->yoloOverwriteDistance_);

        // tracking history size
        this->declare_parameter(this->ns_ + "/history_size", 5);
        this->histSize_ = this->get_parameter(this->ns_ + "/history_size").as_int();
        RCLCPP_INFO(this->get_logger(), "%s: The history for tracking is set to: %d", this->hint_.c_str(), this->histSize_);

        // time difference
        this->declare_parameter(this->ns_ + "/time_difference", 0.033);
        this->dt_ = this->get_parameter(this->ns_ + "/time_difference").as_double();
        this->actualDt_ = this->dt_;  // 初始值使用配置值，后续用实际测量值替代
        this->lastPipelineWallTime_ = std::chrono::steady_clock::now();
        RCLCPP_INFO(this->get_logger(), "%s: The time difference for the system is set to: %f", this->hint_.c_str(), this->dt_);

        // similarity threshold for data association 
        this->declare_parameter(this->ns_ + "/similarity_threshold", 0.9);
        this->simThresh_ = this->get_parameter(this->ns_ + "/similarity_threshold").as_double();
        RCLCPP_INFO(this->get_logger(), "%s: The similarity threshold for data association is set to: %f", this->hint_.c_str(), this->simThresh_);

        // frame skip parameter
        this->declare_parameter(this->ns_ + "/frame_skip", 5);
        this->skipFrame_ = this->get_parameter(this->ns_ + "/frame_skip").as_int();
        RCLCPP_INFO(this->get_logger(), "%s: The frames skipped in classification when comparing two point clouds is set to: %d", this->hint_.c_str(), this->skipFrame_);

        // velocity threshold for dynamic classification
        this->declare_parameter(this->ns_ + "/dynamic_velocity_threshold", 0.35);
        this->dynaVelThresh_ = this->get_parameter(this->ns_ + "/dynamic_velocity_threshold").as_double();
        RCLCPP_INFO(this->get_logger(), "%s: The velocity threshold for dynamic classification is set to: %f", this->hint_.c_str(), this->dynaVelThresh_);

        // voting threshold for dynamic classification (continue below)
        this->declare_parameter(this->ns_ + "/dynamic_voting_threshold", 0.8);
        this->dynaVoteThresh_ = this->get_parameter(this->ns_ + "/dynamic_voting_threshold").as_double();
        RCLCPP_INFO(this->get_logger(), "%s: The voting threshold for dynamic classification is set to: %f", this->hint_.c_str(), this->dynaVoteThresh_);

        // if the percentage of skipped points(because of being out of previous FOV) are higher than this, it will not be voted as dynamic
        this->declare_parameter(this->ns_ + "/maximum_skip_ratio", 0.5);
        this->maxSkipRatio_ = this->get_parameter(this->ns_ + "/maximum_skip_ratio").as_double();
        RCLCPP_INFO(this->get_logger(), "%s: The upper limit of points skipping in classification is set to: %f", this->hint_.c_str(), this->maxSkipRatio_);

        // History threshold for fixing box size
        this->declare_parameter(this->ns_ + "/fix_size_history_threshold", 10);
        this->fixSizeHistThresh_ = this->get_parameter(this->ns_ + "/fix_size_history_threshold").as_int();
        RCLCPP_INFO(this->get_logger(), "%s: History threshold for fixing size parameter is set to: %d", this->hint_.c_str(), this->fixSizeHistThresh_);

        // Dimension threshold for fixing box size
        this->declare_parameter(this->ns_ + "/fix_size_dimension_threshold", 0.4);
        this->fixSizeDimThresh_ = this->get_parameter(this->ns_ + "/fix_size_dimension_threshold").as_double();
        RCLCPP_INFO(this->get_logger(), "%s: Dimension threshold for fixing size parameter is set to: %f", this->hint_.c_str(), this->fixSizeDimThresh_);

        // covariance for Kalman Filter
        this->declare_parameter(this->ns_ + "/e_p", 0.5);
        this->eP_ = this->get_parameter(this->ns_ + "/e_p").as_double();
        RCLCPP_INFO(this->get_logger(), "%s: The covariance for kalman filter is set to: %f", this->hint_.c_str(), this->eP_);

        // noise for prediction for position in Kalman Filter
        this->declare_parameter(this->ns_ + "/e_q_pos", 0.5);
        this->eQPos_ = this->get_parameter(this->ns_ + "/e_q_pos").as_double();
        RCLCPP_INFO(this->get_logger(), "%s: The noise for prediction for position in Kalman Filter is set to: %f", this->hint_.c_str(), this->eQPos_);

        // noise for prediction for velocity in Kalman Filter
        this->declare_parameter(this->ns_ + "/e_q_vel", 0.5);
        this->eQVel_ = this->get_parameter(this->ns_ + "/e_q_vel").as_double();
        RCLCPP_INFO(this->get_logger(), "%s: The noise for prediction for velocity in Kalman Filter is set to: %f", this->hint_.c_str(), this->eQVel_);

        // noise for prediction in Kalman Filter
        this->declare_parameter(this->ns_ + "/e_q_acc", 0.5);
        this->eQAcc_ = this->get_parameter(this->ns_ + "/e_q_acc").as_double();
        RCLCPP_INFO(this->get_logger(), "%s: The noise for prediction for acceleration in Kalman Filter is set to: %f", this->hint_.c_str(), this->eQAcc_);

        // noise for measurement for position in Kalman Filter
        this->declare_parameter(this->ns_ + "/e_r_pos", 0.5);
        this->eRPos_ = this->get_parameter(this->ns_ + "/e_r_pos").as_double();
        RCLCPP_INFO(this->get_logger(), "%s: The noise for measurement for position in Kalman Filter is set to: %f", this->hint_.c_str(), this->eRPos_);

        // noise for measurement for velocity in Kalman Filter
        this->declare_parameter(this->ns_ + "/e_r_vel", 0.5);
        this->eRVel_ = this->get_parameter(this->ns_ + "/e_r_vel").as_double();
        RCLCPP_INFO(this->get_logger(), "%s: The noise for measurement for velocity in Kalman Filter is set to: %f", this->hint_.c_str(), this->eRVel_);

        // noise for measurement for acceleration in Kalman Filter
        this->declare_parameter(this->ns_ + "/e_r_acc", 0.5);
        this->eRAcc_ = this->get_parameter(this->ns_ + "/e_r_acc").as_double();
        RCLCPP_INFO(this->get_logger(), "%s: The noise for measurement for acceleration in Kalman Filter is set to: %f", this->hint_.c_str(), this->eRAcc_);

        // num of frames used in KF for observation
        this->declare_parameter(this->ns_ + "/kalman_filter_averaging_frames", 10);
        this->kfAvgFrames_ = this->get_parameter(this->ns_ + "/kalman_filter_averaging_frames").as_int();
        RCLCPP_INFO(this->get_logger(), "%s: Number of frames used in KF for observation is set to: %d", this->hint_.c_str(), this->kfAvgFrames_);

        // frames to force dynamic
        this->declare_parameter(this->ns_ + "/frames_force_dynamic", 20);
        this->forceDynaFrames_ = this->get_parameter(this->ns_ + "/frames_force_dynamic").as_int();
        RCLCPP_INFO(this->get_logger(), "%s: Threshold for forcing dynamic obstacles is set to: %d", this->hint_.c_str(), this->forceDynaFrames_);

        this->declare_parameter(this->ns_ + "/frames_force_dynamic_check_range", 30);
        this->forceDynaCheckRange_ = this->get_parameter(this->ns_ + "/frames_force_dynamic_check_range").as_int();
        RCLCPP_INFO(this->get_logger(), "%s: Range of searching dynamic obstacles in box history is set to: %d", this->hint_.c_str(), this->forceDynaCheckRange_);

        // dynamic consistency check
        this->declare_parameter(this->ns_ + "/dynamic_consistency_threshold", 3);
        this->dynamicConsistThresh_ = this->get_parameter(this->ns_ + "/dynamic_consistency_threshold").as_int();
        RCLCPP_INFO(this->get_logger(), "%s: Threshold for dynamic consistency check is set to: %d", this->hint_.c_str(), this->dynamicConsistThresh_);

        if ( this->histSize_ < this->forceDynaCheckRange_+1){
            RCLCPP_ERROR(this->get_logger(), "history length is too short to perform force-dynamic");
        }

        // max object size for filtering (与 ROS1 一致)
        std::vector<double> maxObjectSizeTemp;
        this->declare_parameter(this->ns_ + "/max_object_size", std::vector<double>());
        maxObjectSizeTemp = this->get_parameter(this->ns_ + "/max_object_size").as_double_array();
        if (maxObjectSizeTemp.size() >= 3){
            this->maxObjectSize_(0) = maxObjectSizeTemp[0];
            this->maxObjectSize_(1) = maxObjectSizeTemp[1];
            this->maxObjectSize_(2) = maxObjectSizeTemp[2];
            RCLCPP_INFO(this->get_logger(), "%s: Max object size threshold is set to: [%f, %f, %f]", 
                        this->hint_.c_str(), maxObjectSizeTemp[0], maxObjectSizeTemp[1], maxObjectSizeTemp[2]);
        } else {
            this->maxObjectSize_ = Eigen::Vector3d(2.0, 2.0, 2.0);
            RCLCPP_INFO(this->get_logger(), "%s: No max object size threshold found. Use default: [2.0, 2.0, 2.0].", this->hint_.c_str());
        }

        // constrain target object size
        this->declare_parameter(this->ns_ + "/constrain_size", false);
        this->constrainSize_ = this->get_parameter(this->ns_ + "/constrain_size").as_bool();
        RCLCPP_INFO(this->get_logger(), "%s: Target object constrain is set to: %s", this->hint_.c_str(), this->constrainSize_ ? "true" : "false");

        // object target sizes
        std::vector<double> targetObjectSizeTemp;
        this->declare_parameter(this->ns_ + "/target_object_size", std::vector<double>());
        targetObjectSizeTemp = this->get_parameter(this->ns_ + "/target_object_size").as_double_array();
        if (targetObjectSizeTemp.empty()){
            RCLCPP_INFO(this->get_logger(), "%s: No target object size found. Do not apply target object size.", this->hint_.c_str());
        }
        else{
            for (size_t i=0; i<targetObjectSizeTemp.size(); i+=3){
                Eigen::Vector3d targetSize (targetObjectSizeTemp[i+0], targetObjectSizeTemp[i+1], targetObjectSizeTemp[i+2]);
                this->targetObjectSize_.push_back(targetSize);
                RCLCPP_INFO(this->get_logger(), "%s: target object size is set to: [%f, %f, %f]", this->hint_.c_str(), targetObjectSizeTemp[i+0], targetObjectSizeTemp[i+1], targetObjectSizeTemp[i+2]);
            }
        }
    }

    // --- 修改后的 registerPub ---
void dynamicDetector::registerPub(){
    // 1. Image Transport
    auto img_transport = std::make_shared<image_transport::ImageTransport>(shared_from_this());
    
    // UV detector pubs
    this->uvDepthMapPub_ = std::make_shared<image_transport::Publisher>(
        img_transport->advertise(this->ns_ + "/detected_depth_map", 1));
    this->uDepthMapPub_ = std::make_shared<image_transport::Publisher>(
        img_transport->advertise(this->ns_ + "/detected_u_depth_map", 1));
    this->uvBirdViewPub_ = std::make_shared<image_transport::Publisher>(
        img_transport->advertise(this->ns_ + "/bird_view", 1));
    this->detectedAlignedDepthImgPub_ = std::make_shared<image_transport::Publisher>(
        img_transport->advertise(this->ns_ + "/detected_aligned_depth_map_yolo", 1));

    // 2. Standard Publishers
    this->uvBBoxesPub_ = this->create_publisher<visualization_msgs::msg::MarkerArray>(
        this->ns_ + "/uv_bboxes", 10);
    this->dynamicPointsPub_ = this->create_publisher<sensor_msgs::msg::PointCloud2>(
        this->ns_ + "/dynamic_point_cloud", 10);
    this->filteredPointsPub_ = this->create_publisher<sensor_msgs::msg::PointCloud2>(
        this->ns_ + "/filtered_depth_cloud", 10);
    this->dbBBoxesPub_ = this->create_publisher<visualization_msgs::msg::MarkerArray>(
        this->ns_ + "/dbscan_bboxes", 10);
    this->yoloBBoxesPub_ = this->create_publisher<visualization_msgs::msg::MarkerArray>(
        this->ns_ + "/yolo_3d_bboxes", 10);
    this->filteredBBoxesPub_ = this->create_publisher<visualization_msgs::msg::MarkerArray>(
        this->ns_ + "/filtered_bboxes", 10);
    this->trackedBBoxesPub_ = this->create_publisher<visualization_msgs::msg::MarkerArray>(
        this->ns_ + "/tracked_bboxes", 10);
    this->dynamicBBoxesPub_ = this->create_publisher<visualization_msgs::msg::MarkerArray>(
        this->ns_ + "/dynamic_bboxes", 10);
    this->historyTrajPub_ = this->create_publisher<visualization_msgs::msg::MarkerArray>(
        this->ns_ + "/history_trajectories", 10);
    this->velVisPub_ = this->create_publisher<visualization_msgs::msg::MarkerArray>(
        this->ns_ + "/velocity_visualizaton", 10);

    // 3. LiDAR Publishers (你之前补全的部分，确保在这里)
    this->lidarBBoxesPub_ = this->create_publisher<visualization_msgs::msg::MarkerArray>(
        this->ns_ + "/lidar_bboxes", 10);
    this->lidarClustersPub_ = this->create_publisher<sensor_msgs::msg::PointCloud2>(
        this->ns_ + "/lidar_clusters", 10);
    this->downSamplePointsPub_ = this->create_publisher<sensor_msgs::msg::PointCloud2>(
        this->ns_ + "/downsampled_point_cloud", 10);
    this->rawLidarPointsPub_ = this->create_publisher<sensor_msgs::msg::PointCloud2>(
        this->ns_ + "/raw_lidar_point_cloud", 10);
}   

    void dynamicDetector::registerCallback(){
        // QoS for sensor data (Gazebo/PX4 use BEST_EFFORT)
        rmw_qos_profile_t sensor_qos_profile = rmw_qos_profile_sensor_data;
        auto sensor_qos = rclcpp::SensorDataQoS();
        
        if (this->localizationMode_ == 0){
        // Existing depth sync...
        
        // Lidar Sync
        this->lidarSub_ = std::make_shared<message_filters::Subscriber<livox_ros_driver2::msg::CustomMsg>>(
            shared_from_this(), this->lidarTopicName_, sensor_qos_profile);
        
        // 假设你已经在头文件定义了 lidarPoseSync 类型
        this->lidarPoseSync_ = std::make_shared<message_filters::Synchronizer<lidarPoseSync>>(
            lidarPoseSync(100), *this->lidarSub_, *this->poseSub_);
            
        this->lidarPoseSync_->registerCallback(
            std::bind(&dynamicDetector::lidarPoseCB, this, std::placeholders::_1, std::placeholders::_2));
    }
        
        if (this->localizationMode_ == 0){
            // Mode 0: depth + PoseStamped sync
            this->depthSub_ = std::make_shared<message_filters::Subscriber<sensor_msgs::msg::Image>>(
                shared_from_this(), this->depthTopicName_, sensor_qos_profile);
            this->poseSub_ = std::make_shared<message_filters::Subscriber<geometry_msgs::msg::PoseStamped>>(
                shared_from_this(), this->poseTopicName_, sensor_qos_profile);
            this->depthPoseSync_ = std::make_shared<message_filters::Synchronizer<depthPoseSync>>(
                depthPoseSync(100), *this->depthSub_, *this->poseSub_);
            this->depthPoseSync_->registerCallback(
                std::bind(&dynamicDetector::depthPoseCB, this, std::placeholders::_1, std::placeholders::_2));
        }
        else if (this->localizationMode_ == 1){
            // Mode 1: depth + nav_msgs/Odometry sync
            this->depthSub_ = std::make_shared<message_filters::Subscriber<sensor_msgs::msg::Image>>(
                shared_from_this(), this->depthTopicName_, sensor_qos_profile);
            this->odomSub_ = std::make_shared<message_filters::Subscriber<nav_msgs::msg::Odometry>>(
                shared_from_this(), this->odomTopicName_, sensor_qos_profile);
            this->depthOdomSync_ = std::make_shared<message_filters::Synchronizer<depthOdomSync>>(
                depthOdomSync(100), *this->depthSub_, *this->odomSub_);
            this->depthOdomSync_->registerCallback(
                std::bind(&dynamicDetector::depthOdomCB, this, std::placeholders::_1, std::placeholders::_2));

            // LiDAR + Odom sync
            this->lidarSub_ = std::make_shared<message_filters::Subscriber<livox_ros_driver2::msg::CustomMsg>>(
                shared_from_this(), this->lidarTopicName_, sensor_qos_profile);
            this->lidarOdomSync_ = std::make_shared<message_filters::Synchronizer<lidarOdomSync>>(
                lidarOdomSync(100), *this->lidarSub_, *this->odomSub_);
            this->lidarOdomSync_->registerCallback(
                std::bind(&dynamicDetector::lidarOdomCB, this, std::placeholders::_1, std::placeholders::_2));
        }
        else if (this->localizationMode_ == 2){
            // Mode 2: PX4 mode - px4_msgs/VehicleOdometry has no header, cannot use message_filters sync
            // Subscribe to PX4 odom separately and cache latest, depth callback uses cached odom
            this->px4OdomSub_ = this->create_subscription<px4_msgs::msg::VehicleOdometry>(
                this->odomTopicName_, sensor_qos,
                std::bind(&dynamicDetector::px4OdomCB, this, std::placeholders::_1));
            
            // Depth image callback (uses cached PX4 odom)
            this->px4DepthSub_ = this->create_subscription<sensor_msgs::msg::Image>(
                this->depthTopicName_, sensor_qos,
                std::bind(&dynamicDetector::depthCBWithPx4Odom, this, std::placeholders::_1));

            // Lidar callback (uses cached PX4 odom)
            this->px4LidarSub_ = this->create_subscription<livox_ros_driver2::msg::CustomMsg>(
                this->lidarTopicName_, sensor_qos,
                std::bind(&dynamicDetector::lidarCBWithPx4Odom, this, std::placeholders::_1));

            RCLCPP_INFO(this->get_logger(), "%s: PX4 odom mode enabled, topic: %s", this->hint_.c_str(), this->odomTopicName_.c_str());
        }
        else{
            RCLCPP_ERROR(this->get_logger(), "[dynamicDetector]: Invalid localization mode!");
            rclcpp::shutdown();
        }

        // aligned depth subscriber (sensor QoS for Gazebo)
        this->alignedDepthSub_ = this->create_subscription<sensor_msgs::msg::Image>(
            this->alignedDepthTopicName_, sensor_qos,
            std::bind(&dynamicDetector::alignedDepthCB, this, std::placeholders::_1));
            
        this->getDynamicObstacleServer_ = this->create_service<onboard_detector::srv::GetDynamicObstacles>(
    "onboard_detector/get_dynamic_obstacles",
    std::bind(&dynamicDetector::getDynamicObstaclesService, this, std::placeholders::_1, std::placeholders::_2));

        // yolo detection results subscriber
        this->yoloDetectionSub_ = this->create_subscription<vision_msgs::msg::Detection2DArray>(
            "yolo_detector/detected_bounding_boxes", 10,
            std::bind(&dynamicDetector::yoloDetectionCB, this, std::placeholders::_1));

        // 使用单一管线定时器，保证 detection→tracking→classification→vis 的执行顺序
        // 在 ROS2 中，多个同周期 wall timer 的执行顺序不保证，可能导致 tracking 在 detection 之前执行，
        // 从而清除跟踪历史，使得动态检测永远无法积累足够的历史帧
        auto dt_duration = std::chrono::duration<double>(this->dt_);
        this->pipelineTimer_ = this->create_wall_timer(
            std::chrono::duration_cast<std::chrono::milliseconds>(dt_duration),
            std::bind(&dynamicDetector::pipelineCB, this));
    }
    
    void dynamicDetector::lidarPoseCB(const livox_ros_driver2::msg::CustomMsg::ConstSharedPtr& cloudMsg, 
                                  const geometry_msgs::msg::PoseStamped::ConstSharedPtr& pose){
    // 1. Convert Livox CustomMsg to PCL PointCloud
    pcl::PointCloud<pcl::PointXYZ>::Ptr tempCloud(new pcl::PointCloud<pcl::PointXYZ>());
    
    for (const auto& point : cloudMsg->points) {
        pcl::PointXYZ pt;
        pt.x = point.x;
        pt.y = point.y;
        pt.z = point.z;
        tempCloud->push_back(pt);
    }

    // Save for visualization
    sensor_msgs::msg::PointCloud2 debugCloud;
    pcl::toROSMsg(*tempCloud, debugCloud);
    debugCloud.header = cloudMsg->header;
    this->latestCloud_ = std::make_shared<sensor_msgs::msg::PointCloud2>(debugCloud);

    // 3. 范围滤波 (PassThrough)
    pcl::PointCloud<pcl::PointXYZ>::Ptr filteredCloud(new pcl::PointCloud<pcl::PointXYZ>());
    pcl::PassThrough<pcl::PointXYZ> pass;
    pass.setInputCloud(tempCloud);
    pass.setFilterFieldName("x");
    pass.setFilterLimits(-this->localLidarRange_.x(), this->localLidarRange_.x()); // 需确保 localLidarRange_ 已定义
    pass.filter(*filteredCloud);
    
    pass.setInputCloud(filteredCloud);
    pass.setFilterFieldName("y");
    pass.setFilterLimits(-this->localLidarRange_.y(), this->localLidarRange_.y());
    pass.filter(*filteredCloud);

    // 4. 高斯下采样 (Gaussian distance-based downsampling)
    int sigma = this->gaussianDownSampleRate_;
    pcl::PointCloud<pcl::PointXYZ>::Ptr preTransformCloud(new pcl::PointCloud<pcl::PointXYZ>());
    preTransformCloud->reserve(filteredCloud->size());

    for (pcl::PointXYZ &pt : filteredCloud->points) {
        double dist = pow(pow(pt.x, 2) + pow(pt.y, 2), 0.5);
        double p = std::exp(-(dist * dist) / (2 * sigma * sigma));
        double r = static_cast<float>(rand()) / static_cast<float>(RAND_MAX);
        if (r < p) {
            preTransformCloud->push_back(pt);
        }
    }

    // 5. 获取 LiDAR 位姿并变换点云到世界坐标系
    Eigen::Matrix4d lidarPoseMatrix;
    this->getLidarPose(pose, lidarPoseMatrix); 

    // store body (robot) position and orientation
    this->position_(0) = pose->pose.position.x;
    this->position_(1) = pose->pose.position.y;
    this->position_(2) = pose->pose.position.z;
    Eigen::Quaterniond quat;
    quat = Eigen::Quaterniond(pose->pose.orientation.w, pose->pose.orientation.x, pose->pose.orientation.y, pose->pose.orientation.z);
    this->orientation_ = quat.toRotationMatrix();

    this->positionLidar_(0) = lidarPoseMatrix(0, 3);
    this->positionLidar_(1) = lidarPoseMatrix(1, 3);
    this->positionLidar_(2) = lidarPoseMatrix(2, 3);
    this->orientationLidar_ = lidarPoseMatrix.block<3, 3>(0, 0);

    Eigen::Affine3d transform = Eigen::Affine3d::Identity();
    transform.linear() = this->orientationLidar_;
    transform.translation() = this->positionLidar_;

    pcl::PointCloud<pcl::PointXYZ>::Ptr transformedCloud(new pcl::PointCloud<pcl::PointXYZ>());
    pcl::transformPointCloud(*preTransformCloud, *transformedCloud, transform);

    // 6. 高度滤波 (去除地面和天花板)
    pcl::PointCloud<pcl::PointXYZ>::Ptr groundRoofFilterCloud(new pcl::PointCloud<pcl::PointXYZ>());
    pass.setInputCloud(transformedCloud);
    pass.setFilterFieldName("z");
    pass.setFilterLimits(this->groundHeight_, this->roofHeight_);
    pass.filter(*groundRoofFilterCloud);

    // 7. VoxelGrid 下采样 (控制点数量)
    pcl::PointCloud<pcl::PointXYZ>::Ptr downsampledCloud = groundRoofFilterCloud;
    pcl::VoxelGrid<pcl::PointXYZ> sor;
    sor.setInputCloud(groundRoofFilterCloud);
    sor.setLeafSize(0.1f, 0.1f, 0.1f);
    
    // 动态调整 leaf size 直到点数达标
    while (int(downsampledCloud->size()) > this->downSampleThresh_) {
        double leafSize = sor.getLeafSize().x() * 1.1f;
        sor.setLeafSize(leafSize, leafSize, leafSize);
        sor.filter(*downsampledCloud);
    }

    this->lidarCloud_ = downsampledCloud;
    
    // 发布处理后的点云
    sensor_msgs::msg::PointCloud2 outputCloud;
    pcl::toROSMsg(*this->lidarCloud_, outputCloud);
    outputCloud.header.frame_id = "map";
    this->downSamplePointsPub_->publish(outputCloud);
}

    void dynamicDetector::lidarOdomCB(const livox_ros_driver2::msg::CustomMsg::ConstSharedPtr& cloudMsg, 
                                      const nav_msgs::msg::Odometry::ConstSharedPtr& odom){
        // 1. Convert Livox CustomMsg to PCL PointCloud
        pcl::PointCloud<pcl::PointXYZ>::Ptr tempCloud(new pcl::PointCloud<pcl::PointXYZ>());
        for (const auto& point : cloudMsg->points) {
            pcl::PointXYZ pt;
            pt.x = point.x;
            pt.y = point.y;
            pt.z = point.z;
            tempCloud->push_back(pt);
        }

        // Save for visualization
        sensor_msgs::msg::PointCloud2 debugCloud;
        pcl::toROSMsg(*tempCloud, debugCloud);
        debugCloud.header = cloudMsg->header;
        this->latestCloud_ = std::make_shared<sensor_msgs::msg::PointCloud2>(debugCloud);

        // 2. 范围滤波 (PassThrough)
        pcl::PointCloud<pcl::PointXYZ>::Ptr filteredCloud(new pcl::PointCloud<pcl::PointXYZ>());
        pcl::PassThrough<pcl::PointXYZ> pass;
        pass.setInputCloud(tempCloud);
        pass.setFilterFieldName("x");
        pass.setFilterLimits(-this->localLidarRange_.x(), this->localLidarRange_.x());
        pass.filter(*filteredCloud);

        pass.setInputCloud(filteredCloud);
        pass.setFilterFieldName("y");
        pass.setFilterLimits(-this->localLidarRange_.y(), this->localLidarRange_.y());
        pass.filter(*filteredCloud);

        // 3. 高斯下采样
        int sigma = this->gaussianDownSampleRate_;
        pcl::PointCloud<pcl::PointXYZ>::Ptr preTransformCloud(new pcl::PointCloud<pcl::PointXYZ>());
        preTransformCloud->reserve(filteredCloud->size());
        for (pcl::PointXYZ &pt : filteredCloud->points) {
            double dist = pow(pow(pt.x, 2) + pow(pt.y, 2), 0.5);
            double p = std::exp(-(dist * dist) / (2 * sigma * sigma));
            double r = static_cast<float>(rand()) / static_cast<float>(RAND_MAX);
            if (r < p) {
                preTransformCloud->push_back(pt);
            }
        }

        // 4. 获取 LiDAR 位姿并变换点云到世界坐标系
        Eigen::Matrix4d lidarPoseMatrix;
        this->getLidarPose(odom, lidarPoseMatrix);

        // store body (robot) position and orientation
        this->position_(0) = odom->pose.pose.position.x;
        this->position_(1) = odom->pose.pose.position.y;
        this->position_(2) = odom->pose.pose.position.z;
        Eigen::Quaterniond quat;
        quat = Eigen::Quaterniond(odom->pose.pose.orientation.w, odom->pose.pose.orientation.x, 
                                   odom->pose.pose.orientation.y, odom->pose.pose.orientation.z);
        this->orientation_ = quat.toRotationMatrix();

        this->positionLidar_(0) = lidarPoseMatrix(0, 3);
        this->positionLidar_(1) = lidarPoseMatrix(1, 3);
        this->positionLidar_(2) = lidarPoseMatrix(2, 3);
        this->orientationLidar_ = lidarPoseMatrix.block<3, 3>(0, 0);

        Eigen::Affine3d transform = Eigen::Affine3d::Identity();
        transform.linear() = this->orientationLidar_;
        transform.translation() = this->positionLidar_;

        pcl::PointCloud<pcl::PointXYZ>::Ptr transformedCloud(new pcl::PointCloud<pcl::PointXYZ>());
        pcl::transformPointCloud(*preTransformCloud, *transformedCloud, transform);

        // 5. 高度滤波
        pcl::PointCloud<pcl::PointXYZ>::Ptr groundRoofFilterCloud(new pcl::PointCloud<pcl::PointXYZ>());
        pass.setInputCloud(transformedCloud);
        pass.setFilterFieldName("z");
        pass.setFilterLimits(this->groundHeight_, this->roofHeight_);
        pass.filter(*groundRoofFilterCloud);

        // 6. VoxelGrid 下采样
        pcl::PointCloud<pcl::PointXYZ>::Ptr downsampledCloud = groundRoofFilterCloud;
        pcl::VoxelGrid<pcl::PointXYZ> sor;
        sor.setInputCloud(groundRoofFilterCloud);
        sor.setLeafSize(0.1f, 0.1f, 0.1f);
        while (int(downsampledCloud->size()) > this->downSampleThresh_) {
            double leafSize = sor.getLeafSize().x() * 1.1f;
            sor.setLeafSize(leafSize, leafSize, leafSize);
            sor.filter(*downsampledCloud);
        }

        this->lidarCloud_ = downsampledCloud;

        // 发布处理后的点云
        sensor_msgs::msg::PointCloud2 outputCloud;
        pcl::toROSMsg(*this->lidarCloud_, outputCloud);
        outputCloud.header.frame_id = "map";
        this->downSamplePointsPub_->publish(outputCloud);
    }

    void dynamicDetector::lidarCBWithPx4Odom(const livox_ros_driver2::msg::CustomMsg::ConstSharedPtr& cloudMsg){
        if (!this->latestPx4Odom_) {
            return; // no valid odom received yet
        }

        // 1. Convert Livox CustomMsg to PCL PointCloud
        pcl::PointCloud<pcl::PointXYZ>::Ptr tempCloud(new pcl::PointCloud<pcl::PointXYZ>());
        
        for (const auto& point : cloudMsg->points) {
            pcl::PointXYZ pt;
            pt.x = point.x;
            pt.y = point.y;
            pt.z = point.z;
            tempCloud->push_back(pt);
        }

        // Save for visualization
        sensor_msgs::msg::PointCloud2 debugCloud;
        pcl::toROSMsg(*tempCloud, debugCloud);
        debugCloud.header = cloudMsg->header;
        this->latestCloud_ = std::make_shared<sensor_msgs::msg::PointCloud2>(debugCloud);

        // 3. 范围滤波 (PassThrough)
        pcl::PointCloud<pcl::PointXYZ>::Ptr filteredCloud(new pcl::PointCloud<pcl::PointXYZ>());
        pcl::PassThrough<pcl::PointXYZ> pass;
        pass.setInputCloud(tempCloud);
        pass.setFilterFieldName("x");
        pass.setFilterLimits(-this->localLidarRange_.x(), this->localLidarRange_.x()); 
        pass.filter(*filteredCloud);
        
        pass.setInputCloud(filteredCloud);
        pass.setFilterFieldName("y");
        pass.setFilterLimits(-this->localLidarRange_.y(), this->localLidarRange_.y());
        pass.filter(*filteredCloud);

        // 5. 获取 LiDAR 位姿并变换点云到世界坐标系
        Eigen::Matrix4d lidarPoseMatrix;
        this->getLidarPose(this->latestPx4Odom_, lidarPoseMatrix); 

        this->positionLidar_(0) = lidarPoseMatrix(0, 3);
        this->positionLidar_(1) = lidarPoseMatrix(1, 3);
        this->positionLidar_(2) = lidarPoseMatrix(2, 3);
        this->orientationLidar_ = lidarPoseMatrix.block<3, 3>(0, 0);

        Eigen::Affine3d transform = Eigen::Affine3d::Identity();
        transform.linear() = this->orientationLidar_;
        transform.translation() = this->positionLidar_;

        pcl::PointCloud<pcl::PointXYZ>::Ptr transformedCloud(new pcl::PointCloud<pcl::PointXYZ>());
        pcl::transformPointCloud(*filteredCloud, *transformedCloud, transform);

        // 6. 高度滤波 (去除地面和天花板)
        pcl::PointCloud<pcl::PointXYZ>::Ptr groundRoofFilterCloud(new pcl::PointCloud<pcl::PointXYZ>());
        pass.setInputCloud(transformedCloud);
        pass.setFilterFieldName("z");
        pass.setFilterLimits(this->groundHeight_, this->roofHeight_);
        pass.filter(*groundRoofFilterCloud);

        // 7. VoxelGrid 下采样 (控制点数量)
        pcl::PointCloud<pcl::PointXYZ>::Ptr downsampledCloud = groundRoofFilterCloud;
        pcl::VoxelGrid<pcl::PointXYZ> sor;
        sor.setInputCloud(groundRoofFilterCloud);
        sor.setLeafSize(0.1f, 0.1f, 0.1f);
        
        // 动态调整 leaf size 直到点数达标
        while (int(downsampledCloud->size()) > this->downSampleThresh_) {
            double leafSize = sor.getLeafSize().x() * 1.1f;
            sor.setLeafSize(leafSize, leafSize, leafSize);
            sor.filter(*downsampledCloud);
        }

        this->lidarCloud_ = downsampledCloud;
        
        // 发布处理后的点云
        sensor_msgs::msg::PointCloud2 outputCloud;
        pcl::toROSMsg(*this->lidarCloud_, outputCloud);
        outputCloud.header.frame_id = "map";
        this->downSamplePointsPub_->publish(outputCloud);
    }

    void dynamicDetector::lidarDetect(){
    // 可以在构造函数初始化 lidarDetector_
    if (this->lidarDetector_ == NULL){
        this->lidarDetector_.reset(new lidarDetector()); 
        this->lidarDetector_->setParams(this->lidarDBEpsilon_, this->lidarDBMinPoints_);
    }

    if (this->lidarCloud_ != NULL && !this->lidarCloud_->empty()){
        this->lidarDetector_->getPointcloud(this->lidarCloud_);
        this->lidarDetector_->lidarDBSCAN();

        std::vector<onboardDetector::Cluster> lidarClustersRaw = this->lidarDetector_->getClusters();
        std::vector<onboardDetector::box3D> lidarBBoxesRaw = this->lidarDetector_->getBBoxes();
        
        std::vector<onboardDetector::box3D> lidarBBoxesFiltered;
        std::vector<onboardDetector::Cluster> lidarClustersFiltered;

        // 过滤过大的包围盒
        for (int i=0; i<int(lidarBBoxesRaw.size()); ++i){
            onboardDetector::box3D lidarBBox = lidarBBoxesRaw[i];
            // 假设 maxObjectSize_ 已读取
            if(lidarBBox.x_width > 2.0 || lidarBBox.y_width > 2.0 || lidarBBox.z_width > 2.0){ 
                continue;
            }
            lidarBBoxesFiltered.push_back(lidarBBox);
            lidarClustersFiltered.push_back(lidarClustersRaw[i]);            
        }
        this->lidarBBoxes_ = lidarBBoxesFiltered;
        this->lidarClusters_ = lidarClustersFiltered;
    }
}

void dynamicDetector::lidarDetectionCB(){
    this->lidarDetect();
}


    void dynamicDetector::depthPoseCB(const sensor_msgs::msg::Image::ConstSharedPtr& img, const geometry_msgs::msg::PoseStamped::ConstSharedPtr& pose){
        // store current depth image
        cv_bridge::CvImagePtr imgPtr = cv_bridge::toCvCopy(*img, img->encoding);
        if (img->encoding == sensor_msgs::image_encodings::TYPE_32FC1){
            (imgPtr->image).convertTo(imgPtr->image, CV_16UC1, this->depthScale_);
        }
        imgPtr->image.copyTo(this->depthImage_);

        // store current position and orientation (camera)
        Eigen::Matrix4d camPoseDepthMatrix, camPoseColorMatrix;
        this->getCameraPose(pose, camPoseDepthMatrix, camPoseColorMatrix);

        // store body (robot) position and orientation
        this->position_(0) = pose->pose.position.x;
        this->position_(1) = pose->pose.position.y;
        this->position_(2) = pose->pose.position.z;
        Eigen::Quaterniond quat;
        quat = Eigen::Quaterniond(pose->pose.orientation.w, pose->pose.orientation.x, pose->pose.orientation.y, pose->pose.orientation.z);
        this->orientation_ = quat.toRotationMatrix();

        // store depth camera position and orientation
        this->positionDepth_(0) = camPoseDepthMatrix(0, 3);
        this->positionDepth_(1) = camPoseDepthMatrix(1, 3);
        this->positionDepth_(2) = camPoseDepthMatrix(2, 3);
        this->orientationDepth_ = camPoseDepthMatrix.block<3, 3>(0, 0);

        // store color camera position and orientation
        this->positionColor_(0) = camPoseColorMatrix(0, 3);
        this->positionColor_(1) = camPoseColorMatrix(1, 3);
        this->positionColor_(2) = camPoseColorMatrix(2, 3);
        this->orientationColor_ = camPoseColorMatrix.block<3, 3>(0, 0);

        this->newDepthData_ = true;  // 标记有新深度数据可用
    }

    void dynamicDetector::depthOdomCB(const sensor_msgs::msg::Image::ConstSharedPtr& img, const nav_msgs::msg::Odometry::ConstSharedPtr& odom){
        // store current depth image
        cv_bridge::CvImagePtr imgPtr = cv_bridge::toCvCopy(*img, img->encoding);
        if (img->encoding == sensor_msgs::image_encodings::TYPE_32FC1){
            (imgPtr->image).convertTo(imgPtr->image, CV_16UC1, this->depthScale_);
        }
        imgPtr->image.copyTo(this->depthImage_);

        // store current position and orientation (camera)
        Eigen::Matrix4d camPoseDepthMatrix, camPoseColorMatrix;
        this->getCameraPose(odom, camPoseDepthMatrix, camPoseColorMatrix);

        // store body (robot) position and orientation
        this->position_(0) = odom->pose.pose.position.x;
        this->position_(1) = odom->pose.pose.position.y;
        this->position_(2) = odom->pose.pose.position.z;
        Eigen::Quaterniond quat;
        quat = Eigen::Quaterniond(odom->pose.pose.orientation.w, odom->pose.pose.orientation.x, odom->pose.pose.orientation.y, odom->pose.pose.orientation.z);
        this->orientation_ = quat.toRotationMatrix();

        // store depth camera position and orientation
        this->positionDepth_(0) = camPoseDepthMatrix(0, 3);
        this->positionDepth_(1) = camPoseDepthMatrix(1, 3);
        this->positionDepth_(2) = camPoseDepthMatrix(2, 3);
        this->orientationDepth_ = camPoseDepthMatrix.block<3, 3>(0, 0);

        // store color camera position and orientation
        this->positionColor_(0) = camPoseColorMatrix(0, 3);
        this->positionColor_(1) = camPoseColorMatrix(1, 3);
        this->positionColor_(2) = camPoseColorMatrix(2, 3);
        this->orientationColor_ = camPoseColorMatrix.block<3, 3>(0, 0);

        this->newDepthData_ = true;  // 标记有新深度数据可用
    }

    void dynamicDetector::px4OdomCB(const px4_msgs::msg::VehicleOdometry::SharedPtr msg){
        // Check for valid quaternion (PX4 sets q[0] to NaN if invalid)
        if (std::isnan(msg->q[0]) || std::isnan(msg->position[0])) {
            return;
        }
        this->latestPx4Odom_ = msg;
    }

    void dynamicDetector::depthCBWithPx4Odom(const sensor_msgs::msg::Image::ConstSharedPtr& img){
        if (!this->latestPx4Odom_) {
            return; // no valid odom received yet
        }

        // store current depth image
        cv_bridge::CvImagePtr imgPtr;
        try {
            imgPtr = cv_bridge::toCvCopy(*img, img->encoding);
        } catch (cv_bridge::Exception& e) {
            RCLCPP_ERROR(this->get_logger(), "cv_bridge exception: %s", e.what());
            return;
        }
        if (img->encoding == sensor_msgs::image_encodings::TYPE_32FC1){
            (imgPtr->image).convertTo(imgPtr->image, CV_16UC1, this->depthScale_);
        }
        imgPtr->image.copyTo(this->depthImage_);

        // store current position and orientation (camera)
        Eigen::Matrix4d camPoseDepthMatrix, camPoseColorMatrix;
        this->getCameraPose(this->latestPx4Odom_, camPoseDepthMatrix, camPoseColorMatrix);

        // PX4 body position (NED -> ENU conversion, same as in getCameraPose)
        double x_enu = this->latestPx4Odom_->position[1];
        double y_enu = this->latestPx4Odom_->position[0];
        double z_enu = -this->latestPx4Odom_->position[2];
        this->position_(0) = x_enu;
        this->position_(1) = y_enu;
        this->position_(2) = z_enu;

        Eigen::Quaterniond q_ned(this->latestPx4Odom_->q[0], this->latestPx4Odom_->q[1], 
                                  this->latestPx4Odom_->q[2], this->latestPx4Odom_->q[3]);
        Eigen::Matrix3d R_ned = q_ned.toRotationMatrix();
        Eigen::Matrix3d R_ned2enu;
        R_ned2enu << 0, 1, 0, 1, 0, 0, 0, 0, -1;
        Eigen::Matrix3d R_frd2flu;
        R_frd2flu << 1, 0, 0, 0, -1, 0, 0, 0, -1;
        this->orientation_ = R_ned2enu * R_ned * R_frd2flu;

        // store depth camera position and orientation
        this->positionDepth_(0) = camPoseDepthMatrix(0, 3);
        this->positionDepth_(1) = camPoseDepthMatrix(1, 3);
        this->positionDepth_(2) = camPoseDepthMatrix(2, 3);
        this->orientationDepth_ = camPoseDepthMatrix.block<3, 3>(0, 0);

        // store color camera position and orientation
        this->positionColor_(0) = camPoseColorMatrix(0, 3);
        this->positionColor_(1) = camPoseColorMatrix(1, 3);
        this->positionColor_(2) = camPoseColorMatrix(2, 3);
        this->orientationColor_ = camPoseColorMatrix.block<3, 3>(0, 0);

        this->newDepthData_ = true;  // 标记有新深度数据可用
    }

    void dynamicDetector::alignedDepthCB(const sensor_msgs::msg::Image::ConstSharedPtr& img){
        cv_bridge::CvImagePtr imgPtr = cv_bridge::toCvCopy(*img, img->encoding);
        if (img->encoding == sensor_msgs::image_encodings::TYPE_32FC1){
            (imgPtr->image).convertTo(imgPtr->image, CV_16UC1, this->depthScale_);
        }
        imgPtr->image.copyTo(this->alignedDepthImage_);

        cv::Mat depthNormalized;
        imgPtr->image.copyTo(depthNormalized);
        double min, max;
        cv::minMaxIdx(depthNormalized, &min, &max);
        cv::convertScaleAbs(depthNormalized, depthNormalized, 255. / max);
        depthNormalized.convertTo(depthNormalized, CV_8UC1);
        cv::applyColorMap(depthNormalized, depthNormalized, cv::COLORMAP_BONE);
        this->detectedAlignedDepthImg_ = depthNormalized;
    }

    void dynamicDetector::yoloDetectionCB(const vision_msgs::msg::Detection2DArray::ConstSharedPtr& detections){
        this->yoloDetectionResults_ = *detections;
    }

    void dynamicDetector::pipelineCB(){
        // 关键修复：如果没有新的深度数据，跳过本次执行。
        // 这让单线程执行器有机会处理订阅回调（深度图、里程计），
        // 防止定时器饥饿导致传感器数据永远不更新。
        if (!this->newDepthData_) {
            return;
        }
        this->newDepthData_ = false;

        // 测量实际帧间时间（替代固定 dt_ 用于速度计算）
        auto now = std::chrono::steady_clock::now();
        double elapsed = std::chrono::duration<double>(now - this->lastPipelineWallTime_).count();
        if (elapsed > 0.001 && elapsed < 10.0) {
            this->actualDt_ = elapsed;
        }
        this->lastPipelineWallTime_ = now;

        auto t0 = std::chrono::steady_clock::now();

        // 统一管线回调：按顺序执行 detection → tracking → classification → visualization
        this->detectionCB();
        auto t1 = std::chrono::steady_clock::now();
        this->trackingCB();
        auto t2 = std::chrono::steady_clock::now();
        this->classificationCB();
        auto t3 = std::chrono::steady_clock::now();
        this->visCB();
        auto t4 = std::chrono::steady_clock::now();

        double ms_det  = std::chrono::duration<double, std::milli>(t1 - t0).count();
        double ms_trk  = std::chrono::duration<double, std::milli>(t2 - t1).count();
        double ms_cls  = std::chrono::duration<double, std::milli>(t3 - t2).count();
        double ms_vis  = std::chrono::duration<double, std::milli>(t4 - t3).count();
        double ms_total = std::chrono::duration<double, std::milli>(t4 - t0).count();

        RCLCPP_INFO_THROTTLE(this->get_logger(), *this->get_clock(), 2000,
            "[PIPELINE] actualDt=%.3fs, total=%.1fms (det=%.1f trk=%.1f cls=%.1f vis=%.1f)",
            this->actualDt_, ms_total, ms_det, ms_trk, ms_cls, ms_vis);
    }

    void dynamicDetector::detectionCB(){
        // detection thread
        this->dbscanDetect();
        this->uvDetect();
        this->yoloDetectionTo3D();
        
        // 调试日志：检查各检测器输出
        RCLCPP_INFO_THROTTLE(this->get_logger(), *this->get_clock(), 2000,
            "[DEBUG] projPointsNum=%d, filteredDepthPts=%zu, dbBBoxes=%zu, uvBBoxes=%zu, lidarBBoxes=%zu, yoloBBoxes=%zu",
            this->projPointsNum_, this->filteredDepthPoints_.size(), 
            this->dbBBoxes_.size(), this->uvBBoxes_.size(),
            this->lidarBBoxes_.size(), this->yoloBBoxes_.size());

        this->filterLVBBoxes();

        RCLCPP_INFO_THROTTLE(this->get_logger(), *this->get_clock(), 2000,
            "[DEBUG] filteredBBoxes=%zu, filteredPcClusters=%zu",
            this->filteredBBoxes_.size(), this->filteredPcClusters_.size());

        this->newDetectFlag_ = true; // get a new detection
    }

    void dynamicDetector::trackingCB(){
        // data association thread
        std::vector<int> bestMatch; // for each current detection, which index of previous obstacle match
        this->boxAssociation(bestMatch);

        // kalman filter tracking
        if (bestMatch.size()){
            this->kalmanFilterAndUpdateHist(bestMatch);
        }
        else {
            this->boxHist_.clear();
            this->pcHist_.clear();
        }

        {
            int maxHL = 0;
            for (size_t h = 0; h < this->boxHist_.size(); ++h){
                if (int(this->boxHist_[h].size()) > maxHL) maxHL = int(this->boxHist_[h].size());
            }
            RCLCPP_INFO_THROTTLE(this->get_logger(), *this->get_clock(), 2000,
                "[DEBUG-TRACK] bestMatch.size=%zu, boxHist.size=%zu, trackedBBoxes=%zu, maxHistLen=%d",
                bestMatch.size(), this->boxHist_.size(), this->trackedBBoxes_.size(), maxHL);
        }
    }

    void dynamicDetector::classificationCB(){
        // Identification thread
        std::vector<onboardDetector::box3D> dynamicBBoxesTemp;
        std::string voteDebugStr;  // 收集所有对象的调试信息

        // Iterate through all pointcloud/bounding boxes history (note that yolo's pointclouds are dummy pointcloud (empty))
        // NOTE: There are 3 cases which we don't need to perform dynamic obstacle identification.
        for (size_t i=0; i<this->pcHist_.size() ; ++i){
            // ===================================================================================
            // CASE I: yolo recognized as dynamic dynamic obstacle
            if (this->boxHist_[i][0].is_human){
                dynamicBBoxesTemp.push_back(this->boxHist_[i][0]);
                continue;
            }
            // ===================================================================================


            // ===================================================================================
            // CASE II: history length is not enough to run classification
            int curFrameGap;
            if (int(this->pcHist_[i].size()) < this->skipFrame_+1){
                curFrameGap = this->pcHist_[i].size() - 1;
            }
            else{
                curFrameGap = this->skipFrame_;
            }
            // ===================================================================================


            // ==================================================================================
            // CASE III: Force Dynamic (if the obstacle is classifed as dynamic for several time steps)
            int dynaFrames = 0;
            if (int(this->boxHist_[i].size()) > this->forceDynaCheckRange_){
                for (int j=1 ; j<this->forceDynaCheckRange_+1 ; ++j){
                    if (this->boxHist_[i][j].is_dynamic){
                        ++dynaFrames;
                    }
                }
            }

            if (dynaFrames >= this->forceDynaFrames_){
                this->boxHist_[i][0].is_dynamic = true;
                dynamicBBoxesTemp.push_back(this->boxHist_[i][0]);
                continue;
            }
            // ===================================================================================

            std::vector<Eigen::Vector3d> currPc = this->pcHist_[i][0];
            std::vector<Eigen::Vector3d> prevPc = this->pcHist_[i][curFrameGap];
            Eigen::Vector3d Vcur(0.,0.,0.); // single point velocity 
            Eigen::Vector3d Vbox(0.,0.,0.); // bounding box velocity 
            Eigen::Vector3d Vkf(0.,0.,0.);  // velocity estimated from kalman filter
            int numPoints = currPc.size(); // it changes within loop
            int votes = 0;

            Vbox(0) = (this->boxHist_[i][0].x - this->boxHist_[i][curFrameGap].x)/(this->actualDt_*curFrameGap);
            Vbox(1) = (this->boxHist_[i][0].y - this->boxHist_[i][curFrameGap].y)/(this->actualDt_*curFrameGap);
            Vbox(2) = (this->boxHist_[i][0].z - this->boxHist_[i][curFrameGap].z)/(this->actualDt_*curFrameGap);
            Vkf(0) = this->boxHist_[i][0].Vx;
            Vkf(1) = this->boxHist_[i][0].Vy;

            // find nearest neighbor (与 ROS1 原版一致，不使用 isInFov 过滤)
            for (size_t j=0 ; j<currPc.size() ; ++j){
                double minDist = 2;
                Eigen::Vector3d nearestVect;
                for (size_t k=0 ; k<prevPc.size() ; k++){ // find the nearest point in the previous pointcloud
                    double dist = (currPc[j]-prevPc[k]).norm();
                    if (abs(dist) < minDist){
                        minDist = dist;
                        nearestVect = currPc[j]-prevPc[k];
                    }
                }
                Vcur = nearestVect/(this->actualDt_*curFrameGap); Vcur(2) = 0;
                double velSim = Vcur.dot(Vbox)/(Vcur.norm()*Vbox.norm());

                if (velSim < 0){
                    --numPoints;
                }
                else{
                    if (Vcur.norm()>this->dynaVelThresh_){
                        ++votes;
                    }
                }
            }
            
            
            // update dynamic boxes
            double voteRatio = (numPoints>0)?double(votes)/double(numPoints):0;
            double velNorm = Vkf.norm();

            // 收集每个对象的调试信息（在循环结束后统一打印）
            voteDebugStr += " obj[" + std::to_string(i) + "]: pc=" + std::to_string(currPc.size())
                + " vR=" + std::to_string(voteRatio).substr(0,4)
                + " vN=" + std::to_string(velNorm).substr(0,5)
                + " Vb=(" + std::to_string(Vbox(0)).substr(0,6) + "," + std::to_string(Vbox(1)).substr(0,6) + ")";

            // voting and velocity threshold (与 ROS1 一致，只检查 voteRatio 和 velNorm)
            // 1. point cloud voting ratio.
            // 2. velocity (from kalman filter) 
            if (voteRatio>=this->dynaVoteThresh_ && velNorm>=this->dynaVelThresh_){
                this->boxHist_[i][0].is_dynamic_candidate = true;
                // dynamic-consistency check (与 ROS1 一致，还检查 is_human 和 is_dynamic)
                int dynaConsistCount = 0;
                if (int(this->boxHist_[i].size()) >= this->dynamicConsistThresh_){
                    for (int j=0 ; j<this->dynamicConsistThresh_; ++j){
                        if (this->boxHist_[i][j].is_dynamic_candidate or this->boxHist_[i][j].is_human or this->boxHist_[i][j].is_dynamic){
                            ++dynaConsistCount;
                        }
                    }
                }            
                if (dynaConsistCount == this->dynamicConsistThresh_){
                    // set as dynamic and push into history
                    this->boxHist_[i][0].is_dynamic = true;
                    dynamicBBoxesTemp.push_back(this->boxHist_[i][0]);    
                }
            }
        }

        // 统一打印所有对象的分类信息（避免 THROTTLE 同行号共享 key 导致只打印第一个对象）
        RCLCPP_INFO_THROTTLE(this->get_logger(), *this->get_clock(), 2000,
            "[DEBUG-VOTE] th(vR>=%.2f,vN>=%.2f) |%s | dyna=%zu",
            this->dynaVoteThresh_, this->dynaVelThresh_, voteDebugStr.c_str(), dynamicBBoxesTemp.size());

        // filter the dynamic obstacles based on the target sizes
        if (this->constrainSize_){
            std::vector<onboardDetector::box3D> dynamicBBoxesBeforeConstrain = dynamicBBoxesTemp;
            dynamicBBoxesTemp.clear();

            for (onboardDetector::box3D ob : dynamicBBoxesBeforeConstrain){
                bool findMatch = false;
                for (Eigen::Vector3d targetSize : this->targetObjectSize_){
                    double xdiff = std::abs(ob.x_width - targetSize(0));
                    double ydiff = std::abs(ob.y_width - targetSize(1));
                    double zdiff = std::abs(ob.z_width - targetSize(2)); 
                    if (xdiff < 0.5 and ydiff < 0.5 and zdiff < 0.5){
                        findMatch = true;
                    }
                }

                if (findMatch){
                    dynamicBBoxesTemp.push_back(ob);
                }
            }
        }

        this->dynamicBBoxes_ = dynamicBBoxesTemp;

        RCLCPP_INFO_THROTTLE(this->get_logger(), *this->get_clock(), 2000,
            "[DEBUG-CLASS] pcHist.size=%zu, dynamicBBoxes=%zu",
            this->pcHist_.size(), this->dynamicBBoxes_.size());
    }

    void dynamicDetector::visCB(){
        this->publishUVImages();
        this->publish3dBox(this->uvBBoxes_, this->uvBBoxesPub_, 0, 1, 0);
        std::vector<Eigen::Vector3d> dynamicPoints;
        this->getDynamicPc(dynamicPoints);
        this->publishPoints(dynamicPoints, this->dynamicPointsPub_);
        this->publishPoints(this->filteredDepthPoints_, this->filteredPointsPub_);
        this->publish3dBox(this->dbBBoxes_, this->dbBBoxesPub_, 1, 0, 0);
        this->publishYoloImages();
        this->publish3dBox(this->yoloBBoxes_, this->yoloBBoxesPub_, 1, 0, 1);
        this->publish3dBox(this->filteredBBoxes_, this->filteredBBoxesPub_, 0, 1, 1);
        this->publish3dBox(this->trackedBBoxes_, this->trackedBBoxesPub_, 1, 1, 0);
        this->publish3dBox(this->dynamicBBoxes_, this->dynamicBBoxesPub_, 0, 0, 1);
        this->publishHistoryTraj();
        this->publishVelVis();
    }
    
    void dynamicDetector::getDynamicObstaclesService(
    const std::shared_ptr<onboard_detector::srv::GetDynamicObstacles::Request> request,
    std::shared_ptr<onboard_detector::srv::GetDynamicObstacles::Response> response)
{
    // Get the current robot position
    Eigen::Vector3d currPos = Eigen::Vector3d (request->current_position.x, request->current_position.y, request->current_position.z);

    // Vector to store obstacles along with their distances
    std::vector<std::pair<double, onboardDetector::box3D>> obstaclesWithDistances;

    // Go through all obstacles and calculate distances
    for (const onboardDetector::box3D& bbox : this->dynamicBBoxes_) {
        Eigen::Vector3d obsPos(bbox.x, bbox.y, bbox.z);
        Eigen::Vector3d diff = currPos - obsPos;
        diff(2) = 0.;
        double distance = diff.norm();
        if (distance <= request->range) {
            obstaclesWithDistances.push_back(std::make_pair(distance, bbox));
        }
    }

    // Sort obstacles by distance in ascending order
    std::sort(obstaclesWithDistances.begin(), obstaclesWithDistances.end(), 
            [](const std::pair<double, onboardDetector::box3D>& a, const std::pair<double, onboardDetector::box3D>& b) {
                return a.first < b.first;
            });

    // Push sorted obstacles into the response
    for (const auto& item : obstaclesWithDistances) {
        const onboardDetector::box3D& bbox = item.second;

        geometry_msgs::msg::Vector3 pos;
        geometry_msgs::msg::Vector3 vel;
        geometry_msgs::msg::Vector3 size;

        pos.x = bbox.x;
        pos.y = bbox.y;
        pos.z = bbox.z;

        vel.x = bbox.Vx;
        vel.y = bbox.Vy;
        vel.z = 0.;

        size.x = bbox.x_width;
        size.y = bbox.y_width;
        size.z = bbox.z_width;

        response->position.push_back(pos);
        response->velocity.push_back(vel);
        response->size.push_back(size);
    }
}

    void dynamicDetector::uvDetect(){
        // initialization
        if (this->uvDetector_ == NULL){
            this->uvDetector_.reset(new UVdetector ());
            this->uvDetector_->fx = this->fx_;
            this->uvDetector_->fy = this->fy_;
            this->uvDetector_->px = this->cx_;
            this->uvDetector_->py = this->cy_;
            this->uvDetector_->depthScale_ = this->depthScale_; 
            this->uvDetector_->max_dist = this->raycastMaxLength_ * 1000;
        }

        // detect from depth mapcalBox
        if (not this->depthImage_.empty()){
            this->uvDetector_->depth = this->depthImage_;
            this->uvDetector_->detect();
            this->uvDetector_->extract_3Dbox();

            this->uvDetector_->display_U_map();
            this->uvDetector_->display_bird_view();
            this->uvDetector_->display_depth();

            // transform to the world frame (recalculate the boudning boxes)
            std::vector<onboardDetector::box3D> uvBBoxes;
            this->transformUVBBoxes(uvBBoxes);
            this->uvBBoxes_ = uvBBoxes;
        }
    }

    void dynamicDetector::dbscanDetect(){
        // 1. get pointcloud
        this->projectDepthImage();

        // 2. update pose history
        this->updatePoseHist();

        // 3. filter points
        this->filterPoints(this->projPoints_, this->filteredDepthPoints_);

        // 4. cluster points and get bounding boxes
        this->clusterPointsAndBBoxes(this->filteredDepthPoints_, this->dbBBoxes_, this->pcClustersVisual_, this->pcClusterCentersVisual_, this->pcClusterStdsVisual_);
    }

    void dynamicDetector::yoloDetectionTo3D(){
        std::vector<onboardDetector::box3D> yoloBBoxesTemp;
        for (size_t i=0; i<this->yoloDetectionResults_.detections.size(); ++i){
            onboardDetector::box3D bbox3D;
            cv::Rect bboxVis;
            this->getYolo3DBBox(this->yoloDetectionResults_.detections[i], bbox3D, bboxVis);
            cv::rectangle(this->detectedAlignedDepthImg_, bboxVis, cv::Scalar(0, 255, 0), 5, 8, 0);
            yoloBBoxesTemp.push_back(bbox3D);
        }
        this->yoloBBoxes_ = yoloBBoxesTemp;    
    }

    void dynamicDetector::filterLVBBoxes(){
        std::vector<onboardDetector::box3D> filteredBBoxesTemp;
        std::vector<std::vector<Eigen::Vector3d>> filteredPcClustersTemp;
        std::vector<Eigen::Vector3d> filteredPcClusterCentersTemp;
        std::vector<Eigen::Vector3d> filteredPcClusterStdsTemp; 

        std::vector<onboardDetector::box3D> visualBBoxesTemp;
        std::vector<std::vector<Eigen::Vector3d>> visualPcClustersTemp;
        std::vector<Eigen::Vector3d> visualPcClusterCentersTemp;
        std::vector<Eigen::Vector3d> visualPcClusterStdsTemp; // store visual output

        std::vector<onboardDetector::box3D> lidarBBoxesTemp;
        std::vector<std::vector<Eigen::Vector3d>> lidarPcClustersTemp;
        std::vector<Eigen::Vector3d> lidarPcClusterCentersTemp;
        std::vector<Eigen::Vector3d> lidarPcClusterStdsTemp; // store lidar output

        // STEP 1: Get visual bboxes by fusing visual bounding boxes (UV + DBSCAN mutual matching)
        for (size_t i=0 ; i<this->uvBBoxes_.size(); ++i){
            onboardDetector::box3D uvBBox = this->uvBBoxes_[i];
            double bestIOUForUVBBox, bestIOUForDBBBox;
            int bestMatchForUVBBox = this->getBestOverlapBBox(uvBBox, this->dbBBoxes_, bestIOUForUVBBox);

            // 调试日志：打印 UV bbox 及其最佳 DBSCAN 匹配
            RCLCPP_INFO_THROTTLE(this->get_logger(), *this->get_clock(), 3000,
                "[STEP1] uvBBox[%zu]: pos(%.2f,%.2f,%.2f) size(%.2f,%.2f,%.2f) bestDB=%d bestIOU=%.3f",
                i, uvBBox.x, uvBBox.y, uvBBox.z, uvBBox.x_width, uvBBox.y_width, uvBBox.z_width,
                bestMatchForUVBBox, bestIOUForUVBBox);
            if (bestMatchForUVBBox >= 0){
                auto& db = this->dbBBoxes_[bestMatchForUVBBox];
                RCLCPP_INFO_THROTTLE(this->get_logger(), *this->get_clock(), 3000,
                    "[STEP1]   dbBBox[%d]: pos(%.2f,%.2f,%.2f) size(%.2f,%.2f,%.2f)",
                    bestMatchForUVBBox, db.x, db.y, db.z, db.x_width, db.y_width, db.z_width);
            }

            if (bestMatchForUVBBox == -1) continue; // no match at all
            onboardDetector::box3D matchedDBBBox = this->dbBBoxes_[bestMatchForUVBBox]; 
            std::vector<Eigen::Vector3d> matchedPcCluster = this->pcClustersVisual_[bestMatchForUVBBox];
            Eigen::Vector3d matchedPcClusterCenter = this->pcClusterCentersVisual_[bestMatchForUVBBox];
            Eigen::Vector3d matchedPcClusterStd = this->pcClusterStdsVisual_[bestMatchForUVBBox];
            int bestMatchForDBBBox = this->getBestOverlapBBox(matchedDBBBox, this->uvBBoxes_, bestIOUForDBBBox);

            RCLCPP_INFO_THROTTLE(this->get_logger(), *this->get_clock(), 3000,
                "[STEP1]   mutual: dbBestUV=%d (i=%zu), dbIOU=%.3f, threshold=%.3f, pass=%s",
                bestMatchForDBBBox, i, bestIOUForDBBBox, this->boxIOUThresh_,
                (bestMatchForDBBBox == int(i) && bestIOUForUVBBox > this->boxIOUThresh_ && bestIOUForDBBBox > this->boxIOUThresh_) ? "YES" : "NO");

            // if best match is each other and both the IOU is greater than the threshold
            if (bestMatchForDBBBox == int(i) and bestIOUForUVBBox > this->boxIOUThresh_ and bestIOUForDBBBox > this->boxIOUThresh_){
                onboardDetector::box3D bbox;
                
                // take conservative strategy (union)
                double xmax = std::max(uvBBox.x+uvBBox.x_width/2, matchedDBBBox.x+matchedDBBBox.x_width/2);
                double xmin = std::min(uvBBox.x-uvBBox.x_width/2, matchedDBBBox.x-matchedDBBBox.x_width/2);
                double ymax = std::max(uvBBox.y+uvBBox.y_width/2, matchedDBBBox.y+matchedDBBBox.y_width/2);
                double ymin = std::min(uvBBox.y-uvBBox.y_width/2, matchedDBBBox.y-matchedDBBBox.y_width/2);
                double zmax = std::max(uvBBox.z+uvBBox.z_width/2, matchedDBBBox.z+matchedDBBBox.z_width/2);
                double zmin = std::min(uvBBox.z-uvBBox.z_width/2, matchedDBBBox.z-matchedDBBBox.z_width/2);
                bbox.x = (xmin+xmax)/2;
                bbox.y = (ymin+ymax)/2;
                bbox.z = (zmin+zmax)/2;
                bbox.x_width = xmax-xmin;
                bbox.y_width = ymax-ymin;
                bbox.z_width = zmax-zmin;
                bbox.Vx = 0;
                bbox.Vy = 0;

                visualBBoxesTemp.push_back(bbox);
                visualPcClustersTemp.push_back(matchedPcCluster);
                visualPcClusterCentersTemp.push_back(matchedPcClusterCenter);
                visualPcClusterStdsTemp.push_back(matchedPcClusterStd);
            }
        }
        this->visualBBoxes_ = visualBBoxesTemp; // for visualization

        // STEP 2: Get lidar bboxes and its corresponding clusters and features
        for (size_t i = 0; i < this->lidarBBoxes_.size(); ++i) {
            onboardDetector::box3D lidarBBox = this->lidarBBoxes_[i];
            
            // get corresponding point cloud cluster
            onboardDetector::Cluster cluster = this->lidarClusters_[i];

            std::vector<Eigen::Vector3d> pcCluster;
            for (const pcl::PointXYZ& point : cluster.points->points) {
                pcCluster.emplace_back(point.x, point.y, point.z);
            }

            // extract the cluster center
            Eigen::Vector3d clusterCenter(cluster.centroid[0], cluster.centroid[1], cluster.centroid[2]);

            // compute std
            Eigen::Vector3d clusterStd = cluster.eigen_values.cwiseSqrt().cast<double>();

            lidarBBoxesTemp.push_back(lidarBBox);
            lidarPcClustersTemp.push_back(pcCluster);
            lidarPcClusterCentersTemp.push_back(clusterCenter);
            lidarPcClusterStdsTemp.push_back(clusterStd);
        }

        // STEP 3: Fuse LiDAR and visual bounding boxes
        std::vector<bool> processedLidarBBoxes(lidarBBoxesTemp.size(), false);
        std::vector<bool> processedVisualBBoxes(visualBBoxesTemp.size(), false);
        for (size_t i = 0; i < visualBBoxesTemp.size(); ++i) {
            if (processedVisualBBoxes[i]) continue;
            onboardDetector::box3D visualBBox = visualBBoxesTemp[i];
            std::vector<int> overlappingLidarBBoxes;
            std::vector<int> overlappingVisualBBoxes;

            // loop through all LiDAR boxes
            for (size_t j = 0; j < lidarBBoxesTemp.size(); ++j) {
                if (processedLidarBBoxes[j]) continue;
                onboardDetector::box3D lidarBBox = lidarBBoxesTemp[j];

                double lvIOU = this->calBoxIOU(visualBBox, lidarBBox, true);
                if (lvIOU > this->boxIOUThresh_){
                    overlappingLidarBBoxes.push_back(j);
                    for (size_t k=0; k<visualBBoxesTemp.size(); ++k){
                        if (processedVisualBBoxes[k] or i==k) continue;
                        onboardDetector::box3D visualBBoxPotentialMatch = visualBBoxesTemp[k];
                        double lvIOUPotentialMatch = this->calBoxIOU(visualBBoxPotentialMatch, lidarBBox, true);
                        if (lvIOUPotentialMatch > this->boxIOUThresh_){
                            overlappingVisualBBoxes.push_back(k);
                        }
                    }
                }
            }

            // Case 1: no overlapping LiDAR boxes
            if (overlappingLidarBBoxes.empty()) {
                filteredBBoxesTemp.push_back(visualBBox);
                filteredPcClustersTemp.push_back(visualPcClustersTemp[i]);
                filteredPcClusterCentersTemp.push_back(visualPcClusterCentersTemp[i]);
                filteredPcClusterStdsTemp.push_back(visualPcClusterStdsTemp[i]);
                processedVisualBBoxes[i] = true;
            // Case 2: overlapping bboxes found
            }else{
                std::vector<onboardDetector::box3D> overlappingBBoxes {visualBBox};
                std::vector<Eigen::Vector3d> overlappingPcCluster = visualPcClustersTemp[i];
                double xmax = visualBBox.x + visualBBox.x_width / 2;
                double xmin = visualBBox.x - visualBBox.x_width / 2;
                double ymax = visualBBox.y + visualBBox.y_width / 2;
                double ymin = visualBBox.y - visualBBox.y_width / 2;
                double zmax = visualBBox.z + visualBBox.z_width / 2;
                double zmin = visualBBox.z - visualBBox.z_width / 2;

                for (int lidarIdx : overlappingLidarBBoxes){
                    overlappingBBoxes.push_back(lidarBBoxesTemp[lidarIdx]);
                    xmax = std::max(xmax, lidarBBoxesTemp[lidarIdx].x + lidarBBoxesTemp[lidarIdx].x_width / 2);
                    xmin = std::min(xmin, lidarBBoxesTemp[lidarIdx].x - lidarBBoxesTemp[lidarIdx].x_width / 2);
                    ymax = std::max(ymax, lidarBBoxesTemp[lidarIdx].y + lidarBBoxesTemp[lidarIdx].y_width / 2);
                    ymin = std::min(ymin, lidarBBoxesTemp[lidarIdx].y - lidarBBoxesTemp[lidarIdx].y_width / 2);
                    zmax = std::max(zmax, lidarBBoxesTemp[lidarIdx].z + lidarBBoxesTemp[lidarIdx].z_width / 2);
                    zmin = std::min(zmin, lidarBBoxesTemp[lidarIdx].z - lidarBBoxesTemp[lidarIdx].z_width / 2);
                    for (const Eigen::Vector3d& lidarPoints : lidarPcClustersTemp[lidarIdx]){
                        overlappingPcCluster.push_back(lidarPoints);
                    }
                    processedLidarBBoxes[lidarIdx] = true;
                }
                for (int visualIdx : overlappingVisualBBoxes){
                    overlappingBBoxes.push_back(visualBBoxesTemp[visualIdx]);
                    xmax = std::max(xmax, visualBBoxesTemp[visualIdx].x + visualBBoxesTemp[visualIdx].x_width / 2);
                    xmin = std::min(xmin, visualBBoxesTemp[visualIdx].x - visualBBoxesTemp[visualIdx].x_width / 2);
                    ymax = std::max(ymax, visualBBoxesTemp[visualIdx].y + visualBBoxesTemp[visualIdx].y_width / 2);
                    ymin = std::min(ymin, visualBBoxesTemp[visualIdx].y - visualBBoxesTemp[visualIdx].y_width / 2);
                    zmax = std::max(zmax, visualBBoxesTemp[visualIdx].z + visualBBoxesTemp[visualIdx].z_width / 2);
                    zmin = std::min(zmin, visualBBoxesTemp[visualIdx].z - visualBBoxesTemp[visualIdx].z_width / 2);
                    for (const Eigen::Vector3d& visualPoints : visualPcClustersTemp[visualIdx]){
                        overlappingPcCluster.push_back(visualPoints);
                    }
                    processedVisualBBoxes[visualIdx] = true;
                }

                std::vector<Eigen::Vector3d>& fusedPcCluster = overlappingPcCluster;
                Eigen::Vector3d fusedPcClusterCenter, fusedPcClusterStd;
                this->calcPcFeat(fusedPcCluster, fusedPcClusterCenter, fusedPcClusterStd);

                onboardDetector::box3D fusedBBox;
                fusedBBox.x = (xmin + xmax) / 2;
                fusedBBox.y = (ymin + ymax) / 2;
                fusedBBox.z = (zmin + zmax) / 2;
                fusedBBox.x_width = xmax - xmin;
                fusedBBox.y_width = ymax - ymin;
                fusedBBox.z_width = zmax - zmin;
                fusedBBox.Vx = 0;
                fusedBBox.Vy = 0;

                filteredBBoxesTemp.push_back(fusedBBox);
                filteredPcClustersTemp.push_back(fusedPcCluster); 
                filteredPcClusterCentersTemp.push_back(fusedPcClusterCenter);
                filteredPcClusterStdsTemp.push_back(fusedPcClusterStd);
                processedVisualBBoxes[i] = true;
            }
        }

        // STEP 4: Add rest of LiDAR detection 
        for (size_t i = 0; i < lidarBBoxesTemp.size(); ++i) {
            if (processedLidarBBoxes[i]) continue;
            onboardDetector::box3D lidarBBox = lidarBBoxesTemp[i];

            filteredBBoxesTemp.push_back(lidarBBox);
            filteredPcClustersTemp.push_back(lidarPcClustersTemp[i]);
            filteredPcClusterCentersTemp.push_back(lidarPcClusterCentersTemp[i]);
            filteredPcClusterStdsTemp.push_back(lidarPcClusterStdsTemp[i]);
            processedLidarBBoxes[i] = true;
        }
        // STEP 4.5 (Fallback): 如果 UV+DBSCAN 的 IOU 匹配和 LiDAR 都没有产生结果，
        // 以 UV 检测为主体输出所有 UV boxes：
        //   - UV 的 position/size 帧间非常稳定（基于像素范围），适合作为跟踪基础
        //   - 如果某个 UV box 有近距离的 DBSCAN 簇，使用其点云数据
        //   - 如果没有近距离 DBSCAN，使用空点云（仍输出该 UV box 以保持检测连续性）
        //   - 不使用远处的噪声 DBSCAN 簇（它们位置随机跳变，破坏跟踪）
        if (filteredBBoxesTemp.empty() && !this->uvBBoxes_.empty()){
            const double distThresh = 1.5; // UV-DBSCAN 中心距离阈值（米）
            std::vector<bool> dbUsed(this->dbBBoxes_.size(), false);

            for (size_t u = 0; u < this->uvBBoxes_.size(); ++u){
                onboardDetector::box3D uvBox = this->uvBBoxes_[u];

                // 过滤地面边缘假检测：y_width 横跨整个视野（>1.2m）的 UV 框
                // 是地面边缘的深度不连续性，不是真正的障碍物
                // 典型特征：pos(1.16,0.03,*) size(0.44,1.51,*)，y_width=1.51 恒定
                // 注意：z_width 会在 0.32~1.06 之间波动，不能用作过滤条件
                if (uvBox.y_width > 1.2){
                    continue; // 跳过地面边缘假检测
                }

                Eigen::Vector3d uvCenter(uvBox.x, uvBox.y, uvBox.z);

                // 找离该 UV box 最近的、尚未被使用的 DBSCAN 簇
                int bestDB = -1;
                double bestDist = distThresh;
                for (size_t d = 0; d < this->dbBBoxes_.size(); ++d){
                    if (dbUsed[d]) continue;
                    Eigen::Vector3d dbCenter(this->dbBBoxes_[d].x, this->dbBBoxes_[d].y, this->dbBBoxes_[d].z);
                    double dist = (uvCenter - dbCenter).norm();
                    if (dist < bestDist){
                        bestDist = dist;
                        bestDB = static_cast<int>(d);
                    }
                }

                // 始终输出 UV box（保持检测数量帧间一致）
                filteredBBoxesTemp.push_back(uvBox);
                if (bestDB >= 0){
                    // 有近距离的 DBSCAN 簇：附加其点云
                    dbUsed[bestDB] = true;
                    filteredPcClustersTemp.push_back(this->pcClustersVisual_[bestDB]);
                    filteredPcClusterCentersTemp.push_back(this->pcClusterCentersVisual_[bestDB]);
                    filteredPcClusterStdsTemp.push_back(this->pcClusterStdsVisual_[bestDB]);
                }
                else {
                    // 无近距离 DBSCAN：从原始投影点中提取落在 UV box 内的点作为点云
                    // 这解决了 voxelOccThresh 过高导致人体点被全部滤除的问题
                    // 限制最大点数为 200，避免分类计算 O(n*m) 爆炸
                    const int maxPcPoints = 200;
                    std::vector<Eigen::Vector3d> uvPc;
                    double xmin = uvBox.x - uvBox.x_width / 2.0;
                    double xmax = uvBox.x + uvBox.x_width / 2.0;
                    double ymin = uvBox.y - uvBox.y_width / 2.0;
                    double ymax = uvBox.y + uvBox.y_width / 2.0;
                    double zmin = uvBox.z - uvBox.z_width / 2.0;
                    double zmax = uvBox.z + uvBox.z_width / 2.0;
                    // 步进采样：如果投影点很多，按步长跳过以保持速度
                    int step = std::max(1, this->projPointsNum_ / 50000);
                    for (int pi = 0; pi < this->projPointsNum_; pi += step){
                        const Eigen::Vector3d& p = this->projPoints_[pi];
                        if (p(0) >= xmin && p(0) <= xmax &&
                            p(1) >= ymin && p(1) <= ymax &&
                            p(2) >= zmin && p(2) <= zmax){
                            uvPc.push_back(p);
                            if (int(uvPc.size()) >= maxPcPoints) break;
                        }
                    }
                    filteredPcClustersTemp.push_back(uvPc);
                    // 计算点云中心和标准差
                    Eigen::Vector3d pcCenter(uvBox.x, uvBox.y, uvBox.z);
                    Eigen::Vector3d pcStd(0.1, 0.1, 0.1);
                    if (!uvPc.empty()){
                        pcCenter = Eigen::Vector3d::Zero();
                        for (const auto& p : uvPc) pcCenter += p;
                        pcCenter /= double(uvPc.size());
                        pcStd = Eigen::Vector3d::Zero();
                        for (const auto& p : uvPc){
                            pcStd(0) += (p(0) - pcCenter(0)) * (p(0) - pcCenter(0));
                            pcStd(1) += (p(1) - pcCenter(1)) * (p(1) - pcCenter(1));
                            pcStd(2) += (p(2) - pcCenter(2)) * (p(2) - pcCenter(2));
                        }
                        pcStd /= double(uvPc.size());
                        pcStd(0) = std::sqrt(pcStd(0));
                        pcStd(1) = std::sqrt(pcStd(1));
                        pcStd(2) = std::sqrt(pcStd(2));
                    }
                    filteredPcClusterCentersTemp.push_back(pcCenter);
                    filteredPcClusterStdsTemp.push_back(pcStd);
                }
            }

            RCLCPP_INFO_THROTTLE(this->get_logger(), *this->get_clock(), 3000,
                "[STEP4.5] UV-based fallback: %zu boxes (UV=%zu, DB=%zu)",
                filteredBBoxesTemp.size(), this->uvBBoxes_.size(), this->dbBBoxes_.size());
        }

        this->filteredBBoxesBeforeYolo_ = filteredBBoxesTemp; // for visualization

        // STEP 5: YOLO fusion - improve classification and split incorrect bboxes
        if (this->yoloDetectionResults_.detections.size() != 0){
            std::vector<int> best3DBBoxForYOLO(this->yoloDetectionResults_.detections.size(), -1);

            // Project 2D bbox in color image plane from 3D
            vision_msgs::msg::Detection2DArray filteredDetectionResults;
            for (int j=0; j<int(filteredBBoxesTemp.size()); ++j){
                onboardDetector::box3D bbox = filteredBBoxesTemp[j];

                // 1. transform the bounding boxes into the camera frame
                Eigen::Vector3d centerWorld (bbox.x, bbox.y, bbox.z);
                Eigen::Vector3d sizeWorld (bbox.x_width, bbox.y_width, bbox.z_width);
                Eigen::Vector3d centerCam, sizeCam;
                this->transformBBox(centerWorld, sizeWorld, -this->orientationColor_.inverse() * this->positionColor_, this->orientationColor_.inverse(), centerCam, sizeCam);

                // 2. find the top left and bottom right corner 3D position
                Eigen::Vector3d topleft (centerCam(0)-sizeCam(0)/2, centerCam(1)-sizeCam(1)/2, centerCam(2));
                Eigen::Vector3d bottomright (centerCam(0)+sizeCam(0)/2, centerCam(1)+sizeCam(1)/2, centerCam(2));

                // 3. project those two points into the camera image plane
                int tlX = (this->fxC_ * topleft(0) + this->cxC_ * topleft(2)) / topleft(2);
                int tlY = (this->fyC_ * topleft(1) + this->cyC_ * topleft(2)) / topleft(2);
                int brX = (this->fxC_ * bottomright(0) + this->cxC_ * bottomright(2)) / bottomright(2);
                int brY = (this->fyC_ * bottomright(1) + this->cyC_ * bottomright(2)) / bottomright(2);

                vision_msgs::msg::Detection2D result;
                result.bbox.center.position.x = tlX;
                result.bbox.center.position.y = tlY;
                result.bbox.size_x = brX - tlX;
                result.bbox.size_y = brY - tlY;
                filteredDetectionResults.detections.push_back(result);
            }

            for (int i=0; i<int(this->yoloDetectionResults_.detections.size()); ++i){
                int tlXTarget = int(this->yoloDetectionResults_.detections[i].bbox.center.position.x);
                int tlYTarget = int(this->yoloDetectionResults_.detections[i].bbox.center.position.y);
                int brXTarget = tlXTarget + int(this->yoloDetectionResults_.detections[i].bbox.size_x);
                int brYTarget = tlYTarget + int(this->yoloDetectionResults_.detections[i].bbox.size_y);

                double bestIOU = 0.0;
                int bestIdx = -1;
                for (int j = 0; j < int(filteredBBoxesTemp.size()); ++j) {
                    int tlX = int(filteredDetectionResults.detections[j].bbox.center.position.x);
                    int tlY = int(filteredDetectionResults.detections[j].bbox.center.position.y);
                    int brX = tlX + int(filteredDetectionResults.detections[j].bbox.size_x);
                    int brY = tlY + int(filteredDetectionResults.detections[j].bbox.size_y);

                    double xOverlap = double(std::max(0, std::min(brX, brXTarget) - std::max(tlX, tlXTarget)));
                    double yOverlap = double(std::max(0, std::min(brY, brYTarget) - std::max(tlY, tlYTarget)));
                    double intersection = xOverlap * yOverlap;

                    double areaBox = double((brX - tlX) * (brY - tlY));
                    double areaBoxTarget = double((brXTarget - tlXTarget) * (brYTarget - tlYTarget));
                    double unionArea = areaBox + areaBoxTarget - intersection;

                    double IOU = (unionArea == 0) ? 0 : intersection / unionArea;
                    if (IOU > bestIOU){
                        bestIOU = IOU;
                        bestIdx = j;
                    }
                }

                if (bestIOU > 0.0){
                    best3DBBoxForYOLO[i] = bestIdx;
                }
            }

            std::map<int, std::vector<int>> box3DToYolo;
            for (int i = 0; i < int(best3DBBoxForYOLO.size()); ++i) {
                int idx3D = best3DBBoxForYOLO[i];
                if (idx3D >= 0 && idx3D < int(filteredBBoxesTemp.size())){
                    box3DToYolo[idx3D].push_back(i);
                }
            }

            std::vector<onboardDetector::box3D> newFilteredBBoxes;
            std::vector<std::vector<Eigen::Vector3d>> newFilteredPcClusters;
            std::vector<Eigen::Vector3d> newFilteredPcClusterCenters;
            std::vector<Eigen::Vector3d> newFilteredPcClusterStds;
            
            for (int idx3D = 0; idx3D < int(filteredBBoxesTemp.size()); ++idx3D) {
                auto it = box3DToYolo.find(idx3D);
                // Case 1: No corresponding yolo box
                if (it == box3DToYolo.end()) {
                    newFilteredBBoxes.push_back(filteredBBoxesTemp[idx3D]);
                    newFilteredPcClusters.push_back(filteredPcClustersTemp[idx3D]);
                    newFilteredPcClusterCenters.push_back(filteredPcClusterCentersTemp[idx3D]);
                    newFilteredPcClusterStds.push_back(filteredPcClusterStdsTemp[idx3D]);
                    continue;
                }

                std::vector<int> yoloIndices = it->second;
                // Case 2: one yolo box corresponds to one 3D box
                if (yoloIndices.size() == 1) {
                    filteredBBoxesTemp[idx3D].is_dynamic = true;
                    filteredBBoxesTemp[idx3D].is_human = true;
                    newFilteredBBoxes.push_back(filteredBBoxesTemp[idx3D]);
                    newFilteredPcClusters.push_back(filteredPcClustersTemp[idx3D]);
                    newFilteredPcClusterCenters.push_back(filteredPcClusterCentersTemp[idx3D]);
                    newFilteredPcClusterStds.push_back(filteredPcClusterStdsTemp[idx3D]);
                // Case 3: multiple yolo boxes correspond to one 3D box -> split
                } else {
                    std::vector<Eigen::Vector3d> cloudCluster = filteredPcClustersTemp[idx3D];

                    // assign points to closest YOLO box
                    int allowMargin = 0;
                    std::vector<int> assignment(cloudCluster.size(), -1);
                    for (size_t pi = 0; pi < cloudCluster.size(); ++pi){
                        Eigen::Vector3d ptWorld = cloudCluster[pi];
                        Eigen::Vector3d ptCam = this->orientationColor_.inverse() * (ptWorld - this->positionColor_);

                        int u = (this->fxC_ * ptCam(0) + this->cxC_ * ptCam(2)) / ptCam(2);
                        int v = (this->fyC_ * ptCam(1) + this->cyC_ * ptCam(2)) / ptCam(2);

                        int closestDist = std::numeric_limits<int>::max();
                        for (int yidx : yoloIndices){
                            int XTarget = int(this->yoloDetectionResults_.detections[yidx].bbox.center.position.x);
                            int YTarget = int(this->yoloDetectionResults_.detections[yidx].bbox.center.position.y);
                            int XTargetWid = int(this->yoloDetectionResults_.detections[yidx].bbox.size_x);
                            int YTargetWid = int(this->yoloDetectionResults_.detections[yidx].bbox.size_y);
                            int xMin = XTarget;
                            int xMax = XTarget + XTargetWid;
                            int yMin = YTarget;
                            int yMax = YTarget + YTargetWid;

                            if (u >= xMin-allowMargin && u <= xMax+allowMargin && v >= yMin-allowMargin && v <= yMax+allowMargin) {
                                int horizontalDistance = 0;
                                if (u < xMin) {
                                    horizontalDistance = xMin - u;
                                } else if (u > xMax) {
                                    horizontalDistance = u - xMax;
                                } else {
                                    horizontalDistance = std::max(xMin - u, u - xMax);
                                }

                                int distance = horizontalDistance;
                                if (distance < closestDist){
                                    assignment[pi] = yidx;
                                    closestDist = distance;
                                }
                            }
                        }
                    }

                    std::vector<bool> flag(cloudCluster.size(), false);
                    for (int yidx : yoloIndices){
                        std::vector<Eigen::Vector3d> subCloud;
                        for (size_t pi = 0; pi < cloudCluster.size(); ++pi){
                            if (flag[pi]) continue;
                            if (assignment[pi] == yidx){
                                subCloud.push_back(cloudCluster[pi]);
                                flag[pi] = true;
                            }
                        }
                        if (subCloud.size() != 0){
                            onboardDetector::box3D newBox;
                            Eigen::Vector3d center, stddev;
                            center = onboardDetector::computeCenter(subCloud);

                            double xMin = std::numeric_limits<double>::max(), xMax = std::numeric_limits<double>::lowest();
                            double yMin = std::numeric_limits<double>::max(), yMax = std::numeric_limits<double>::lowest();
                            double zMin = std::numeric_limits<double>::max(), zMax = std::numeric_limits<double>::lowest();

                            for (const auto &pt : subCloud) {
                                xMin = std::min(xMin, pt.x());
                                xMax = std::max(xMax, pt.x());
                                yMin = std::min(yMin, pt.y());
                                yMax = std::max(yMax, pt.y());
                                zMin = std::min(zMin, pt.z());
                                zMax = std::max(zMax, pt.z());
                            }
                            newBox.x = (xMin + xMax) / 2.;
                            newBox.y = (yMin + yMax) / 2.;
                            newBox.z = (zMin + zMax) / 2.;
                            newBox.x_width = xMax - xMin;
                            newBox.y_width = yMax - yMin;
                            newBox.z_width = zMax - zMin;
                            if (newBox.x_width <= 0 or newBox.y_width <= 0 or newBox.z_width <= 0){
                                continue;
                            }

                            newBox.is_dynamic = true;
                            newBox.is_human = true;

                            stddev = onboardDetector::computeStd(subCloud, center);
                            newFilteredBBoxes.push_back(newBox);
                            newFilteredPcClusters.push_back(subCloud);
                            newFilteredPcClusterCenters.push_back(center);
                            newFilteredPcClusterStds.push_back(stddev);
                        }
                    }
                }
            }
            filteredBBoxesTemp = newFilteredBBoxes;
            filteredPcClustersTemp = newFilteredPcClusters;
            filteredPcClusterCentersTemp = newFilteredPcClusterCenters;
            filteredPcClusterStdsTemp = newFilteredPcClusterStds;
        }
        this->filteredBBoxes_ = filteredBBoxesTemp;
        this->filteredPcClusters_ = filteredPcClustersTemp;
        this->filteredPcClusterCenters_ = filteredPcClusterCentersTemp;
        this->filteredPcClusterStds_ = filteredPcClusterStdsTemp;
    }

    void dynamicDetector::transformUVBBoxes(std::vector<onboardDetector::box3D>& bboxes){
        bboxes.clear();
        for(size_t i = 0; i < this->uvDetector_->box3Ds.size(); ++i){
            onboardDetector::box3D bbox;
            double x = this->uvDetector_->box3Ds[i].x; 
            double y = this->uvDetector_->box3Ds[i].y;
            double z = this->uvDetector_->box3Ds[i].z;
            double xWidth = this->uvDetector_->box3Ds[i].x_width;
            double yWidth = this->uvDetector_->box3Ds[i].y_width;
            double zWidth = this->uvDetector_->box3Ds[i].z_width;

            Eigen::Vector3d center (x, y, z);
            Eigen::Vector3d size (xWidth, yWidth, zWidth);
            Eigen::Vector3d newCenter, newSize;

            this->transformBBox(center, size, this->positionDepth_, this->orientationDepth_, newCenter, newSize);

            // assign values to bounding boxes in the map frame
            bbox.x = newCenter(0);
            bbox.y = newCenter(1);
            bbox.z = newCenter(2);
            bbox.x_width = newSize(0);
            bbox.y_width = newSize(1);
            bbox.z_width = newSize(2);
            bboxes.push_back(bbox);            
        }        
    }

    void dynamicDetector::projectDepthImage(){
        this->projPointsNum_ = 0;

        int cols = this->depthImage_.cols;
        int rows = this->depthImage_.rows;
        uint16_t* rowPtr;

        Eigen::Vector3d currPointCam, currPointMap;
        double depth;
        const double inv_factor = 1.0 / this->depthScale_;
        const double inv_fx = 1.0 / this->fx_;
        const double inv_fy = 1.0 / this->fy_;

        // iterate through each pixel in the depth image
        for (int v=this->depthFilterMargin_; v<rows-this->depthFilterMargin_; v=v+this->skipPixel_){ // row
            rowPtr = this->depthImage_.ptr<uint16_t>(v) + this->depthFilterMargin_;
            for (int u=this->depthFilterMargin_; u<cols-this->depthFilterMargin_; u=u+this->skipPixel_){ // column
                depth = (*rowPtr) * inv_factor;
                
                if (*rowPtr == 0) {
                    depth = this->raycastMaxLength_ + 0.1;
                } else if (depth < this->depthMinValue_) {
                    continue;
                } else if (depth > this->depthMaxValue_) {
                    depth = this->raycastMaxLength_ + 0.1;
                }
                rowPtr =  rowPtr + this->skipPixel_;

                // get 3D point in camera frame
                currPointCam(0) = (u - this->cx_) * depth * inv_fx;
                currPointCam(1) = (v - this->cy_) * depth * inv_fy;
                currPointCam(2) = depth;
                currPointMap = this->orientationDepth_ * currPointCam + this->positionDepth_; // transform to map coordinate

                this->projPoints_[this->projPointsNum_] = currPointMap;
                this->pointsDepth_[this->projPointsNum_] = depth;
                this->projPointsNum_ = this->projPointsNum_ + 1;
            }
        } 
    }

    void dynamicDetector::filterPoints(const std::vector<Eigen::Vector3d>& points, std::vector<Eigen::Vector3d>& filteredPoints){
        // currently there is only one filtered (might include more in the future)
        std::vector<Eigen::Vector3d> voxelFilteredPoints;
        this->voxelFilter(points, voxelFilteredPoints);
        filteredPoints = voxelFilteredPoints;
    }


    void dynamicDetector::clusterPointsAndBBoxes(const std::vector<Eigen::Vector3d>& points, std::vector<onboardDetector::box3D>& bboxes, std::vector<std::vector<Eigen::Vector3d>>& pcClusters, std::vector<Eigen::Vector3d>& pcClusterCenters, std::vector<Eigen::Vector3d>& pcClusterStds){
        std::vector<onboardDetector::Point> pointsDB;
        this->eigenToDBPointVec(points, pointsDB, points.size());

        this->dbCluster_.reset(new DBSCAN (this->dbMinPointsCluster_, this->dbEpsilon_, pointsDB));

        // DBSCAN clustering
        this->dbCluster_->run();

        // get the cluster data with bounding boxes
        // iterate through all the clustered points and find number of clusters
        int clusterNum = 0;
        for (size_t i=0; i<this->dbCluster_->m_points.size(); ++i){
            onboardDetector::Point pDB = this->dbCluster_->m_points[i];
            if (pDB.clusterID > clusterNum){
                clusterNum = pDB.clusterID;
            }
        }

        // 与 ROS1 一致：使用临时变量，然后过滤过大的 bounding box
        std::vector<std::vector<Eigen::Vector3d>> pcClustersTemp;
        pcClustersTemp.resize(clusterNum);
        for (size_t i=0; i<this->dbCluster_->m_points.size(); ++i){
            onboardDetector::Point pDB = this->dbCluster_->m_points[i];
            if (pDB.clusterID > 0){
                Eigen::Vector3d p = this->dbPointToEigen(pDB);
                pcClustersTemp[pDB.clusterID-1].push_back(p);
            }            
        }

        // calculate the bounding boxes and clusters (与 ROS1 一致：先计算 bbox，过滤过大的，再选择性添加)
        pcClusters.clear();
        bboxes.clear();
        for (size_t i=0; i<pcClustersTemp.size(); ++i){
            onboardDetector::box3D box;

            double xmin = pcClustersTemp[i][0](0);
            double ymin = pcClustersTemp[i][0](1);
            double zmin = pcClustersTemp[i][0](2);
            double xmax = pcClustersTemp[i][0](0);
            double ymax = pcClustersTemp[i][0](1);
            double zmax = pcClustersTemp[i][0](2);
            for (size_t j=0; j<pcClustersTemp[i].size(); ++j){
                xmin = (pcClustersTemp[i][j](0)<xmin)?pcClustersTemp[i][j](0):xmin;
                ymin = (pcClustersTemp[i][j](1)<ymin)?pcClustersTemp[i][j](1):ymin;
                zmin = (pcClustersTemp[i][j](2)<zmin)?pcClustersTemp[i][j](2):zmin;
                xmax = (pcClustersTemp[i][j](0)>xmax)?pcClustersTemp[i][j](0):xmax;
                ymax = (pcClustersTemp[i][j](1)>ymax)?pcClustersTemp[i][j](1):ymax;
                zmax = (pcClustersTemp[i][j](2)>zmax)?pcClustersTemp[i][j](2):zmax;
            }
            box.id = i;

            box.x = (xmax + xmin)/2.0;
            box.y = (ymax + ymin)/2.0;
            box.z = (zmax + zmin)/2.0;
            box.x_width = (xmax - xmin)>0.1?(xmax-xmin):0.1;
            box.y_width = (ymax - ymin)>0.1?(ymax-ymin):0.1;
            box.z_width = (zmax - zmin);

            // 与 ROS1 一致：过滤过大的 bounding box
            if(box.x_width > this->maxObjectSize_(0) || box.y_width > this->maxObjectSize_(1) || box.z_width > this->maxObjectSize_(2)){
                continue;
            }
            bboxes.push_back(box);
            pcClusters.push_back(pcClustersTemp[i]);
        }

        // 计算聚类特征（必须清空后再添加，否则每帧累积导致索引错位）
        pcClusterCenters.clear();
        pcClusterStds.clear();
        for (size_t i=0 ; i<pcClusters.size() ; ++i){
            Eigen::Vector3d pcClusterCenter(0.,0.,0.);
            Eigen::Vector3d pcClusterStd(0.,0.,0.);
            this->calcPcFeat(pcClusters[i], pcClusterCenter, pcClusterStd);
            pcClusterCenters.push_back(pcClusterCenter);
            pcClusterStds.push_back(pcClusterStd);
        }
    }

    void dynamicDetector::voxelFilter(const std::vector<Eigen::Vector3d>& points, std::vector<Eigen::Vector3d>& filteredPoints){
        const double res = 0.1; // resolution of voxel
        int xVoxels = ceil(2*this->localSensorRange_(0)/res); int yVoxels = ceil(2*this->localSensorRange_(1)/res); int zVoxels = ceil(2*this->localSensorRange_(2)/res);
        int totalVoxels = xVoxels * yVoxels * zVoxels;

        // Debug logging to catch bad allocation size
        if (totalVoxels <= 0 || totalVoxels > 100000000) {
             RCLCPP_ERROR(this->get_logger(), "Invalid totalVoxels: %d. Range: [%f, %f, %f]", 
                totalVoxels, this->localSensorRange_(0), this->localSensorRange_(1), this->localSensorRange_(2));
             return;
        }

        // std::vector<bool> voxelOccupancyVec (totalVoxels, false);
        std::vector<int> voxelOccupancyVec (totalVoxels, 0);

        // Iterate through each points in the cloud
        filteredPoints.clear();
        
        for (int i=0; i<this->projPointsNum_; ++i){
            Eigen::Vector3d p = points[i];

            if (this->isInFilterRange(p) and p(2) >= this->groundHeight_ and this->pointsDepth_[i] <= this->raycastMaxLength_){
                // find the corresponding voxel id in the vector and check whether it is occupied
                int pID = this->posToAddress(p, res);

                // Check for valid pID to avoid out-of-bounds access
                if (pID >= 0 && pID < totalVoxels) {
                    // add one point
                    voxelOccupancyVec[pID] +=1;

                    // add only if thresh points are found
                    if (voxelOccupancyVec[pID] == this->voxelOccThresh_){
                        filteredPoints.push_back(p);
                    }
                }
            }
        }  
    }

    void dynamicDetector::calcPcFeat(const std::vector<Eigen::Vector3d>& pcCluster, Eigen::Vector3d& pcClusterCenter, Eigen::Vector3d& pcClusterStd){
        int numPoints = pcCluster.size();
        
        // center
        for (int i=0 ; i<numPoints ; i++){
            pcClusterCenter(0) += pcCluster[i](0)/numPoints;
            pcClusterCenter(1) += pcCluster[i](1)/numPoints;
            pcClusterCenter(2) += pcCluster[i](2)/numPoints;
        }

        // std
        for (int i=0 ; i<numPoints ; i++){
            pcClusterStd(0) += std::pow(pcCluster[i](0) - pcClusterCenter(0),2);
            pcClusterStd(1) += std::pow(pcCluster[i](1) - pcClusterCenter(1),2);
            pcClusterStd(2) += std::pow(pcCluster[i](2) - pcClusterCenter(2),2);
        }        

        // take square root
        pcClusterStd(0) = std::sqrt(pcClusterStd(0)/numPoints);
        pcClusterStd(1) = std::sqrt(pcClusterStd(1)/numPoints);
        pcClusterStd(2) = std::sqrt(pcClusterStd(2)/numPoints);
    }


    double dynamicDetector::calBoxIOU(const onboardDetector::box3D& box1, const onboardDetector::box3D& box2, bool ignoreZmin){
        double box1Volume = box1.x_width * box1.y_width * box1.z_width;
        double box2Volume = box2.x_width * box2.y_width * box2.z_width;

        double l1Y = box1.y+box1.y_width/2.-(box2.y-box2.y_width/2.);
        double l2Y = box2.y+box2.y_width/2.-(box1.y-box1.y_width/2.);
        double l1X = box1.x+box1.x_width/2.-(box2.x-box2.x_width/2.);
        double l2X = box2.x+box2.x_width/2.-(box1.x-box1.x_width/2.);
        double l1Z = box1.z+box1.z_width/2.-(box2.z-box2.z_width/2.);
        double l2Z = box2.z+box2.z_width/2.-(box1.z-box1.z_width/2.);

        if (ignoreZmin){
            // modify box1 and box2 volume based on the maximum lower z of two
            double zmin = std::max(box1.z - box1.z_width/2., box2.z - box2.z_width/2.);
            double zWidth1 = box1.z_width/2. + (box1.z - zmin);
            double zWidth2 = box2.z_width/2. + (box2.z - zmin);
            box1Volume = box1.x_width * box1.y_width * zWidth1;
            box2Volume = box2.x_width * box2.y_width * zWidth2;

            l1Z = box1.z+box1.z_width/2. - zmin;
            l2Z = box2.z+box2.z_width/2. - zmin;
        }

        double overlapX = std::min( l1X , l2X );
        double overlapY = std::min( l1Y , l2Y );
        double overlapZ = std::min( l1Z , l2Z );
       
        if (std::max(l1X, l2X)<=std::max(box1.x_width,box2.x_width)){ 
            overlapX = std::min(box1.x_width, box2.x_width);
        }
        if (std::max(l1Y, l2Y)<=std::max(box1.y_width,box2.y_width)){ 
            overlapY = std::min(box1.y_width, box2.y_width);
        }
        if (std::max(l1Z, l2Z)<=std::max(box1.z_width,box2.z_width)){ 
            overlapZ = std::min(box1.z_width, box2.z_width);
        }


        double overlapVolume = overlapX * overlapY *  overlapZ;
        double IOU = overlapVolume / (box1Volume+box2Volume-overlapVolume);
        
        // D-IOU
        if (overlapX<=0 || overlapY<=0 ||overlapZ<=0){
            IOU = 0;
        }
        return IOU;
    }

    void dynamicDetector::getYolo3DBBox(const vision_msgs::msg::Detection2D& detection, onboardDetector::box3D& bbox3D, cv::Rect& bboxVis){
        if (this->alignedDepthImage_.empty()){
            return;
        }

        const Eigen::Vector3d humanSize (0.5, 0.5, 1.8);

        // 1. retrive 2D detection result
        int topX = int(detection.bbox.center.position.x - detection.bbox.size_x / 2.0); 
        int topY = int(detection.bbox.center.position.y - detection.bbox.size_y / 2.0); 
        int xWidth = int(detection.bbox.size_x); 
        int yWidth = int(detection.bbox.size_y); 
        bboxVis.x = topX;
        bboxVis.y = topY;
        bboxVis.height = yWidth;
        bboxVis.width = xWidth;

        // 2. get thickness estimation (double MAD: double Median Absolute Deviation)
        uint16_t* rowPtr;
        double depth;
        const double inv_factor = 1.0 / this->depthScale_;
        int vMin = std::max(topY, this->depthFilterMargin_);
        int uMin = std::max(topX, this->depthFilterMargin_);
        int vMax = std::min(topY+yWidth, this->imgRows_-this->depthFilterMargin_);
        int uMax = std::min(topX+xWidth, this->imgCols_-this->depthFilterMargin_);
        std::vector<double> depthValues;


        // record the depth values in the potential regions
        for (int v=vMin; v<vMax; ++v){ // row
            rowPtr = this->alignedDepthImage_.ptr<uint16_t>(v);
            for (int u=uMin; u<uMax; ++u){ // column
                depth = (*rowPtr) * inv_factor;
                if (depth >= this->depthMinValue_ and depth <= this->depthMaxValue_){
                    depthValues.push_back(depth);
                }
                ++rowPtr;
            }
        }
        if (depthValues.size() == 0){ // in case of out of range
            return;
        }

        // double MAD calculation
        double depthMedian, MAD;
        this->calculateMAD(depthValues, depthMedian, MAD);
        // cout << "MAD: " << MAD << endl;

        double depthMin = 10.0; double depthMax = -10.0;
        // find min max depth value
        for (int v=vMin; v<vMax; ++v){ // row
            rowPtr = this->alignedDepthImage_.ptr<uint16_t>(v);
            for (int u=uMin; u<uMax; ++u){ // column
                depth = (*rowPtr) * inv_factor;
                if (depth >= this->depthMinValue_ and depth <= this->depthMaxValue_){
                    if ((depth < depthMin) and (depth >= depthMedian - 1.5 * MAD)){
                        depthMin = depth;
                    }

                    if ((depth > depthMax) and (depth <= depthMedian + 1.5 * MAD)){
                        depthMax = depth;
                    }
                }
                ++rowPtr;
            }
        }
        
        if (depthMin == 10.0 or depthMax == -10.0){ // in case the depth value is not available
            return;
        }

        // 3. project points into 3D in the camera frame
        Eigen::Vector3d pUL, pBR, center;
        pUL(0) = (topX - this->cxC_) * depthMedian / this->fxC_;
        pUL(1) = (topY - this->cyC_) * depthMedian / this->fyC_;
        pUL(2) = depthMedian;

        pBR(0) = (topX + xWidth - this->cxC_) * depthMedian / this->fxC_;
        pBR(1) = (topY + yWidth- this->cyC_) * depthMedian / this->fyC_;
        pBR(2) = depthMedian;

        center(0) = (pUL(0) + pBR(0))/2.0;
        center(1) = (pUL(1) + pBR(1))/2.0;
        center(2) = depthMedian;

        double xWidth3D = std::abs(pBR(0) - pUL(0));
        double yWidth3D = std::abs(pBR(1) - pUL(1));
        double zWidth3D = depthMax - depthMin; 
        if ((zWidth3D/humanSize(2)>=2.0) or (zWidth3D/humanSize(2) <= 0.5)){ // error is too large, then use the predefined size
            zWidth3D = humanSize(2);
        }       
        Eigen::Vector3d size (xWidth3D, yWidth3D, zWidth3D);

        // 4. transform 3D points into world frame
        Eigen::Vector3d newCenter, newSize;
        this->transformBBox(center, size, this->positionColor_, this->orientationColor_, newCenter, newSize);
        bbox3D.x = newCenter(0);
        bbox3D.y = newCenter(1);
        bbox3D.z = newCenter(2);

        bbox3D.x_width = newSize(0);
        bbox3D.y_width = newSize(1);
        bbox3D.z_width = newSize(2);

        // 5. check the bounding box size. If the bounding box size is too different from the predefined size, overwrite the size
        if ((bbox3D.x_width/humanSize(0)>=2.0) or (bbox3D.x_width/humanSize(0)<=0.5)){
            bbox3D.x_width = humanSize(0);
        }

        if ((bbox3D.y_width/humanSize(1)>=2.0) or (bbox3D.y_width/humanSize(1)<=0.5)){
            bbox3D.y_width = humanSize(1);
        }

        if ((bbox3D.z_width/humanSize(2)>=2.0) or (bbox3D.z_width/humanSize(2)<=0.5)){
            bbox3D.z = humanSize(2)/2.;
            bbox3D.z_width = humanSize(2);
        }
    }


    void dynamicDetector::calculateMAD(std::vector<double>& depthValues, double& depthMedian, double& MAD){
        std::sort(depthValues.begin(), depthValues.end());
        int medianIdx = int(depthValues.size()/2);
        depthMedian = depthValues[medianIdx]; // median of all data

        std::vector<double> deviations;
        for (size_t i=0; i<depthValues.size(); ++i){
            deviations.push_back(std::abs(depthValues[i] - depthMedian));
        }
        std::sort(deviations.begin(), deviations.end());
        MAD = deviations[int(deviations.size()/2)];
    }


    void dynamicDetector::boxAssociation(std::vector<int>& bestMatch){
        int numObjs = this->filteredBBoxes_.size();
        
        if (this->boxHist_.size() == 0){ // initialize new bounding box history if no history exists
            this->boxHist_.resize(numObjs);
            this->pcHist_.resize(numObjs);
            bestMatch.resize(this->filteredBBoxes_.size(), -1); // first detection no match
            for (int i=0 ; i<numObjs ; ++i){
                // initialize history for bbox, pc and KF
                this->boxHist_[i].push_back(this->filteredBBoxes_[i]);
                this->pcHist_[i].push_back(this->filteredPcClusters_[i]);
                MatrixXd states, A, B, H, P, Q, R;       
                this->kalmanFilterMatrixAcc(this->filteredBBoxes_[i], states, A, B, H, P, Q, R);
                onboardDetector::kalman_filter newFilter;
                newFilter.setup(states, A, B, H, P, Q, R);
                this->filters_.push_back(newFilter);
            }
        }
        else{
            // start association only if a new detection is available
            if (this->newDetectFlag_){
                this->boxAssociationHelper(bestMatch);
            }
        }

        this->newDetectFlag_ = false; // the most recent detection has been associated
    }

    void dynamicDetector::boxAssociationHelper(std::vector<int>& bestMatch){
        int numObjs = this->filteredBBoxes_.size();
        std::vector<onboardDetector::box3D> propedBoxes;
        std::vector<Eigen::VectorXd> propedBoxesFeat;
        std::vector<Eigen::VectorXd> currBoxesFeat;
        bestMatch.resize(numObjs);

        // linear propagation: prediction of previous box in current frame
        this->linearProp(propedBoxes);

        // generate feature
        this->genFeat(propedBoxes, numObjs, propedBoxesFeat, currBoxesFeat);

        // calculate association: find best match
        this->findBestMatch(propedBoxesFeat, currBoxesFeat, propedBoxes, bestMatch);

        // 注意：不在此处调用 kalmanFilterAndUpdateHist
        // 由 trackingCB 统一调用，与 ROS1 原版一致
    }

    void dynamicDetector::genFeat(const std::vector<onboardDetector::box3D>& propedBoxes, int numObjs, std::vector<Eigen::VectorXd>& propedBoxesFeat, std::vector<Eigen::VectorXd>& currBoxesFeat){
        propedBoxesFeat.resize(propedBoxes.size());
        currBoxesFeat.resize(numObjs);
        this->genFeatHelper(propedBoxesFeat, propedBoxes);
        this->genFeatHelper(currBoxesFeat, this->filteredBBoxes_);
    }

    void dynamicDetector::genFeatHelper(std::vector<Eigen::VectorXd>& features, const std::vector<onboardDetector::box3D>& boxes){ 
        Eigen::VectorXd featureWeights(10); // 3pos + 3size + 1 pc length + 3 pc std
        featureWeights << 2, 2, 2, 1, 1, 1, 0.5, 0.5, 0.5, 0.5;
        for (size_t i=0 ; i<boxes.size() ; i++){
            Eigen::VectorXd feature = Eigen::VectorXd::Zero(10);
            features[i] = feature;
            features[i](0) = (boxes[i].x - this->position_(0)) * featureWeights(0) ;
            features[i](1) = (boxes[i].y - this->position_(1)) * featureWeights(1);
            features[i](2) = (boxes[i].z - this->position_(2)) * featureWeights(2);
            features[i](3) = boxes[i].x_width * featureWeights(3);
            features[i](4) = boxes[i].y_width * featureWeights(4);
            features[i](5) = boxes[i].z_width * featureWeights(5);
            // 仅当索引在当前帧数据范围内时才使用点云特征
            // 对于历史预测的 proposed boxes，这些特征不可用，使用 0
            if (i < this->filteredPcClusters_.size() && i < this->filteredPcClusterStds_.size()){
                features[i](6) = this->filteredPcClusters_[i].size() * featureWeights(6);
                features[i](7) = this->filteredPcClusterStds_[i](0) * featureWeights(7);
                features[i](8) = this->filteredPcClusterStds_[i](1) * featureWeights(8);
                features[i](9) = this->filteredPcClusterStds_[i](2) * featureWeights(9);
            }
            // 修复 NaN 问题（与 ROS1 一致）
            for(int j = 0; j < features[i].size(); ++j) {
                if(std::isnan(features[i](j)) || std::isinf(features[i](j))) {
                    features[i](j) = 0.0;
                }
            }
        }
    }

    void dynamicDetector::linearProp(std::vector<onboardDetector::box3D>& propedBoxes){
        onboardDetector::box3D propedBox;
        for (size_t i=0 ; i<this->boxHist_.size() ; i++){
            propedBox = this->boxHist_[i][0];
            propedBox.x += propedBox.Vx*this->actualDt_;
            propedBox.y += propedBox.Vy*this->actualDt_;
            propedBoxes.push_back(propedBox);
        }
    }

    void dynamicDetector::findBestMatch(const std::vector<Eigen::VectorXd>& propedBoxesFeat, const std::vector<Eigen::VectorXd>& currBoxesFeat, const std::vector<onboardDetector::box3D>& propedBoxes, std::vector<int>& bestMatch){
        
        int numObjs = this->filteredBBoxes_.size();
        std::vector<double> bestSims; // best similarity
        bestSims.resize(numObjs);

        for (int i=0 ; i<numObjs ; i++){
            double bestSim = -1.;
            int bestMatchInd = -1;
            for (size_t j=0 ; j<propedBoxes.size() ; j++){
                double sim = propedBoxesFeat[j].dot(currBoxesFeat[i])/(propedBoxesFeat[j].norm()*currBoxesFeat[i].norm());
                if (sim >= bestSim){
                    bestSim = sim;
                    bestSims[i] = sim;
                    bestMatchInd = j;
                }
            }

            if (bestMatchInd < 0 || bestMatchInd >= int(propedBoxes.size())){
                bestSims[i] = 0;
                bestMatch[i] = -1;
            }
            else {
                double iou = this->calBoxIOU(this->filteredBBoxes_[i], propedBoxes[bestMatchInd]);
                if(!(bestSims[i]>this->simThresh_ && iou)){
                    bestSims[i] = 0;
                    bestMatch[i] = -1;
                }
                else {
                    bestMatch[i] = bestMatchInd;
                }
            }
        }
    }


    void dynamicDetector::kalmanFilterAndUpdateHist(const std::vector<int>& bestMatch){
        std::vector<std::deque<onboardDetector::box3D>> boxHistTemp; 
        std::vector<std::deque<std::vector<Eigen::Vector3d>>> pcHistTemp;
        std::vector<onboardDetector::kalman_filter> filtersTemp;
        std::deque<onboardDetector::box3D> newSingleBoxHist;
        std::deque<std::vector<Eigen::Vector3d>> newSinglePcHist; 
        onboardDetector::kalman_filter newFilter;
        std::vector<onboardDetector::box3D> trackedBBoxesTemp;

        newSingleBoxHist.resize(0);
        newSinglePcHist.resize(0);
        int numObjs = this->filteredBBoxes_.size();

        for (int i=0 ; i<numObjs ; i++){
            onboardDetector::box3D newEstimatedBBox; // from kalman filter

            // inheret history. push history one by one
            if (bestMatch[i]>=0){
                boxHistTemp.push_back(this->boxHist_[bestMatch[i]]);
                pcHistTemp.push_back(this->pcHist_[bestMatch[i]]);
                filtersTemp.push_back(this->filters_[bestMatch[i]]);

                // kalman filter to get new state estimation
                onboardDetector::box3D currDetectedBBox = this->filteredBBoxes_[i];

                // 用实际测量的帧间时间更新 KF 的状态转移矩阵 A
                {
                    double adt = this->actualDt_;
                    Eigen::MatrixXd ANew(6, 6);
                    ANew << 1, 0, adt, 0, 0.5*adt*adt, 0,
                            0, 1, 0, adt, 0, 0.5*adt*adt,
                            0, 0, 1, 0, adt, 0,
                            0, 0, 0, 1, 0, adt,
                            0, 0, 0, 0, 1, 0,
                            0, 0, 0, 0, 0, 1;
                    filtersTemp.back().setA(ANew);
                }

                Eigen::MatrixXd Z;
                this->getKalmanObservationAcc(currDetectedBBox, bestMatch[i], Z);
                filtersTemp.back().estimate(Z, MatrixXd::Zero(6,1));
                
                
                newEstimatedBBox.x = filtersTemp.back().output(0);
                newEstimatedBBox.y = filtersTemp.back().output(1);
                newEstimatedBBox.z = currDetectedBBox.z;
                newEstimatedBBox.Vx = filtersTemp.back().output(2);
                newEstimatedBBox.Vy = filtersTemp.back().output(3);
                newEstimatedBBox.Ax = filtersTemp.back().output(4);
                newEstimatedBBox.Ay = filtersTemp.back().output(5);   
                          

                newEstimatedBBox.x_width = currDetectedBBox.x_width;
                newEstimatedBBox.y_width = currDetectedBBox.y_width;
                newEstimatedBBox.z_width = currDetectedBBox.z_width;
                newEstimatedBBox.is_dynamic = currDetectedBBox.is_dynamic;
                newEstimatedBBox.is_human = currDetectedBBox.is_human;
            }
            else{
                boxHistTemp.push_back(newSingleBoxHist);
                pcHistTemp.push_back(newSinglePcHist);

                // create new kalman filter for this object
                onboardDetector::box3D currDetectedBBox = this->filteredBBoxes_[i];
                MatrixXd states, A, B, H, P, Q, R;    
                this->kalmanFilterMatrixAcc(currDetectedBBox, states, A, B, H, P, Q, R);
                
                newFilter.setup(states, A, B, H, P, Q, R);
                filtersTemp.push_back(newFilter);
                newEstimatedBBox = currDetectedBBox;
                
            }

            // pop old data if len of hist > size limit
            if (int(boxHistTemp[i].size()) == this->histSize_){
                boxHistTemp[i].pop_back();
                pcHistTemp[i].pop_back();
            }

            // push new data into history
            boxHistTemp[i].push_front(newEstimatedBBox); 
            pcHistTemp[i].push_front(this->filteredPcClusters_[i]);

            // update new tracked bounding boxes
            trackedBBoxesTemp.push_back(newEstimatedBBox);
        }

        if (boxHistTemp.size()){
            for (size_t i=0; i<trackedBBoxesTemp.size(); ++i){ 
                if (int(boxHistTemp[i].size()) >= this->fixSizeHistThresh_){
                    if ((abs(trackedBBoxesTemp[i].x_width-boxHistTemp[i][1].x_width)/boxHistTemp[i][1].x_width) <= this->fixSizeDimThresh_ &&
                        (abs(trackedBBoxesTemp[i].y_width-boxHistTemp[i][1].y_width)/boxHistTemp[i][1].y_width) <= this->fixSizeDimThresh_&&
                        (abs(trackedBBoxesTemp[i].z_width-boxHistTemp[i][1].z_width)/boxHistTemp[i][1].z_width) <= this->fixSizeDimThresh_){
                        trackedBBoxesTemp[i].x_width = boxHistTemp[i][1].x_width;
                        trackedBBoxesTemp[i].y_width = boxHistTemp[i][1].y_width;
                        trackedBBoxesTemp[i].z_width = boxHistTemp[i][1].z_width;
                        boxHistTemp[i][0].x_width = trackedBBoxesTemp[i].x_width;
                        boxHistTemp[i][0].y_width = trackedBBoxesTemp[i].y_width;
                        boxHistTemp[i][0].z_width = trackedBBoxesTemp[i].z_width;
                    }

                }
            }
        }
        
        // update history member variable
        this->boxHist_ = boxHistTemp;
        this->pcHist_ = pcHistTemp;
        this->filters_ = filtersTemp;

        // update tracked bounding boxes
        this->trackedBBoxes_=  trackedBBoxesTemp;

    }

    void dynamicDetector::kalmanFilterMatrixVel(const onboardDetector::box3D& currDetectedBBox, MatrixXd& states, MatrixXd& A, MatrixXd& B, MatrixXd& H, MatrixXd& P, MatrixXd& Q, MatrixXd& R){
        states.resize(4,1);
        states(0) = currDetectedBBox.x;
        states(1) = currDetectedBBox.y;
        // init vel and acc to zeros
        states(2) = 0.;
        states(3) = 0.;

        MatrixXd ATemp;
        ATemp.resize(4, 4);
        ATemp <<  0, 0, 1, 0,
                  0, 0, 0, 1,
                  0, 0, 0, 0,
                  0 ,0, 0, 0;
        A = MatrixXd::Identity(4,4) + this->actualDt_*ATemp;
        B = MatrixXd::Zero(4, 4);
        H = MatrixXd::Identity(4, 4);
        P = MatrixXd::Identity(4, 4) * this->eP_;
        Q = MatrixXd::Identity(4, 4);
        Q(0,0) *= this->eQPos_; Q(1,1) *= this->eQPos_; Q(2,2) *= this->eQVel_; Q(3,3) *= this->eQVel_; 
        R = MatrixXd::Identity(4, 4);
        R(0,0) *= this->eRPos_; R(1,1) *= this->eRPos_; R(2,2) *= this->eRVel_; R(3,3) *= this->eRVel_;

    }

    void dynamicDetector::kalmanFilterMatrixAcc(const onboardDetector::box3D& currDetectedBBox, MatrixXd& states, MatrixXd& A, MatrixXd& B, MatrixXd& H, MatrixXd& P, MatrixXd& Q, MatrixXd& R){
        states.resize(6,1);
        states(0) = currDetectedBBox.x;
        states(1) = currDetectedBBox.y;
        // init vel and acc to zeros
        states(2) = 0.;
        states(3) = 0.;
        states(4) = 0.;
        states(5) = 0.;

        MatrixXd ATemp;
        ATemp.resize(6, 6);

        {
            double adt = this->actualDt_;
            ATemp <<  1, 0, adt, 0, 0.5*adt*adt, 0,
                      0, 1, 0, adt, 0, 0.5*adt*adt,
                      0, 0, 1, 0, adt, 0,
                      0 ,0, 0, 1, 0, adt,
                      0, 0, 0, 0, 1, 0,
                      0, 0, 0, 0, 0, 1;
        }
        A = ATemp;
        B = MatrixXd::Zero(6, 6);
        H = MatrixXd::Identity(6, 6);
        P = MatrixXd::Identity(6, 6) * this->eP_;
        Q = MatrixXd::Identity(6, 6);
        Q(0,0) *= this->eQPos_; Q(1,1) *= this->eQPos_; Q(2,2) *= this->eQVel_; Q(3,3) *= this->eQVel_; Q(4,4) *= this->eQAcc_; Q(5,5) *= this->eQAcc_;
        R = MatrixXd::Identity(6, 6);
        R(0,0) *= this->eRPos_; R(1,1) *= this->eRPos_; R(2,2) *= this->eRVel_; R(3,3) *= this->eRVel_; R(4,4) *= this->eRAcc_; R(5,5) *= this->eRAcc_;
    }

    void dynamicDetector::getKalmanObservationVel(const onboardDetector::box3D& currDetectedBBox, int bestMatchIdx, MatrixXd& Z){
        Z.resize(4,1);
        Z(0) = currDetectedBBox.x; 
        Z(1) = currDetectedBBox.y;

        // use previous k frame for velocity estimation
        int k = this->kfAvgFrames_;
        int historySize = this->boxHist_[bestMatchIdx].size();
        if (historySize < k){
            k = historySize;
        }
        onboardDetector::box3D prevMatchBBox = this->boxHist_[bestMatchIdx][k-1];

        Z(2) = (currDetectedBBox.x-prevMatchBBox.x)/(this->actualDt_*k);
        Z(3) = (currDetectedBBox.y-prevMatchBBox.y)/(this->actualDt_*k);
    }

    void dynamicDetector::getKalmanObservationAcc(const onboardDetector::box3D& currDetectedBBox, int bestMatchIdx, MatrixXd& Z){
        Z.resize(6, 1);
        Z(0) = currDetectedBBox.x;
        Z(1) = currDetectedBBox.y;

        // use previous k frame for velocity estimation
        int k = this->kfAvgFrames_;
        int historySize = this->boxHist_[bestMatchIdx].size();
        if (historySize < k){
            k = historySize;
        }
        onboardDetector::box3D prevMatchBBox = this->boxHist_[bestMatchIdx][k-1];

        Z(2) = (currDetectedBBox.x - prevMatchBBox.x)/(this->actualDt_*k);
        Z(3) = (currDetectedBBox.y - prevMatchBBox.y)/(this->actualDt_*k);
        Z(4) = (Z(2) - prevMatchBBox.Vx)/(this->actualDt_*k);
        Z(5) = (Z(3) - prevMatchBBox.Vy)/(this->actualDt_*k);
    }
 
    void dynamicDetector::getDynamicPc(std::vector<Eigen::Vector3d>& dynamicPc){
        Eigen::Vector3d curPoint;
        for (size_t i=0 ; i<this->filteredDepthPoints_.size() ; ++i){
            curPoint = this->filteredDepthPoints_[i];
            for (size_t j=0; j<this->dynamicBBoxes_.size() ; ++j){
                if (abs(curPoint(0)-this->dynamicBBoxes_[j].x)<=this->dynamicBBoxes_[j].x_width/2 and 
                    abs(curPoint(1)-this->dynamicBBoxes_[j].y)<=this->dynamicBBoxes_[j].y_width/2 and 
                    abs(curPoint(2)-this->dynamicBBoxes_[j].z)<=this->dynamicBBoxes_[j].z_width/2) {
                        dynamicPc.push_back(curPoint);
                        break;
                    }
            }
        }
    } 
    
    void dynamicDetector::publishUVImages(){
        sensor_msgs::msg::Image::SharedPtr depthBoxMsg = cv_bridge::CvImage(std_msgs::msg::Header(), "bgr8", this->uvDetector_->depth_show).toImageMsg();
        sensor_msgs::msg::Image::SharedPtr UmapBoxMsg = cv_bridge::CvImage(std_msgs::msg::Header(), "bgr8", this->uvDetector_->U_map_show).toImageMsg();
        sensor_msgs::msg::Image::SharedPtr birdBoxMsg = cv_bridge::CvImage(std_msgs::msg::Header(), "bgr8", this->uvDetector_->bird_view).toImageMsg();  
        this->uvDepthMapPub_->publish(*depthBoxMsg);
        this->uDepthMapPub_->publish(*UmapBoxMsg); 
        this->uvBirdViewPub_->publish(*birdBoxMsg);     
    }

    void dynamicDetector::publishYoloImages(){
        sensor_msgs::msg::Image::SharedPtr detectedAlignedImgMsg = cv_bridge::CvImage(std_msgs::msg::Header(), "bgr8", this->detectedAlignedDepthImg_).toImageMsg();
        this->detectedAlignedDepthImgPub_->publish(*detectedAlignedImgMsg);
    }


    void dynamicDetector::publishPoints(const std::vector<Eigen::Vector3d>& points, const rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr& publisher){
        pcl::PointXYZ pt;
        pcl::PointCloud<pcl::PointXYZ> cloud;        
        for (size_t i=0; i<points.size(); ++i){
            pt.x = points[i](0);
            pt.y = points[i](1);
            pt.z = points[i](2);
            cloud.push_back(pt);
        }    
        cloud.width = cloud.points.size();
        cloud.height = 1;
        cloud.is_dense = true;
        cloud.header.frame_id = "map";

        sensor_msgs::msg::PointCloud2 cloudMsg;
        pcl::toROSMsg(cloud, cloudMsg);
        cloudMsg.header.stamp = this->now();  // 设置时间戳，避免 RViz 显示异常
        publisher->publish(cloudMsg);
    }


    void dynamicDetector::publish3dBox(const std::vector<onboardDetector::box3D>& boxes, const rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr& publisher, double r, double g, double b) {
        // visualization using bounding boxes 
        visualization_msgs::msg::Marker line;
        visualization_msgs::msg::MarkerArray lines;
        line.header.frame_id = "map";
        line.type = visualization_msgs::msg::Marker::LINE_LIST;
        line.action = visualization_msgs::msg::Marker::ADD;
        line.ns = "box3D";  
        line.scale.x = 0.06;
        line.color.r = r;
        line.color.g = g;
        line.color.b = b;
        line.color.a = 1.0;
        line.lifetime = rclcpp::Duration::from_seconds(0.1);
        
        for(size_t i = 0; i < boxes.size(); i++){
            // visualization msgs
            line.text = " Vx " + std::to_string(boxes[i].Vx) + " Vy " + std::to_string(boxes[i].Vy);
            double x = boxes[i].x; 
            double y = boxes[i].y; 
            double z = (boxes[i].z+boxes[i].z_width/2)/2; 

            // double x_width = std::max(boxes[i].x_width,boxes[i].y_width);
            // double y_width = std::max(boxes[i].x_width,boxes[i].y_width);
            double x_width = boxes[i].x_width;
            double y_width = boxes[i].y_width;
            double z_width = 2*z;

            // double z = 
            
            vector<geometry_msgs::msg::Point> verts;
            geometry_msgs::msg::Point p;
            // vertice 0
            p.x = x-x_width / 2.; p.y = y-y_width / 2.; p.z = z-z_width / 2.;
            verts.push_back(p);

            // vertice 1
            p.x = x-x_width / 2.; p.y = y+y_width / 2.; p.z = z-z_width / 2.;
            verts.push_back(p);

            // vertice 2
            p.x = x+x_width / 2.; p.y = y+y_width / 2.; p.z = z-z_width / 2.;
            verts.push_back(p);

            // vertice 3
            p.x = x+x_width / 2.; p.y = y-y_width / 2.; p.z = z-z_width / 2.;
            verts.push_back(p);

            // vertice 4
            p.x = x-x_width / 2.; p.y = y-y_width / 2.; p.z = z+z_width / 2.;
            verts.push_back(p);

            // vertice 5
            p.x = x-x_width / 2.; p.y = y+y_width / 2.; p.z = z+z_width / 2.;
            verts.push_back(p);

            // vertice 6
            p.x = x+x_width / 2.; p.y = y+y_width / 2.; p.z = z+z_width / 2.;
            verts.push_back(p);

            // vertice 7
            p.x = x+x_width / 2.; p.y = y-y_width / 2.; p.z = z+z_width / 2.;
            verts.push_back(p);
            
            int vert_idx[12][2] = {
                {0,1},
                {1,2},
                {2,3},
                {0,3},
                {0,4},
                {1,5},
                {3,7},
                {2,6},
                {4,5},
                {5,6},
                {4,7},
                {6,7}
            };
            
            for (size_t i=0;i<12;i++){
                line.points.push_back(verts[vert_idx[i][0]]);
                line.points.push_back(verts[vert_idx[i][1]]);
            }
            
            lines.markers.push_back(line);
            
            line.id++;
        }
        // publish
        publisher->publish(lines);
    }

    void dynamicDetector::publishHistoryTraj(){
        visualization_msgs::msg::MarkerArray trajMsg;
        int countMarker = 0;
        for (size_t i=0; i<this->boxHist_.size(); ++i){
            visualization_msgs::msg::Marker traj;
            traj.header.frame_id = "map";
            traj.header.stamp = this->now();
            traj.ns = "dynamic_detector";
            traj.id = countMarker;
            traj.type = visualization_msgs::msg::Marker::LINE_LIST;
            traj.scale.x = 0.03;
            traj.scale.y = 0.03;
            traj.scale.z = 0.03;
            traj.color.a = 1.0; // Don't forget to set the alpha!
            traj.color.r = 0.0;
            traj.color.g = 1.0;
            traj.color.b = 0.0;
            for (size_t j=0; j<this->boxHist_[i].size()-1; ++j){
                geometry_msgs::msg::Point p1, p2;
                onboardDetector::box3D box1 = this->boxHist_[i][j];
                onboardDetector::box3D box2 = this->boxHist_[i][j+1];
                p1.x = box1.x; p1.y = box1.y; p1.z = box1.z;
                p2.x = box2.x; p2.y = box2.y; p2.z = box2.z;
                traj.points.push_back(p1);
                traj.points.push_back(p2);
            }

            ++countMarker;
            trajMsg.markers.push_back(traj);
        }
        this->historyTrajPub_->publish(trajMsg);
    }

    void dynamicDetector::publishVelVis(){ // publish velocities for all tracked objects
        visualization_msgs::msg::MarkerArray velVisMsg;
        int countMarker = 0;
        for (size_t i=0; i<this->trackedBBoxes_.size(); ++i){
            visualization_msgs::msg::Marker velMarker;
            velMarker.header.frame_id = "map";
            velMarker.header.stamp = this->now();
            velMarker.ns = "dynamic_detector";
            velMarker.id =  countMarker;
            velMarker.type = visualization_msgs::msg::Marker::TEXT_VIEW_FACING;
            velMarker.pose.position.x = this->trackedBBoxes_[i].x;
            velMarker.pose.position.y = this->trackedBBoxes_[i].y;
            velMarker.pose.position.z = this->trackedBBoxes_[i].z + this->trackedBBoxes_[i].z_width/2. + 0.3;
            velMarker.scale.x = 0.15;
            velMarker.scale.y = 0.15;
            velMarker.scale.z = 0.15;
            velMarker.color.a = 1.0;
            velMarker.color.r = 1.0;
            velMarker.color.g = 0.0;
            velMarker.color.b = 0.0;
            velMarker.lifetime = rclcpp::Duration::from_seconds(0.1);
            double vx = this->trackedBBoxes_[i].Vx;
            double vy = this->trackedBBoxes_[i].Vy;
            double vNorm = sqrt(vx*vx+vy*vy);
            std::string velText = "Vx=" + std::to_string(vx) + ", Vy=" + std::to_string(vy) + ", |V|=" + std::to_string(vNorm);
            velMarker.text = velText;
            velVisMsg.markers.push_back(velMarker);
            ++countMarker;
        }
        this->velVisPub_->publish(velVisMsg);
    }


    void dynamicDetector::transformBBox(const Eigen::Vector3d& center, const Eigen::Vector3d& size, const Eigen::Vector3d& position, const Eigen::Matrix3d& orientation,
                                               Eigen::Vector3d& newCenter, Eigen::Vector3d& newSize){
        double x = center(0); 
        double y = center(1);
        double z = center(2);
        double xWidth = size(0);
        double yWidth = size(1);
        double zWidth = size(2);

        // get 8 bouding boxes coordinates in the camera frame
        Eigen::Vector3d p1 (x+xWidth/2.0, y+yWidth/2.0, z+zWidth/2.0);
        Eigen::Vector3d p2 (x+xWidth/2.0, y+yWidth/2.0, z-zWidth/2.0);
        Eigen::Vector3d p3 (x+xWidth/2.0, y-yWidth/2.0, z+zWidth/2.0);
        Eigen::Vector3d p4 (x+xWidth/2.0, y-yWidth/2.0, z-zWidth/2.0);
        Eigen::Vector3d p5 (x-xWidth/2.0, y+yWidth/2.0, z+zWidth/2.0);
        Eigen::Vector3d p6 (x-xWidth/2.0, y+yWidth/2.0, z-zWidth/2.0);
        Eigen::Vector3d p7 (x-xWidth/2.0, y-yWidth/2.0, z+zWidth/2.0);
        Eigen::Vector3d p8 (x-xWidth/2.0, y-yWidth/2.0, z-zWidth/2.0);

        // transform 8 points to the map coordinate frame
        Eigen::Vector3d p1m = orientation * p1 + position;
        Eigen::Vector3d p2m = orientation * p2 + position;
        Eigen::Vector3d p3m = orientation * p3 + position;
        Eigen::Vector3d p4m = orientation * p4 + position;
        Eigen::Vector3d p5m = orientation * p5 + position;
        Eigen::Vector3d p6m = orientation * p6 + position;
        Eigen::Vector3d p7m = orientation * p7 + position;
        Eigen::Vector3d p8m = orientation * p8 + position;
        std::vector<Eigen::Vector3d> pointsMap {p1m, p2m, p3m, p4m, p5m, p6m, p7m, p8m};

        // find max min in x, y, z directions
        double xmin=p1m(0); double xmax=p1m(0); 
        double ymin=p1m(1); double ymax=p1m(1);
        double zmin=p1m(2); double zmax=p1m(2);
        for (Eigen::Vector3d pm : pointsMap){
            if (pm(0) < xmin){xmin = pm(0);}
            if (pm(0) > xmax){xmax = pm(0);}
            if (pm(1) < ymin){ymin = pm(1);}
            if (pm(1) > ymax){ymax = pm(1);}
            if (pm(2) < zmin){zmin = pm(2);}
            if (pm(2) > zmax){zmax = pm(2);}
        }
        newCenter(0) = (xmin + xmax)/2.0;
        newCenter(1) = (ymin + ymax)/2.0;
        newCenter(2) = (zmin + zmax)/2.0;
        newSize(0) = xmax - xmin;
        newSize(1) = ymax - ymin;
        newSize(2) = zmax - zmin;
    }

    bool dynamicDetector::isInFov(const Eigen::Vector3d& position, const Eigen::Matrix3d& orientation, Eigen::Vector3d& point){
        Eigen::Vector3d worldRay = point - position;
        Eigen::Vector3d camUnitX(1,0,0);
        Eigen::Vector3d camUnitY(0,1,0);
        Eigen::Vector3d camUnitZ(0,0,1);
        Eigen::Vector3d camRay;
        Eigen::Vector3d displacement; 
    
        // z is in depth direction in camera coord
        camRay = orientation.inverse()*worldRay;
        double camRayX = abs(camRay.dot(camUnitX));
        double camRayY = abs(camRay.dot(camUnitY));
        double camRayZ = abs(camRay.dot(camUnitZ));

        double htan = camRayX/camRayZ;
        double vtan = camRayY/camRayZ;
        
        double pi = 3.1415926;
        return htan<tan(42*pi/180) && vtan<tan(28*pi/180) && camRayZ<this->depthMaxValue_;
    }
    
    int dynamicDetector::getBestOverlapBBox(const onboardDetector::box3D& currBBox, const std::vector<onboardDetector::box3D>& targetBBoxes, double& bestIOU){
        bestIOU = 0.0;
        int bestIOUIdx = -1; // no match
        for (size_t i=0; i<targetBBoxes.size(); ++i){
            onboardDetector::box3D targetBBox = targetBBoxes[i];
            double IOU = this->calBoxIOU(currBBox, targetBBox);
            if (IOU > bestIOU){
                bestIOU = IOU;
                bestIOUIdx = i;
            }
        }
        return bestIOUIdx;
    }

    // user functions
    void dynamicDetector::getDynamicObstacles(std::vector<onboardDetector::box3D>& incomeDynamicBBoxes, const Eigen::Vector3d &robotSize){
        incomeDynamicBBoxes.clear();
        for (int i=0; i<int(this->dynamicBBoxes_.size()); i++){
            onboardDetector::box3D box = this->dynamicBBoxes_[i];
            box.x_width += robotSize(0);
            box.y_width += robotSize(1);
            box.z_width += robotSize(2);
            incomeDynamicBBoxes.push_back(box);
        }
    }

    void dynamicDetector::updatePoseHist(){
        // 需要存储 skipFrame_+1 个条目，因为 classificationCB 中 curFrameGap 最大为 skipFrame_
        // 即需要访问 positionHist_[skipFrame_]，所以容量必须是 skipFrame_+1
        if (int(this->positionHist_.size()) == this->skipFrame_ + 1){
            this->positionHist_.pop_back();
        }
        this->positionHist_.push_front(this->position_);
        
        if (int(this->orientationHist_.size()) == this->skipFrame_ + 1){
            this->orientationHist_.pop_back();
        }
        this->orientationHist_.push_front(this->orientation_);
    }
    
    
    // 在文件末尾添加，或者在 getCameraPose 附近
/*
void dynamicDetector::getLidarPose(const geometry_msgs::msg::PoseStamped::ConstSharedPtr& pose, Eigen::Matrix4d& lidarPose){
    Eigen::Quaterniond quat;
    quat = Eigen::Quaterniond(pose->pose.orientation.w, pose->pose.orientation.x, pose->pose.orientation.y, pose->pose.orientation.z);
    Eigen::Matrix3d rot = quat.toRotationMatrix();

    Eigen::Matrix4d poseMatrix = Eigen::Matrix4d::Identity();
    poseMatrix.block<3, 3>(0, 0) = rot;
    poseMatrix(0, 3) = pose->pose.position.x;
    poseMatrix(1, 3) = pose->pose.position.y;
    poseMatrix(2, 3) = pose->pose.position.z;

    // Body to Lidar
    lidarPose = poseMatrix * this->body2Lidar_;
}

// 还需要重载一个给 Odom 用的
void dynamicDetector::getLidarPose(const nav_msgs::msg::Odometry::ConstSharedPtr& odom, Eigen::Matrix4d& lidarPose){
    Eigen::Quaterniond quat;
    quat = Eigen::Quaterniond(odom->pose.pose.orientation.w, odom->pose.pose.orientation.x, odom->pose.pose.orientation.y, odom->pose.pose.orientation.z);
    Eigen::Matrix3d rot = quat.toRotationMatrix();

    Eigen::Matrix4d poseMatrix = Eigen::Matrix4d::Identity();
    poseMatrix.block<3, 3>(0, 0) = rot;
    poseMatrix(0, 3) = odom->pose.pose.position.x;
    poseMatrix(1, 3) = odom->pose.pose.position.y;
    poseMatrix(2, 3) = odom->pose.pose.position.z;

    lidarPose = poseMatrix * this->body2Lidar_;
}
*/

}


