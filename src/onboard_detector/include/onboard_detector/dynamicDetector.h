/*
    FILE: dynamicDetector.h
    ---------------------------------
    header file of dynamic obstacle detector
*/
#ifndef ONBOARDDETECTOR_DYNAMICDETECTOR_H
#define ONBOARDDETECTOR_DYNAMICDETECTOR_H

#include <rclcpp/rclcpp.hpp>
#include <chrono>
#include <Eigen/Eigen>
#include <Eigen/StdVector>
#include <cv_bridge/cv_bridge.h>
#include <sensor_msgs/msg/image.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <px4_msgs/msg/vehicle_odometry.hpp>
#include <visualization_msgs/msg/marker_array.hpp>
#include <vision_msgs/msg/detection2_d_array.hpp>
#include <image_transport/image_transport.hpp>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
#include <pcl_conversions/pcl_conversions.h>
#include <message_filters/subscriber.h>
#include <message_filters/synchronizer.h>
#include <message_filters/sync_policies/approximate_time.h>
#include <onboard_detector/dbscan.h>
#include <onboard_detector/uvDetector.h>
#include <onboard_detector/kalmanFilter.h>
#include <onboard_detector/utils.h>
#include <pcl_conversions/pcl_conversions.h>
#include <onboard_detector/lidarDetector.h>
#include <onboard_detector/srv/get_dynamic_obstacles.hpp>
#include <pcl/filters/passthrough.h>
#include <pcl/filters/voxel_grid.h>
#include <pcl/common/transforms.h>
#include <livox_ros_driver2/msg/custom_msg.hpp>

namespace onboardDetector{
    class dynamicDetector : public rclcpp::Node {
    private:
        std::string ns_;
        std::string hint_;

        // ROS2
        std::shared_ptr<message_filters::Subscriber<sensor_msgs::msg::Image>> depthSub_;
        std::shared_ptr<message_filters::Subscriber<geometry_msgs::msg::PoseStamped>> poseSub_;
        typedef message_filters::sync_policies::ApproximateTime<sensor_msgs::msg::Image, geometry_msgs::msg::PoseStamped> depthPoseSync;
        std::shared_ptr<message_filters::Synchronizer<depthPoseSync>> depthPoseSync_;
        std::shared_ptr<message_filters::Subscriber<nav_msgs::msg::Odometry>> odomSub_;
        typedef message_filters::sync_policies::ApproximateTime<sensor_msgs::msg::Image, nav_msgs::msg::Odometry> depthOdomSync;
        std::shared_ptr<message_filters::Synchronizer<depthOdomSync>> depthOdomSync_;
        
        std::shared_ptr<message_filters::Subscriber<livox_ros_driver2::msg::CustomMsg>> lidarSub_;
        typedef message_filters::sync_policies::ApproximateTime<livox_ros_driver2::msg::CustomMsg, geometry_msgs::msg::PoseStamped> lidarPoseSync;
        std::shared_ptr<message_filters::Synchronizer<lidarPoseSync>> lidarPoseSync_;
        typedef message_filters::sync_policies::ApproximateTime<livox_ros_driver2::msg::CustomMsg, nav_msgs::msg::Odometry> lidarOdomSync;
        std::shared_ptr<message_filters::Synchronizer<lidarOdomSync>> lidarOdomSync_;
        // PX4 odometry support
        rclcpp::Subscription<px4_msgs::msg::VehicleOdometry>::SharedPtr px4OdomSub_;
        rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr px4DepthSub_;  // depth sub for PX4 mode
        rclcpp::Subscription<livox_ros_driver2::msg::CustomMsg>::SharedPtr px4LidarSub_; // lidar sub for PX4 mode
        px4_msgs::msg::VehicleOdometry::SharedPtr latestPx4Odom_;
        rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr alignedDepthSub_; 
        rclcpp::Subscription<vision_msgs::msg::Detection2DArray>::SharedPtr yoloDetectionSub_;
        rclcpp::TimerBase::SharedPtr pipelineTimer_;  // 单一管线定时器，保证 detection→tracking→classification→vis 顺序执行
        std::shared_ptr<image_transport::Publisher> uvDepthMapPub_;
        std::shared_ptr<image_transport::Publisher> uDepthMapPub_;
        std::shared_ptr<image_transport::Publisher> uvBirdViewPub_;
        std::shared_ptr<image_transport::Publisher> detectedAlignedDepthImgPub_;
        rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr uvBBoxesPub_;
        rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr dynamicPointsPub_;
        rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr filteredPointsPub_;
        rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr dbBBoxesPub_;
        rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr yoloBBoxesPub_;
        rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr filteredBBoxesPub_;
        rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr trackedBBoxesPub_;
        rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr dynamicBBoxesPub_;
        rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr historyTrajPub_;
        rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr velVisPub_;
        rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr lidarBBoxesPub_;
        rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr lidarClustersPub_;
        rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr downSamplePointsPub_;
        rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr rawLidarPointsPub_;
        
        rclcpp::Service<onboard_detector::srv::GetDynamicObstacles>::SharedPtr getDynamicObstacleServer_;

        // DETECTOR
        std::shared_ptr<onboardDetector::UVdetector> uvDetector_;
        std::shared_ptr<onboardDetector::DBSCAN> dbCluster_;
        std::shared_ptr<onboardDetector::lidarDetector> lidarDetector_;

        // CAMERA DEPTH
        double fx_, fy_, cx_, cy_; // depth camera intrinsics
        double depthScale_; // value / depthScale
        double depthMinValue_, depthMaxValue_;
        double raycastMaxLength_;
        int depthFilterMargin_, skipPixel_; // depth filter margin
        int imgCols_, imgRows_;
        Eigen::Matrix4d body2CamDepth_; // from body frame to depth camera frame

        // CAMERA COLOR
        double fxC_, fyC_, cxC_, cyC_;
        Eigen::Matrix4d body2CamColor_;

        // LIDAR
        Eigen::Matrix4d body2Lidar_;


        // DETECTOR PARAMETER
        // Topics
        int localizationMode_;
        std::string depthTopicName_;
        std::string colorImgTopicName_;
        std::string lidarTopicName_;
        std::string alignedDepthTopicName_;
        std::string poseTopicName_;
        std::string odomTopicName_;

        // DBSCAN Common
        double groundHeight_;
        double roofHeight_;
        int dbMinPointsCluster_;
        double dbEpsilon_;
        int lidarDBMinPoints_;
        double lidarDBEpsilon_;
        int gaussianDownSampleRate_;
        int downSampleThresh_;

        // LiDAR Visual Filtering
        double boxIOUThresh_;
        double yoloOverwriteDistance_; // distance that yolo can overwrite the detection results
        int histSize_;
        double dt_;          // 配置的时间步长（仅用于 KF 初始化）
        double actualDt_;    // 实际测量的帧间时间（用于速度计算）
        std::chrono::steady_clock::time_point lastPipelineWallTime_;  // 上一次 pipeline 执行时间戳
        bool newDepthData_ = false;  // 深度图是否已更新（防止定时器饥饿订阅回调）
        double simThresh_;
        int skipFrame_;
        double dynaVelThresh_;
        double dynaVoteThresh_;
        double maxSkipRatio_;
        double voxelOccThresh_;
        int fixSizeHistThresh_;
        double fixSizeDimThresh_;
        double eP_; // kalman filter initial uncertainty matrix
        double eQPos_; // motion model uncertainty matrix for position
        double eQVel_; // motion model uncertainty matrix for velocity
        double eQAcc_; // motion model uncertainty matrix for acceleration
        double eRPos_; // observation uncertainty matrix for position
        double eRVel_; // observation uncertainty matrix for velocity
        double eRAcc_; // observation uncertainty matrix for acceleration
        int forceDynaFrames_;
        int forceDynaCheckRange_;
        int dynamicConsistThresh_;
        int kfAvgFrames_;
        bool constrainSize_;
        std::vector<Eigen::Vector3d> targetObjectSize_; 
        Eigen::Vector3d maxObjectSize_; // 过滤过大 bounding box 的阈值

        // SENSOR DATA
        cv::Mat depthImage_;
        cv::Mat alignedDepthImage_;
        Eigen::Vector3d position_; // robot body position
        Eigen::Matrix3d orientation_; // robot body orientation
        Eigen::Vector3d positionDepth_; // depth camera position
        Eigen::Matrix3d orientationDepth_; // depth camera orientation
        Eigen::Vector3d positionColor_; // color camera position
        Eigen::Matrix3d orientationColor_; // color camera orientation
        Eigen::Vector3d positionLidar_; // lidar position
        Eigen::Matrix3d orientationLidar_; // lidar orientation
        bool hasSensorPose_ = false;
        Eigen::Vector3d localSensorRange_ {5.0, 5.0, 5.0};
        Eigen::Vector3d localLidarRange_ {10.0, 10.0, 5.0};

        // LIDAR DATA
        sensor_msgs::msg::PointCloud2::ConstSharedPtr latestCloud_;
        pcl::PointCloud<pcl::PointXYZ>::Ptr lidarCloud_ = nullptr;
        std::vector<onboardDetector::Cluster> lidarClusters_;

        // DETECTOR DATA
        std::vector<onboardDetector::box3D> uvBBoxes_; // uv detector bounding boxes
        int projPointsNum_ = 0;
        std::vector<Eigen::Vector3d> projPoints_; // projected points from depth image
        std::vector<double> pointsDepth_;
        std::vector<Eigen::Vector3d> filteredDepthPoints_; // filtered point cloud data
        std::vector<onboardDetector::box3D> dbBBoxes_; // DBSCAN bounding boxes        
        std::vector<std::vector<Eigen::Vector3d>> pcClustersVisual_; // visual pointcloud clusters
        std::vector<Eigen::Vector3d> pcClusterCentersVisual_; // visual pointcloud cluster centers
        std::vector<Eigen::Vector3d> pcClusterStdsVisual_; // visual pointcloud cluster standard deviation
        std::vector<onboardDetector::box3D> filteredBBoxesBeforeYolo_; // filtered bboxes before yolo
        std::vector<onboardDetector::box3D> filteredBBoxes_; // filtered bboxes
        std::vector<std::vector<Eigen::Vector3d>> filteredPcClusters_; // pointcloud clusters after filtering
        std::vector<Eigen::Vector3d> filteredPcClusterCenters_; // filtered pointcloud cluster centers
        std::vector<Eigen::Vector3d> filteredPcClusterStds_; // filtered pointcloud cluster standard deviation
        std::vector<onboardDetector::box3D> visualBBoxes_; // visual boxes detected by camera
        std::vector<onboardDetector::box3D> lidarBBoxes_; // bboxes detected by lidar
        std::vector<onboardDetector::box3D> trackedBBoxes_; // bboxes tracked from kalman filtering
        std::vector<onboardDetector::box3D> dynamicBBoxes_; // boxes classified as dynamic

        // TRACKING AND ASSOCIATION DATA
        bool newDetectFlag_ = false;
        std::vector<std::deque<onboardDetector::box3D>> boxHist_; // data association result: history of filtered bounding boxes
        std::vector<std::deque<std::vector<Eigen::Vector3d>>> pcHist_; // data association result: history of filtered pc clusters
        std::vector<std::deque<Eigen::Vector3d>> pcCenterHist_; // history of pointcloud cluster centers
        std::deque<Eigen::Vector3d> positionHist_; // position history for classification
        std::deque<Eigen::Matrix3d> orientationHist_; // orientation history for classification
        std::vector<onboardDetector::kalman_filter> filters_; // kalman filter for each objects


        // YOLO RESULTS
        std::vector<onboardDetector::box3D> yoloBBoxes_; // yolo 3D bboxes (for visualization)
        vision_msgs::msg::Detection2DArray yoloDetectionResults_; // yolo detected 2D results
        cv::Mat detectedAlignedDepthImg_;
        cv::Mat detectedColorImage_;

    public:
        dynamicDetector();
        ~dynamicDetector() = default;

        void init();  // Initialize callbacks after construction
        void initParam();
        void registerPub();
        void registerCallback();

        // callback
        void depthPoseCB(const sensor_msgs::msg::Image::ConstSharedPtr& img, const geometry_msgs::msg::PoseStamped::ConstSharedPtr& pose);
        void depthOdomCB(const sensor_msgs::msg::Image::ConstSharedPtr& img, const nav_msgs::msg::Odometry::ConstSharedPtr& odom);
        void px4OdomCB(const px4_msgs::msg::VehicleOdometry::SharedPtr msg);
        void depthCBWithPx4Odom(const sensor_msgs::msg::Image::ConstSharedPtr& img);
        void alignedDepthCB(const sensor_msgs::msg::Image::ConstSharedPtr& img);
        void lidarPoseCB(const livox_ros_driver2::msg::CustomMsg::ConstSharedPtr& cloudMsg, const geometry_msgs::msg::PoseStamped::ConstSharedPtr& pose);
        void lidarOdomCB(const livox_ros_driver2::msg::CustomMsg::ConstSharedPtr& cloudMsg, const nav_msgs::msg::Odometry::ConstSharedPtr& odom);
        void lidarCBWithPx4Odom(const livox_ros_driver2::msg::CustomMsg::ConstSharedPtr& cloudMsg);
        void yoloDetectionCB(const vision_msgs::msg::Detection2DArray::ConstSharedPtr& detections);
        void detectionCB();
        void lidarDetectionCB();
        void trackingCB();
        void classificationCB();
        void visCB();
        void pipelineCB();  // 统一管线回调，按顺序调用 detection→tracking→classification→vis

        // detect function
        void uvDetect();
        void dbscanDetect();
        void lidarDetect();
        void yoloDetectionTo3D();
        void filterLVBBoxes();

        // uv Detector Functions
        void transformUVBBoxes(std::vector<onboardDetector::box3D>& bboxes);
        
        // DBSCAN Detector Functions
        void projectDepthImage();
        void filterPoints(const std::vector<Eigen::Vector3d>& points, std::vector<Eigen::Vector3d>& filteredPoints);
        void clusterPointsAndBBoxes(const std::vector<Eigen::Vector3d>& points, std::vector<onboardDetector::box3D>& bboxes, std::vector<std::vector<Eigen::Vector3d>>& pcClusters, std::vector<Eigen::Vector3d>& pcClusterCenters, std::vector<Eigen::Vector3d>& pcClusterStds);
        void voxelFilter(const std::vector<Eigen::Vector3d>& points, std::vector<Eigen::Vector3d>& filteredPoints);
        void calcPcFeat(const std::vector<Eigen::Vector3d>& pcCluster, Eigen::Vector3d& pcClusterCenter, Eigen::Vector3d& pcClusterStd);
        
        // detection helper functions
        double calBoxIOU(const onboardDetector::box3D& box1, const onboardDetector::box3D& box2, bool ignoreZmin=false);
        
        // yolo helper functions
        void getYolo3DBBox(const vision_msgs::msg::Detection2D& detection, onboardDetector::box3D& bbox3D, cv::Rect& bboxVis); 
        void calculateMAD(std::vector<double>& depthValues, double& depthMedian, double& MAD);

        // Data association and tracking functions
        void boxAssociation(std::vector<int>& bestMatch);
        void boxAssociationHelper(std::vector<int>& bestMatch);
        void genFeat(const std::vector<onboardDetector::box3D>& propedBoxes, int numObjs, std::vector<Eigen::VectorXd>& propedBoxesFeat, std::vector<Eigen::VectorXd>& currBoxesFeat);
        void genFeatHelper(std::vector<Eigen::VectorXd>& feature, const std::vector<onboardDetector::box3D>& boxes);
        void linearProp(std::vector<onboardDetector::box3D>& propedBoxes);
        void findBestMatch(const std::vector<Eigen::VectorXd>& propedBoxesFeat, const std::vector<Eigen::VectorXd>& currBoxesFeat, const std::vector<onboardDetector::box3D>& propedBoxes, std::vector<int>& bestMatch);
        void kalmanFilterAndUpdateHist(const std::vector<int>& bestMatch);
        void kalmanFilterMatrixVel(const onboardDetector::box3D& currDetectedBBox, MatrixXd& states, MatrixXd& A, MatrixXd& B, MatrixXd& H, MatrixXd& P, MatrixXd& Q, MatrixXd& R);
        void kalmanFilterMatrixAcc(const onboardDetector::box3D& currDetectedBBox, MatrixXd& states, MatrixXd& A, MatrixXd& B, MatrixXd& H, MatrixXd& P, MatrixXd& Q, MatrixXd& R);
        void getKalmanObservationVel(const onboardDetector::box3D& currDetectedBBox, int bestMatchIdx, MatrixXd& Z);
        void getKalmanObservationAcc(const onboardDetector::box3D& currDetectedBBox, int bestMatchIdx, MatrixXd& Z);

        // visualization
        void getDynamicPc(std::vector<Eigen::Vector3d>& dynamicPc);
        void publishUVImages(); 
        void publishYoloImages();
        void publishPoints(const std::vector<Eigen::Vector3d>& points, const rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr& publisher);
        void publish3dBox(const std::vector<onboardDetector::box3D>& bboxes, const rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr& publisher, double r, double g, double b);
        void publishHistoryTraj();
        void publishVelVis();

        // helper function
        void transformBBox(const Eigen::Vector3d& center, const Eigen::Vector3d& size, const Eigen::Vector3d& position, const Eigen::Matrix3d& orientation,
                                  Eigen::Vector3d& newCenter, Eigen::Vector3d& newSize);
        bool isInFov(const Eigen::Vector3d& position, const Eigen::Matrix3d& orientation, Eigen::Vector3d& point);
        int getBestOverlapBBox(const onboardDetector::box3D& currBBox, const std::vector<onboardDetector::box3D>& targetBBoxes, double& bestIOU);
        void updatePoseHist();


        // inline helper functions
        bool isInFilterRange(const Eigen::Vector3d& pos);
        void posToIndex(const Eigen::Vector3d& pos, Eigen::Vector3i& idx, double res);
        int indexToAddress(const Eigen::Vector3i& idx, double res);
        int posToAddress(const Eigen::Vector3d& pos, double res);
        void indexToPos(const Eigen::Vector3i& idx, Eigen::Vector3d& pos, double res);
        void getCameraPose(const geometry_msgs::msg::PoseStamped::ConstSharedPtr& pose, Eigen::Matrix4d& camPoseMatrix, Eigen::Matrix4d& camPoseColorMatrix);
        void getCameraPose(const nav_msgs::msg::Odometry::ConstSharedPtr& odom, Eigen::Matrix4d& camPoseMatrix, Eigen::Matrix4d& camPoseColorMatrix);
        void getCameraPose(const px4_msgs::msg::VehicleOdometry::SharedPtr& odom, Eigen::Matrix4d& camPoseMatrix, Eigen::Matrix4d& camPoseColorMatrix);
        void getLidarPose(const geometry_msgs::msg::PoseStamped::ConstSharedPtr& pose, Eigen::Matrix4d& lidarPoseMatrix);
        void getLidarPose(const nav_msgs::msg::Odometry::ConstSharedPtr& odom, Eigen::Matrix4d& lidarPoseMatrix);
        void getLidarPose(const px4_msgs::msg::VehicleOdometry::SharedPtr& odom, Eigen::Matrix4d& lidarPoseMatrix);
        onboardDetector::Point eigenToDBPoint(const Eigen::Vector3d& p);
        Eigen::Vector3d dbPointToEigen(const onboardDetector::Point& pDB);
        void eigenToDBPointVec(const std::vector<Eigen::Vector3d>& points, std::vector<onboardDetector::Point>& pointsDB, int size);

        // user functions
        void getDynamicObstacles(std::vector<onboardDetector::box3D>& incomeDynamicBBoxes, const Eigen::Vector3d &robotSize = Eigen::Vector3d(0.0,0.0,0.0));
        void getDynamicObstaclesService(const std::shared_ptr<onboard_detector::srv::GetDynamicObstacles::Request> request,
                                        std::shared_ptr<onboard_detector::srv::GetDynamicObstacles::Response> response);
    };


    inline bool dynamicDetector::isInFilterRange(const Eigen::Vector3d& pos){
        if ((pos(0) >= this->position_(0) - this->localSensorRange_(0)) and (pos(0) <= this->position_(0) + this->localSensorRange_(0)) and 
            (pos(1) >= this->position_(1) - this->localSensorRange_(1)) and (pos(1) <= this->position_(1) + this->localSensorRange_(1)) and 
            (pos(2) >= this->position_(2) - this->localSensorRange_(2)) and (pos(2) <= this->position_(2) + this->localSensorRange_(2))){
            return true;
        }
        else{
            return false;
        }        
    }

    inline void dynamicDetector::posToIndex(const Eigen::Vector3d& pos, Eigen::Vector3i& idx, double res){
        idx(0) = floor( (pos(0) - this->position_(0) + localSensorRange_(0)) / res);
        idx(1) = floor( (pos(1) - this->position_(1) + localSensorRange_(1)) / res);
        idx(2) = floor( (pos(2) - this->position_(2) + localSensorRange_(2)) / res);
    }

    inline int dynamicDetector::indexToAddress(const Eigen::Vector3i& idx, double res){
        return idx(0) * ceil(2*this->localSensorRange_(1)/res) * ceil(2*this->localSensorRange_(2)/res) + idx(1) * ceil(2*this->localSensorRange_(2)/res) + idx(2);
        // return idx(0) * ceil(this->localSensorRange_(0)/res) + idx(1) * ceil(this->localSensorRange_(1)/res) + idx(2);
    }

    inline int dynamicDetector::posToAddress(const Eigen::Vector3d& pos, double res){
        Eigen::Vector3i idx;
        this->posToIndex(pos, idx, res);
        // ROS_INFO("passed posToIndex, idx: %i", idx);
        // cout << "PASSED posToIndex, idx: " << idx <<endl;
        return this->indexToAddress(idx, res);
    }

    inline void dynamicDetector::indexToPos(const Eigen::Vector3i& idx, Eigen::Vector3d& pos, double res){
		pos(0) = (idx(0) + 0.5) * res - localSensorRange_(0) + this->position_(0);
		pos(1) = (idx(1) + 0.5) * res - localSensorRange_(1) + this->position_(1);
		pos(2) = (idx(2) + 0.5) * res - localSensorRange_(2) + this->position_(2);
	}
    
    inline void dynamicDetector::getCameraPose(const geometry_msgs::msg::PoseStamped::ConstSharedPtr& pose, Eigen::Matrix4d& camPoseMatrix, Eigen::Matrix4d& camPoseColorMatrix){
        Eigen::Quaterniond quat;
        quat = Eigen::Quaterniond(pose->pose.orientation.w, pose->pose.orientation.x, pose->pose.orientation.y, pose->pose.orientation.z);
        Eigen::Matrix3d rot = quat.toRotationMatrix();

        // convert body pose to camera pose
        Eigen::Matrix4d map2body; map2body.setZero();
        map2body.block<3, 3>(0, 0) = rot;
        map2body(0, 3) = pose->pose.position.x; 
        map2body(1, 3) = pose->pose.position.y;
        map2body(2, 3) = pose->pose.position.z;
        map2body(3, 3) = 1.0;

        camPoseMatrix = map2body * this->body2CamDepth_;
        camPoseColorMatrix = map2body * this->body2CamColor_;
    }

    inline void dynamicDetector::getCameraPose(const nav_msgs::msg::Odometry::ConstSharedPtr& odom, Eigen::Matrix4d& camPoseMatrix, Eigen::Matrix4d& camPoseColorMatrix){
        Eigen::Quaterniond quat;
        quat = Eigen::Quaterniond(odom->pose.pose.orientation.w, odom->pose.pose.orientation.x, odom->pose.pose.orientation.y, odom->pose.pose.orientation.z);
        Eigen::Matrix3d rot = quat.toRotationMatrix();

        // convert body pose to camera pose
        Eigen::Matrix4d map2body; map2body.setZero();
        map2body.block<3, 3>(0, 0) = rot;
        map2body(0, 3) = odom->pose.pose.position.x; 
        map2body(1, 3) = odom->pose.pose.position.y;
        map2body(2, 3) = odom->pose.pose.position.z;
        map2body(3, 3) = 1.0;

        camPoseMatrix = map2body * this->body2CamDepth_;
        camPoseColorMatrix = map2body * this->body2CamColor_;
    }

    inline void dynamicDetector::getCameraPose(const px4_msgs::msg::VehicleOdometry::SharedPtr& odom, Eigen::Matrix4d& camPoseMatrix, Eigen::Matrix4d& camPoseColorMatrix){
        // PX4 VehicleOdometry:
        //   q[4] = quaternion from FRD body frame to NED world frame
        //   position[3] = position in NED frame
        //
        // ROS convention (what this code expects):
        //   quaternion from FLU body frame to ENU world frame
        //   position in ENU frame

        // 1. Get PX4 rotation matrix (FRD body -> NED world)
        Eigen::Quaterniond q_ned(odom->q[0], odom->q[1], odom->q[2], odom->q[3]);
        Eigen::Matrix3d R_ned = q_ned.toRotationMatrix();

        // 2. Conversion matrices
        // NED -> ENU: x_enu = y_ned, y_enu = x_ned, z_enu = -z_ned
        Eigen::Matrix3d R_ned2enu;
        R_ned2enu << 0, 1, 0,
                     1, 0, 0,
                     0, 0, -1;

        // FRD -> FLU: x stays, y negates, z negates
        Eigen::Matrix3d R_frd2flu;
        R_frd2flu << 1,  0,  0,
                     0, -1,  0,
                     0,  0, -1;

        // 3. Convert rotation: FLU body -> ENU world
        Eigen::Matrix3d R_enu = R_ned2enu * R_ned * R_frd2flu;

        // 4. Convert position: NED -> ENU
        double x_enu = odom->position[1];   // NED y (east) -> ENU x (east)
        double y_enu = odom->position[0];   // NED x (north) -> ENU y (north)
        double z_enu = -odom->position[2];  // NED z (down) -> ENU z (up)

        // 5. Build transform matrix (FLU body -> ENU world)
        Eigen::Matrix4d map2body; map2body.setZero();
        map2body.block<3, 3>(0, 0) = R_enu;
        map2body(0, 3) = x_enu;
        map2body(1, 3) = y_enu;
        map2body(2, 3) = z_enu;
        map2body(3, 3) = 1.0;

        camPoseMatrix = map2body * this->body2CamDepth_;
        camPoseColorMatrix = map2body * this->body2CamColor_;
    }

    inline void dynamicDetector::getLidarPose(const geometry_msgs::msg::PoseStamped::ConstSharedPtr& pose, Eigen::Matrix4d& lidarPoseMatrix){
        Eigen::Quaterniond quat;
        quat = Eigen::Quaterniond(pose->pose.orientation.w, pose->pose.orientation.x, pose->pose.orientation.y, pose->pose.orientation.z);
        Eigen::Matrix3d rot = quat.toRotationMatrix();

        // convert body pose to camera pose
        Eigen::Matrix4d map2body; map2body.setZero();
        map2body.block<3, 3>(0, 0) = rot;
        map2body(0, 3) = pose->pose.position.x; 
        map2body(1, 3) = pose->pose.position.y;
        map2body(2, 3) = pose->pose.position.z;
        map2body(3, 3) = 1.0;

        lidarPoseMatrix = map2body * this->body2Lidar_;
    }

    inline void dynamicDetector::getLidarPose(const nav_msgs::msg::Odometry::ConstSharedPtr& odom, Eigen::Matrix4d& lidarPoseMatrix){
        Eigen::Quaterniond quat;
        quat = Eigen::Quaterniond(odom->pose.pose.orientation.w, odom->pose.pose.orientation.x, odom->pose.pose.orientation.y, odom->pose.pose.orientation.z);
        Eigen::Matrix3d rot = quat.toRotationMatrix();

        // convert body pose to camera pose
        Eigen::Matrix4d map2body; map2body.setZero();
        map2body.block<3, 3>(0, 0) = rot;
        map2body(0, 3) = odom->pose.pose.position.x; 
        map2body(1, 3) = odom->pose.pose.position.y;
        map2body(2, 3) = odom->pose.pose.position.z;
        map2body(3, 3) = 1.0;

        lidarPoseMatrix = map2body * this->body2Lidar_;
    }

    inline void dynamicDetector::getLidarPose(const px4_msgs::msg::VehicleOdometry::SharedPtr& odom, Eigen::Matrix4d& lidarPoseMatrix){
        // PX4 VehicleOdometry: FRD body -> NED world
        // ROS: FLU body -> ENU world

        // 1. Get PX4 rotation matrix (FRD body -> NED world)
        Eigen::Quaterniond q_ned(odom->q[0], odom->q[1], odom->q[2], odom->q[3]);
        Eigen::Matrix3d R_ned = q_ned.toRotationMatrix();

        // 2. Conversion matrices
        // NED -> ENU: x_enu = y_ned, y_enu = x_ned, z_enu = -z_ned
        Eigen::Matrix3d R_ned2enu;
        R_ned2enu << 0, 1, 0,
                     1, 0, 0,
                     0, 0, -1;

        // FRD -> FLU: x stays, y negates, z negates
        Eigen::Matrix3d R_frd2flu;
        R_frd2flu << 1,  0,  0,
                     0, -1,  0,
                     0,  0, -1;

        // 3. Convert rotation: FLU body -> ENU world
        Eigen::Matrix3d R_enu = R_ned2enu * R_ned * R_frd2flu;

        // 4. Convert position: NED -> ENU
        double x_enu = odom->position[1];   // NED y (east) -> ENU x (east)
        double y_enu = odom->position[0];   // NED x (north) -> ENU y (north)
        double z_enu = -odom->position[2];  // NED z (down) -> ENU z (up)

        // 5. Build transform matrix (FLU body -> ENU world)
        Eigen::Matrix4d map2body; map2body.setZero();
        map2body.block<3, 3>(0, 0) = R_enu;
        map2body(0, 3) = x_enu;
        map2body(1, 3) = y_enu;
        map2body(2, 3) = z_enu;
        map2body(3, 3) = 1.0;

        lidarPoseMatrix = map2body * this->body2Lidar_;
    }
    
    inline onboardDetector::Point dynamicDetector::eigenToDBPoint(const Eigen::Vector3d& p){
        onboardDetector::Point pDB;
        pDB.x = p(0);
        pDB.y = p(1);
        pDB.z = p(2);
        pDB.clusterID = -1;
        return pDB;
    }

    inline Eigen::Vector3d dynamicDetector::dbPointToEigen(const onboardDetector::Point& pDB){
        Eigen::Vector3d p;
        p(0) = pDB.x;
        p(1) = pDB.y;
        p(2) = pDB.z;
        return p;
    }

    inline void dynamicDetector::eigenToDBPointVec(const std::vector<Eigen::Vector3d>& points, std::vector<onboardDetector::Point>& pointsDB, int size){
        for (int i=0; i<size; ++i){
            Eigen::Vector3d p = points[i];
            onboardDetector::Point pDB = this->eigenToDBPoint(p);
            pointsDB.push_back(pDB);
        }
    }
}

#endif
