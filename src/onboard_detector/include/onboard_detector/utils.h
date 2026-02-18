#ifndef ONBOARD_DETECTOR_UTILS_H
#define ONBOARD_DETECTOR_UTILS_H

#include <iomanip>
#include <cmath>

#include <tf2/LinearMath/Quaternion.h>
#include <tf2/LinearMath/Matrix3x3.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>
#include <geometry_msgs/msg/quaternion.hpp>

#include <Eigen/Eigen>

namespace onboardDetector {

constexpr double PI_const = 3.141592653589793;

struct box3D
{
    double x, y, z;
    double x_width, y_width, z_width;
    double id;
    double Vx=0, Vy=0, Vz=0;
    double Ax=0, Ay=0, Az=0;
    bool is_human=false; // false: not detected by yolo as dynamic, true: detected by yolo
    bool is_dynamic=false; // false: not detected as dynamic, true: detected as dynamic
    bool fix_size=false; // flag to force future boxes to fix size
    bool is_dynamic_candidate=false;
    bool is_estimated=false;
};

/**
 * @brief Convert roll-pitch-yaw to quaternion
 */
inline geometry_msgs::msg::Quaternion
quaternion_from_rpy(double roll, double pitch, double yaw)
{
    if (yaw > PI_const) {
        yaw -= 2.0 * PI_const;
    }

    tf2::Quaternion q_tf;
    q_tf.setRPY(roll, pitch, yaw);

    return tf2::toMsg(q_tf);
}

/**
 * @brief Extract yaw from quaternion (returns yaw only)
 */
inline double
rpy_from_quaternion(const geometry_msgs::msg::Quaternion & quat)
{
    tf2::Quaternion q_tf;
    tf2::fromMsg(quat, q_tf);

    double roll, pitch, yaw;
    tf2::Matrix3x3(q_tf).getRPY(roll, pitch, yaw);
    return yaw;
}

/**
 * @brief Extract roll, pitch, yaw from quaternion
 */
inline void
rpy_from_quaternion(
    const geometry_msgs::msg::Quaternion & quat,
    double & roll,
    double & pitch,
    double & yaw)
{
    tf2::Quaternion q_tf;
    tf2::fromMsg(quat, q_tf);

    tf2::Matrix3x3(q_tf).getRPY(roll, pitch, yaw);
}

/**
 * @brief Angle between two vectors
 */
inline double
angleBetweenVectors(const Eigen::Vector3d & a,
                    const Eigen::Vector3d & b)
{
    return std::atan2(a.cross(b).norm(), a.dot(b));
}

/**
 * @brief Compute center of a set of 3D points
 */
inline Eigen::Vector3d computeCenter(const std::vector<Eigen::Vector3d> &points) {
    Eigen::Vector3d center(0.0, 0.0, 0.0);
    if (points.empty()) {
        return center; 
    }

    for (const auto &p : points) {
        center += p;
    }
    center /= static_cast<double>(points.size());

    return center;
}

/**
 * @brief Compute standard deviation of a set of 3D points
 */
inline Eigen::Vector3d computeStd(const std::vector<Eigen::Vector3d> &points, const Eigen::Vector3d &center) {
    Eigen::Vector3d stds(0.0, 0.0, 0.0);
    if (points.empty()) {
        return stds; 
    }

    for (const auto &p : points) {
        Eigen::Vector3d diff = p - center;
        stds(0) += diff(0) * diff(0);
        stds(1) += diff(1) * diff(1);
        stds(2) += diff(2) * diff(2);
    }
    stds /= static_cast<double>(points.size());
    stds = stds.array().sqrt(); 

    return stds;
}

}  // namespace onboardDetector

#endif
