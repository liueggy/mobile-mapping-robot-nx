#pragma once

#include <Eigen/Core>
#include <sophus/so3.hpp>

namespace fastlio2
{

inline Eigen::Matrix<double, 1, 3> pointToPlaneRotationJacobian(
  const Eigen::Matrix3d & r_wi,
  const Eigen::Matrix3d & r_il,
  const Eigen::Vector3d & t_il,
  const Eigen::Vector3d & laser_point,
  const Eigen::Vector3d & normal)
{
  const Eigen::Vector3d point_imu = r_il * laser_point + t_il;
  return -normal.transpose() * r_wi * Sophus::SO3d::hat(point_imu);
}

}  // namespace fastlio2
