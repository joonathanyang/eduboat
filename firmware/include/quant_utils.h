#ifndef QUANT_UTILS_H
#define QUANT_UTILS_H

#include <ArduinoEigenDense.h>

namespace attitude 
{
  class Config; 
}

namespace quant
{
  // functions beloow are used for time update
  inline Eigen::Matrix4d Somega(const Eigen::Vector3d& omega)
  {
    Eigen::Matrix4d s_mat;
    
    s_mat << 0.0, -omega(0), -omega(1), -omega(2),
             omega(0), 0.0, omega(2), -omega(1),
             omega(1), -omega(2), 0.0, omega(0),
             omega(2), omega(1), -omega(0), 0.0;

    return s_mat;
  }

  inline Eigen::Matrix<double, 4, 3> Sdash(const Eigen::Vector4d& q)
  {
    Eigen::Matrix<double, 4, 3>  s_dash;
    
    s_dash << -q(1), -q(2), -q(3),
               q(0), -q(3), q(2),
               q(3), q(0), -q(1), 
              -q(2), q(1), q(0);

    return s_dash;
  }

  // Quanterion rotation av joan sol
  inline Eigen::Matrix3d rotMat(const Eigen::Vector4d& q)
  {
    const double r00 = q(0)*q(0) + q(1)*q(1) - q(2)*q(2) - q(3)*q(3);
    const double r11 = q(0)*q(0) - q(1)*q(1) + q(2)*q(2) - q(3)*q(3);
    const double r22 = q(0)*q(0) - q(1)*q(1) - q(2)*q(2) + q(3)*q(3);

    const double r01 = 2*(q(1)*q(2) - q(0)*q(3)), r02 = 2*(q(1)*q(3) + q(0)*q(2));
    const double r10 = 2*(q(1)*q(2) + q(0)*q(3)), r12 = 2*(q(2)*q(3) - q(0)*q(1));
    const double r20 = 2*(q(1)*q(3) - q(0)*q(2)), r21 = 2*(q(2)*q(3) + q(0)*q(1));

    Eigen::Matrix3d rot_mat;

    rot_mat << r00, r01, r02,
               r10, r11, r12,
               r20, r21, r22;

    return rot_mat;
  }

  //used for measuremnet update
  inline Eigen::Vector3d h_Omega(
      const Eigen::Vector4d& q,
      const Eigen::Vector3d& ref_vec)
  {
    Eigen::Matrix3d rot_mat = rotMat(q);
    Eigen::MatrixXd ref_vec;
  
    return rot_mat * ref_vec;
  }

  inline Eigentype::Matrix3x12 dh_dq(
      const Eigen::Vector4d& q,
      const Eigen::Vector3d& ref_vec) 
  {
    Eigentype::Matrix3x4 dh_dq1;
    Eigentype::Matrix3x4 dh_dq2;
    Eigentype::Matrix3x4 dh_dq3;
  }

}

#endif
