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

    const double omega_x = omega(0), omega_y = omega(1), omega_z = omega(2);
    
    s_mat << 0.0,  -omega_x,  -omega_y,  -omega_z,
             omega_x,   0.0,   omega_z,  -omega_y,
             omega_y,  -omega_z,   0.0,   omega_x,
             omega_z,   omega_y,  -omega_x,   0.0;

    return s_mat;
  }

  inline Eigen::Matrix<double, 4, 3> Sdash(const Eigen::Vector4d& q)
  {
    Eigen::Matrix<double, 4, 3>  s_dash;
    const double qw = q(0), qx = q(1), qy = q(2), qz = q(3);
    
    s_dash << -qx,  -qy,  -qz,
               qw,  -qz,   qy,
               qz,   qw,  -qx, 
              -qy,   qx,   qw;

    return s_dash;
  }

  inline Eigen::Matrix3d rotMat(const Eigen::Vector4d& q)
  {

    const double qw = q(0), qx = q(1), qy = q(2), qz = q(3);
    
    const double r00 = qw*qw + qx*qx - qy*qy - qz*qz;
    const double r11 = qw*qw - qx*qx + qy*qy - qz*qz;
    const double r22 = qw*qw - qx*qx - qy*qy + qz*qz;

    const double r01 = 2*(qx*qy - qw*qz), r02 = 2*(qx*qz + qw*qy);
    const double r10 = 2*(qx*qy + qw*qz), r12 = 2*(qy*qz - qw*qx);
    const double r20 = 2*(qx*qz - qw*qy), r21 = 2*(qy*qz + qw*qx);

    Eigen::Matrix3d rot_mat;

    rot_mat << r00, r01, r02,
               r10, r11, r12,
               r20, r21, r22;

    return rot_mat;
  }

  //gives refvec from world to sensor. refvec needs to be in world frame
  inline Eigen::Vector3d h_Omega(
      const Eigen::Vector4d& q,
      const Eigen::Vector3d& ref_vec)
  {
    const Eigen::Matrix3d rot_mat = rotMat(q).transpose();
    return rot_mat * ref_vec;
  }
  
  //partial derivites of R'v
  inline Eigentype::Matrix3x12 dh_dq(
      const Eigen::Vector4d& q) 
  {
    const double qw = q(0), qx = q(1), qy = q(2), qz = q(3);
    Eigentype::Matrix3x4 dh_dq1, dh_dq2, dh_dq3;

    dh_dq1 <<  2*qw,  2*qx, -2*qy, -2*qz,
              -2*qz,  2*qy,  2*qx, -2*qw,
               2*qy,  2*qz,  2*qw,  2*qx;

    dh_dq2 <<  2*qz,  2*qy,  2*qx,  2*qw,
               2*qw, -2*qx,  2*qy, -2*qz,
              -2*qx, -2*qw,  2*qz,  2*qy;

    dh_dq3 << -2*qy,  2*qz, -2*qw,  2*qx,
               2*qx,  2*qw,  2*qz,  2*qy,
               2*qw, -2*qx, -2*qy,  2*qz;

    Eigentype::Matrix3x12 J;
    J << dh_dq1, dh_dq2, dh_dq3;
    return J;
  }

  inline Eigen::Matrix3d sensor2World(const Eigen::Vector4d& q)
  {
    return rotMat(q);
  }
  
  inline Eigen::Matrix3d world2Sensor(const Eigen::Vector4d& q)
  {
    return rotMat(q).transpose();
  }

}

#endif
