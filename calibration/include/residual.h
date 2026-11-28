#ifndef RESIDUAL_H
#define RESIDUAL_H

#include <Eigen/Dense>
#include <ceres/ceres.h>
#include <cmath>

struct ResidualCostFunction
{
  ResidualCostFunction(double x, double y, double z)
    :x_(x), y_(y), z_(z) {}
  
  template <typename T>

  bool operator()(
      const T* const A_inv, 
      const T* const b, T* residual) const
  {
    //fix hard iron shift
    T x_centered = x_ - b[0]; 
    T y_centered = y_ - b[1];
    T z_centered = z_ - b[2];
    
    //fix soft iron distortion
    T h_cal_x = A_inv[0] * x_centered + A_inv[3] * y_centered + A_inv[6] * z_centered;
    T h_cal_y = A_inv[1] * x_centered + A_inv[4] * y_centered + A_inv[7] * z_centered;
    T h_cal_z = A_inv[2] * x_centered + A_inv[5] * y_centered + A_inv[8] * z_centered;
    
    //length of vector 
    T h_cal_norm = h_cal_x * h_cal_x + h_cal_y * h_cal_y + h_cal_z * h_cal_z;
    
    //constrains the vector length to||h_cal|| = 1, removes scale ambugitues and trivial solutions
    residual[0] = h_cal_norm - T(1.0);

    return true;
  }
  
  private:
    const double x_; const double y_; const double z_;
};

#endif
