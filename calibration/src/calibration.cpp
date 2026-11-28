#include "../include/calibration.h"
#include "../include/residual.h"
#include <ceres/ceres.h>
#include <Eigen/Dense>
#include <iostream>
#include <fstream>
#include <sstream>
#include <string>

Eigen::Matrix<double,3, 2000>Calibration::readCsv2Matrix()
{
  Eigen::Matrix<double,3 ,2000> data;

  std::ifstream file("../data/magData.csv");
  if (!file.is_open())
  {
    std::cerr << "Kunde inte öppna filen!" << std::endl;
    return data;
  }

  std::string line;
  int col = 0;

  //ignore header ("x,y,z")
  std::getline(file, line);

  while (std::getline(file, line) && col < 2000)
  {
    std::stringstream ss(line);
    std::string value;

    for (int row = 0; row < 3; row++)
    {
      std::getline(ss, value, ',');
      data(row, col) = std::stod(value);
    }
    col++;
  }
  return data;
}

void Calibration::ellipsoidFit(
    Eigen::Matrix<double,3, 2000> mag_data)
{
  //inital guess soft iron
  Eigen::Matrix3d A_inv_ceres = Eigen::Matrix3d::Identity();

  //initial guess hard iron
  Eigen::Vector3d b_ceres = Eigen::Vector3d::Zero();
  
  //residual blocks needs pointers to the params 
  double *ptr2_Ainv = A_inv_ceres.data();
  double *ptr2_b = b_ceres.data();

  //inovation gating 
  ceres::Problem problem;
  for (int i = 0; i < mag_data.cols() ; i++)
  {
    double x_ = mag_data(0, i); 
    double y_ = mag_data(1, i);    
    double z_ = mag_data(2, i);    

    ResidualCostFunction* ptr_2_functor = 
    new ResidualCostFunction(x_, y_, z_);
    
    ceres::CostFunction* cost_function = 
    new ceres::AutoDiffCostFunction<ResidualCostFunction, 1, 9, 3>
    (ptr_2_functor);
    
    problem.AddResidualBlock(
    cost_function, nullptr,
    ptr2_Ainv, ptr2_b);
  }
  
  //nonlinear optimization. print out summary
  ceres::Solver::Options options;
  options.linear_solver_type = ceres::DENSE_NORMAL_CHOLESKY;
  options.minimizer_progress_to_stdout = true;
  ceres::Solver::Summary summary;
  ceres::Solve(options, &problem, &summary);
 
  //saves the estimated params
  A_inv = A_inv_ceres;
  b = b_ceres;
}

void Calibration::printParams()
{
  std::cout << "Ainv: " << A_inv << std::endl;
  std::cout << "b: " << b << std::endl;
}

const Eigen::Vector3d Calibration::applyCal(
    const Eigen::Vector3d& mag_meas)
{
  return A_inv * (mag_meas - b);
}



