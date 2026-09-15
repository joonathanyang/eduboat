#include "../include/calibration.h"
#include <Eigen/Dense>

//small program for offline clalibration. Use params för mag cal
int main()
{
  Calibration calOBJ;
  Eigen::Matrix<double,3,2000> mag_data = calOBJ.readCsv2Matrix();
  calOBJ.ellipsoidFit(mag_data);
  calOBJ.printParams();
}


