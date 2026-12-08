#ifndef OUTLIER_H
#define OUTLIER_H

#include <ArduinoEigenDense.h>
#include <cmath>

//innovation gating funkar inte bra, normtest räcker
namespace outlier_test
{
    inline bool innovationGating(
        const Eigen::Vector3d& y,
        const Eigen::Vector3d& yhat,
        const Eigen::Matrix3d& S)
    {
        const double mahobialis_dist = 
        (y - yhat).transpose() * S.inverse() * (y - yhat);
        
        if (mahobialis_dist < 11.345) return false;
        return true;
    }

    inline bool rejectOutlierAcc(
        const Eigen::Vector3d& y_raw,
        const Eigen::Vector3d& y,
        const Eigen::Vector3d& yhat,
        const Eigen::Matrix3d& S)
    {
        //norm
        if (std::abs(y_raw.norm() - 1.0) > 0.15) return true;
        
        return false; //slå av tillfälligt

        //return innovationGating(y , yhat, S);
    } 

    inline bool rejectOutlierMag(
        const Eigen::Vector3d& y,
        const Eigen::Vector3d& yhat,
        const Eigen::Matrix3d& S)
    {
        //norm
        if (abs(y.norm() - 1.0) > 10.0) return true;
        
        return false; //slå av tillfälligt
        //return innovationGating(y, yhat, S);
    } 
}

#endif