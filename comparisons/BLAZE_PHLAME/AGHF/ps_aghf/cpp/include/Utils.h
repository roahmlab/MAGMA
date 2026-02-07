// Adapted from: https://github.com/roahmlab/RAPTOR
#ifndef UTILS_H
#define UTILS_H

#include <cmath>
#include <vector>
#include <string>
#include <fstream>
#include <Eigen/Dense>

namespace Utils {

inline Eigen::Vector3d skew(const Eigen::Matrix3d& m) {
    Eigen::Vector3d res;
    res << m(2,1) - m(1,2), 
           m(0,2) - m(2,0), 
           m(1,0) - m(0,1);
    return 0.5 * res;
}

// inline Eigen::Matrix<double, 6, 6> plux(const Eigen::Matrix3d& R, 
//                                         const Eigen::Vector3d& p) {
//     Eigen::Matrix<double, 6, 6> res;
//     res << R,            Eigen::MatrixXd::Zero(3, 3),
//            -R * skew(p), R;
//     return res;
// }

inline double sign(double val, double eps = 1e-8) {
    if (val > eps) {
        return 1.0;
    } 
    else if (val < -eps) {
        return -1.0;
    } 
    else {
        return 0.0;
    }
}

inline double wrapToPi(const double angle) {
    double res = angle;
    while (res > M_PI) {
        res -= 2.0 * M_PI;
    }
    while (res < -M_PI) {
        res += 2.0 * M_PI;
    }
    return res;
}

inline Eigen::VectorXd wrapToPi(const Eigen::VectorXd& angles) {
    Eigen::VectorXd res = angles;
    for (int i = 0; i < res.size(); i++) {
        res(i) = wrapToPi(res(i));
    }
    return res;
}

}

#endif // UTILS_H