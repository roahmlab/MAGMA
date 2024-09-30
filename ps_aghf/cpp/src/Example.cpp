// #include "PybindWrapper.h"
// #include <Eigen/Dense>

#include <iostream>

int main()
{
    const std::string fp_urdf = "/home/cesarramos/repos/AGHF/AGHF_comparisons/urdfs/kinova.urdf";
    int NB = 7;
    double k = 10.0;
    double num_samples = 15;
    // AghfPybindWrapper wrapper(fp_urdf, NB, k);
    // Eigen::MatrixXd x = Eigen::MatrixXd::Zero(num_samples, NB);
    // Eigen::MatrixXd xd = Eigen::MatrixXd::Zero(num_samples, NB);
    // Eigen::MatrixXd xdd = Eigen::MatrixXd::Zero(num_samples, NB);
    // Eigen::MatrixXd D_dot = Eigen::MatrixXd::Zero(NB, NB);
    // Eigen::MatrixXd NM = Eigen::MatrixXd::Zero(num_samples, NB);

    // wrapper.update_NM(x, xd, xdd, D_dot, num_samples, NM);
    return 0;
}
