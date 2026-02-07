#ifndef PENALTY_H
#define PENALTY_H

#include <Eigen/Dense>
#include <iostream>

// Base class for a penalty function
// Penalty: k_p * g_i(X_s, Xd_s)

class Penalty
{
public:
    using Vec3 = Eigen::Vector3d;
    using VecX = Eigen::VectorXd;
    using MatX = Eigen::MatrixXd;

    Penalty() = default;

    ~Penalty() = default;

    virtual double compute_value(const VecX& x, const VecX& xd, int ii) = 0;

    virtual std::pair<VecX, VecX> compute_derivatives(const VecX& x,
                                                      const VecX& xd,
                                                      const VecX& xdd, 
                                                      const MatX& D, 
                                                      const MatX& D_dot, 
                                                      const VecX& C_dot,
                                                      int ii) = 0;

    virtual std::pair<std::pair<VecX, VecX>, std::tuple<MatX, MatX, MatX>> compute_hessian(const VecX& x, const VecX& xd, int ii) = 0;
};

#endif // PENALTY_H