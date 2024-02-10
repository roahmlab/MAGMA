#ifndef SPHERE_OBSTACLE_AVOIDANCE_BARRIER_H
#define SPHERE_OBSTACLE_AVOIDANCE_BARRIER_H

#include "Barriers.h"

#include "pinocchio/algorithm/joint-configuration.hpp"
#include "pinocchio/algorithm/kinematics-derivatives.hpp"
#include "pinocchio/algorithm/kinematics.hpp"
#include "pinocchio/algorithm/frames.hpp"

namespace pino = pinocchio;

class SphereObstacleAvoidanceBarrier : public Barriers {
public:
    using Model = pino::Model;
    using Data = pino::Data;
    using Vec3 = Eigen::Vector3d;
    using VecX = Eigen::VectorXd;
    using MatX = Eigen::MatrixXd;

    SphereObstacleAvoidanceBarrier() = default;

    SphereObstacleAvoidanceBarrier(const Model& model_inp, 
                                   const Data& data_inp, 
                                   const double tau_inp);

    SphereObstacleAvoidanceBarrier(const Model& model_inp, 
                                   const Data& data_inp, 
                                   const double tau_inp, 
                                   const MatX& obstaclesInfo);

    ~SphereObstacleAvoidanceBarrier() = default;

    void set_obstacles(const MatX& obstaclesInfo);

    double compute_value(const VecX& x) override;

    VecX compute_derivative(const VecX& x) override;

    Model model;
    Data data;

    int num_obstacles = 0;
    Eigen::Array<Vec3, 1, Eigen::Dynamic> obstacleCenters;
    Eigen::Array<double, 1, Eigen::Dynamic> obstacleRadii;
};

#endif // SPHERE_OBSTACLE_AVOIDANCE_BARRIER_H