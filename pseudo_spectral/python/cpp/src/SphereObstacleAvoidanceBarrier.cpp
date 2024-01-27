#ifndef SPHERE_OBSTACLE_AVOIDANCE_BARRIER_CPP
#define SPHERE_OBSTACLE_AVOIDANCE_BARRIER_CPP

#include "SphereObstacleAvoidanceBarrier.h"

SphereObstacleAvoidanceBarrier::SphereObstacleAvoidanceBarrier(const Model& model_inp, 
                                                               const Data& data_inp, 
                                                               const double tau_inp) :
    model(model_inp),
    data(data_inp), 
    Barriers(tau_inp) {
}

SphereObstacleAvoidanceBarrier::SphereObstacleAvoidanceBarrier(const Model& model_inp, 
                                                               const Data& data_inp, 
                                                               const double tau_inp,
                                                               const MatX& obstaclesInfo) :
    model(model_inp),
    data(data_inp), 
    Barriers(tau_inp) {
    num_obstacles = obstaclesInfo.rows();

    if (obstaclesInfo.cols() != 4) {
        throw std::invalid_argument("obstaclesInfo has wrong row dimensions!");
    }

    obstacleCenters.resize(num_obstacles);
    obstacleRadii.resize(num_obstacles);

    for (size_t i = 0; i < num_obstacles; i++) {
        obstacleCenters(i) = obstaclesInfo.block(i, 0, 1, 3).transpose();
        obstacleRadii(i) = obstaclesInfo(i, 3);
    }
}

void SphereObstacleAvoidanceBarrier::set_obstacles(const MatX& obstaclesInfo) {
    num_obstacles = obstaclesInfo.rows();

    if (obstaclesInfo.cols() != 4) {
        throw std::invalid_argument("obstaclesInfo has wrong row dimensions!");
    }

    obstacleCenters.resize(num_obstacles);
    obstacleRadii.resize(num_obstacles);

    for (size_t i = 0; i < num_obstacles; i++) {
        obstacleCenters(i) = obstaclesInfo.block(i, 0, 1, 3).transpose();
        obstacleRadii(i) = obstaclesInfo(i, 3);
    }
}

double SphereObstacleAvoidanceBarrier::compute_value(const VecX& x) {
    const VecX& q = x.head(model.nv);
    pino::forwardKinematics(model, data, q);
    pino::updateFramePlacements(model, data);

    double total_barrier_value = 0;
    for (int i = 1; i < model.nframes; i++) { // pinocchio's first joint is world joint, so start from 1
        auto frameId = i;
        // auto frameId = model.getFrameId("end_effector_link");
        const Vec3 frame_position = data.oMf[frameId].translation();

        // std::cout << frameId << ' ' << frame_position.transpose() << std::endl;
    
        for (int j = 0; j < num_obstacles; j++) {
            Vec3 distance = obstacleCenters(j) - frame_position;
            double barrier_value = exp((obstacleRadii(j) * obstacleRadii(j) - 
                                        distance.transpose() * distance) / tau);

            total_barrier_value += barrier_value;

            // std::cout << i << ' ' << j << ' ' << obstacleRadii(j) * obstacleRadii(j) << ' ' << distance.transpose() * distance << std::endl;
        }
    }

    // std::cout << "SphereObstacleAvoidanceBarrier: total_barrier_value: " << total_barrier_value << std::endl;

    return total_barrier_value;
}

Eigen::VectorXd SphereObstacleAvoidanceBarrier::compute_derivative(const VecX& x) {
    const VecX& q = x.head(model.nv);
    pino::computeJointJacobians(model, data, q);
    pino::updateFramePlacements(model, data);

    Data::Matrix6x J(6, model.nv); 
    MatX frame_position_jacobian(3, model.nv); 
    VecX total_barrier_derivative = VecX::Zero(model.nv);
    for (int i = 1; i < model.nframes; i++) { // pinocchio's first joint is world joint, so start from 1
        // auto frameId = model.getFrameId("end_effector_link");
        auto frameId = i;
        const Vec3 frame_position = data.oMf[frameId].translation();
        J.setZero();
        pino::getFrameJacobian(model, data, frameId, pino::LOCAL_WORLD_ALIGNED, J);
        frame_position_jacobian = J.topRows(3);

        // std::cout << frameId << '\n' << frame_position_jacobian << std::endl;

        for (int j = 0; j < num_obstacles; j++) {
            Vec3 distance = obstacleCenters(j) - frame_position;
            double barrier_value = exp((obstacleRadii(j) * obstacleRadii(j) - 
                                        distance.transpose() * distance) / tau);

            total_barrier_derivative += 2 * frame_position_jacobian.transpose() * distance * barrier_value / tau;
        }
    }

    VecX result = VecX::Zero(2 * model.nv);
    result.head(model.nv) = total_barrier_derivative;

    return result;
}

#endif // SPHERE_OBSTACLE_AVOIDANCE_BARRIER_CPP