#ifndef ACTIVATED_SPHERE_AVOIDANCE_BARRIER_CPP
#define ACTIVATED_SPHERE_AVOIDANCE_BARRIER_CPP

#include "ActivatedSphereAvoidanceBarrier.h"

ActivatedSphereAvoidanceBarrier::ActivatedSphereAvoidanceBarrier(const Model& model_inp, 
                                                                 const Data& data_inp, 
                                                                 const double k_cons_inp, 
                                                                 const double c_cons_inp,
                                                                 const MatX& obstaclesInfo) {
    model = model_inp;
    data = data_inp;
    k_cons = k_cons_inp;
    c_cons = c_cons_inp;

    if (obstaclesInfo.cols() != 4) {
        throw std::invalid_argument("obstaclesInfo has wrong row dimensions!");
    }

    obstacleCenters.resize(num_obstacles);
    obstacleRadii.resize(num_obstacles);

    for (size_t i = 0; i < num_obstacles; i++) {
        obstacleCenters(i) = obstaclesInfo.block(i, 0, 1, 3).transpose();
        obstacleRadii(i) = obstaclesInfo(i, 3);
    }

    sphere_ineq_cons = SphereInequalityConstraint();
    activation_ins = TanhActivation(c_cons);
    
}

double ActivatedSphereAvoidanceBarrier::compute_value(const VecX& x) {
    const VecX& q = x.head(model.nv);

    pino::forwardKinematics(model, data, q);
    pino::updateFramePlacements(model, data);

    double total_barrier_value = 0;
    double curr_g = 0;
    double curr_S = 0;
    VecX barrier_derivative = VecX::Zero(x.size());

    for (int i = 1; i < model.nframes; i++) {
        auto frameId = i;
        // auto frameId = model.getFrameId("end_effector_link");
        const Vec3 frame_position = data.oMf[frameId].translation();

        //Introduce dirty logic to handle repeated frames.
        if ( i > 1) {
            Eigen::Vector3d diff = frame_position - data.oMf[frameId-1].translation();
            double distance = diff.norm();
            if ( distance < 1e-6) {
                continue;
            }
        }
        for (int j = 0; j < num_obstacles; j++) {
            curr_g = sphere_ineq_cons.compute_value(obstacleRadii(j), frame_position, obstacleCenters(j));
            curr_S = activation_ins.compute_value(curr_g);
            total_barrier_value += k_cons * pow(curr_g, 2) * curr_S;
        }              
    }

    return total_barrier_value;
}

// VecX
Eigen::VectorXd ActivatedSphereAvoidanceBarrier::compute_derivative(const VecX& x) {
    const VecX& q = x.head(model.nv);
    pino::computeJointJacobians(model, data, q);
    pino::updateFramePlacements(model, data);

    Data::Matrix6x J(6, model.nv); 
    MatX frame_position_jacobian(3, model.nv); 
    VecX total_barrier_derivative = VecX::Zero(x.size());
    double curr_g = 0;
    double curr_S = 0;
    double dS_dg = 0;
    VecX dg_dx = VecX::Zero(x.size());


    for (int i = 1; i < model.nframes; i++) {
        auto frameId = i;
        // auto frameId = model.getFrameId("end_effector_link");
        const Vec3 frame_position = data.oMf[frameId].translation();

        //Introduce dirty logic to handle repeated frames.
        if ( i > 1) {
            Eigen::Vector3d diff = frame_position - data.oMf[frameId-1].translation();
            double distance = diff.norm();
            if ( distance < 1e-6) {
                continue;
            }
        }

        // Compute FK jacobian
        J.setZero();
        pino::getFrameJacobian(model, data, frameId, pino::LOCAL_WORLD_ALIGNED, J);
        frame_position_jacobian = J.topRows(3);        

        for (int j = 0; j < num_obstacles; j++) {
            curr_g = sphere_ineq_cons.compute_value(obstacleRadii(j), frame_position, obstacleCenters(j));
            curr_S = activation_ins.compute_value(curr_g);
            dg_dx = sphere_ineq_cons.compute_derivative(frame_position, obstacleCenters(j), frame_position_jacobian);
            dS_dg = activation_ins.compute_derivative(curr_g);
            total_barrier_derivative += k_cons * ( curr_g * ( 2 * dg_dx * curr_S + curr_g * dS_dg * dg_dx ) );
            // total_barrier_derivative += k_cons * ( curr_g * dg_dx * ( 2.0 * curr_S + (c_cons / 2.0) * curr_g * pow( sech( c_cons * curr_g ), 2 ) ) );
        }              
    }

    return total_barrier_derivative;

}

#endif