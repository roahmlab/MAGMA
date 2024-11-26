#ifndef ACTIVATED_SPHERE_AVOIDANCE_BARRIER_CPP
#define ACTIVATED_SPHERE_AVOIDANCE_BARRIER_CPP

#include "ActivatedSphereAvoidanceBarrier.h"

ActivatedSphereAvoidanceBarrier::ActivatedSphereAvoidanceBarrier(const Model& model_inp, 
                                                                 const Data& data_inp, 
                                                                 const double k_cons_inp, 
                                                                 const double c_cons_inp,
                                                                 const MatX& obstaclesInfo):
    model(model_inp),
    data(data_inp)
    {
    // model = model_inp;
    // data = data_inp;
    k_cons = k_cons_inp;
    c_cons = c_cons_inp;
    
    num_obstacles = obstaclesInfo.rows();

    if (obstaclesInfo.cols() != 4) {
        throw std::invalid_argument("obstaclesInfo has wrong row dimensions!");
    }
    // print model.nv
    // std::cout << "model.nv: " << model.nv << std::endl;
    // do it with model_inp
    // std::cout << "model_inp.nv: " << model_inp.nv << std::endl;

    // before resize
    // std::cout << "Before resize centers " << std::endl;
    obstacleCenters.resize(num_obstacles);
    // std::cout << "Before resize radii " << std::endl;
    obstacleRadii.resize(num_obstacles);
    // std::cout << "After resize " << std::endl;

    for (size_t i = 0; i < num_obstacles; i++) {
        obstacleCenters(i) = obstaclesInfo.block(i, 0, 1, 3).transpose();
        obstacleRadii(i) = obstaclesInfo(i, 3);
    }

    activation_ins = std::make_unique<TanhActivation>(c_cons_inp);
    sphere_ineq_cons = std::make_unique<SphereInequalityConstraint>(model_inp);
    // sphere_ineq_cons = SphereInequalityConstraint::SphereInequalityConstraint(model_inp);
    // activation_ins = TanhActivation::TanhActivation(c_cons);

    // print obstacleCenters, obstacleRadii
    // std::cout << "End of the constructor" << std::endl;
    // std::cout << "obstacleCenters: " << obstacleCenters << " obstacleRadii: " << obstacleRadii << std::endl;
    
}

double ActivatedSphereAvoidanceBarrier::compute_value(const VecX& x, const VecX& xd) {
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
            Vec3 diff = frame_position - data.oMf[frameId-1].translation();
            double distance = diff.norm();
            if ( distance < 1e-6) {
                continue;
            }
        }
        for (int j = 0; j < num_obstacles; j++) {
            curr_g = sphere_ineq_cons->compute_value(obstacleRadii(j), frame_position, obstacleCenters(j));
            curr_S = activation_ins->compute_value(curr_g);
            total_barrier_value += k_cons * pow(curr_g, 2) * curr_S;
        }              
    }

    return total_barrier_value;
}

// VecX
std::pair<ActivatedBarrier::VecX, ActivatedBarrier::VecX> ActivatedSphereAvoidanceBarrier::compute_derivative(const VecX& x, 
                                                                                                              const VecX& xd,
                                                                                                              const VecX& xdd,
                                                                                                              const MatX& D,
                                                                                                              const MatX& D_dot,
                                                                                                              const VecX& C_dot) {
    const VecX& q = x.head(model.nv);
    pino::computeJointJacobians(model, data, q);
    pino::updateFramePlacements(model, data);

    Data::Matrix6x J(6, model.nv); 
    MatX frame_position_jacobian(3, model.nv); 
    VecX total_barrier_derivative = VecX::Zero(x.size());
    VecX curr_barrier_derivative = VecX::Zero(x.size());
    double curr_g = 0;
    double curr_S = 0;
    double dS_dg = 0;
    VecX dg_dx = VecX::Zero(x.size());
    

    for (int i = 1; i < model.joints.size(); i++) {
        auto joint_id = i;
        const Vec3 frame_position = data.oMi[joint_id].translation();

        // Compute FK Jacobian
        J.setZero();
        pino::getJointJacobian(model, data, joint_id, pino::LOCAL_WORLD_ALIGNED, J);
        frame_position_jacobian = J.topRows(3);        
        

        // print frame_position
        // std::cout << "frame_position: " << frame_position.transpose() << std::endl;
                // print number of obstacles
        // std::cout << "num_obstacles: " << num_obstacles << std::endl;
        for (int j = 0; j < num_obstacles; j++) {
            // std::cout << "j: " << j << std::endl;
            curr_g = sphere_ineq_cons->compute_value(obstacleRadii(j), frame_position, obstacleCenters(j));
            // std::cout << "curr_g: " << curr_g << std::endl;
            curr_S = activation_ins->compute_value(curr_g);
            // std::cout << "curr_S: " << curr_S << std::endl;
            
            // value of x
            // std::cout << "x: " << x.transpose() << std::endl;
            dg_dx = sphere_ineq_cons->compute_derivative(frame_position, obstacleCenters(j), frame_position_jacobian);
            // std::cout << "dg_dx: " << dg_dx << std::endl;
            dS_dg = activation_ins->compute_derivative(curr_g);
            // std::cout << "dS_dg: " << dS_dg << std::endl;

            curr_barrier_derivative = k_cons * ( curr_g * ( 2 * dg_dx * curr_S + curr_g * dS_dg * dg_dx ) ); // Remove this when finished debugging
            total_barrier_derivative += k_cons * ( curr_g * ( 2 * dg_dx * curr_S + curr_g * dS_dg * dg_dx ) );

            // print curr_g, curr_S, dg_dx, dS_dg
            // std::cout << "curr_g: " << curr_g << " curr_S: " << curr_S << " dg_dx: " << dg_dx.transpose() << " dS_dg: " << dS_dg << std::endl;
            // print obstacle radius, center, , frame position
            // std::cout << "obstacleRadii(j): " << obstacleRadii(j) << " obstacleCenters(j): " << obstacleCenters(j) << " frame_position: " << frame_position << std::endl;
            // print curr_barrier_derivative, total_barrier_derivative
            // std::cout << "curr_barrier_derivative: " << curr_barrier_derivative.transpose() << std::endl;
            // std::cout <<"curr_barrier_derivative: " << std::fixed << std::setprecision(20) <<  curr_barrier_derivative.transpose() << std::endl;
            // print the eigen vector curr_barrier_derivative with decimals
            // std::cout << "curr_barrier_derivative with decimals: " << curr_barrier_derivative.transpose().format(DecimalFormat) << std::endl;
        }              
    }

    return std::make_pair(VecX::Zero(x.size()), total_barrier_derivative);

}


std::pair<ActivatedBarrier::VecX, ActivatedBarrier::MatX> ActivatedSphereAvoidanceBarrier::compute_hessian(const VecX& x, const VecX& xd) {
    // std::cout << "Start of the sphere barrier function" << std::endl;
    const VecX& q = x.head(model.nv);
    // std::cout << "q: " << q << std::endl;
    pino::computeJointKinematicHessians(model, data, q);
    pino::updateFramePlacements(model, data);
    MatX dFK_dx(6, model.nv); 
    Eigen::Tensor<double, 3> ddFK_ddx(6, model.nv, model.nv);
    Eigen::Tensor<double, 3> joint_position_hessian(3, model.nv, model.nv);
    joint_position_hessian.setZero();
    MatX joint_position_jacobian = MatX::Zero(3, model.nv);
    MatX total_barrier_hessian = MatX::Zero(x.size(), x.size());
    MatX curr_barrier_hessian = MatX::Zero(x.size(), x.size());
    VecX total_barrier_derivative = VecX::Zero(x.size());
    double curr_g = 0;
    double curr_S = 0;
    double dS_dg = 0;
    VecX d__dS_dg__dx = VecX::Zero(x.size());
    VecX dg_dx = VecX::Zero(x.size());
    VecX deriv_term = VecX::Zero(x.size());
    MatX ddg_ddx = MatX::Zero(x.size(), x.size());
    
    // std::cout << "Start of the compute_derivative" << std::endl;
    // print number of frames
    // std::cout << "model.nframes: " << model.nframes << std::endl;

    for (int i = 1; i < model.joints.size(); i++) {
        // std::cout << "i: " << i << std::endl;  
        // std::cout << "Joint " << i << ": " << model.names[i] << std::endl; 
        // auto frameId = model.getFrameId("end_effector_link");
        auto jointId = i;
        const Vec3 joint_position = data.oMi[jointId].translation();

        // Compute FK jacobian and Hessian
        dFK_dx.setZero();
        ddFK_ddx.setZero();
        pino::getJointJacobian(model, data, jointId, pino::LOCAL_WORLD_ALIGNED, dFK_dx);
        joint_position_jacobian = dFK_dx.topRows(3);
        pino::getJointKinematicHessian(model, data, jointId, pino::LOCAL_WORLD_ALIGNED, ddFK_ddx);

        /* get the first 3 rows of the tensor */ 
        // Define the offsets and extents for slicing
        Eigen::array<Eigen::Index, 3> offsets = {0, 0, 0};
        Eigen::array<Eigen::Index, 3> extents = {3, model.nv, model.nv};

        // Slice the tensor to get the first 3 rows (3 x n x n)
        joint_position_hessian = ddFK_ddx.slice(offsets, extents);    

        // print joint_position
        // std::cout << "joint_position: " << joint_position.transpose() << std::endl;
                // print number of obstacles
        // std::cout << "num_obstacles: " << num_obstacles << std::endl;
        for (int j = 0; j < num_obstacles; j++) {
            // std::cout << "j: " << j << std::endl;
            curr_g = sphere_ineq_cons->compute_value(obstacleRadii(j), joint_position, obstacleCenters(j));
            // std::cout << "curr_g: " << curr_g << std::endl;
            curr_S = activation_ins->compute_value(curr_g);
            // std::cout << "curr_S: " << curr_S << std::endl;
            
            // S_i = @(g) 0.5*(1 + tanh(k_step * g));
            // dS_i_dx = @(g,dg_dx) 0.5*k_step*dg_dx*(sech(k_step*g))^2;
            // dS_i_dg = @(g) 0.5*k_step*(sech(k_step*g))^2;
            // d__dS_i_dg__dx = @(g,dg_dx) -k_step^2 * (sech(k_step*g))^2 * tanh(k_step * g) * dg_dx;

            // // value of x
            // std::cout << "x: " << x.transpose() << std::endl;
            // std::cout << "joint_position_jacobian " << std::endl;
            // std::cout << joint_position_jacobian << std::endl;
            // std::cout << "joint_position_hessian: " << std::endl;
            // std::cout << joint_position_hessian << std::endl;

            dg_dx = sphere_ineq_cons->compute_derivative(joint_position, obstacleCenters(j), joint_position_jacobian);
            ddg_ddx = sphere_ineq_cons->compute_hessian(joint_position, obstacleCenters(j), 
                                                         joint_position_jacobian, joint_position_hessian);
            // std::cout << "dg_dx: " << std::endl;
            // std::cout <<  dg_dx << std::endl;
            // std::cout << "ddg_ddx: " << std::endl;
            // std::cout << ddg_ddx << std::endl;
            dS_dg = activation_ins->compute_derivative(curr_g);
            d__dS_dg__dx = activation_ins->compute_hessian(curr_g) * dg_dx;
            // std::cout << "dS_dg: " << dS_dg << std::endl;
            // ddb_i_p1 = @(g,dg_dx) (2 * dg_dx * S_i(g) + g * dS_i_dg(g) * dg_dx) * dg_dx.';
            // ddb_i_p2 = @(g,dg_dx,ddg_ddx) g * 2 * (ddg_ddx * S_i(g) + dg_dx * (dS_i_dg(g) * dg_dx).' );
            // ddb_i_p3 = @(g,dg_dx) g * dS_i_dx(g, dg_dx) * dg_dx.';
            // ddb_i_p4 = @(g,dg_dx,ddg_ddx) g * g * (dg_dx * (d__dS_i_dg__dx(g,dg_dx)).' + dS_i_dg(g)*ddg_ddx);

            deriv_term = 2 * dg_dx * curr_S + curr_g * dS_dg * dg_dx;

            // curr_barrier_derivative = k_cons * ( curr_g * ( 2 * dg_dx * curr_S + curr_g * dS_dg * dg_dx ) ); // Remove this when finished debugging
            // total_barrier_derivative += k_cons * ( curr_g * ( 2 * dg_dx * curr_S + curr_g * dS_dg * dg_dx ) );

            total_barrier_derivative += k_cons * ( curr_g * deriv_term ); // Remove this when finished debugging

            curr_barrier_hessian = k_cons * ( deriv_term * dg_dx.transpose() +
                                                  2 * curr_g * (ddg_ddx * curr_S + dg_dx * (dS_dg * dg_dx).transpose()) + 
                                                  curr_g * dS_dg * dg_dx * dg_dx.transpose() +
                                                  curr_g * curr_g * (dg_dx * d__dS_dg__dx.transpose() +  dS_dg * ddg_ddx) );

            // curr_barrier_hessian = k_cons * ( (2 * dg_dx * curr_S + curr_g * dS_dg * dg_dx) * dg_dx.transpose() +
            //                                       2 * curr_g * (ddg_ddx * curr_S + dg_dx * (dS_dg * dg_dx).transpose()) + 
            //                                       curr_g * dS_dg * dg_dx * dg_dx.transpose() +
            //                                       curr_g * curr_g * (dg_dx * d__dS_dg__dx.transpose() +  dS_dg * ddg_ddx) );
            
            total_barrier_hessian += curr_barrier_hessian;

            // print curr_g, curr_S, dg_dx, dS_dg
            // std::cout << "curr_g: " << curr_g << " curr_S: " << curr_S << " dg_dx: " << dg_dx.transpose() << " dS_dg: " << dS_dg << std::endl;
            // print obstacle radius, center, , frame position
            // std::cout << "obstacleRadii(j): " << obstacleRadii(j) << " obstacleCenters(j): " << obstacleCenters(j).transpose() << " joint_position: " << joint_position.transpose() << std::endl;
            // // print curr_barrier_derivative, total_barrier_derivative
            // std::cout << "curr_barrier_hessian: " << std::endl;
            // std::cout << curr_barrier_hessian << std::endl;
            // std::cout <<"curr_barrier_derivative: " << std::fixed << std::setprecision(20) <<  curr_barrier_derivative.transpose() << std::endl;
            // print the eigen vector curr_barrier_derivative with decimals
            // std::cout << "curr_barrier_derivative with decimals: " << curr_barrier_derivative.transpose().format(DecimalFormat) << std::endl;
        }              
    }

    return std::make_pair(total_barrier_derivative, total_barrier_hessian);
    // return total_barrier_hessian;

}

#endif