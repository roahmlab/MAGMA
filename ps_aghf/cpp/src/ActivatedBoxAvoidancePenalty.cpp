#include "ActivatedBoxAvoidancePenalty.h"

ActivatedBoxAvoidancePenalty::ActivatedBoxAvoidancePenalty(const Model& model_inp,
                                  const Data& data_inp,
                                  const double k_cons_inp,
                                  const double c_cons_inp,
                                  const std::vector<Vec3>& boxCenters_input,
                                  const std::vector<Vec3>& boxOrientation_input,
                                  const std::vector<Vec3>& boxSize_input,
                                  const std::vector<double>& jointsSphereRadius_input
                                  ) : model(model_inp),
                                    data(data_inp),
                                    boxCenters(boxCenters_input), 
                                    boxOrientation(boxOrientation_input),
                                    boxSize(boxSize_input),
                                    jointsSphereRadius(jointsSphereRadius_input)
{
	if (boxCenters.size() != boxOrientation.size() || 
		boxCenters.size() != boxSize.size()) {
		throw std::invalid_argument("boxCenters, boxOrientation, and boxSize should have the same size");
	}

    k_cons = k_cons_inp;
    c_cons = c_cons_inp;
    num_obstacles = boxCenters_input.size();
    boxR.resize(num_obstacles);

    for (int obs_id = 0; obs_id < num_obstacles; obs_id++) {
        const Vec3& rpy = boxOrientation[obs_id];
		Mat3 R = (Eigen::AngleAxisd(rpy[2], Vec3::UnitZ()) *
				  Eigen::AngleAxisd(rpy[1], Vec3::UnitY()) *
				  Eigen::AngleAxisd(rpy[0], Vec3::UnitX())).matrix();
        boxR(obs_id) = R;
    }

    activation_ins = std::make_unique<TanhActivation>(c_cons_inp);
    box_ineq_cons = std::make_unique<BoxInequalityConstraint>(model_inp);
}

double ActivatedBoxAvoidancePenalty::compute_value(const VecX& x, const VecX& xd)
{
    const VecX& q = x.head(model.nv);

    pino::forwardKinematics(model, data, q);
    pino::updateFramePlacements(model, data);

    double total_penalty_value = 0;
    double curr_g = 0;
    double curr_S = 0;

    for (int i = 1; i < model.joints.size(); i++)
    {
        auto joint_id = i;
        const Vec3 frame_position = data.oMi[joint_id].translation();
        for (int j = 0; j < num_obstacles; j++)
        {
            // // std::cout << "joint: " << i << "obs: " << j << "frame_position: " << frame_position << std::endl;
            // // std::cout << "joint: " << i << "obs: " << j << "boxCenters[j]: " << boxCenters[j] << std::endl;
            // // std::cout << "joint: " << i << "obs: " << j << "boxR(j): " << boxR(j) << std::endl;
            // // std::cout << "joint: " << i << "obs: " << j << "boxSize[j]: " << boxSize[j] << std::endl;
            // // std::cout << "joint: " << i << "obs: " << j << "jointsSphereRadius: " << jointsSphereRadius[i] << std::endl;


            curr_g = box_ineq_cons->compute_value(frame_position, 
                                                  boxCenters[j],
                                                  boxR(j),
                                                  boxSize[j],
                                                  jointsSphereRadius[i]);
            curr_S = activation_ins->compute_value(curr_g);
            // // std::cout << "curr_g: "<< curr_g << std::endl;
            // // std::cout << "curr_S: " << curr_S << std::endl;

            total_penalty_value += k_cons * pow(curr_g, 2) * curr_S;
        }        
    }

    return total_penalty_value;
}

std::pair<Eigen::VectorXd, Eigen::VectorXd> ActivatedBoxAvoidancePenalty::compute_derivatives(const VecX& x, 
                                            const VecX& xd,
                                            const VecX& xdd,
                                            const MatX& D,
                                            const MatX& D_dot,
                                            const VecX& C_dot)
{
    const VecX& q = x.head(model.nv);
    pino::computeJointJacobians(model, data, q);
    pino::updateFramePlacements(model, data);

    Data::Matrix6x J(6, model.nv);
    MatX dFK_dx = MatX::Zero(3, 2 * model.nv);

    VecX total_dp_dx = VecX::Zero(x.size());
    VecX curr_dp_dx = VecX::Zero(x.size());
    double curr_g = 0;
    double curr_S = 0;
    double dS_dg = 0;
    VecX dg_dx = VecX::Zero(x.size());

    for (int i = 1; i < model.joints.size(); i++)
    {
        auto joint_id = i;
        const Vec3 frame_position = data.oMi[joint_id].translation();

        // Compute FK Jacobian
        J.setZero();
        pino::getJointJacobian(model, data, joint_id, pino::LOCAL_WORLD_ALIGNED, J);
        // frame_position_jacobian = J.topRows(3);
        dFK_dx.leftCols(model.nv) = J.topRows(3); // the right columns are never modified
        for (int j = 0; j < num_obstacles; j++)
        {
            curr_g = box_ineq_cons->compute_value(frame_position, 
                                                    boxCenters[j],
                                                    boxR(j),
                                                    boxSize[j],
                                                    jointsSphereRadius[i]);
            curr_S = activation_ins->compute_value(curr_g);
            dg_dx = box_ineq_cons->compute_derivative(frame_position, 
                                                    boxCenters[j],
                                                    boxR(j),
                                                    boxSize[j],
                                                    dFK_dx);
            dS_dg = activation_ins->compute_derivative(curr_g);
            // curr_dp_dx =
            //     k_cons *
            //     (curr_g *
            //     (2 * dg_dx * curr_S +
            //         curr_g * dS_dg * dg_dx));  // Remove this when finished debugging
            total_dp_dx +=
                k_cons * (curr_g * (2 * dg_dx * curr_S + curr_g * dS_dg * dg_dx));            
        }
    }
    return std::make_pair(total_dp_dx, VecX::Zero(x.size()));
}

std::pair<
std::pair<ActivatedPenalty::VecX, ActivatedPenalty::VecX>, 
std::tuple<ActivatedPenalty::MatX, ActivatedPenalty::MatX, ActivatedPenalty::MatX> > 
    ActivatedBoxAvoidancePenalty::compute_hessian(
        const VecX& x, 
        const VecX& xd, 
        const VecX& xdd, 
        const MatX& H,
        const MatX& H_dot,
        const VecX& C_dot,
        const Eigen::Tensor<double, 3>& dHdot_dq,
        const Eigen::Tensor<double, 3>& dH_dq,
        const MatX& dCdot_dxp1,
        const MatX& dCdot_dxp2,
        const Eigen::Tensor<double, 3>& ddID_ddq_ins,
        const Eigen::Tensor<double, 3>& ddID_ddv_ins,
        const Eigen::Tensor<double, 3>& ddID_dqdv_ins,
        const Eigen::Tensor<double, 3>& ddID_dadq_ins,
        const MatX& dC_dq, const MatX& dC_dv)
{   
    /*
    This actually computes the dp_dx, dt_dp_dxdot and the hessian components
    */
    const VecX& q = x.head(model.nv);
    pino::computeJointKinematicHessians(model, data, q);
    pino::updateFramePlacements(model, data);
    // MatX dFK_dq(6, model.nv);
    Data::Matrix6x J(6, model.nv);
    MatX dFK_dx = MatX::Zero(3, 2 * model.nv);
    Eigen::Tensor<double, 3> ddFK_ddq(6, model.nv, model.nv);
    Eigen::Tensor<double, 3> joint_position_hessian(3, model.nv, model.nv);
    joint_position_hessian.setZero();
    MatX joint_position_jacobian = MatX::Zero(3, model.nv);
    MatX total_penalty_hessian = MatX::Zero(x.size(), x.size());
    MatX curr_penalty_hessian = MatX::Zero(x.size(), x.size());
    VecX total_penalty_derivative = VecX::Zero(x.size());
    double curr_g = 0;
    double curr_S = 0;
    double dS_dg = 0;
    VecX d__dS_dg__dx = VecX::Zero(x.size());
    VecX dg_dx = VecX::Zero(x.size());
    VecX deriv_term = VecX::Zero(x.size());
    MatX ddg_ddx = MatX::Zero(x.size(), x.size());
    Eigen::Array<MatX, 3, 1> ppoint_pz_pz;
    // Eigen::Tensor<double, 2> ppoint_pz_pz_tensor_temp;

    for (int i = 1; i < model.joints.size(); i++)
    {
        auto jointId = i;
        const Vec3 joint_position = data.oMi[jointId].translation();

        // Compute FK jacobian and Hessian
        // dFK_dq.setZero();
        ddFK_ddq.setZero();

        J.setZero();
        pino::getJointJacobian(
            model, data, jointId, pino::LOCAL_WORLD_ALIGNED, J);
        // joint_position_jacobian = dFK_dq.topRows(3);
        dFK_dx.leftCols(model.nv) = J.topRows(3); // the right columns are never modified

        pino::getJointKinematicHessian(
            model, data, jointId, pino::LOCAL_WORLD_ALIGNED, ddFK_ddq);

        /* get the first 3 rows of the tensor */
        // Define the offsets and extents for slicing
        Eigen::array<Eigen::Index, 3> offsets = {0, 0, 0};
        Eigen::array<Eigen::Index, 3> extents = {3, model.nv, model.nv};

        // Slice the tensor to get the first 3 rows (3 x n x n)
        joint_position_hessian = ddFK_ddq.slice(offsets, extents);

        for (int idx = 0; idx < 3; ++idx) {
            ppoint_pz_pz(idx) = MatX::Zero(2 * model.nv, 2 * model.nv); 

            Eigen::Tensor<double, 2> hessian_slice_tensor = joint_position_hessian.chip<0>(idx);

            // MatX hessian_slice = Eigen::Map<Eigen::MatrixXd>(hessian_slice_tensor.data(), model.nv, model.nv);
            MatX hessian_slice = Eigen::Map<Eigen::MatrixXd>(
                hessian_slice_tensor.data(),
                hessian_slice_tensor.dimension(0),
                hessian_slice_tensor.dimension(1));

            ppoint_pz_pz(idx).block(0, 0, model.nv, model.nv) = hessian_slice;

        }

        for (int j = 0; j < num_obstacles; j++)
        {
            curr_g = box_ineq_cons->compute_value(joint_position,
                                                  boxCenters[j],
                                                  boxR(j),
                                                  boxSize[j],
                                                  jointsSphereRadius[i]);

            // Print all the arguments of compute_derivative hessian for debugging purposes
            // std::cout << "joint_position: " << joint_position << std::endl;
            // std::cout << "boxCenters[j]: " << boxCenters[j] << std::endl;
            // std::cout << "boxR(j): " << boxR(j) << std::endl;
            // std::cout << "boxSize[j]: " << boxSize[j] << std::endl;
            // std::cout << "dFK_dx: " << dFK_dx << std::endl;
            // std::cout << "ppoint_pz_pz contents:" << std::endl;
            // for (int i = 0; i < 3; ++i) {
                // std::cout << "Matrix " << i << ":\n" << ppoint_pz_pz(i) << std::endl;
            // }


            std::pair<VecX, MatX> derivative_hessian = box_ineq_cons->compute_derivative_hessian(
                joint_position,
                boxCenters[j],
                boxR(j),
                boxSize[j],
                dFK_dx,
                ppoint_pz_pz);

            // std::cout << "After compute derivative hessian" << std::endl;

            dg_dx = derivative_hessian.first;
            ddg_ddx = derivative_hessian.second;
            dS_dg = activation_ins->compute_derivative(curr_g);
            d__dS_dg__dx = activation_ins->compute_hessian(curr_g) * dg_dx;
            deriv_term = 2 * dg_dx * curr_S + curr_g * dS_dg * dg_dx;

            total_penalty_derivative +=
                k_cons *
                (curr_g * deriv_term);

            curr_penalty_hessian =
                k_cons *
                (deriv_term * dg_dx.transpose() +
                2 * curr_g *
                    (ddg_ddx * curr_S + dg_dx * (dS_dg * dg_dx).transpose()) +
                curr_g * dS_dg * dg_dx * dg_dx.transpose() +
                curr_g * curr_g *
                    (dg_dx * d__dS_dg__dx.transpose() + dS_dg * ddg_ddx));

            total_penalty_hessian += curr_penalty_hessian;

        }
    }

    return std::make_pair(
        std::make_pair(total_penalty_derivative, VecX::Zero(x.size())), 
        std::make_tuple(MatX::Zero(2 * model.nv, 2 * model.nv) - total_penalty_hessian, 
                        MatX::Zero(2 * model.nv, 2 * model.nv), 
                        MatX::Zero(2 * model.nv, 2 * model.nv)));    
    // return std::make_pair(
    //     std::make_pair(VecX::Zero( x.size() ), 
    //                     VecX::Zero(x.size())), 
    //     std::make_tuple(MatX::Zero(2 * model.nv, 2 * model.nv), 
    //                     MatX::Zero(2 * model.nv, 2 * model.nv), 
    //                     MatX::Zero(2 * model.nv, 2 * model.nv)));
}