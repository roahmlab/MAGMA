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
            // std::cout << "joint: " << i << "obs: " << j << "frame_position: " << frame_position << std::endl;
            // std::cout << "joint: " << i << "obs: " << j << "boxCenters[j]: " << boxCenters[j] << std::endl;
            // std::cout << "joint: " << i << "obs: " << j << "boxR(j): " << boxR(j) << std::endl;
            // std::cout << "joint: " << i << "obs: " << j << "boxSize[j]: " << boxSize[j] << std::endl;
            // std::cout << "joint: " << i << "obs: " << j << "jointsSphereRadius: " << jointsSphereRadius[i] << std::endl;


            curr_g = box_ineq_cons->compute_value(frame_position, 
                                                  boxCenters[j],
                                                  boxR(j),
                                                  boxSize[j],
                                                  jointsSphereRadius[i]);
            curr_S = activation_ins->compute_value(curr_g);
            // std::cout << "curr_g: "<< curr_g << std::endl;
            // std::cout << "curr_S: " << curr_S << std::endl;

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
    std::cout << "NOT IMPLEMENTED, DO NOT USE THE JACOBIAN!" << std::endl;
    
    return std::make_pair(
        std::make_pair(VecX::Zero( x.size() ), 
                        VecX::Zero(x.size())), 
        std::make_tuple(MatX::Zero(2 * model.nv, 2 * model.nv), 
                        MatX::Zero(2 * model.nv, 2 * model.nv), 
                        MatX::Zero(2 * model.nv, 2 * model.nv)));
}