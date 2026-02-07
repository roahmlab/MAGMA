#include "TrajectoryTrackingPenalty.h"

TrajectoryTrackingPenalty::TrajectoryTrackingPenalty(
    const Model& model_inp,
    const Eigen::Ref<MatX> q_traj,
    double position_weight)
    : m_q_traj(q_traj), m_position_weight(position_weight), model(model_inp) {}

TrajectoryTrackingPenalty::TrajectoryTrackingPenalty(
    const Model& model_inp,
    const Eigen::Ref<MatX> q_traj,
    const Eigen::Ref<MatX> q_d_traj,
    double position_weight,
    double velocity_weight)
    : m_q_traj(q_traj), m_q_d_traj(q_d_traj), 
      m_position_weight(position_weight), 
      m_velocity_weight(velocity_weight),
      model(model_inp) {}

TrajectoryTrackingPenalty::TrajectoryTrackingPenalty(
    const Model& model_inp,
    const Eigen::Ref<MatX> q_traj,
    const Eigen::Ref<MatX> q_d_traj,
    const Eigen::Ref<MatX> q_dd_traj,
    double position_weight,
    double velocity_weight,
    double acceleration_weight)
    : m_q_traj(q_traj), m_q_d_traj(q_d_traj), m_q_dd_traj(q_dd_traj),
      m_position_weight(position_weight),
      m_velocity_weight(velocity_weight),
      m_acceleration_weight(acceleration_weight),
      model(model_inp) {}

double TrajectoryTrackingPenalty::compute_value(const VecX& x, const VecX& xd, int ii)
{
    if (x.size() != xd.size()) {
        throw std::invalid_argument("xd must have the same number of columns as x.");
    }

    VecX q = x.head(model.nv);
    VecX v = x.tail(model.nv);
    VecX a = xd.tail(model.nv);

    double p = 0;

    if (m_position_weight != 0) {
        VecX curr_q_traj = m_q_traj.row(ii);
        p += m_position_weight * pow((Utils::wrapToPi(q) - Utils::wrapToPi(curr_q_traj)).norm(), 2);
    }
    
    if (m_velocity_weight != 0 ) {
        VecX curr_q_d_traj = m_q_d_traj.row(ii);
        p += m_velocity_weight * pow( (v - curr_q_d_traj ).norm(), 2);
    }
    
    if (m_acceleration_weight != 0){
        VecX curr_q_dd_traj = m_q_dd_traj.row(ii);
        p += m_acceleration_weight * pow( ( a - curr_q_dd_traj).norm(), 2);
    }

    return p;
}

std::pair<Penalty::VecX, Penalty::VecX> TrajectoryTrackingPenalty::compute_derivatives(const VecX& x, 
                                            const VecX& xd,
                                            const VecX& xdd,
                                            const MatX& D,
                                            const MatX& D_dot,
                                            const VecX& C_dot,
                                            int ii)
{   
    // std::cout << "begin" << std::endl;
    // Note: only implemented to track positions q
    // form needed components
    VecX q = x.head(model.nv);
    VecX v = x.tail(model.nv);
    VecX a = xd.tail(model.nv);

    VecX dp_dx = VecX::Zero(x.size());
    VecX d_dt_dp_dxd = VecX::Zero(x.size());

    int N = model.nv; // or model.nv


    if (m_position_weight != 0) {
        // std::cout << "before row index" << std::endl;
        VecX curr_q_traj = m_q_traj.row(ii);

        // dp_dx
        // std::cout << "before head" << std::endl;
        // std::cout << "m_position_weight: " << m_position_weight << std::endl;
        // std::cout << "q: " << q.transpose() << std::endl;
        // std::cout << "curr_q_traj: " << curr_q_traj.transpose() << std::endl;
        // std::cout << "dp_dx: " << dp_dx << std::endl;
        // std::cout << "dp_dx.head(N): " << dp_dx.head(N) << std::endl;
        dp_dx.head(N) += 2 * m_position_weight * (q - curr_q_traj);
        // std::cout << "after head" << std::endl;
        // dt_dp_dxd
    }
    
    // if (m_velocity_weight != 0 ) {
    //     VecX curr_q_d_traj = m_q_d_traj.row(ii);

    //     // dp_dx
    //     // dt_dp_dxd

    // }
    
    // if (m_acceleration_weight != 0){
    //     VecX curr_q_dd_traj = m_q_dd_traj.row(ii);
    // }
    // std::cout << "end" << std::endl;

    return std::make_pair(dp_dx, d_dt_dp_dxd);
}

std::pair<std::pair<Penalty::VecX, Penalty::VecX>, std::tuple<Penalty::MatX, Penalty::MatX, Penalty::MatX>> TrajectoryTrackingPenalty::compute_hessian(const VecX& x, const VecX& xd, int ii)
{   
    // Note: only implemented to track positions q
    int N = model.nv;

    VecX q = x.head(N);
    VecX v = x.tail(N);
    VecX a = xd.tail(N);

    VecX dp_dx = VecX::Zero(x.size());
    VecX d_dt_dp_dxd = VecX::Zero(x.size());
    MatX first_contribution = MatX::Zero(x.size(), x.size());

    first_contribution.block(0, 0, N, N) = 2 * m_position_weight * Eigen::MatrixXd::Identity(N, N);

    if (m_position_weight != 0) {
        VecX curr_q_traj = m_q_traj.row(ii);
        dp_dx.head(N) += 2 * m_position_weight * (q - curr_q_traj);
    }

    return std::make_pair(std::make_pair(dp_dx, d_dt_dp_dxd), std::make_tuple(-first_contribution, MatX::Zero(2 * N, 2 * N), MatX::Zero(2 * N, 2 * N)));
}