#ifndef TRAJECTORY_TRACKING_PENALTY
#define TRAJECTORY_TRACKING_PENALTY

#include <Eigen/Dense>
#include <cmath>
#include <memory>
#include "pinocchio/parsers/urdf.hpp"
 
#include "pinocchio/algorithm/joint-configuration.hpp"
#include "pinocchio/algorithm/model.hpp"

#include "Penalty.h"
#include "Utils.h"

namespace pino = pinocchio;


class TrajectoryTrackingPenalty : public Penalty
{
private:
    double m_position_weight = 0;
    double m_velocity_weight = 0;
    double m_acceleration_weight = 0;

public:
    using Model = pino::Model;

    Model model;
    MatX m_q_traj;     // Stores a copy of the trajectory
    MatX m_q_d_traj;   // Stores a copy of the velocity trajectory
    MatX m_q_dd_traj;  // Stores a copy of the acceleration trajectory

    TrajectoryTrackingPenalty() = default;

    TrajectoryTrackingPenalty(
        const Model& model_inp,
        const Eigen::Ref<MatX> q_traj,
        double position_weight);
    
    TrajectoryTrackingPenalty(const Model& model_inp, const Eigen::Ref<MatX> q_traj,
                              const Eigen::Ref<MatX> q_d_traj,
                              double position_weight,
                              double velocity_weight);

    TrajectoryTrackingPenalty(const Model& model_inp, const Eigen::Ref<MatX> q_traj,
                              const Eigen::Ref<MatX> q_d,
                              const Eigen::Ref<MatX> q_dd_traj,
                              double position_weight,
                              double velocity_weight,
                              double acceleration_weight);

    // TrajectoryTrackingPenalty(double position_weight);
    
    // TrajectoryTrackingPenalty(double position_weight,
    //                           double velocity_weight);

    // TrajectoryTrackingPenalty(double position_weight,
    //                           double velocity_weight,
    //                           double acceleration_weight);

    double compute_value(const VecX& x, const VecX& xd, int ii) override;

    std::pair<VecX, VecX> compute_derivatives(const VecX& x, 
                                              const VecX& xd,
                                              const VecX& xdd,
                                              const MatX& D,
                                              const MatX& D_dot,
                                              const VecX& C_dot,
                                              int ii) override;
                                            
    std::pair<std::pair<Penalty::VecX, Penalty::VecX>, std::tuple<Penalty::MatX, Penalty::MatX, Penalty::MatX>> compute_hessian(const VecX& x, const VecX& xd, int ii) override;

};

#endif // TRAJECTORY_TRACKING_PENALTY