#include "ActivatedPenaltyAugLag.h"
#include "ActivatedBoxAvoidancePenalty.h" // Reuse existing box logic
#include "TanhActivation.h"
#include "BoxInequalityConstraint.h"


class ActivatedAugmentedLagrangianBoxPenalty : public ActivatedPenaltyAugLag{
private:
    double k_cons;
    double c_cons;

    VecX k_per_constraint;           // Per-constraint penalties
    VecX g_previous;                 // Previous constraint values for adaptation
    bool first_iteration;
    //std::unique_ptr<ActivatedBoxAvoidancePenalty> box_penalty;
    std::vector<std::unique_ptr<BoxInequalityConstraint>> box_constraints;
    std::unique_ptr<TanhActivation> activation_ins;
    std::unique_ptr<BoxInequalityConstraint> box_ineq_cons; //this is the g, dont get it confused with box_penalty
    int num_obstacles;
    int num_active_frames;
    std::vector<Vec3> boxCenters;
    std::vector<Vec3> boxOrientations;
    std::vector<Vec3> boxSizes;
    std::vector<double> jointRadii;
    std::vector<Mat3> boxR;
    int total_constraints;

    // Adaptation parameters (compile-time constants for speed),omnissiah's blessings
    static constexpr double PENALTY_INCREASE_FACTOR = 2.0;
    static constexpr double PENALTY_DECREASE_FACTOR = 0.8;
    static constexpr double PROGRESS_THRESHOLD = 0.9;  // Must reduce violation by 10%
    static constexpr double FEASIBILITY_TOLERANCE = 1e-6;
    static constexpr double MIN_PENALTY_FACTOR = 0.1;
      // k_per_constraint[i] >= k_cons * MIN_PENALTY_FACTOR

    private:
    inline void update_penalty_parameters(const VecX& current_g) {
        if (first_iteration) {
            g_previous = current_g;
            first_iteration = false;
            return;
        }
        
        // Vectorized adaptation - very fast
        for (int i = 0; i < total_constraints; ++i) {
            const double g_curr = current_g(i);
            const double g_prev = g_previous(i);
            
            // Increase penalty if violation increased or insufficient progress
            if (g_curr > FEASIBILITY_TOLERANCE && 
                std::abs(g_curr) >= PROGRESS_THRESHOLD * std::abs(g_prev)) {
                k_per_constraint(i) *= PENALTY_INCREASE_FACTOR;
            }
            // Decrease penalty if well inside feasible region (optional)
            else if (g_curr < -FEASIBILITY_TOLERANCE) {
                k_per_constraint(i) = std::max(k_per_constraint(i) * PENALTY_DECREASE_FACTOR, 
                                               k_cons * MIN_PENALTY_FACTOR);
            }
        }
        g_previous = current_g;
    }

public:
    using Model = pino::Model;
    using Data = pino::Data;
    using Vec3 = Eigen::Vector3d;
    using VecX = Eigen::VectorXd;
    using MatX = Eigen::MatrixXd;
    using Mat3 = Eigen::Matrix3d;
    ActivatedAugmentedLagrangianBoxPenalty(
        const Model& model_inp, const Data& data_inp,
        const std::vector<Vec3>& box_centers,
        const std::vector<Vec3>& box_orientations,
        const std::vector<Vec3>& box_sizes,
        const std::vector<double>& joint_radii,
        double c_cons, double k_cons);

        double compute_value_with_multipliers(const VecX& x, const VecX& xd, const VecX& mu) override;
    std::pair<VecX, VecX> compute_derivatives_with_multipliers(
        const VecX& x, const VecX& xd, const VecX& xdd, const VecX& mu,
        const MatX& H, const MatX& H_dot, const VecX& C_dot) override;

    std::pair<VecX,VecX>get_dL_dx_dL_dxd(
        const VecX& x, const VecX& xd, const VecX& mu,
        const MatX& H)  override;
    VecX compute_multiplier_rhs(const VecX& x, const VecX& xd, const VecX& mu) override;


};