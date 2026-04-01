#ifndef ACTIVATED_AUGMENTED_LAGRANGIAN_COMPOSITE_H
#define ACTIVATED_AUGMENTED_LAGRANGIAN_COMPOSITE_H

#include "ActivatedPenaltyAugLag.h"
#include "ActivatedAugmentedLagrangianInputPenalty.h"
#include "ActivatedAugmentedLagrangianStateConstraints.h"
#include "ActivatedAugmentedLagrangianSphereAvoidancePenalty.h"
#include "ActivatedAugmentedLagrangianBoxPenalty.h"
#include "ActivatedAugmentedLagrangianDynamicFeasibility.h"
#include <vector>
#include <memory>

class ActivatedAugmentedLagrangianComposite : public ActivatedPenaltyAugLag {
public:
    ActivatedAugmentedLagrangianComposite(const Model& model_inp, const Data& data_inp);

    // Add individual constraint types
    void add_input_constraints(const VecX& u_lower, const VecX& u_upper, double c_cons, double k_cons);
    void add_state_constraints(const VecX& x_lower, const VecX& x_upper, double c_cons, double k_cons);
    void add_obstacle_constraints(const MatX& obstacles_info, double c_cons, double k_cons);
    void add_box_constraints(const std::vector<Vec3>& box_centers,
    const std::vector<Vec3>& box_orientations, 
    const std::vector<Vec3>& box_sizes,
    const std::vector<double>& joint_radii,
    double c_cons, double k_cons  
    );
    void add_dynamic_feasibility_constraints(double k_cons, double scaling);
    void set_dynamics_data_for_feasibility(
        const MatX& dFD_dq, const MatX& dFD_dv, const VecX& FD_0);
    void set_xdd_for_feasibility(const VecX& xdd);
    // Override base methods
    double compute_value_with_multipliers(const VecX& x, const VecX& xd, const VecX& mu) override;
    
    std::pair<VecX, VecX> compute_derivatives_with_multipliers(
        const VecX& x, const VecX& xd, const VecX& xdd, const VecX& mu,
        const MatX& H, const MatX& H_dot, const VecX& C_dot) override;
    
    
    std::pair<VecX,VecX>get_dL_dx_dL_dxd(
        const VecX& x, const VecX& xd, const VecX& mu,
        const MatX& H)  override;
    
    VecX compute_multiplier_rhs(const VecX& x, const VecX& xd, const VecX& mu) override;

    // Utility methods
    int get_total_constraints() const { return total_constraints; }
    void clear_constraints();

private:
    struct ConstraintInfo {
        std::unique_ptr<ActivatedPenaltyAugLag> penalty_object;
        int start_index;  // Starting index in the multiplier vector
        int constraint_count;  // Number of constraints for this type
        std::string type;  // "input", "state", or "obstacles"
    };
    
    std::vector<ConstraintInfo> constraints;
    int total_constraints = 0;
    
    void update_constraint_indices();
};

#endif