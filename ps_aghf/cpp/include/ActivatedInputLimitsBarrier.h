#ifndef ACTIVATED_INPUT_LIMITS_BARRIER_H
#define ACTIVATED_INPUT_LIMITS_BARRIER_H

#include "ActivatedBarrier.h"
#include "Activation.h"
#include "StateInequalityConstraint.h"
#include "TanhActivation.h"
#include "LowerDifferenceInequalityConstraint.h"
#include "UpperDifferenceInequalityConstraint.h"

#include <pinocchio/algorithm/rnea.hpp>
#include <pinocchio/algorithm/rnea-derivatives.hpp>

#include <cmath>
#include <memory>

namespace pino = pinocchio;

class ActivatedInputLimitsBarrier : public ActivatedBarrier {

public:

    using Model = pino::Model;
    using Data = pino::Data;

    ActivatedInputLimitsBarrier() = default;
    
    ActivatedInputLimitsBarrier(const Model& model_inp,
                                const Data& data_inp,
                                const VecX& inputLimits_inp,
                                const double c_cons_inp,
                                const double k_cons_inp);

    ~ActivatedInputLimitsBarrier() = default;

    double compute_value(const VecX& x, const VecX& xd) override;

    std::pair<VecX, VecX> compute_derivative(const VecX& x, 
                                             const VecX& xd,
                                             const VecX& xdd,
                                             const MatX& D,
                                             const MatX& D_dot,
                                             const VecX& C_dot) override;
                                             
    std::pair<VecX, MatX> compute_hessian(const VecX& x, const VecX& xd) override;

    Model model;
    Data data;

    VecX inputLimits;
    double c_cons;
    double k_cons;

private:

    std::unique_ptr<StateInequalityConstraint> ineq_cons_ins;
    std::unique_ptr<Activation> activation_ins;

};

#endif // ACTIVATED_INPUT_LIMITS_BARRIER_H