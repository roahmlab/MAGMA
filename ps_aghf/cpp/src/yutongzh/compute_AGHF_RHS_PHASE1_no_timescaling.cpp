#include "PybindWrapper.h"

void AghfPybindWrapper::compute_AGHF_RHS_PHASE1_no_timescaling(const Eigen::Ref<MatX> x,
                                         const Eigen::Ref<MatX> xd,
                                         const Eigen::Ref<MatX> xdd,
                                         const int num_samples,
                                         Eigen::Ref<MatX> AGHF_RHS)
{
  if (x.rows() != num_samples || x.cols() != 2 * model.nv)
  {
    throw std::invalid_argument("x has wrong dimensions!");
  }
  if (xd.rows() != num_samples || xd.cols() != 2 * model.nv)
  {
    throw std::invalid_argument("xd has wrong dimensions!");
  }
  if (xdd.rows() != num_samples || xdd.cols() != 2 * model.nv)
  {
    throw std::invalid_argument("xdd has wrong dimensions!");
  }
  if (AGHF_RHS.rows() != num_samples || AGHF_RHS.cols() != 2 * model.nv)
  {
    throw std::invalid_argument("AGHF_RHS has wrong dimensions!");
  }

  for (size_t i = 0; i < num_samples; i++)
  {
    // get x information at each sample
    xp2 = x.row(i).tail(model.nv);
    xdp1 = xd.row(i).head(model.nv);
    xdp2 = xd.row(i).tail(model.nv);
    xddp1 = xdd.row(i).head(model.nv);

    // need further discussion, we have this extra k because we are ignoring the G_inv, maybe we need to get rid of this k
    Omega_1.head(model.nv) = 2 * k * (xddp1 - xdp2); 
    Omega_1.tail(model.nv) = VecX::Zero(model.nv);

    Omega_2 = VecX::Zero(2 * model.nv);

    Omega_3.head(model.nv) = VecX::Zero(model.nv);
    // here is a bug, the sign is wro
    Omega_3.tail(model.nv) = 2 * k * (xdp1 - xp2);

    Omega_4 = VecX::Zero(2 * model.nv);

    // compute penalties
    d_penalty_dx = VecX::Zero(2 * model.nv);
    for (size_t bid = 0; bid < activated_penalty_vec.size(); bid++)
    {
      d_penalty_dx += activated_penalty_vec[bid]->compute_derivative(x.row(i));
    }

    // compute AGHF_RHS
    AGHF_RHS.row(i) =
        Omega_1 - (Omega_2 - Omega_3 + Omega_4) - d_penalty_dx;
  }
}