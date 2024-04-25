#ifndef PYBIND_WRAPPER_CPP
#define PYBIND_WRAPPER_CPP

#include "PybindWrapper.h"

AghfPybindWrapper::AghfPybindWrapper(double k_val, int N_val) 
{
    k = k_val;
    N = N_val;
}

AghfPybindWrapper::AghfPybindWrapper(const std::string& urdf_filename,
                                     double k_val,
                                     const Eigen::Ref<VecX> j_type_val) 
{
    // Initialization
    k = k_val;
    j_type = j_type_val;
    
    pino::urdf::buildModel(urdf_filename, model);

    std::cout << "model.nq: " << model.nq << " model.nv: " << model.nv << std::endl;

    data = pino::Data(model);

    // define gravity explicitly
    model.gravity.linear()(2) = -9.81;

    // Define a Roy Featherstone model to compute D_dot
    Xtree.resize(model.nv);
    I.resize(model.nv);
    Xup.resize(model.nv);
    dXupdt.resize(model.nv);
    S.resize(model.nv);
    IC.resize(model.nv);
    dICdt.resize(model.nv);
    for (size_t i = 0; i < model.nv; i++) {
        int pid = i + 1;
        Xtree(i).setZero();
        Xtree(i).topLeftCorner<3,3>() = model.jointPlacements[pid].rotation().transpose();
        Xtree(i).bottomRightCorner<3,3>() = model.jointPlacements[pid].rotation().transpose();
        Xtree(i).bottomLeftCorner<3,3>() = -model.jointPlacements[pid].rotation().transpose() * skew(model.jointPlacements[pid].translation());

        I(i).setZero();
        Eigen::Matrix3d C = skew(model.inertias[pid].lever());
        I(i).topLeftCorner<3,3>() = model.inertias[pid].inertia().matrix() + model.inertias[pid].mass() * C * C.transpose();
        I(i).topRightCorner<3,3>() = model.inertias[pid].mass() * C;
        I(i).bottomLeftCorner<3,3>() = model.inertias[pid].mass() * C.transpose();
        I(i).bottomRightCorner<3,3>() = model.inertias[pid].mass() * Eigen::Matrix3d::Identity();
    }

    // Preallocate memory for the intermediate variables
    zero_vec = VecX::Zero(model.nv);

    // Allocate joint configuration as well as joint velocity and torque
    q = VecX::Zero(model.nv);;
    v = VecX::Zero(model.nv);
    xdp1 = VecX::Zero(model.nv);
    xdp2 = VecX::Zero(model.nv);
    xddp1 = VecX::Zero(model.nv);
    xddp2 = VecX::Zero(model.nv);

    k_diag = MatX::Identity(model.nv, model.nv)*k;
    k_inv_diag = MatX::Identity(model.nv, model.nv)/k;

    FD_bot = VecX::Zero(model.nv);
    dFD_dq = MatX::Zero(model.nv, model.nv);
    dFD_dqd = MatX::Zero(model.nv, model.nv);

    D = MatX::Zero(model.nv, model.nv);
    D_dot = MatX::Zero(model.nv, model.nv);
    D_inv = MatX::Zero(model.nv, model.nv);

    dCbar_dq = MatX::Zero(model.nv, model.nv);
    C_bar = VecX::Zero(model.nv);
    Cbar_dot = VecX::Zero(model.nv);
    dCbar_dv = MatX::Zero(model.nv, model.nv);

    rnea_partial_dq = MatX::Zero(model.nv, model.nv);
    rnea_partial_dv = MatX::Zero(model.nv, model.nv);
    rnea_partial_da = MatX::Zero(model.nv, model.nv);

    // N_p2p3p4 = VecX::Zero(2*model.nv);

    G = MatX::Zero(2*model.nv, 2*model.nv);
    G.topLeftCorner(model.nv, model.nv) = k_diag;
    G_inv = MatX::Zero(2*model.nv, 2*model.nv);
    G_inv.topLeftCorner(model.nv, model.nv) = k_inv_diag;
    G_inv_dL_dx = VecX::Zero(2*model.nv);
    G_inv_dL_dxd = VecX::Zero(2*model.nv);
    G_inv_d_dt_dL_dxd = VecX::Zero(2*model.nv);
    G_inv_dLprime_dx = VecX::Zero(2*model.nv);
    G_inv_d_dt_dLprime_dxd = VecX::Zero(2*model.nv);

    barriers_vec.clear();
    activated_barriers_vec.clear(); // for the new formulation of the constraints
}

AghfPybindWrapper::AghfPybindWrapper(const std::string& urdf_filename, 
                      double k_val, 
                      const Eigen::Ref<VecX> j_type_val,
                      double k_cons_val)
{
    // This and the other constructor(the one above) are almost the same.
    // THink of a way to not repeat code.

    // Initialization
    k_cons = k_cons_val;
    // AghfPybindWrapper(urdf_filename, k_val, j_type_val);
    // Initialization
    k = k_val;
    j_type = j_type_val;
    
    pino::urdf::buildModel(urdf_filename, model);

    // std::cout << "model.nq: " << model.nq << " model.nv: " << model.nv << std::endl;
    
    data = pino::Data(model);

    // define gravity explicitly
    model.gravity.linear()(2) = -9.81;

    // Define a Roy Featherstone model to compute D_dot
    Xtree.resize(model.nv);
    I.resize(model.nv);
    Xup.resize(model.nv);
    dXupdt.resize(model.nv);
    S.resize(model.nv);
    IC.resize(model.nv);
    dICdt.resize(model.nv);
    for (size_t i = 0; i < model.nv; i++) {
        int pid = i + 1;
        Xtree(i).setZero();
        Xtree(i).topLeftCorner<3,3>() = model.jointPlacements[pid].rotation().transpose();
        Xtree(i).bottomRightCorner<3,3>() = model.jointPlacements[pid].rotation().transpose();
        Xtree(i).bottomLeftCorner<3,3>() = -model.jointPlacements[pid].rotation().transpose() * skew(model.jointPlacements[pid].translation());

        I(i).setZero();
        Eigen::Matrix3d C = skew(model.inertias[pid].lever());
        I(i).topLeftCorner<3,3>() = model.inertias[pid].inertia().matrix() + model.inertias[pid].mass() * C * C.transpose();
        I(i).topRightCorner<3,3>() = model.inertias[pid].mass() * C;
        I(i).bottomLeftCorner<3,3>() = model.inertias[pid].mass() * C.transpose();
        I(i).bottomRightCorner<3,3>() = model.inertias[pid].mass() * Eigen::Matrix3d::Identity();
    }

    // Preallocate memory for the intermediate variables
    zero_vec = VecX::Zero(model.nv);

    // Allocate joint configuration as well as joint velocity and torque
    q = VecX::Zero(model.nv);;
    v = VecX::Zero(model.nv);
    xdp1 = VecX::Zero(model.nv);
    xdp2 = VecX::Zero(model.nv);
    xddp1 = VecX::Zero(model.nv);
    xddp2 = VecX::Zero(model.nv);

    k_diag = MatX::Identity(model.nv, model.nv)*k;
    k_inv_diag = MatX::Identity(model.nv, model.nv)/k;

    FD_bot = VecX::Zero(model.nv);
    dFD_dq = MatX::Zero(model.nv, model.nv);
    dFD_dqd = MatX::Zero(model.nv, model.nv);

    D = MatX::Zero(model.nv, model.nv);
    D_dot = MatX::Zero(model.nv, model.nv);
    D_inv = MatX::Zero(model.nv, model.nv);

    dCbar_dq = MatX::Zero(model.nv, model.nv);
    C_bar = VecX::Zero(model.nv);
    Cbar_dot = VecX::Zero(model.nv);
    dCbar_dv = MatX::Zero(model.nv, model.nv);

    rnea_partial_dq = MatX::Zero(model.nv, model.nv);
    rnea_partial_dv = MatX::Zero(model.nv, model.nv);
    rnea_partial_da = MatX::Zero(model.nv, model.nv);

    // N_p2p3p4 = VecX::Zero(2*model.nv);

    G = MatX::Zero(2*model.nv, 2*model.nv);
    G.topLeftCorner(model.nv, model.nv) = k_diag;
    G_inv = MatX::Zero(2*model.nv, 2*model.nv);
    G_inv.topLeftCorner(model.nv, model.nv) = k_inv_diag;
    G_inv_dL_dx = VecX::Zero(2*model.nv);
    G_inv_dL_dxd = VecX::Zero(2*model.nv);
    G_inv_d_dt_dL_dxd = VecX::Zero(2*model.nv);
    G_inv_dLprime_dx = VecX::Zero(2*model.nv);
    G_inv_d_dt_dLprime_dxd = VecX::Zero(2*model.nv);

    barriers_vec.clear();
    activated_barriers_vec.clear(); // for the new formulation of the constraints
}

void AghfPybindWrapper::set_activated_obstacles(const py::array_t<double> obstaclesInfo_inp,
                                                const double c_cons_inp,
                                                const double k_cons_inp) {
    py::buffer_info info = obstaclesInfo_inp.request();

    if (info.ndim != 2) {
        throw std::invalid_argument("obstaclesInfo has wrong row dimensions!");
    }

    if (info.shape[1] != 4) {
        throw std::invalid_argument("obstaclesInfo has wrong column dimensions!");
    }

    MatX obstaclesInfo = MatX::Map((double*)info.ptr, info.shape[0], info.shape[1]);

    activated_barriers_vec.push_back(std::make_unique<ActivatedSphereAvoidanceBarrier>(model,
                                                                             data,
                                                                             k_cons_inp,
                                                                             c_cons_inp, 
                                                                             obstaclesInfo));
}

void AghfPybindWrapper::set_obstacles(const py::array_t<double> obstaclesInfo_inp,
                                      const double tau) {
    py::buffer_info info = obstaclesInfo_inp.request();

    if (info.ndim != 2) {
        throw std::invalid_argument("obstaclesInfo has wrong row dimensions!");
    }

    if (info.shape[1] != 4) {
        throw std::invalid_argument("obstaclesInfo has wrong column dimensions!");
    }

    if (tau <= 0) {
        throw std::invalid_argument("tau must be positive!");
    }

    MatX obstaclesInfo = MatX::Map((double*)info.ptr, info.shape[0], info.shape[1]);

    barriers_vec.push_back(std::make_unique<SphereObstacleAvoidanceBarrier>(model, 
                                                                            data, 
                                                                            tau, 
                                                                            obstaclesInfo));
}

void AghfPybindWrapper::set_state_limits(const Eigen::Ref<VecX> stateLimitsLower_inp,
                                         const Eigen::Ref<VecX> stateLimitsUpper_inp,
                                         const double tau) {
    if (stateLimitsLower_inp.size() != model.nq + model.nv || 
        stateLimitsUpper_inp.size() != model.nq + model.nv) {
        throw std::invalid_argument("lower state limits or upper state limits has wrong dimensions!");
    }

    if (tau <= 0) {
        throw std::invalid_argument("tau must be positive!");
    }

    barriers_vec.push_back(std::make_unique<StateLimitsBarrier>(stateLimitsLower_inp, 
                                                                stateLimitsUpper_inp, 
                                                                tau));
}

void AghfPybindWrapper::set_activated_state_limits(const Eigen::Ref<VecX> stateLimitsLower_inp,
                                                   const Eigen::Ref<VecX> stateLimitsUpper_inp,
                                                   const double c_cons_inp,
                                                   const double k_cons_inp) {
    if (stateLimitsLower_inp.size() != model.nq + model.nv || 
        stateLimitsUpper_inp.size() != model.nq + model.nv) {
        // std::cout << "size lower limit: " << stateLimitsLower_inp.size() << " size upper inp: " << stateLimitsUpper_inp.size() << std::endl;
        // std::cout << "model.nq: " << model.nq << " model.nv: " << model.nv << std::endl;
        throw std::invalid_argument("lower state limits or upper state limits has wrong dimensions!");
    }

    if (c_cons_inp <= 0) {
        throw std::invalid_argument("c_cons_inp must be positive!");
    }

    if (k_cons_inp <= 0) {
        throw std::invalid_argument("k_cons_inp must be positive!");
    }

    // print state limits, c_cons_inp and k_cons_inp
    // std::cout << "stateLimitsLower_inp: " << stateLimitsLower_inp.transpose() << std::endl;
    // std::cout << "stateLimitsUpper_inp: " << stateLimitsUpper_inp.transpose() << std::endl;
    // std::cout << "c_cons_inp: " << c_cons_inp << std::endl;
    // std::cout << "k_cons_inp: " << k_cons_inp << std::endl;



    // lower limit on the state
    activated_barriers_vec.push_back(std::make_unique<ActivatedStateLimitsBarrier>(stateLimitsLower_inp,
                                                                         c_cons_inp,
                                                                         k_cons_inp));

    // upper limit on the state
    activated_barriers_vec.push_back(std::make_unique<ActivatedStateLimitsBarrier>(stateLimitsUpper_inp,
                                                                         c_cons_inp,
                                                                         k_cons_inp));                                                       
}

void AghfPybindWrapper::update_D_D_dot(const Eigen::Ref<VecX> q,
                                       const Eigen::Ref<VecX> v)
{
    Matrix6 XJ, dXJdq;
    for (size_t j = 0; j < model.nv; j++) {
        jcalc(XJ, dXJdq, S(j), j_type(j), q(j), v(j));
        Xup(j) = XJ * Xtree(j);
        dXupdt(j) = dXJdq * Xtree(j);
    }

    IC = I;
    for (size_t j = 0; j < model.nv; j++) {
        dICdt(j).setZero();
    }

    for (int j = model.nv - 1; j >= 0; j--) {
        if (model.parents[j] >= 0 && model.parents[j] != j) {
            IC(model.parents[j]) += Xup(j).transpose() * IC(j) * Xup(j);
            dICdt(model.parents[j]) += Xup(j).transpose() * IC(j) * dXupdt(j) + 
                                       Xup(j).transpose() * dICdt(j) * Xup(j) + 
                                       dXupdt(j).transpose() * IC(j) * Xup(j);
        }
    }

    for (size_t j = 0; j < model.nv; j++) {
        Vector6 fh = IC(j) * S(j);
        Vector6 dfhdt = dICdt(j) * S(j);

        D(j, j) = S(j).transpose() * fh;
        D_dot(j, j) = S(j).transpose() * dfhdt;

        size_t k = j;
        while (model.parents[k] >= 0 && model.parents[k] != k) {
            dfhdt = dXupdt(k).transpose() * fh + Xup(k).transpose() * dfhdt;
            fh = Xup(k).transpose() * fh;
            k = model.parents[k];
            D(j, k) = S(j).transpose() * fh;
            D(k, j) = D(j, k);
            D_dot(j, k) = S(j).transpose() * dfhdt;
            D_dot(k, j) = D_dot(j, k);
        }
    }
}

// void AghfPybindWrapper::update_L_barr(const Eigen::Ref<MatX> x, 
//                                  const Eigen::Ref<MatX> xd, 
//                                  const Eigen::Ref<MatX> xdd, 
//                                  const int num_samples,
//                                  Eigen::Ref<VecX> L_barr)
// {
//     if (x.rows() != num_samples || x.cols() != 2*model.nv) {
//         throw std::invalid_argument("x has wrong dimensions!");
//     }
//     if (xd.rows() != num_samples || xd.cols() != 2*model.nv) {
//         throw std::invalid_argument("xd has wrong dimensions!");
//     }
//     if (xdd.rows() != num_samples || xdd.cols() != 2*model.nv) {
//         throw std::invalid_argument("xdd has wrong dimensions!");
//     }
//     if (L_barr.rows() != num_samples) {
//         throw std::invalid_argument("L_barr has wrong dimensions!");
//     }

//     for (size_t i = 0; i < num_samples; i++) {
//         // get x information at each sample
//         q = x.row(i).head(model.nv);
//         v = x.row(i).tail(model.nv);
//         xdp1 = xd.row(i).head(model.nv);
//         xdp2 = xd.row(i).tail(model.nv);
//         xddp1 = xdd.row(i).head(model.nv);
//         xddp2 = xdd.row(i).tail(model.nv);

//         // compute inertia matrix related terms (D and D_dot)
//         update_D_D_dot(q, xdp1);

//         // compute generalized forces related terms (Coriolis, centrifugal, gravity)
//         pino::computeABADerivatives(model, data, q, v, zero_vec, 
//                                     dFD_dq, dFD_dqd, D_inv);
//         nonLinearEffects(model, data, q, v);
//         C_bar = data.nle;

//         // compute drift related terms
//         FD_bot = data.ddq;
//         VecX FD(2 * model.nv);
//         FD << v, FD_bot;

//         // compute G related terms
//         MatX DTD = D.transpose() * D;
//         MatX DinvTDinv = D_inv.transpose() * D_inv;
//         G.bottomRightCorner(model.nv, model.nv) = DTD;
//         G_inv.bottomRightCorner(model.nv, model.nv) = DinvTDinv;        

//         // compute L related terms
//         VecX drift = xd.row(i).transpose() - FD;
        
//         // compute barriers
//         double barrier_value = 1;
//         VecX d_barrier_dx = VecX::Zero(2 * model.nv);
//         for (size_t bid = 0; bid < barriers_vec.size(); bid++) {
//             barrier_value += barriers_vec[bid]->compute_value(x.row(i));
//         }

//         // Compute L
//         L_barr[i] = barrier_value * ( drift.transpose() * G * drift );
//     }
// }

void AghfPybindWrapper::update_NMT_aug(const Eigen::Ref<MatX> x, 
                        const Eigen::Ref<MatX> xd, 
                        const Eigen::Ref<MatX> xdd, 
                        const int num_samples,
                        Eigen::Ref<MatX> NMT)
{
    // Corresponds to the formulation where the lagrangian is augmented by summing
    // a term that corresponds to the barrier function.
    if (x.rows() != num_samples || x.cols() != 2*model.nv) {
        throw std::invalid_argument("x has wrong dimensions!");
    }
    if (xd.rows() != num_samples || xd.cols() != 2*model.nv) {
        throw std::invalid_argument("xd has wrong dimensions!");
    }
    if (xdd.rows() != num_samples || xdd.cols() != 2*model.nv) {
        throw std::invalid_argument("xdd has wrong dimensions!");
    }
    if (NMT.rows() != num_samples || NMT.cols() != 2*model.nv) {
        throw std::invalid_argument("NMT has wrong dimensions!");
    }

    // auto start = std::chrono::high_resolution_clock::now();

    for (size_t i = 0; i < num_samples; i++) {   
        // get x information at each sample
        q = x.row(i).head(model.nv);
        v = x.row(i).tail(model.nv);
        xdp1 = xd.row(i).head(model.nv);
        xdp2 = xd.row(i).tail(model.nv);
        xddp1 = xdd.row(i).head(model.nv);
        xddp2 = xdd.row(i).tail(model.nv);
        
        // compute inertia matrix related terms (D and D_dot)
        update_D_D_dot(q, xdp1);

        // compute generalized forces related terms (Coriolis, centrifugal, gravity)
        pino::computeABADerivatives(model, data, q, v, zero_vec, 
                                    dFD_dq, dFD_dqd, D_inv);
        nonLinearEffects(model, data, q, v);
        C_bar = data.nle;

        // compute drift related terms
        FD_bot = data.ddq;
        VecX FD(2 * model.nv);
        FD << v, FD_bot;
        
        // compute derivatives of generalized forces related terms
        pino::computeRNEADerivatives(model, data, q, v, zero_vec, 
                                     dCbar_dq, dCbar_dv, rnea_partial_da); 
        Cbar_dot = dCbar_dq*xdp1 + dCbar_dv*xdp2;
        
        // compute G related terms
        MatX DTD = D.transpose() * D;
        MatX DinvTDinv = D_inv.transpose() * D_inv;
        G.bottomRightCorner(model.nv, model.nv) = DTD;
        G_inv.bottomRightCorner(model.nv, model.nv) = DinvTDinv;

        // compute p
        VecX p2_top = -k_inv_diag * dFD_dq.transpose() * D * C_bar;
        VecX p3_top = p2_top;
        VecX p4_top = -2 * k_inv_diag * dFD_dq.transpose() * DTD * xdp2;

        VecX p2_bot = -DinvTDinv * dFD_dqd.transpose() * D * C_bar;
        VecX p3_bot = p2_bot;
        VecX p4_bot = -2 * DinvTDinv * dFD_dqd.transpose() * DTD * xdp2;

        // compute dg
        model.gravity.setZero(); // temporarily set gravity to zero
        pino::computeRNEADerivatives(model, data, q, zero_vec, xdp2 - FD_bot, 
                                     rnea_partial_dq, rnea_partial_dv, rnea_partial_da);
        // rnea_partial_dq now stores d D*(xdp2 - FD_bot) dq
        VecX dg_top = 2 * rnea_partial_dq.transpose() * (D * (xdp2 - FD_bot));
        model.gravity.linear()(2) = -9.81; // set the gravity back to normal

        // compute MT
        VecX M_top = VecX::Zero(model.nv);
        VecX M_bot = k * 2 * DinvTDinv * (xdp1 - v);
        VecX T_top = -k_inv_diag * dg_top;
        VecX T_bot = VecX::Zero(model.nv);

        // compute L related terms
        VecX drift = xd.row(i).transpose() - FD;

        double L = drift.transpose() * G * drift;

        G_inv_dL_dx.head(model.nv) = (p2_top + p3_top + p4_top) - M_top - T_top;
        G_inv_dL_dx.tail(model.nv) = (p2_bot + p3_bot + p4_bot) - M_bot - T_bot;

        G_inv_dL_dxd = 2 * drift;

        G_inv_d_dt_dL_dxd.head(model.nv) = 2 * (xddp1 - xdp2);
        G_inv_d_dt_dL_dxd.tail(model.nv) = 2 * DinvTDinv *
                                           (D_dot * D * xdp2 + 
                                            D_dot * C_bar + 
                                            D.transpose() * D_dot * xdp2 + 
                                            DTD * xddp2 + 
                                            D.transpose() * Cbar_dot);

        // compute barriers
        // double barrier_value = 1;
        VecX d_barrier_dx = VecX::Zero(2 * model.nv);
        for (size_t bid = 0; bid < activated_barriers_vec.size(); bid++) {
            d_barrier_dx += activated_barriers_vec[bid]->compute_derivative(x.row(i));
            // std::cout << "bid: " << bid << " value: " << d_barrier_dx.transpose() << std::endl;
            // std::cout << std::fixed << std::setprecision(20) <<  d_barrier_dx.transpose() << std::endl;
        }
        // double d_barrier_dt = xd.row(i) * d_barrier_dx;

        // std::cout << "\tbarrier_value: " << barrier_value << std::endl;
        // std::cout << "\td_barrier_dx: " << d_barrier_dx.transpose() << std::endl;
        // std::cout << "\td_barrier_dt: " << d_barrier_dt << std::endl;
        // std::cout << std::endl;

        // compute NMT
        // G_inv_dLprime_dx = G_inv * d_barrier_dx * L + barrier_value * G_inv_dL_dx;
        // G_inv_d_dt_dLprime_dxd = d_barrier_dt * G_inv_dL_dxd + barrier_value * G_inv_d_dt_dL_dxd;
        NMT.row(i) = G_inv_d_dt_dL_dxd - G_inv_dL_dx - G_inv * d_barrier_dx;

        // Print the 3 components that make up NMT
        // std::cout << "NMT.row(i): " << NMT.row(i) << std::endl;
        // std::cout << "G_inv_d_dt_dL_dxd: " << G_inv_d_dt_dL_dxd.transpose() << std::endl;
        // std::cout << "G_inv_dL_dx: " << G_inv_dL_dx.transpose() << std::endl;
        // std::cout << "d_barrier_dx: " << d_barrier_dx.transpose() << std::endl;
        // std::cout << std::endl;

        // std::cout << "\tL: " << L << std::endl;
        // std::cout << "\tG_inv_dL_dx:" <<  G_inv_dL_dx.transpose() << std::endl;
        // std::cout << "\tG_inv_dL_dxd:" <<  G_inv_dL_dxd.transpose() << std::endl;
        // std::cout << "\tG_inv_d_dt_dL_dxd:" <<  G_inv_d_dt_dL_dxd.transpose() << std::endl;
        // std::cout << "\tG_inv_dLprime_dx:" <<  G_inv_dLprime_dx.transpose() << std::endl;
        // std::cout << "\tG_inv_d_dt_dLprime_dxd:" <<  G_inv_d_dt_dLprime_dxd.transpose() << std::endl;
        // std::cout << std::endl;
    }

    // auto stop = std::chrono::high_resolution_clock::now();
    // auto duration = std::chrono::duration_cast<std::chrono::microseconds>(stop - start);
    // std::cout << "Elapsed time: " << duration.count() << " us with " << num_samples << " samples\n";    
}

void AghfPybindWrapper::update_NMT(const Eigen::Ref<MatX> x, 
                                   const Eigen::Ref<MatX> xd, 
                                   const Eigen::Ref<MatX> xdd, 
                                   const int num_samples,
                                   Eigen::Ref<MatX> NMT)
{
    // Corresponds to the formulation where the lagrangian is augmented by multiplying it
    // by a barrier function
    if (x.rows() != num_samples || x.cols() != 2*model.nv) {
        throw std::invalid_argument("x has wrong dimensions!");
    }
    if (xd.rows() != num_samples || xd.cols() != 2*model.nv) {
        throw std::invalid_argument("xd has wrong dimensions!");
    }
    if (xdd.rows() != num_samples || xdd.cols() != 2*model.nv) {
        throw std::invalid_argument("xdd has wrong dimensions!");
    }
    if (NMT.rows() != num_samples || NMT.cols() != 2*model.nv) {
        throw std::invalid_argument("NMT has wrong dimensions!");
    }

    // auto start = std::chrono::high_resolution_clock::now();

    for (size_t i = 0; i < num_samples; i++) {   
        // get x information at each sample
        q = x.row(i).head(model.nv);
        v = x.row(i).tail(model.nv);
        xdp1 = xd.row(i).head(model.nv);
        xdp2 = xd.row(i).tail(model.nv);
        xddp1 = xdd.row(i).head(model.nv);
        xddp2 = xdd.row(i).tail(model.nv);
        
        // compute inertia matrix related terms (D and D_dot)
        update_D_D_dot(q, xdp1);

        // compute generalized forces related terms (Coriolis, centrifugal, gravity)
        pino::computeABADerivatives(model, data, q, v, zero_vec, 
                                    dFD_dq, dFD_dqd, D_inv);
        nonLinearEffects(model, data, q, v);
        C_bar = data.nle;

        // compute drift related terms
        FD_bot = data.ddq;
        VecX FD(2 * model.nv);
        FD << v, FD_bot;
        
        // compute derivatives of generalized forces related terms
        pino::computeRNEADerivatives(model, data, q, v, zero_vec, 
                                     dCbar_dq, dCbar_dv, rnea_partial_da); 
        Cbar_dot = dCbar_dq*xdp1 + dCbar_dv*xdp2;
        
        // compute G related terms
        MatX DTD = D.transpose() * D;
        MatX DinvTDinv = D_inv.transpose() * D_inv;
        G.bottomRightCorner(model.nv, model.nv) = DTD;
        G_inv.bottomRightCorner(model.nv, model.nv) = DinvTDinv;

        // compute p
        VecX p2_top = -k_inv_diag * dFD_dq.transpose() * D * C_bar;
        VecX p3_top = p2_top;
        VecX p4_top = -2 * k_inv_diag * dFD_dq.transpose() * DTD * xdp2;

        VecX p2_bot = -DinvTDinv * dFD_dqd.transpose() * D * C_bar;
        VecX p3_bot = p2_bot;
        VecX p4_bot = -2 * DinvTDinv * dFD_dqd.transpose() * DTD * xdp2;

        // compute dg
        model.gravity.setZero(); // temporarily set gravity to zero
        pino::computeRNEADerivatives(model, data, q, zero_vec, xdp2 - FD_bot, 
                                     rnea_partial_dq, rnea_partial_dv, rnea_partial_da);
        // rnea_partial_dq now stores d D*(xdp2 - FD_bot) dq
        VecX dg_top = 2 * rnea_partial_dq.transpose() * (D * (xdp2 - FD_bot));
        model.gravity.linear()(2) = -9.81; // set the gravity back to normal

        // compute MT
        VecX M_top = VecX::Zero(model.nv);
        VecX M_bot = k * 2 * DinvTDinv * (xdp1 - v);
        VecX T_top = -k_inv_diag * dg_top;
        VecX T_bot = VecX::Zero(model.nv);

        // compute L related terms
        VecX drift = xd.row(i).transpose() - FD;

        double L = drift.transpose() * G * drift;

        G_inv_dL_dx.head(model.nv) = (p2_top + p3_top + p4_top) - M_top - T_top;
        G_inv_dL_dx.tail(model.nv) = (p2_bot + p3_bot + p4_bot) - M_bot - T_bot;

        G_inv_dL_dxd = 2 * drift;

        G_inv_d_dt_dL_dxd.head(model.nv) = 2 * (xddp1 - xdp2);
        G_inv_d_dt_dL_dxd.tail(model.nv) = 2 * DinvTDinv *
                                           (D_dot * D * xdp2 + 
                                            D_dot * C_bar + 
                                            D.transpose() * D_dot * xdp2 + 
                                            DTD * xddp2 + 
                                            D.transpose() * Cbar_dot);

        // compute barriers
        double barrier_value = 1;
        VecX d_barrier_dx = VecX::Zero(2 * model.nv);
        for (size_t bid = 0; bid < barriers_vec.size(); bid++) {
            barrier_value += barriers_vec[bid]->compute_value(x.row(i));
            d_barrier_dx += barriers_vec[bid]->compute_derivative(x.row(i));
        }
        double d_barrier_dt = xd.row(i) * d_barrier_dx;

        // std::cout << "\tbarrier_value: " << barrier_value << std::endl;
        // std::cout << "\td_barrier_dx: " << d_barrier_dx.transpose() << std::endl;
        // std::cout << "\td_barrier_dt: " << d_barrier_dt << std::endl;
        // std::cout << std::endl;

        // compute NMT
        G_inv_dLprime_dx = G_inv * d_barrier_dx * L + barrier_value * G_inv_dL_dx;
        G_inv_d_dt_dLprime_dxd = d_barrier_dt * G_inv_dL_dxd + barrier_value * G_inv_d_dt_dL_dxd;
        NMT.row(i) = G_inv_d_dt_dLprime_dxd - G_inv_dLprime_dx;

        // std::cout << "\tL: " << L << std::endl;
        // std::cout << "\tG_inv_dL_dx:" <<  G_inv_dL_dx.transpose() << std::endl;
        // std::cout << "\tG_inv_dL_dxd:" <<  G_inv_dL_dxd.transpose() << std::endl;
        // std::cout << "\tG_inv_d_dt_dL_dxd:" <<  G_inv_d_dt_dL_dxd.transpose() << std::endl;
        // std::cout << "\tG_inv_dLprime_dx:" <<  G_inv_dLprime_dx.transpose() << std::endl;
        // std::cout << "\tG_inv_d_dt_dLprime_dxd:" <<  G_inv_d_dt_dLprime_dxd.transpose() << std::endl;
        // std::cout << std::endl;
    }

    // auto stop = std::chrono::high_resolution_clock::now();
    // auto duration = std::chrono::duration_cast<std::chrono::microseconds>(stop - start);
    // std::cout << "Elapsed time: " << duration.count() << " us with " << num_samples << " samples\n";
}

void AghfPybindWrapper::update_NMT_doubleint(const Eigen::Ref<MatX> x, 
                                             const Eigen::Ref<MatX> xd, 
                                             const Eigen::Ref<MatX> xdd, 
                                             const int num_samples,
                                             Eigen::Ref<MatX> NMT)
{
    // if (x.rows() != num_samples || x.cols() != 2*model.nv) {
    //     throw std::invalid_argument("x has wrong dimensions!");
    // }
    // if (xd.rows() != num_samples || xd.cols() != 2*model.nv) {
    //     throw std::invalid_argument("xd has wrong dimensions!");
    // }
    // if (xdd.rows() != num_samples || xdd.cols() != 2*model.nv) {
    //     throw std::invalid_argument("xdd has wrong dimensions!");
    // }
    // if (NMT.rows() != num_samples || NMT.cols() != 2*model.nv) {
    //     throw std::invalid_argument("NMT has wrong dimensions!");
    // }

    // auto start = std::chrono::high_resolution_clock::now();
    int N = x.cols() / 2;
    // Allocate joint configuration as well as joint velocity and torque
    q = VecX::Zero(N);
    v = VecX::Zero(N);
    xdp1 = VecX::Zero(N);
    xdp2 = VecX::Zero(N);
    xddp1 = VecX::Zero(N);
    xddp2 = VecX::Zero(N);
    
    VecX NMT_i = VecX::Zero(2 * N);
    for (size_t i = 0; i < num_samples; i++) {
        // get x information at each sample
        q = x.row(i).head(N);
        v = x.row(i).tail(N);
        xdp1 = xd.row(i).head(N);
        xdp2 = xd.row(i).tail(N);
        xddp1 = xdd.row(i).head(N);
        xddp2 = xdd.row(i).tail(N);
        
        // compute NMT
        NMT_i << xdp2 * (-2.0) + xddp1 * 2.0, 
                     xddp2 * 2.0 - k * (v - xdp1) * 2.0;
        NMT.row(i) = NMT_i;
    }
}

void AghfPybindWrapper::update_NMT_doubleint_vel_cons(const Eigen::Ref<MatX> x,
                                                      const Eigen::Ref<MatX> xd,
                                                      const Eigen::Ref<MatX> xdd,
                                                      const int num_samples,
                                                      Eigen::Ref<MatX> NMT)
{
    int N = x.cols() / 2;
    // Allocate joint configuration as well as joint velocity and torque
    q = VecX::Zero(N);
    v = VecX::Zero(N);
    xdp1 = VecX::Zero(N);
    xdp2 = VecX::Zero(N);
    xddp1 = VecX::Zero(N);
    xddp2 = VecX::Zero(N);
    
    VecX NMT_i = VecX::Zero(2 * N);
    for (size_t i = 0; i < num_samples; i++) {
        // print i value
        std::cout << "i: " << i << std::endl;

        // get x information at each sample
        q = x.row(i).head(N);
        v = x.row(i).tail(N);
        xdp1 = xd.row(i).head(N);
        xdp2 = xd.row(i).tail(N);
        xddp1 = xdd.row(i).head(N);
        xddp2 = xdd.row(i).tail(N);

        //print read values
        std::cout << "q: " << q.transpose() << std::endl;
        std::cout << "v: " << v.transpose() << std::endl;
        std::cout << "xdp1: " << xdp1.transpose() << std::endl;
        std::cout << "xdp2: " << xdp2.transpose() << std::endl;
        std::cout << "xddp1: " << xddp1.transpose() << std::endl;
        std::cout << "xddp2: " << xddp2.transpose() << std::endl;


        // Calculate t2, t3, t4, and t5
        Eigen::VectorXd t2 = v.array() * 2.0;
        Eigen::VectorXd t3 = v.array() * 5.0e+1;
        Eigen::VectorXd t4 = t3.array() + 2.5e+2;
        Eigen::VectorXd t5 = t3.array() - 2.5e+2;

        // Calculate t6 and t7 using the hyperbolic tangent function (tanh)
        Eigen::VectorXd t6 = Eigen::tanh(t4.array());
        Eigen::VectorXd t7 = Eigen::tanh(t5.array());

        // Displaying the results
        std::cout << "t2: " << t2.transpose() << std::endl;
        std::cout << "t3: " << t3.transpose() << std::endl;
        std::cout << "t4: " << t4.transpose() << std::endl;
        std::cout << "t5: " << t5.transpose() << std::endl;
        std::cout << "t6: " << t6.transpose() << std::endl;
        std::cout << "t7: " << t7.transpose() << std::endl;


        VecX a = xddp2.array() * 2.0 -
                    k * (v - xdp1).array() * 2.0 -
                    k * (t6.array().pow(2) * 2.5e+1 - 2.5e+1) * (v.array() + 5.0).pow(2) +
                    k * (t7.array().pow(2) * 2.5e+1 - 2.5e+1) * (v.array() - 5.0).pow(2) +
                    k * (t6.array() / 2.0 - 1.0 / 2.0) * (t2.array() + 1.0e+1) -
                    k * (t7.array() / 2.0 + 1.0 / 2.0) * (t2.array() - 1.0e+1);

        // print a
        std::cout << "a: " << a.transpose() << std::endl;

        // compute NMT
        NMT_i << xdp2 * (-2.0) + xddp1 * 2.0,
                 a;

        NMT.row(i) = NMT_i;
    }

}

void AghfPybindWrapper::update_NMT_spiral(const Eigen::Ref<MatX> x, 
                                          const Eigen::Ref<MatX> xd, 
                                          const Eigen::Ref<MatX> xdd, 
                                          const int num_samples,
                                          Eigen::Ref<MatX> NMT)
{
    int N = x.cols() / 2;
    // Allocate joint configuration as well as joint velocity and torque
    q = VecX::Zero(N);
    v = VecX::Zero(N);
    xdp1 = VecX::Zero(N);
    xdp2 = VecX::Zero(N);
    xddp1 = VecX::Zero(N);
    xddp2 = VecX::Zero(N);


    for (size_t i = 0; i < num_samples; i++) {
        q = x.row(i).head(N);
        v = x.row(i).tail(N);
        xdp1 = xd.row(i).head(N);
        xdp2 = xd.row(i).tail(N);
        xddp1 = xdd.row(i).head(N);
        xddp2 = xdd.row(i).tail(N);

        VecX t2 = xdp1 * 4.0;
        VecX t3 = xdp2 * 4.0;
        VecX t4 = x.row(i).head(N) * (1.4e+1 / 5.0);
        VecX t5 = x.row(i).tail(N) * (1.4e+1 / 5.0);
        VecX t6 = t3 - t5 - x.row(i).head(N) * (4.9e+1 / 5.0e+1) + xddp1 * 2.0 + (t3 + t5 - x.row(i).head(N) * 8.0) / k;
        VecX t7 = -t2 + t4 - x.row(i).tail(N) * (4.9e+1 / 5.0e+1) + xddp2 * 2.0 - k * (t2 + t4 + x.row(i).tail(N) * 8.0);

        // Concatenate t6 and t7 into a single row of NMT
        NMT.row(i) << t6.transpose(), t7.transpose();      
    }

}

#endif // PYBIND_WRAPPER_CPP