#ifndef PYBIND_WRAPPER_CPP
#define PYBIND_WRAPPER_CPP

#include "PybindWrapper.h"
#include <iostream>

AghfPybindWrapper::AghfPybindWrapper(const std::string& urdf_filename,
                                     double k_val,
                                     const Eigen::Ref<VecX> j_type_val) 
{
    // Initialization
    k = k_val;
    j_type = j_type_val;
    
    pino::urdf::buildModel(urdf_filename, model);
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
}

void AghfPybindWrapper::print_stuff(const MatX& mat, const std::string& name)
{
    std::cout << name << "--"<<  mat.rows() << "--" <<name << "--" << mat.cols() << std::endl;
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

void AghfPybindWrapper::update_NMT(const Eigen::Ref<MatX> x, 
                                   const Eigen::Ref<MatX> xd, 
                                   const Eigen::Ref<MatX> xdd, 
                                   const int num_samples,
                                   Eigen::Ref<MatX> NMT)
{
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

    for (size_t ii = 0; ii < num_samples; ii++) {   
        // get x information at each sample
        q = x.row(ii).head(model.nv);
        v = x.row(ii).tail(model.nv);
        xdp1 = xd.row(ii).head(model.nv);
        xdp2 = xd.row(ii).tail(model.nv);
        xddp1 = xdd.row(ii).head(model.nv);
        xddp2 = xdd.row(ii).tail(model.nv);
        
        // compute inertia matrix related terms (D and D_dot)
        update_D_D_dot(q, xdp1);

        // compute generalized forces related terms (Coriolis, centrifugal, gravity)
        pino::computeABADerivatives(model, data, q, v, zero_vec, 
                                    dFD_dq, dFD_dqd, D_inv);
        nonLinearEffects(model, data, q, v);
        FD_bot = data.ddq;
        C_bar = data.nle;

        pino::computeRNEADerivatives(model, data, q, v, zero_vec, 
                                     dCbar_dq, dCbar_dv, rnea_partial_da); 
        Cbar_dot = dCbar_dq*xdp1 + dCbar_dv*xdp2;
        
        // compute G related terms
        MatX DTD = D.transpose() * D;
        MatX DinvTDinv = D_inv.transpose() * D_inv;
        G.bottomRightCorner(model.nv, model.nv) = DTD;
        G_inv.bottomRightCorner(model.nv, model.nv) = DinvTDinv;

        // compute p
        VecX p2_top = -k_inv_diag * dFD_dq * D * C_bar;
        VecX p3_top = p2_top;
        VecX p4_top = -2 * k_inv_diag * dFD_dq.transpose() * DTD * xdp2;

        VecX p2_bot = -DinvTDinv * dFD_dqd.transpose() * D * C_bar;
        VecX p3_bot = p2_bot;
        VecX p4_bot = -2 * DinvTDinv * dFD_dqd.transpose() * DTD * xdp2;

        G_inv_d_dt_dL_dxd = 2 * DinvTDinv *
                            (D_dot * D * xdp2 + 
                             D_dot * C_bar + 
                             D.transpose() * D_dot * xdp2 + 
                             DTD * xddp2 + 
                             D.transpose() * Cbar_dot);

        // compute dg
        model.gravity.setZero(); // temporarily set gravity to zero
        pino::computeRNEADerivatives(model, data, q, zero_vec, xdp2 - FD_bot, 
                                     rnea_partial_dq, rnea_partial_dv, rnea_partial_da);
        // rnea_partial_dq now stores d D*(xdp2 - FD_bot) dq
        VecX dg_top = 2 * rnea_partial_dq.transpose() * (D * (xdp2 - FD_bot));
        model.gravity.linear()(2) = -9.81; // set the gravity back to normal

        // compute NMT
        VecX N_top = 2 * (xddp1 - xdp2) - (p2_top + p3_top + p4_top);
        VecX N_bot = G_inv_d_dt_dL_dxd - (p2_bot + p3_bot + p4_bot);
        VecX M_top = VecX::Zero(model.nv);
        VecX M_bot = k * 2 * DinvTDinv * (xdp1 - v);
        VecX T_top = -k_inv_diag * dg_top;
        VecX T_bot = VecX::Zero(model.nv);

        // std::cout << N_top.transpose() << ' ' << N_bot.transpose() << std::endl;
        // std::cout << M_top.transpose() << ' ' << M_bot.transpose() << std::endl;
        // std::cout << T_top.transpose() << ' ' << T_bot.transpose() << std::endl;
        // std::cout << std::endl;

        NMT.row(ii).head(model.nv) = N_top + M_top + T_top;
        NMT.row(ii).tail(model.nv) = N_bot + M_bot + T_bot;
    }

    // auto stop = std::chrono::high_resolution_clock::now();
    // auto duration = std::chrono::duration_cast<std::chrono::microseconds>(stop - start);
    // std::cout << "Elapsed time: " << duration.count() << " us with " << num_samples << " samples\n";
}

void AghfPybindWrapper::jcalc(Matrix6& Xj, 
                              Matrix6& dXjdt,
                              Vector6& S, 
                              const int jtyp,
                              const double q,
                              const double q_d)
{
    Xj.setIdentity();
    dXjdt.setZero();
    S.setZero();

    double c = cos(q);
    double s = sin(q);
    double dcdt = -s * q_d;
    double dsdt = c * q_d;

    if (jtyp < 0) { // reversed direction
        // c = cos(-q) = cos(q)
        s = -s; // s = sin(-q) = -sin(q)
    }

    switch (jtyp)
    {
        case 1: // revolute X axis 'Rx'
            Xj(1,1) = c;
            Xj(1,2) = s;
            Xj(2,1) = -s;
            Xj(2,2) = c;
            dXjdt(1,1) = dcdt;
            dXjdt(1,2) = dsdt;
            dXjdt(2,1) = -dsdt;
            dXjdt(2,2) = dcdt;
            S(0) = 1;
            break;
        case 2: // revolute Y axis 'Ry'
            Xj(0,0) = c;
            Xj(0,2) = -s;
            Xj(2,0) = s;
            Xj(2,2) = c;
            dXjdt(0,0) = dcdt;
            dXjdt(0,2) = -dsdt;
            dXjdt(2,0) = dsdt;
            dXjdt(2,2) = dcdt;
            S(1) = 1;
            break;
        case 3: // revolute Z axis 'Rz'
            Xj(0,0) = c;
            Xj(0,1) = s;
            Xj(1,0) = -s;
            Xj(1,1) = c;
            dXjdt(0,0) = dcdt;
            dXjdt(0,1) = dsdt;
            dXjdt(1,0) = -dsdt;
            dXjdt(1,1) = dcdt;
            S(2) = 1;
            break;
        case -1: // reversed revolute X axis '-Rx'
            Xj(1,1) = c;
            Xj(1,2) = s;
            Xj(2,1) = -s;
            Xj(2,2) = c;
            dXjdt(1,1) = dcdt;
            dXjdt(1,2) = dsdt;
            dXjdt(2,1) = -dsdt;
            dXjdt(2,2) = dcdt;
            S(0) = -1;
            break;
        case -2: // reversed revolute Y axis '-Ry'
            Xj(0,0) = c;
            Xj(0,2) = -s;
            Xj(2,0) = s;
            Xj(2,2) = c;
            dXjdt(0,0) = dcdt;
            dXjdt(0,2) = -dsdt;
            dXjdt(2,0) = dsdt;
            dXjdt(2,2) = dcdt;
            S(1) = -1;
            break;
        case -3: // reversed revolute Z axis '-Rz'
            Xj(0,0) = c;
            Xj(0,1) = s;
            Xj(1,0) = -s;
            Xj(1,1) = c;
            dXjdt(0,0) = dcdt;
            dXjdt(0,1) = dsdt;
            dXjdt(1,0) = -dsdt;
            dXjdt(1,1) = dcdt;
            S(2) = -1;
            break;
        case 4: // prismatic X axis 'Px'
            Xj(4,2) = q;
            Xj(5,1) = -q;
            dXjdt(4,2) = q_d;
            dXjdt(5,1) = -q_d;
            S(3) = 1;
            break;
        case 5: // prismatic Y axis 'Py'
            Xj(3,2) = -q;
            Xj(5,0) = q;
            dXjdt(3,2) = -q_d;
            dXjdt(5,0) = q_d;
            S(4) = 1;
            break;
        case 6: // prismatic Z axis 'Pz'
            Xj(3,1) = q;
            Xj(4,0) = -q;
            dXjdt(3,1) = q_d;
            dXjdt(4,0) = -q_d;                                                                                                                                                                                                                                                                                                                                                                          
            S(5) = 1;
            break;
        case -4: // reversed prismatic X axis '-Px'
            Xj(4,2) = -q;
            Xj(5,1) = q;
            dXjdt(4,2) = -q_d;
            dXjdt(5,1) = q_d;
            S(3) = -1;
            break;
        case -5: // reversed prismatic Y axis '-Py'
            Xj(3,2) = q;
            Xj(5,0) = -q;
            dXjdt(3,2) = q_d;
            dXjdt(5,0) = -q_d;
            S(4) = -1;
            break;
        case -6: // reversed prismatic Z axis '-Pz'
            Xj(4,2) = q;
            Xj(5,1) = -q;
            dXjdt(4,2) = q_d;
            dXjdt(5,1) = -q_d;
            S(5) = -1;
            break;
        default:
            throw std::invalid_argument("spatial.hpp: jcalc(): unknown joint type!");
            break;
    }
    
    if (fabs(jtyp) <= 3) {
        Xj.block(3,3,3,3) = Xj.block(0,0,3,3);
        dXjdt.block(3,3,3,3) = dXjdt.block(0,0,3,3);
    }    
}

Eigen::Matrix3d AghfPybindWrapper::skew(const Eigen::Vector3d& v) {
    Eigen::Matrix3d m;
    m << 0,   -v(2), v(1),
         v(2), 0,   -v(0),
        -v(1), v(0), 0;
    return m;
}
#endif // PYBIND_WRAPPER_CPP