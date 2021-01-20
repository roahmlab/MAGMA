#ifndef PYBIND_WRAPPER_CPP
#define PYBIND_WRAPPER_CPP

#include "PybindWrapper.h"
#include <iostream>

AghfPybindWrapper::AghfPybindWrapper(const std::string& urdf_filename, int NB_val, double k_val,
                                     Eigen::Ref<VecX> j_type_val) 
{
    NB = NB_val;
    k = k_val;
    j_type = j_type_val;
    // std::cout << "Hello" << std::endl;
    // std::cout << "NB: " << NB << std::endl;
    // std::cout << "k: " << k << std::endl;
    pino::urdf::buildModel(urdf_filename, model);
    pino::urdf::buildModel(urdf_filename, model_fake);



    // data_real = pino::Data(model);
    // data_fake = pino::Data(model_fake);


    model_fake.gravity.linear().setZero(); // Will be used by  D_dot calculation
    rnea_partial_dq_Ddot = Eigen::MatrixXd::Zero(model.nv, model.nv);
    rnea_partial_dv_Ddot = Eigen::MatrixXd::Zero(model.nv, model.nv);
    rnea_partial_da_Ddot = Eigen::MatrixXd::Zero(model.nv, model.nv);
    D_dot = Eigen::MatrixXd::Zero(NB, NB);
    zero_vec = Eigen::VectorXd::Zero(model.nv);

    // Allocate joint configuration as well as joint velocity and torque
    q = Eigen::VectorXd::Zero(NB);;
    v = Eigen::VectorXd::Zero(NB);
    xdp1 = Eigen::VectorXd::Zero(NB);
    acc = Eigen::VectorXd::Zero(NB);

    xddp1 = Eigen::VectorXd::Zero(NB);
    xddp2 = Eigen::VectorXd::Zero(NB);

    dFD_dq = Eigen::MatrixXd::Zero(model.nv, model.nv);
    dFD_dqd = Eigen::MatrixXd::Zero(model.nv, model.nv);
    dFD_dtau = Eigen::MatrixXd::Zero(model.nv, model.nv);

    dCbar_dq = Eigen::MatrixXd::Zero(model.nv, model.nv);
    Cbar_dot = Eigen::VectorXd::Zero(model.nv);
    dCbar_dv = Eigen::MatrixXd::Zero(model.nv, model.nv);
    rnea_partial_da = Eigen::MatrixXd::Zero(model.nv, model.nv);
    D = Eigen::MatrixXd::Zero(NB, NB);

}

// py::array_t<double> AghfPybindWrapper::get_NM_explicit(const py::array_t<double>& x,
//                                                        const py::array_t<double>& xd,
//                                                        const py::array_t<double>& xdd, 
//                                                        const int num_samples,
//                                                        const int NB)
// {

//    py::buffer_info x_buf = x.request();
//    py::buffer_info xd_buf = xd.request();
//    py::buffer_info xdd_buf = xdd.request();

//    // O.initialize(num_obstacles, (const double*)obstacles_buf.ptr);


//     num_samples = q.cols();
// }

void AghfPybindWrapper::print_stuff(const MatX& mat, const std::string& name)
{
    std::cout << name << "--"<<  mat.rows() << "--" <<name << "--" << mat.cols() << std::endl;
}


void AghfPybindWrapper::update_NM(Eigen::Ref<MatX> x, 
                                        Eigen::Ref<MatX> xd, 
                                        Eigen::Ref<MatX> xdd,
                                        const int num_samples,
                                        Eigen::Ref<MatX> NM)
{
    /*
    x, xd, xdd : (num_samples, 2*NB)
    */

    // I'll move these lines to the constructor later so they are only called once!
    MatX N_p2p3p4_pino = Eigen::MatrixXd::Zero(NB, num_samples);
    MatX N_Ginv_d_dt_dL_dxd = Eigen::MatrixXd::Zero(NB, num_samples);
    MatX C_bar = Eigen::VectorXd::Zero(NB);
    // -------------------------------//
    // std::cout << "num_samples: " << num_samples << std::endl;
    pino::Data curr_data = pino::Data(model);
    for (size_t ii = 0; ii < num_samples; ii++)
    {   
        // std::cout << "Line" << ii << std::endl;
        // The following lines might be causing unnecessary reallocations
        // std::cout << "Matrix dimensions: " << x.rows() << " x " << x.cols() << std::endl;
        // std::cout << "NB: " << NB << std::endl;
        q = x.row(ii).head(NB);
        v = x.row(ii).segment(NB, NB);
        xdp1 = xd.row(ii).head(NB);
        acc = xd.row(ii).segment(NB, NB);
        xddp1 = xdd.row(ii).head(NB);
        xddp2 = xdd.row(ii).segment(NB, NB);
        
        pino::computeABADerivatives(model, curr_data, q, v, zero_vec, dFD_dq, 
                                    dFD_dqd, dFD_dtau);
        nonLinearEffects(model, curr_data, q, v);
        C_bar = curr_data.nle;
        //To compute dCbar_dq = dC/dq*qd + dg/dq

        pino::computeRNEADerivatives(model, curr_data, q, v, zero_vec, dCbar_dq,dCbar_dv,rnea_partial_da); 
        
        Cbar_dot = dCbar_dq*xdp1 + dCbar_dv*acc;
        
        // this line might not be necessary
        pino::crba(model, curr_data, q);
        //
        curr_data.M.triangularView<Eigen::StrictlyLower>() = 
            curr_data.M.transpose().triangularView<Eigen::StrictlyLower>();
        D = curr_data.M;
        update_D_dot(q, xdp1);
        N_p2p3p4_pino = ( -dFD_dtau * dFD_dtau * dFD_dqd.transpose() ) * 
                        ( - 2.0 * D * C_bar - 2 * D.transpose() * D * acc );
        // all good so far
        N_Ginv_d_dt_dL_dxd = 2 * dFD_dtau * dFD_dtau *
            (D_dot * D * acc + D_dot * C_bar + 
            D.transpose() * D_dot * acc + D.transpose() * D * xddp2 + D.transpose() * Cbar_dot );

        // std::cout << "NM: " << NM.rows() << " NM " << NM.cols() << std::endl;
        NM.row(ii).segment(0, NB) = 2 * ( xddp1 - acc );
        // std::cout << "h1" << std::endl;
        // print_stuff(NM, "NM");
        // print_stuff(N_Ginv_d_dt_dL_dxd, "N_Ginv_d_dt_dL_dxd");
        // print_stuff(N_p2p3p4_pino, "N_p2p3p4_pino");
        // print_stuff(dFD_dtau, "dFD_dtau");

        // NM.row(ii).segment(NB, NB) = N_Ginv_d_dt_dL_dxd.transpose();
        // NM.row(ii).tail(NB) = N_Ginv_d_dt_dL_dxd;
        NM.row(ii).segment(NB, NB) = ( N_Ginv_d_dt_dL_dxd + N_p2p3p4_pino 
                                       + k * 2.0 * dFD_dtau * dFD_dtau * (xdp1 - v) ).transpose();
        // std::cout << "h2" << std::endl;
    }
}



void AghfPybindWrapper::update_D_dot(Eigen::Ref<VecX> q, Eigen::Ref<VecX> xdp1)
{
    // Copied from Bohao's code mostly
    // Compute the inverse dynamics (RNEA) derivatives for all the joints of the robot
    // Should I compute data every time?

    data_fake = pino::Data(model_fake);
    for (size_t j = 0; j < model.nv; j++) 
    {
        Eigen::VectorXd indicator = Eigen::VectorXd::Zero(model.nv);
        indicator(j) = 1;
        pino::computeRNEADerivatives(model_fake, 
                                     data_fake, 
                                     q, 
                                     zero_vec, 
                                     indicator, 
                                     rnea_partial_dq_Ddot, 
                                     rnea_partial_dv_Ddot, 
                                     rnea_partial_da_Ddot);
        D_dot.col(j) = rnea_partial_dq_Ddot * xdp1;
    }
}

void AghfPybindWrapper::update_D_D_dot_BZ(Eigen::Ref<VecX> q, Eigen::Ref<VecX> xdp1)
{
    data_fake = pino::Data(model_fake);
    // I might be able to move this to the class constructor so memory is not reallocated
    // everytime
    Eigen::Array<Matrix6, 1, Eigen::Dynamic> Xtree(model_fake.nv);
    Eigen::Array<Matrix6, 1, Eigen::Dynamic> I(model_fake.nv);
    Eigen::Array<Matrix6, 1, Eigen::Dynamic> Xup(model_fake.nv);
    Eigen::Array<Matrix6, 1, Eigen::Dynamic> dXupdt(model_fake.nv);
    Eigen::Array<Vector6, 1, Eigen::Dynamic> S(model_fake.nv);
    Eigen::Array<Matrix6, 1, Eigen::Dynamic> IC(model_fake.nv);
    Eigen::Array<Matrix6, 1, Eigen::Dynamic> dICdt(model_fake.nv);

    // Initialize intermediate variables from a pinocchio model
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

    // The following is fast!
    Matrix6 XJ, dXJdq;
    for (size_t j = 0; j < model.nv; j++) {
        jcalc(XJ, dXJdq, S(j), j_type(j), q(j), xdp1(j));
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

void AghfPybindWrapper::update_NM_BZ(Eigen::Ref<MatX> x, 
                                     Eigen::Ref<MatX> xd, 
                                     Eigen::Ref<MatX> xdd, 
                                     const int num_samples,
                                     Eigen::Ref<MatX> NM)
{
    /*
    x, xd, xdd : (num_samples, 2*NB)
    */

    // I'll move these lines to the constructor later so they are only called once!
    MatX N_p2p3p4_pino = Eigen::MatrixXd::Zero(NB, num_samples);
    MatX N_Ginv_d_dt_dL_dxd = Eigen::MatrixXd::Zero(NB, num_samples);
    MatX C_bar = Eigen::VectorXd::Zero(NB);
    // -------------------------------//
    pino::Data curr_data = pino::Data(model);
    for (size_t ii = 0; ii < num_samples; ii++)
    {   
        // std::cout << "Line" << ii << std::endl;
        // The following lines might be causing unnecessary reallocations
        // std::cout << "Matrix dimensions: " << x.rows() << " x " << x.cols() << std::endl;
        // std::cout << "NB: " << NB << std::endl;
        q = x.row(ii).head(NB);
        v = x.row(ii).segment(NB, NB);
        xdp1 = xd.row(ii).head(NB);
        acc = xd.row(ii).segment(NB, NB);
        xddp1 = xdd.row(ii).head(NB);
        xddp2 = xdd.row(ii).segment(NB, NB);
        
        pino::computeABADerivatives(model, curr_data, q, v, zero_vec, dFD_dq, 
                                    dFD_dqd, dFD_dtau);
        nonLinearEffects(model, curr_data, q, v);
        C_bar = curr_data.nle;
        //To compute dCbar_dq = dC/dq*qd + dg/dq

        pino::computeRNEADerivatives(model, curr_data, q, v, zero_vec, dCbar_dq,dCbar_dv,rnea_partial_da); 
        
        Cbar_dot = dCbar_dq*xdp1 + dCbar_dv*acc;
        
        // this line might not be necessary
        // pino::crba(model, curr_data, q);
        // curr_data.M.triangularView<Eigen::StrictlyLower>() = 
        //     curr_data.M.transpose().triangularView<Eigen::StrictlyLower>();
        // D = curr_data.M;
        // update_D_dot(q, xdp1);
        //
        update_D_D_dot_BZ(q, xdp1);

        N_p2p3p4_pino = ( -dFD_dtau * dFD_dtau * dFD_dqd.transpose() ) * 
                        ( - 2.0 * D * C_bar - 2 * D.transpose() * D * acc );
        // all good so far
        N_Ginv_d_dt_dL_dxd = 2 * dFD_dtau * dFD_dtau *
            (D_dot * D * acc + D_dot * C_bar + 
            D.transpose() * D_dot * acc + D.transpose() * D * xddp2 + D.transpose() * Cbar_dot );

        // std::cout << "NM: " << NM.rows() << " NM " << NM.cols() << std::endl;
        NM.row(ii).segment(0, NB) = 2 * ( xddp1 - acc );
        // std::cout << "h1" << std::endl;
        // print_stuff(NM, "NM");
        // print_stuff(N_Ginv_d_dt_dL_dxd, "N_Ginv_d_dt_dL_dxd");
        // print_stuff(N_p2p3p4_pino, "N_p2p3p4_pino");
        // print_stuff(dFD_dtau, "dFD_dtau");

        // NM.row(ii).segment(NB, NB) = N_Ginv_d_dt_dL_dxd.transpose();
        // NM.row(ii).tail(NB) = N_Ginv_d_dt_dL_dxd;
        NM.row(ii).segment(NB, NB) = ( N_Ginv_d_dt_dL_dxd + N_p2p3p4_pino 
                                       + k * 2.0 * dFD_dtau * dFD_dtau * (xdp1 - v) ).transpose();
        // std::cout << "h2" << std::endl;
    }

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