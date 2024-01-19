#ifndef PYBIND_WRAPPER_CPP
#define PYBIND_WRAPPER_CPP

#include "PybindWrapper.h"
#include <iostream>

AghfPybindWrapper::AghfPybindWrapper(const std::string& urdf_filename, int NB_val, double k_val) {
    NB = NB_val;
    k = k_val;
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
    // D_dot = D_dot * D_dot;
}

#endif // PYBIND_WRAPPER_CPP