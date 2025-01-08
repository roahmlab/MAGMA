#include "PybindWrapper.h"

// in PybindWrapper.h: line 61, 62
// in PybindWrapper.cpp: line 387, 415, 1526
// to understand structure of x, go to PybindWrapper.cpp line 1250, 1284

// idea: modify SphereInequalityConstraint and LowerDifferenceInequalityConstraint and UpperDifferenceInequalityConstraint
// add new memeber variables and constructors so that we can construct objects that can memorize info and return g value of a certain inequality constraint given x.row(i), current InequalityConstraint class is just a function, cannot memorize info
// in PybindWrapper.h create a new member variable, a vector g_vec, that contain all penalty objects whose compute_value return g value given x.row(i)
// also need to implement a new function set_g_obstacles() and set_g_state_limits() that fill the constraints_vec using push_back given obstacles information

//problem: Sephere inquality constraint class does not inherit from Inequality constraint


// these three vectors contain pointers to contraint objects, for initialization of these vectors, refer to PybindWrapper.cpp line 
std::vector<std::unique_ptr<SphereInequalityConstraint>> sphere_ineq_cons_vec;
std::vector<std::unique_ptr<LowerDifferenceInequalityConstraint>> lower_diff_ineq_cons_vec;
std::vector<std::unique_ptr<UpperDifferenceInequalityConstraint>> upper_diff_ineq_cons_vec;

// TO INITIALZIE THESE VECTORS: initialized, refer to PW.cpp line 479 - 496, line 390 - 403
// goto ps_aghf/src/ps_aghf/aghf.py line 69 - 77 to see how python interact with C++
// goto test_constraintes_checker line 98 to see which function is called during testing


std::vector<MatX> g_value_for_shpere_obs; // 3d, first dimension correpsond to ith node, second dimension correspond to jth joint, the third dimension correspond to kth obstacle
std::vector<MatX> g_value_for_upper_and_lower;// 3d, first dimension correspond to ith node, second dimension correspond to jth state, for the third dimension, col 0 is upper, col 1 is lower

//input matrix x: x.row(i) correspond to q and qd at time step x_i, refer to PW line 1526
bool AghfPybindWrapper::constraints_checker(const Eigen::Ref<MatX> & x, const Eigen::Ref<MatX> & xd)
{
    g_value_for_sphere_obs.clear();
    g_value_for_upper_and_lower.clear();

    bool flag = true;
    double curr_g = 0;
    for (size_t i = 0; i < x.rows(); i++) { //x.rows() == num_samples
        const VecX& x_i = x.row(i);
        const VecX& xd_i = xd.row(i);
        //first we deal with sphere inequality constraint
        if (!sphere_ineq_cons_vec.empty()) {
          
          MatX joint_obs(model.joints.size(), sphere_ineq_cons_vec.size()); // initialize the matrix for ith node， jth row correspond to jth joint, kth column correpsond to kth obstacle

          const VecX& q = x_i.head(model.nv);
          pino::forwardKinematics(model, data, q);
          pino::updateFramePlacements(model, data);

          for (int j = 1; j < model.joints.size(); j++) // should this start from 0 or 1?
          {
            auto joint_id = j;
            const VecX frame_position = data.oMi[joint_id].translation();
            

            for (int k = 0; k < sphere_ineq_cons_vec.size(); k++) // num_obstacles == sphere_ineq_cons_vec.size()
            {
              curr_g = sphere_ineq_cons_vec[k]->compute_value(frame_position);

              joint_obs(j, k) = curr_g; //store curr_g into the matrix

              if(curr_g > 0) {
                flag = false;
                std::cout << "Obstacle Violated: at node[" << i << "], frame[" << j << "] violate obstacle[" << k << "]." << std::endl;
              }
            }
          }
          //push the matrix into the vector that store g value for sphere obs
          g_value_for_sphere_obs.push_back(joint_obs);
        }


        // then we deal with lower_diff and upper_diff
        // first we need to make sure that the vectors are non empty

        if (!upper_diff_ineq_cons_vec.empty()) {

          if (upper_diff_ineq_cons_vec.size() != lower_diff_ineq_cons_vec.size() || upper_diff_ineq_cons_vec.size() != x_i.size()) {
            throw std::invalid_argument("upper_diff_ineq_cons_vec and lower_diff_ineq_cons_vec have different size!");
          }
          
          MatX state_upperlower(x_i.size(), 2);

          for (size_t j = 0; j < upper_diff_ineq_cons_vec.size(); j++) { // x_i size == upper_diff_ineq_cons_vec
              // for each element x_ij in matrix x, iterate through first row then column, check whether x_ij violate any constraints
              double x_ij = x_i(j);
              // first deal with upper
              curr_g = upper_diff_ineq_cons_vec[j]->compute_value(x_ij);
              state_upperlower(j, 0) = curr_g;
              if (curr_g > 0) {
                flag = false;
                std::cout << "Upper State Limit Violated: at node[" << i << "], state limit[" << j << "] violated" << std::endl;
              }

              curr_g = lower_diff_ineq_cons_vec[j]->compute_value(x_ij);
              state_upperlower(j, 1) = curr_g;
              if (curr_g > 0) {
                flag = false;
                std::cout << "Lower State Limit Violated: at node[" << i << "], state limit[" << j << "] violated" << std::endl;
              }
          }
          g_value_for_upper_and_lower.push_back(state_upperlower);
        }

        // lastly we deal with input constraints
        if (!upper_diff_input_ineq_cons_vec.empty()) {
          if (upper_diff_input_ineq_cons_vec.size() != lower_diff_input_ineq_cons_vec.size() || upper_diff_input_ineq_cons_vec.size() != N) {
            throw std::invalid_argument("upper_diff_input_ineq_cons_vec and lower_diff_input_ineq_cons_vec have different size!");
          }

          MatX input_upperlower(N, 2);

          VecX q = x_i.head(model.nv);
          VecX v = x_i.tail(model.nv);
          VecX a = xd_i.tail(model.nv);
          VecX u = pino::rnea(model, data, q, v, a);

          for (size_t j = 0; j < upper_diff_input_ineq_cons_vec.size(); j++) {
            double u_j = u(j);
            curr_g = upper_diff_input_ineq_cons_vec[j]->compute_value(u_j);
            input_upperlower(j, 0) = curr_g;
            if (curr_g > 0) {
              flag = false;
              std::cout << "Upper input limit violated: at node [" << i << "], input limit[" << j << "] violated." << std::endl;
            }
            curr_g = lower_diff_input_ineq_cons_vec[j]->compute_value(u_j);
            input_upperlower(j, 1) = curr_g;
            if (curr_g > 0) {
              flag = false;
              std::cout << "Lower input limit violated: at node [" << i << "], input limit[" << j << "] violated." << std::endl;
            }
          }
          g_value_for_input_upper_and_lower.push_back(input_upperlower);
        }
        
    }
    return flag;
}

std::vector<Eigen::MatrixXd> AghfpybindWrapper::get_barrier_value_for_sphere_obs(const double k_cons_inp) {
  std::vector<MatX> barrier_value_for_shpere_obs;
  for (size_t i = 0; i < g_value_for_shpere_obs.size(); i++) {
    const MatX& curr_ref_mat = g_value_for_sphere_obs[i];
    MatX curr_mat = curr_ref_mat;
    for (size_t m = 0; m < curr_mat.rows(); m++) {
      for (size_t n = 0; n < curr_mat.cols(); n++) {
        double curr_g = curr_mat(m, n)
        curr_mat(m, n) = k_cons_inp * curr_g * curr_g * (1/2 + 1/2 * tanh(c * curr_g)); // need to specify the c value and tanh function here
      }
    }
    barrier_value_for_shpere_obs.push_back(curr_mat);
  }
  return barrier_value_for_sphere_obs;
}

std::vector<Eigen::MatrixXd> AghfpybindWrapper::get_barrier_value_for_upper_and_lower() {
  return 0;
}