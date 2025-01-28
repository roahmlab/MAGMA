// Heavily based on RAPTOR: https://github.com/roahmlab/RAPTOR
#ifndef BOX_INEQUALITY_CONSTRAINT
#define BOX_INEQUALITY_CONSTRAINT

#include <memory>
#include <vector>
#include <unsupported/Eigen/CXX11/Tensor>
#include <unsupported/Eigen/KroneckerProduct>
#include <Eigen/Dense>
#include <tuple>
#include <utility>
#include "ActivatedPenalty.h"
#include "SphereInequalityConstraint.h"
#include "TanhActivation.h"
#include "pinocchio/algorithm/frames.hpp"
#include "pinocchio/algorithm/joint-configuration.hpp"
#include "pinocchio/algorithm/kinematics-derivatives.hpp"
#include "pinocchio/algorithm/kinematics.hpp"

namespace pino = pinocchio;

#define PROJECT_POINT_ON_FACE_THRESHOLD 1e-4

namespace Box {
constexpr double SQUARE_ROOT_THRESHOLD = 1e-12;
// constexpr double SQUARE_ROOT_THRESHOLD = 0.0;

constexpr int HYPERPLANE_NUM = 6; // 3 * (3 - 1)
constexpr int VERTICES_NUM = 8;

void TensorProduct(const Eigen::Matrix3d& R, 
                   const Eigen::Array<Eigen::MatrixXd, 3, 1>& inp,
                   Eigen::Array<Eigen::MatrixXd, 3, 1>& out);
};

/*
Here:
    point: refers to FK
*/

class BoxInequalityConstraint {
public:
    using Model = pino::Model;
    using Data = pino::Data;
    using Vec3 = Eigen::Vector3d;
    using VecX = Eigen::VectorXd;
    using MatX = Eigen::MatrixXd;
    using Mat3 = Eigen::Matrix3d;
    
    // Constructor
    BoxInequalityConstraint(const Model& model_inp);
    // constructor used by the constraints checker only
    BoxInequalityConstraint(const Model& model_inp, const Vec3& boxCenter, 
        const Mat3& boxR, const Vec3& boxSize);

    // Destructor
    ~BoxInequalityConstraint() = default;

    // Class methods
    double compute_value(const Vec3& point,
                         const Vec3& boxCenter,
                         const Mat3& boxR,
                         const Vec3& boxSize,
                         const double jointShereRadius);
    // for the constraints checker
    double compute_value(const Vec3& point, const double jointSphereRadius);

    // from RAPTOR
    Vec3 computeDifferenceWithClosestPoint(const Vec3& point,
                                          double& isInside,
                                          const Vec3& boxCenter,
                                          const Mat3& boxR,
                                          const Vec3& boxSize) const;

    double computeDistance(const Vec3& point,
                         const Vec3& boxCenter,
                         const Mat3& boxR,
                         const Vec3& boxSize);

    double computeDistance(const Vec3& point,
                         const Vec3& boxCenter,
                         const Mat3& boxR,
                         const Vec3& boxSize,
                         const MatX& ppoint_pz);

    void computeDistance(const Vec3& point, 
                         const MatX& ppoint_pz,
                         const Eigen::Array<MatX, 3, 1>& ppoint_pz_pz,
                         const Vec3& boxCenter,
                         const Mat3& boxR,
                         const Vec3& boxSize);

    Vec3 computeDifferenceWithClosestPoint(const Vec3& point, 
                                          const MatX& ppoint_pz,
                                          MatX& pdiff_pz,
                                          double& isInside,
                                          const Vec3& boxCenter,
                                        const Mat3& boxR,
                                        const Vec3& boxSize) const;

    Vec3 computeDifferenceWithClosestPoint(const Vec3& point, 
                                                      const MatX& ppoint_pz,
                                                      const Eigen::Array<MatX, 3, 1>& ppoint_pz_pz,
                                                      MatX& pdiff_pz,
                                                      Eigen::Array<MatX, 3, 1>& pdiff_pz_pz,
                                                      double& isInside,
													  const Vec3& boxCenter,
														const Mat3& boxR,
														const Vec3& boxSize) const;

    VecX compute_derivative(const VecX& point,
                            const Vec3& boxCenter,
                            const Mat3& boxR,
                            const Vec3& boxSize,
                            const MatX& ppoint_pz);

    VecX compute_derivative(const VecX& point, const MatX& ppoint_pz);

    std::pair<VecX, MatX> compute_derivative_hessian(const VecX& point,
                            const Vec3& boxCenter,
                            const Mat3& boxR,
                            const Vec3& boxSize,
                            const MatX& ppoint_pz,
                            const Eigen::Array<MatX, 3, 1>& ppoint_pz_pz
                            );

    // std::tuple<Eigen::VectorXd, double>  compute_value_and_derivative(const Vec3& point,
    //                      const Vec3& boxCenter,
    //                      const Mat3& boxR,
    //                      const Vec3& boxSize,
    //                      const double jointShereRadius)

    // Class members
    double mDistance = 0;
    VecX pdistance_pz;
    MatX pdistance_pz_pz;
    Model model;
    // Thsese members are only used in the constraints checker!
    Vec3 mBoxCenter;
    Mat3 mBoxR;
    Vec3 mBoxSize;
};

#endif