#include "BoxInequalityConstraint.h"

namespace Box{ 
void TensorProduct(const Eigen::Matrix3d& R, 
                   const Eigen::Array<Eigen::MatrixXd, 3, 1>& inp,
                   Eigen::Array<Eigen::MatrixXd, 3, 1>& out) {
	out(0) = R(0, 0) * inp(0) + R(0, 1) * inp(1) + R(0, 2) * inp(2);
	out(1) = R(1, 0) * inp(0) + R(1, 1) * inp(1) + R(1, 2) * inp(2);
	out(2) = R(2, 0) * inp(0) + R(2, 1) * inp(1) + R(2, 2) * inp(2);
}
}; // namespace Box

double distancePointAndLineSegment(const Eigen::Vector3d& point, 
                                   const Eigen::Vector3d& p1, 
                                   const Eigen::Vector3d& p2) {
    Eigen::Vector3d v = p2 - p1; //!< Vector representing the line segment
    Eigen::Vector3d w = point - p1; //!< Vector from p1 to the point

    double lambda = w.dot(v) / v.dot(v);
    double t = std::max(0.0, std::min(1.0, lambda));
    Eigen::Vector3d projection = p1 + t * v; //!< Projected point on the line segment

    // Compute the distance between the projected point and the given point
    return (projection - point).norm();
}


BoxInequalityConstraint::BoxInequalityConstraint(const Model& model_inp) : model(model_inp) {
    pdistance_pz = VecX::Zero(2 * model.nv);
}

BoxInequalityConstraint::BoxInequalityConstraint(const Model& model_inp, const Vec3& boxCenter, 
        const Mat3& boxR, const Vec3& boxSize): model(model_inp),
                                                mBoxCenter(boxCenter),
                                                mBoxR(boxR),
                                                mBoxSize(boxSize)
{
    pdistance_pz = VecX::Zero(2 * model.nv);
}


double BoxInequalityConstraint::compute_value(const Vec3& point,
                        const Vec3& boxCenter,
                        const Mat3& boxR,
                        const Vec3& boxSize,
                        const double jointShereRadius)
{   
    const double distance = computeDistance(point,
                         boxCenter,
                         boxR,
                         boxSize);

    return distance -  jointShereRadius;
}

double BoxInequalityConstraint::compute_value(const Vec3& point, const double jointShereRadius)
{
    const double distance = computeDistance(point,
                        mBoxCenter,
                        mBoxR,
                        mBoxSize);
    return distance -  jointShereRadius;
}

Eigen::VectorXd BoxInequalityConstraint::compute_derivative(const VecX& point,
                        const Vec3& boxCenter,
                        const Mat3& boxR,
                        const Vec3& boxSize,
                        const MatX& ppoint_pz)
{
    const double distance = computeDistance(point,
                         boxCenter,
                         boxR,
                         boxSize,
                         ppoint_pz);
    return pdistance_pz;
}


Eigen::Vector3d BoxInequalityConstraint::computeDifferenceWithClosestPoint(const Vec3& point,
                                        double& isInside,
                                        const Vec3& boxCenter,
                                        const Mat3& boxR,
                                        const Vec3& boxSize) const
{
	// Compute the closest point in the local frame of the box
	Vec3 localPoint = boxR.transpose() * (point - boxCenter);
	Vec3 localClosestPoint;
	isInside = -1.0;
	double distancesWithFace[3][2];

	for (int i = 0; i < 3; i++) {
		distancesWithFace[i][0] = localPoint(i) + boxSize(i) / 2.0;
		distancesWithFace[i][1] = boxSize(i) / 2.0 - localPoint(i);
		localClosestPoint(i) = std::max(-boxSize(i) / 2.0, std::min(localPoint(i), boxSize(i) / 2.0));

		if (localClosestPoint(i) != localPoint(i)) {
			isInside = 1.0;
		}
	}

	// The point is inside the box, find the closest point on the surface
	if (isInside == -1.0) {
		double minDist = 1e19;
		size_t faceIndex = 0, directionIndex = 0;
		for (int i = 0; i < 3; i++) {
			if (distancesWithFace[i][0] < minDist) {
				minDist = distancesWithFace[i][0];
				faceIndex = i;
				directionIndex = 0;
			}
			if (distancesWithFace[i][1] < minDist) {
				minDist = distancesWithFace[i][1];
				faceIndex = i;
				directionIndex = 1;
			}
		}

		localClosestPoint(faceIndex) = (directionIndex == 0) ? 
											-boxSize(faceIndex) / 2.0 : 
											boxSize(faceIndex) / 2.0;
	}

	// Transform the closest point from the local frame to the global frame
	Vec3 closestPoint = boxR * localClosestPoint + boxCenter;

	return point - closestPoint;
}

Eigen::Vector3d BoxInequalityConstraint::computeDifferenceWithClosestPoint(const Vec3& point, 
																		const MatX& ppoint_pz,
																		MatX& pdiff_pz,
																		double& isInside,
                                                                        const Vec3& boxCenter,
                                                                        const Mat3& boxR,
                                                                        const Vec3& boxSize) const {

	if (ppoint_pz.rows() != 3) {
		throw std::invalid_argument("ppoint_pz should have 3 rows");
	}

    if (ppoint_pz.cols() != 2 * model.nv) {
        throw std::invalid_argument("ppoint_pz should have 2*model.nv columns");
    }

	pdiff_pz.resize(3, ppoint_pz.cols());

	// Compute the closest point in the local frame of the box
	Vec3 localPoint = boxR.transpose() * (point - boxCenter);
	MatX plocalPoint_pz = boxR.transpose() * ppoint_pz;
	Vec3 localClosestPoint;
	MatX plocalClosestPoint_pz(3, ppoint_pz.cols());
	isInside = -1.0;
	double distancesWithFace[3][2];

	for (int i = 0; i < 3; i++) {
		distancesWithFace[i][0] = localPoint(i) + boxSize(i) / 2.0;
		distancesWithFace[i][1] = boxSize(i) / 2.0 - localPoint(i);

		if (localPoint(i) < -boxSize(i) / 2.0) {
			localClosestPoint(i) = -boxSize(i) / 2.0;
			isInside = 1.0;
			plocalClosestPoint_pz.row(i).setZero();
		}
		else if (localPoint(i) > boxSize(i) / 2.0) {
			localClosestPoint(i) = boxSize(i) / 2.0;
			isInside = 1.0;
			plocalClosestPoint_pz.row(i).setZero();
		}
		else {
			localClosestPoint(i) = localPoint(i);
			plocalClosestPoint_pz.row(i) = plocalPoint_pz.row(i);
		}
	}

	// The point is inside the box, find the closest point on the surface
	if (isInside == -1.0) {
		double minDist = 1e19;
		size_t faceIndex = 0, directionIndex = 0;
		for (int i = 0; i < 3; i++) {
			if (distancesWithFace[i][0] < minDist) {
				minDist = distancesWithFace[i][0];
				faceIndex = i;
				directionIndex = 0;
			}
			if (distancesWithFace[i][1] < minDist) {
				minDist = distancesWithFace[i][1];
				faceIndex = i;
				directionIndex = 1;
			}
		}

		localClosestPoint(faceIndex) = (directionIndex == 0) ? 
											-boxSize(faceIndex) / 2.0 : 
											boxSize(faceIndex) / 2.0;
		plocalClosestPoint_pz.row(faceIndex).setZero();
	}

	// Transform the closest point from the local frame to the global frame
	Vec3 closestPoint = boxR * localClosestPoint + boxCenter;
	MatX pclosestPoint_pz = boxR * plocalClosestPoint_pz;
	
	pdiff_pz = ppoint_pz - pclosestPoint_pz;

	return point - closestPoint;											
}


double BoxInequalityConstraint::computeDistance(const Vec3& point,
                         const Vec3& boxCenter,
                         const Mat3& boxR,
                         const Vec3& boxSize) 
{
	minimumDistance = 1e19;
	Vec3 diff;
	double isInside = 1.0;

    diff = computeDifferenceWithClosestPoint(point, 
                                             isInside, 
                                             boxCenter,
                                             boxR,
                                             boxSize);
    const double diffSquared = diff.dot(diff);
    double distance = (diffSquared > Box::SQUARE_ROOT_THRESHOLD) ?
                            isInside * std::sqrt(diffSquared) : 
                            0.0;
    return distance;
}

double BoxInequalityConstraint::computeDistance(const Vec3& point,
                        const Vec3& boxCenter,
                        const Mat3& boxR,
                        const Vec3& boxSize,
                        const MatX& ppoint_pz)
{   
    /*
    Updates the member variable pdistance_pz
    */
	if (ppoint_pz.rows() != 3) {
		throw std::invalid_argument("ppoint_pz should have 3 rows");
	}

    if (ppoint_pz.cols() != 2 * model.nv) {
        throw std::invalid_argument("ppoint_pz should have 2*model.nv columns");
    }

	Vec3 diff;
	MatX pdiff_pz;
	double isInside = 1.0;
    double distance = 0.0;

    pdistance_pz.resize( ppoint_pz.cols() );
    diff = computeDifferenceWithClosestPoint(point, 
                                            ppoint_pz,
                                            pdiff_pz,
                                            isInside,
                                            boxCenter,
                                            boxR,
                                            boxSize);
    const double diffSquared = diff.dot(diff);
    if (diffSquared > Box::SQUARE_ROOT_THRESHOLD) {
        distance =  isInside * std::sqrt(diffSquared);
        pdistance_pz = isInside * diff.transpose() * pdiff_pz / std::sqrt(diffSquared);
    }
    else {
        distance = 0.0;
        pdistance_pz.setZero();
    }

    return distance;
}

