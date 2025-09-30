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
	pdistance_pz_pz = MatX::Zero(2 * model.nv, 2 * model.nv);
}

BoxInequalityConstraint::BoxInequalityConstraint(const Model& model_inp, const Vec3& boxCenter, 
        const Mat3& boxR, const Vec3& boxSize): model(model_inp),
                                                mBoxCenter(boxCenter),
                                                mBoxR(boxR),
                                                mBoxSize(boxSize)
{
    pdistance_pz = VecX::Zero(2 * model.nv);
	pdistance_pz_pz = MatX::Zero(2 * model.nv, 2 * model.nv);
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
	// // std::cout << "point: " << point << std::endl;
	// // std::cout << "boxCenter: " << boxCenter << std::endl;
	// // std::cout << "boxR: " << boxR << std::endl;
	// // std::cout << "boxSize: " << boxSize << std::endl;
	// // std::cout << "jointShereRadius: " << jointShereRadius << std::endl;
	// // std::cout << "distance: " << distance << std::endl;

    return -(distance -  jointShereRadius ); // because we want g<0
}

//THis one not used; it is used in constraint checker tho
double BoxInequalityConstraint::compute_value(const Vec3& point, const double jointShereRadius)
{
    const double distance = computeDistance(point,
                        mBoxCenter,
                        mBoxR,
                        mBoxSize);
	// std::cout << "point: " << point << std::endl;
	// std::cout << "mBoxCenter: " << mBoxCenter << std::endl;
	// std::cout << "mBoxR: " << mBoxR << std::endl;
	// std::cout << "mBoxSize: " << mBoxSize << std::endl;
	// std::cout << "jointShereRadius: " << jointShereRadius << std::endl;
	std::cout << "distance: " << distance << std::endl;
    return -(distance -  jointShereRadius); // because we want g<0
}

Eigen::VectorXd BoxInequalityConstraint::compute_derivative(const VecX& point, const MatX& ppoint_pz)
{
    const double distance = computeDistance(point,
                         mBoxCenter,
                         mBoxR,
                         mBoxSize,
                         ppoint_pz);
    return -pdistance_pz; // because we want g<0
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
    return -pdistance_pz; // because we want g<0
}

std::pair<Eigen::VectorXd, Eigen::MatrixXd> BoxInequalityConstraint::compute_derivative_hessian(const VecX& point,
                            const Vec3& boxCenter,
                            const Mat3& boxR,
                            const Vec3& boxSize,
                            const MatX& ppoint_pz,
                            const Eigen::Array<MatX, 3, 1>& ppoint_pz_pz
                            )
{	
	// std::cout << "Entered compute_derivative_hessian" << std::endl;
	computeDistance(point, 
					ppoint_pz,
					ppoint_pz_pz,
					boxCenter,
					boxR,
					boxSize);
	// std::cout << "after compute distance" << std::endl;
	return std::make_pair(-pdistance_pz, -pdistance_pz_pz); // we want g<0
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

		//Clamping points if outside the box, along each axis
		localClosestPoint(i) = std::max(-boxSize(i) / 2.0, std::min(localPoint(i), boxSize(i) / 2.0));

		//If any coordinate had to be clamped, the point was outside the box along that axis.
		if (localClosestPoint(i) != localPoint(i)) {
			isInside = 1.0; //This means that point is outside the box
		}
	}

	// The point is inside the box, find the closest point on the surface of the box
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
		//snap one coordinate to the chosen face, given by faceIndex
		/*f directionIndex == 0 → assign -boxSize/2 (the negative face).

		Otherwise (directionIndex == 1) → assign +boxSize/2 (the positive face).*/
		localClosestPoint(faceIndex) = (directionIndex == 0) ? 
											-boxSize(faceIndex) / 2.0 : 
											boxSize(faceIndex) / 2.0;
	}

	// Transform the closest point from the local frame to the global frame
	Vec3 closestPoint = boxR * localClosestPoint + boxCenter;
	// // std::cout << "closestPoint: " << closestPoint << std::endl;
	// // std::cout << "boxR * localClosestPoint: " << boxR * localClosestPoint << std::endl;
	// // std::cout << "isInside: " << isInside << std::endl;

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

	// std::cout << "Entered computeDifferenceWithClosestPoint" << std::endl;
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

//HESSIAN VARIANT
Eigen::Vector3d BoxInequalityConstraint::computeDifferenceWithClosestPoint(const Vec3& point, 
                                                      const MatX& ppoint_pz,
                                                      const Eigen::Array<MatX, 3, 1>& ppoint_pz_pz,
                                                      MatX& pdiff_pz,
                                                      Eigen::Array<MatX, 3, 1>& pdiff_pz_pz,
                                                      double& isInside,
													  const Vec3& boxCenter,
														const Mat3& boxR,
														const Vec3& boxSize) const
{	
	// std::cout << "Entered computeDifferenceWithClosestPoint" << std::endl;
	pdiff_pz.resize(3, ppoint_pz.cols());	
	// std::cout << "pdiff_pz: " << pdiff_pz << std::endl;
	for (int i = 0; i < 3; i++) {
		pdiff_pz_pz(i).resize(ppoint_pz.cols(), ppoint_pz.cols());
	}

	// std::cout<< "after pdiff_pz_pz" << std::endl;

	// Compute the closest point in the local frame of the box
	Vec3 localPoint = boxR.transpose() * (point - boxCenter);
	MatX plocalPoint_pz = boxR.transpose() * ppoint_pz;
	Eigen::Array<MatX, 3, 1> plocalPoint_pz_pz;

	// std::cout << "before tensor product" << std::endl;
	Box::TensorProduct(boxR.transpose(), ppoint_pz_pz, plocalPoint_pz_pz);
	Vec3 localClosestPoint;
	MatX plocalClosestPoint_pz(3, ppoint_pz.cols());
	Eigen::Array<MatX, 3, 1> plocalClosestPoint_pz_pz;
	isInside = -1.0;

	double distancesWithFace[3][2];

	for (int i = 0; i < 3; i++) {
		distancesWithFace[i][0] = localPoint(i) + boxSize(i) / 2.0;
		distancesWithFace[i][1] = boxSize(i) / 2.0 - localPoint(i);

		if (localPoint(i) < -boxSize(i) / 2.0) {
			localClosestPoint(i) = -boxSize(i) / 2.0;
			isInside = 1.0;
			plocalClosestPoint_pz.row(i).setZero();
			plocalClosestPoint_pz_pz(i) = MatX::Zero(ppoint_pz.cols(), ppoint_pz.cols());
		}
		else if (localPoint(i) > boxSize(i) / 2.0) {
			localClosestPoint(i) = boxSize(i) / 2.0;
			isInside = 1.0;
			plocalClosestPoint_pz.row(i).setZero();
			plocalClosestPoint_pz_pz(i) = MatX::Zero(ppoint_pz.cols(), ppoint_pz.cols());
		}
		else {
			localClosestPoint(i) = localPoint(i);
			plocalClosestPoint_pz.row(i) = plocalPoint_pz.row(i);
			plocalClosestPoint_pz_pz(i) = plocalPoint_pz_pz(i);
		}
	}

	// std::cout << "before isInside" << std::endl;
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
		plocalClosestPoint_pz_pz(faceIndex).setZero();
	}

	// std::cout << "after isInside" << std::endl;
	// Transform the closest point from the local frame to the global frame
	Vec3 closestPoint = boxR * localClosestPoint + boxCenter;
	MatX pclosestPoint_pz = boxR * plocalClosestPoint_pz;
	Eigen::Array<MatX, 3, 1> pclosestPoint_pz_pz;
	Box::TensorProduct(boxR, plocalClosestPoint_pz_pz, pclosestPoint_pz_pz);

	// std::cout << "after second tensor product" << std::endl;

	pdiff_pz = ppoint_pz - pclosestPoint_pz;
	for (int i = 0; i < 3; i++) {
		pdiff_pz_pz(i) = ppoint_pz_pz(i) - pclosestPoint_pz_pz(i);
	}

	// std::cout << "before return point - closestPoint" << std::endl;
	return point - closestPoint;
}


double BoxInequalityConstraint::computeDistance(const Vec3& point,
                         const Vec3& boxCenter,
                         const Mat3& boxR,
                         const Vec3& boxSize) 
{
	Vec3 diff;
	double isInside = 1.0;

    diff = computeDifferenceWithClosestPoint(point, 
                                             isInside, 
                                             boxCenter,
                                             boxR,
                                             boxSize);
	// // std::cout << "diff: " << diff << std::endl;

    const double diffSquared = diff.dot(diff);
	// // std::cout << "diffSquared: " << diffSquared << std::endl;
    double distance = (diffSquared > Box::SQUARE_ROOT_THRESHOLD) ?
                            isInside * std::sqrt(diffSquared) : 
                            0.0;
	// // std::cout << "distance: " << distance << std::endl;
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

	// std::cout << "Entered computeDistance" << std::endl;
	Vec3 diff;
	MatX pdiff_pz;
	double isInside = 1.0;
    double distance = 0.0;

	// std::cout << "Before computeDifferenceWithClosestPoint" << std::endl;
    pdistance_pz.resize( ppoint_pz.cols() );

	// std::cout << "Before computeDifferenceWithClosestPoint" << std::endl;
    diff = computeDifferenceWithClosestPoint(point, 
                                            ppoint_pz,
                                            pdiff_pz,
                                            isInside,
                                            boxCenter,
                                            boxR,
                                            boxSize);
	// std::cout << "After computeDifferenceWithClosestPoint" << std::endl;

    const double diffSquared = diff.dot(diff);

    if (diffSquared > Box::SQUARE_ROOT_THRESHOLD) {
		// std::cout << "diffSquared: " << diffSquared << std::endl;
        distance =  isInside * std::sqrt(diffSquared);
        pdistance_pz = isInside * diff.transpose() * pdiff_pz / std::sqrt(diffSquared);
		// std::cout << "pdistance_pz: " << pdistance_pz << std::endl;
    }
    else {
        distance = 0.0;
        pdistance_pz.setZero();
		// For debugging purposes
		// pdistance_pz = isInside * diff.transpose() * pdiff_pz / (1e-6);
    }

    return distance;
}

void BoxInequalityConstraint::computeDistance(const Vec3& point, 
						const MatX& ppoint_pz,
						const Eigen::Array<MatX, 3, 1>& ppoint_pz_pz,
						const Vec3& boxCenter,
						const Mat3& boxR,
						const Vec3& boxSize)
{
	// std::cout << "Entered computeDistance" << std::endl;
	if (ppoint_pz.rows() != 3) {
		throw std::invalid_argument("ppoint_pz should have 3 rows");
	}

    if (ppoint_pz_pz(0).rows() != ppoint_pz.cols() || 
		ppoint_pz_pz(0).cols() != ppoint_pz.cols()) {
		throw std::invalid_argument("ppoint_pz_pz should have the same number of columns as ppoint_pz");
	}
	if (ppoint_pz_pz(1).rows() != ppoint_pz.cols() || 
		ppoint_pz_pz(1).cols() != ppoint_pz.cols()) {
		throw std::invalid_argument("ppoint_pz_pz should have the same number of columns as ppoint_pz");
	}
	if (ppoint_pz_pz(2).rows() != ppoint_pz.cols() || 
		ppoint_pz_pz(2).cols() != ppoint_pz.cols()) {
		throw std::invalid_argument("ppoint_pz_pz should have the same number of columns as ppoint_pz");
	}

	// std::cout << "After checking dimensions" << std::endl;
	Vec3 diff;
	MatX pdiff_pz;
	Eigen::Array<MatX, 3, 1> pdiff_pz_pz;
	double isInside = 1.0;

	// std::cout << "Before resize of pdistance_pz" << std::endl;
	pdistance_pz.resize( ppoint_pz.cols() );	
	// std::cout << "Before computeDifferenceWithClosestPoint" << std::endl;
	diff = computeDifferenceWithClosestPoint(point, 
                                             ppoint_pz,
                                             ppoint_pz_pz,
                                             pdiff_pz,
                                             pdiff_pz_pz,
                                             isInside,
											 boxCenter,
											 boxR,
											 boxSize);
	// std::cout << "after computeDifferenceWithClosestPoint" << std::endl;

	double diffSquared = diff.dot(diff);

	// std::cout << "diffSquared: " << diffSquared << std::endl;

	if (diffSquared > Box::SQUARE_ROOT_THRESHOLD) {
		// distance =  isInside * std::sqrt(diffSquared);

		// std::cout << "entered true part of if" << diff << std::endl;
		double dist = std::sqrt(diffSquared);

		// std::cout <<"before pdiffSquare_pz" << std::endl;

		// std::cout << "diff values" << diff << std::endl;
		// std::cout << "diff dimensions" << diff.rows() << " " << diff.cols() << std::endl;
		// std::cout << "pdiff_pz values" << pdiff_pz << std::endl;
		// std::cout << "pdiff_pz dimensions" << pdiff_pz.rows() << " " << pdiff_pz.cols() << std::endl;
		// std::cout <<"isInside" << isInside << std::endl;
		// std::cout << "dist value" << dist << std::endl;

		// MatX pdiffSquare_pz = diff.transpose() * pdiff_pz;
		VecX pdiffSquare_pz = pdiff_pz.transpose() * diff;
		// std::cout << "pdiffSquare_pz value: " << pdiffSquare_pz << std::endl;
		// std::cout << "pdiffSquare_pz dimensions: " << pdiffSquare_pz.rows() << " " << pdiffSquare_pz.cols() << std::endl;

		pdistance_pz = isInside * pdiffSquare_pz / dist;

		// std::cout << "before pdistance_pz_pz" << std::endl;
		mDistance = isInside * std::sqrt(diffSquared);

		// std::cout << "before pdiff_pz_pz" << std::endl;
		pdistance_pz_pz = pdiff_pz.transpose() * pdiff_pz / dist;
		
		// std::cout << "pdistance_pz_pz value: " << pdistance_pz_pz << std::endl;
		// std::cout << "pdistance_pz_pz dimensions: " << pdistance_pz_pz.rows() << " " << pdistance_pz_pz.cols() << std::endl;
		// std::cout << "pdiff_pz_pz(i) value" << pdiff_pz_pz(0) << std::endl;
		// std::cout << "pdiff_pz_pz(i) dimensions" << pdiff_pz_pz(0).rows() << " " << pdiff_pz_pz(0).cols() << std::endl;
		for (int i = 0; i < 3; i++) {
			pdistance_pz_pz += diff(i) * pdiff_pz_pz(i) / dist;
		}

		// std::cout << "before pdistance_pz_pz p2" << std::endl;


		pdistance_pz_pz -= pdiffSquare_pz * pdiffSquare_pz.transpose() / std::pow(diffSquared, 1.5);
		// std::cout << "after pdistance_pz_pz p2" << std::endl;
		pdistance_pz_pz *= isInside;

		// std::cout << "before return" << std::endl;

	}
	else {
		// std::cout << "entered false part of if" << std::endl;
		pdistance_pz.setZero();
		pdistance_pz_pz.setZero();
		// std::cout << "before return p2" << std::endl;
	}

}