#include "solver.hpp"

ComputeMatrix kronecker_prod(const ComputeMatrix& K, const ComputeMatrix& O) {
    ComputeMatrix result(2 * K.rows(), 2 * K.cols());

    for (Eigen::Index i = 0; i < K.rows(); ++i) {
        for (Eigen::Index j = 0; j < K.cols(); ++j) {
            result.block<2, 2>(2 * i, 2 * j) = K(i, j) * O;
        }
    }

    return result;
}

ComputeVector solve(ComputeMatrix K, ComputeVector force, const std::vector<int>& u_fixed_idx, double eps) {
    
    for (int d : u_fixed_idx) {
        K.row(d).setZero();
        K.col(d).setZero();
        K(d, d) = 1.0;
    }

    // Ku = f --> solve u = K^{-1} f numerically efficient
    ComputeVector u = K.ldlt().solve(force);

    // If the first solve produced non-finite values, retry with regularization.
    if (!u.allFinite()) {
        K.diagonal().array() += eps;
        u = K.ldlt().solve(force);
    }

    // Force fixed displacements
    for (int d : u_fixed_idx) {
        u(d) = 0.0;
    }

    return u;
}
