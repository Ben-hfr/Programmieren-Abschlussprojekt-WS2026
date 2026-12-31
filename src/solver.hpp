#ifndef SOLVER_HPP
#define SOLVER_HPP

#include <Eigen/Dense>
#include <vector>

// Using is like a typedef but can be used for templates as well
// ComputeMatrix is a dynamic-size matrix of doubles with row-major storage order
// ComputeVector is a dynamic-size vector of doubles
using ComputeMatrix = Eigen::Matrix<double, Eigen::Dynamic, Eigen::Dynamic, Eigen::RowMajor>;
using ComputeVector = Eigen::VectorXd;

ComputeMatrix kronecker_prod(const ComputeMatrix& K, const ComputeMatrix& O);

ComputeVector solve(ComputeMatrix K, ComputeVector force, const std::vector<int>& u_fixed_idx, double eps = 1e-9);

void test_case_horizontal();
void test_case_diagonal();

#endif  // SOLVER_HPP
