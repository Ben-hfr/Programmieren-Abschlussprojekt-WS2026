#ifndef SOLVER_HPP
#define SOLVER_HPP

#include <Eigen/Dense>
#include <vector>

// Using is like a typedef but can be used for templates as well
// ComputeMatrix is a dynamic-size matrix of doubles with row-major storage order
// ComputeVector is a dynamic-size vector of doubles
using ComputeMatrix = Eigen::Matrix<double, Eigen::Dynamic, Eigen::Dynamic, Eigen::RowMajor>;
using ComputeVector = Eigen::VectorXd;

class Model;

ComputeMatrix kronecker_prod(const ComputeMatrix& K, const ComputeMatrix& O);

ComputeVector solve(ComputeMatrix K, ComputeVector force, const std::vector<int>& u_fixed_idx, double eps = 1e-9);

// Loest K_g * u = F fuer ein Model mit duennbesetzter Matrix (Eigen::SparseMatrix + SimplicialLDLT).
//simplicialLDLT ist ein Cholesky-Faktorisation-Algorithmus fuer Sparse-Matrizen. er löst das Gleichungssystem effizient, wenn die Matrix positiv definit ist.
//speichert nur die nicht-null Elemente der Steifigkeitsmatrix, die durch die aktiven Federn im Modell erzeugt werden.
// Fuer groessere Gitter deutlich schneller und speichersparender als solve().
ComputeVector solve_model_sparse(const Model& model, double eps = 1e-9);

#endif  // SOLVER_HPP
