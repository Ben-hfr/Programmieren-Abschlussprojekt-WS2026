#include "solver.hpp"

#include <Eigen/Sparse>

#include "model.hpp"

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

//K_g Matrix wird als Sparse-Matrix aufgebaut, um Speicherplatz zu sparen und die Berechnung zu beschleunigen.
//sie beinhaltet nur die nicht-null Elemente der Steifigkeitsmatrix, die durch die aktiven Federn im Modell erzeugt werden.
ComputeVector solve_model_sparse(const Model& model, double eps) {
    using SparseMat = Eigen::SparseMatrix<double>;
    using Triplet = Eigen::Triplet<double>;

    const int n_nodes = static_cast<int>(model.nodes().size());
    const int n_dofs = 2 * n_nodes;

    const std::vector<int> fixed = model.build_fixed_indices();
    std::vector<char> is_fixed(n_dofs, 0);
    for (int d : fixed) {
        is_fixed[d] = 1;
    }
    // Sparse-Matrix-Triplets fuer die nicht-null Elemente der globalen Steifigkeitsmatrix K_g
    //wird als triplet Liste aufgebaut, die spaeter in eine SparseMatrix umgewandelt wird.
    std::vector<Triplet> triplets;
    triplets.reserve(model.springs().size() * 16 + fixed.size());

    // Globale Steifigkeitsmatrix K_g als Sparse-Matrix aufbauen.
    // Fixierte Zeilen und Spalten werden direkt uebersprungen (fixiert = 0).
    for (const Spring& s : model.springs()) {
        if (!model.is_spring_active(s)) {
            continue;
        }
        // Elementmatrix K_e fuer die Feder s berechnen
        const ComputeMatrix K_e = model.element_stiffness(s);
        // Die 4x4-Elementmatrix K_e wird an den entsprechenden DOF-Positionen in K_g aufaddiert.
        const int dofs[4] = {
            2 * s.get_i(), 2 * s.get_i() + 1,
            2 * s.get_j(), 2 * s.get_j() + 1
        };
        // Nur die nicht-fixierten Zeilen und Spalten werden in die Sparse-Matrix aufgenommen.
        for (int r = 0; r < 4; ++r) {
            if (is_fixed[dofs[r]]) continue;
            for (int c = 0; c < 4; ++c) {
                if (is_fixed[dofs[c]]) continue;
                const double val = K_e(r, c);
                if (val != 0.0) {
                    triplets.emplace_back(dofs[r], dofs[c], val);
                }
            }
        }
    }

    for (int d : fixed) {
        triplets.emplace_back(d, d, 1.0);
    }
    // Sparse-Matrix K_g aus den Triplets erstellen
    SparseMat K_g(n_dofs, n_dofs);
    K_g.setFromTriplets(triplets.begin(), triplets.end());

    // Kraftvektor F aufbauen und fixierte DOFs auf 0 setzen
    ComputeVector F = model.build_force_vector();
    for (int d : fixed) {
        F(d) = 0.0;
    }
    // Sparse Cholesky-Faktorisation und Loesung des Gleichungssystems K_g * u = F
    Eigen::SimplicialLDLT<SparseMat> solver;
    solver.compute(K_g);
    // Wenn die Faktorisierung erfolgreich war, loese das Gleichungssystem
    ComputeVector u = ComputeVector::Zero(n_dofs);
    if (solver.info() == Eigen::Success) {
        u = solver.solve(F);
    }

    // Wenn die Loesung nicht erfolgreich war, versuche es erneut mit Regularisierung (eps)
    // Regularisierung: K_g + eps * I, um die Matrix positiv definit zu machen
    if (solver.info() != Eigen::Success || !u.allFinite()) {
        SparseMat eye(n_dofs, n_dofs);
        eye.setIdentity();
        solver.compute(K_g + eps * eye);
        if (solver.info() == Eigen::Success) {
            u = solver.solve(F);
        } else {
            u.setZero();
        }
    }

    // Fixierte Verschiebungen erneut auf 0 setzen, um numerische Fehler zu vermeiden
    for (int d : fixed) {
        u(d) = 0.0;
    }
    
    // Wenn die Loesung immer noch nicht erfolgreich war, gebe einen Nullvektor zurueck
    return u;
}
