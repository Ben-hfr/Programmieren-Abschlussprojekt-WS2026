#include "model.hpp"
#include <iostream>
#include <cmath>

//maybe make the build method private and only open the build method via Model::Model(int width, int height) constructor

//Model::Build_Model(int width, int height):
//constructor initializes the node's coordinates with default values of 0.0 for both x and z.
Node::Node(double x, double z) : x_(x), z_(z) {} 
//constructor initializes the spring's endpoint node indices and stiffness.
Spring::Spring(int i, int j, double k) : i_(i), j_(j), k_(k) {} 
//constructor initializes the model's width and height, and then calls the build_model() method to construct the model based on these dimensions.
Model::Model(int width, int height) : width_(width), height_(height) { 
    build_model();
}

// Build the model based on width and height. Private method to be called in the constructor
void Model::build_model() {
    // Create nodes
    nodes_.clear(); // Clear any existing nodes before building the model
    springs_.clear(); // Clear any existing springs before building the model

    nodes_.reserve(width_ * height_);
    for (int row = 0; row < height_; ++row) {
        for (int col = 0; col < width_; ++col) {
            nodes_.emplace_back(col, row); // Initialize nodes with their coordinates
        }
    }

    const double k_axial = 1.0;
    const double k_diag  = 1.0 / std::sqrt(2.0);

    // Create springs
    // Iterate through each node and create springs to its right, below, and diagonally adjacent nodes
    for (int row = 0; row < height_; ++row) {
        for (int col = 0; col < width_; ++col) {
            int i = node_index(col, row);

            // horizontal (rechts)
            if (col + 1 < width_) {
                springs_.emplace_back(i, node_index(col + 1, row), k_axial);
            }
            // vertikal (unten)
            if (row + 1 < height_) {
                springs_.emplace_back(i, node_index(col, row + 1), k_axial);
            }
            // diagonal (rechts unten)
            if (col + 1 < width_ && row + 1 < height_) {
                springs_.emplace_back(i, node_index(col + 1, row + 1), k_diag);
            }
            // diagonal (links unten)
            if (col - 1 >= 0 && row + 1 < height_) {
                springs_.emplace_back(i, node_index(col - 1, row + 1), k_diag);
            }
        }
    }   
}

// Set boundary conditions for the nodes
// This method sets the support type for the nodes at the left and right boundaries of the model.
ComputeMatrix Model::element_stiffness(const Spring& s) const {
    const Node& node_i = nodes_[s.get_i()]; // Access the first endpoint node of the spring
    const Node& node_j = nodes_[s.get_j()]; // Access the second endpoint node of the spring

    ComputeVector e_n(2); // Create a 2D vector to represent the spring's direction
    e_n << (node_j.getX() - node_i.getX()), (node_j.getZ() - node_i.getZ()); // Calculate the direction vector from node_i to node_j
    if (e_n.norm() > 0) {
        e_n.normalize(); // Normalize the direction vector to unit length
    }
    else {
        std::cerr << "Warning: Zero-length spring between nodes " << s.get_i() << " and " << s.get_j() << std::endl;
        // To-Do: impelement error handling for zero-length spring
    }

    ComputeMatrix O = e_n * e_n.transpose(); // Compute the outer product of the direction vector with itself
    ComputeMatrix K(2, 2); // Create a 2x2 matrix to represent the spring's stiffness
    K << s.get_k(), -s.get_k(), -s.get_k(), s.get_k(); // Fill the stiffness matrix based on the spring's stiffness

    return kronecker_prod(K, O);
}

bool Model::is_spring_active(const Spring& s) const {
    return nodes_[s.get_i()].get_active() && nodes_[s.get_j()].get_active();
}

// Globale Steifigkeitsmatrix K_g (2N x 2N) aus allen aktiven Federn zusammensetzen.
// Die 4x4-Elementmatrix besteht aus vier 2x2-Bloecken, die an den DOF-Positionen
// der beiden Endknoten i und j auf K_g aufaddiert werden.
ComputeMatrix Model::assemble_global_stiffness() const {
    const int n_dofs = 2 * static_cast<int>(nodes_.size());
    ComputeMatrix K_g = ComputeMatrix::Zero(n_dofs, n_dofs);

    for (const Spring& s : springs_) {
        if (!is_spring_active(s)) {
            continue;
        }

        ComputeMatrix K_e = element_stiffness(s);
        const int dof_i = 2 * s.get_i(); // erster DOF (ux) von Knoten i
        const int dof_j = 2 * s.get_j(); // erster DOF (ux) von Knoten j

        K_g.block<2, 2>(dof_i, dof_i) += K_e.block<2, 2>(0, 0);
        K_g.block<2, 2>(dof_i, dof_j) += K_e.block<2, 2>(0, 2);
        K_g.block<2, 2>(dof_j, dof_i) += K_e.block<2, 2>(2, 0);
        K_g.block<2, 2>(dof_j, dof_j) += K_e.block<2, 2>(2, 2);
    }

    return K_g;
}

// Kraftvektor F (2N) aus den Knotenkraeften [N] aufbauen: F = [fx_0, fz_0, fx_1, fz_1, ...]
ComputeVector Model::build_force_vector() const {
    const int n_nodes = static_cast<int>(nodes_.size());
    ComputeVector F = ComputeVector::Zero(2 * n_nodes);

    for (int id = 0; id < n_nodes; ++id) {
        F(2 * id)     = nodes_[id].getFx();
        F(2 * id + 1) = nodes_[id].getFz();
    }

    return F;
}

// Liste aller gesperrten DOFs fuer solve().
// Inaktive Knoten werden komplett gesperrt, sonst haetten ihre DOFs keine
// Steifigkeit und K_g waere singulaer.
std::vector<int> Model::build_fixed_indices() const {
    std::vector<int> fixed;
    const int n_nodes = static_cast<int>(nodes_.size());

    for (int id = 0; id < n_nodes; ++id) {
        const Node& n = nodes_[id];
        const int dof_x = 2 * id;
        const int dof_z = 2 * id + 1;

        if (!n.get_active()) {
            fixed.push_back(dof_x);
            fixed.push_back(dof_z);
            continue;
        }

        switch (n.get_support_type()) {
            case SupportType::Fixed:
                fixed.push_back(dof_x);
                fixed.push_back(dof_z);
                break;
            case SupportType::Roller_x: // rollt in x -> nur z gesperrt
                fixed.push_back(dof_z);
                break;
            case SupportType::Roller_z: // rollt in z -> nur x gesperrt
                fixed.push_back(dof_x);
                break;
            case SupportType::None:
                break;
        }
    }

    return fixed;
}
