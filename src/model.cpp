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