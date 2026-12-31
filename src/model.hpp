#ifndef MODEL_HPP
#define MODEL_HPP

#include <vector>

#include "solver.hpp"

// Lagerarten und gesperrte Freiheitsgrade (DOF ux = 2*id, uz = 2*id + 1):
//   None     -> nichts gesperrt
//   Fixed    -> ux und uz gesperrt (Festlager)
//   Roller_x -> rollt in x-Richtung, nur uz gesperrt (z. B. MBB-Lager rechts unten)
//   Roller_z -> rollt in z-Richtung, nur ux gesperrt (z. B. MBB-Symmetrierand links)
enum class SupportType
{
    None,
    Fixed,    // Festlager
    Roller_x, // Loslager in x-Richtung
    Roller_z  // Loslager in z-Richtung
};

class Node
// Node class represents a point in the model with coordinates, forces, energy, and support type.
// It provides getter and setter methods to access and modify its properties.
{
public:
    Node(double x = 0.0, double z = 0.0);

    // getter
    double getX() const { return x_; }
    double getZ() const { return z_; }
    double getFx() const { return fx_; }
    double getFz() const { return fz_; }
    double getEnergy() const { return energy_; }
    bool get_active() const { return active_; }
    SupportType get_support_type() const { return support_type_; }

    // setter
    void set_active(bool active) { active_ = active; }
    void set_support(SupportType support) { support_type_ = support; }
    void set_force(double fx, double fz)
    {
        fx_ = fx;
        fz_ = fz;
    }
    void set_energy(double energy) { energy_ = energy; }
    void add_energy(double delta) { energy_ += delta; }

private:
    double x_ = 0.0;
    double z_ = 0.0;
    double fx_ = 0.0;
    double fz_ = 0.0;
    double energy_ = 0.0;
    bool active_ = true;
    SupportType support_type_ = SupportType::None;
};

class Spring
// Spring class represents a spring connecting two nodes in the model.
// It stores endpoint node indices, stiffness, and strain energy.
{
public:
    Spring(int i, int j, double k);

    // getter
    int get_i() const { return i_; }
    int get_j() const { return j_; }
    double get_k() const { return k_; }
    double get_energy() const { return energy_; }

    // setter
    void set_energy(double energy) { energy_ = energy; }
    void add_energy(double delta) { energy_ += delta; } //increment energy by delta

private:
    int i_;
    int j_;
    double k_;
    double energy_ = 0.0;
};

class Model
{
public:
    Model(int width, int height);

    // getter
    int get_width() const { return width_; }
    int get_height() const { return height_; }
    int node_index(int col, int row) const { return row * width_ + col; }

    Node& node(int idx) { return nodes_[idx]; }
    const Node& node(int idx) const { return nodes_[idx]; }
    Node& node_at(int col, int row) { return nodes_[node_index(col, row)]; }
    const Node& node_at(int col, int row) const { return nodes_[node_index(col, row)]; }

    std::vector<Node>& nodes() { return nodes_; }
    const std::vector<Node>& nodes() const { return nodes_; }
    std::vector<Spring>& springs() { return springs_; }
    const std::vector<Spring>& springs() const { return springs_; }

    // Feder ist nur aktiv, wenn beide Endknoten aktiv sind
    bool is_spring_active(const Spring& s) const;

    // Matrix- und Vektor-Erzeugung für den Solver
    ComputeMatrix element_stiffness(const Spring& s) const;
    ComputeMatrix assemble_global_stiffness() const;
    ComputeVector build_force_vector() const;
    std::vector<int> build_fixed_indices() const;

private:
    // Build the model based on width and height. Private method to be called in the constructor
    // to ensure the model is built correctly.
    void build_model();

    int width_;
    int height_;
    std::vector<Node> nodes_; // Vector of nodes in the model
    std::vector<Spring> springs_; // Vector of springs in the model
};

#endif // MODEL_HPP
