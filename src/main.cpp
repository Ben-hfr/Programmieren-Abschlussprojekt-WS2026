#include <iostream>
#include <vector>

#include "model.hpp"

// mcigraph.hpp vorerst nicht eingebunden: raylib definiert selbst ein 'struct Model',
// das mit unserer Klasse Model kollidiert (Umbenennung mit Ben abstimmen).

// Verschiebungen aller Knoten in der Konsole ausgeben
void print_displacements(const Model& model, const ComputeVector& u) {
    for (int row = 0; row < model.get_height(); ++row) {
        for (int col = 0; col < model.get_width(); ++col) {
            const int id = model.node_index(col, row);
            std::cout << "  Knoten " << id << " (" << col << "," << row << "): "
                      << "ux = " << u(2 * id) << ", uz = " << u(2 * id + 1) << std::endl;
        }
    }
}

// Test 1: eine horizontale Feder (k = 1 N/m), links Festlager, rechts Loslager in x.
// Mit F = 1 N in x muss sich der rechte Knoten um genau 1 m verschieben.
void test_single_spring() {
    std::cout << "--- Test 1: einzelne Feder ---" << std::endl;
    Model model(2, 1);
    model.node(0).set_support(SupportType::Fixed);
    model.node(1).set_support(SupportType::Roller_x);
    model.node(1).set_force(1.0, 0.0);

    ComputeMatrix K_g = model.assemble_global_stiffness();
    ComputeVector F = model.build_force_vector();
    std::vector<int> fixed = model.build_fixed_indices();
    ComputeVector u = solve(K_g, F, fixed);

    print_displacements(model, u);
    std::cout << "  erwartet: ux von Knoten 1 = 1" << std::endl << std::endl;
}

// Test 2: Kragbalken 5x3, linke Spalte eingespannt, Kraft unten rechts nach unten (+z).
// Erwartung: K_g symmetrisch, uz waechst nach rechts an.
// Danach wird der Mittelknoten deaktiviert, das System muss trotzdem loesbar bleiben.
void test_cantilever() {
    std::cout << "--- Test 2: Kragbalken 5x3 ---" << std::endl;
    Model model(5, 3);
    for (int row = 0; row < model.get_height(); ++row) {
        model.node_at(0, row).set_support(SupportType::Fixed);
    }
    model.node_at(4, 2).set_force(0.0, 1.0);

    ComputeMatrix K_g = model.assemble_global_stiffness();
    std::cout << "  K_g: " << K_g.rows() << " x " << K_g.cols()
              << ", Symmetriefehler = " << (K_g - K_g.transpose()).norm() << std::endl;

    ComputeVector F = model.build_force_vector();
    std::vector<int> fixed = model.build_fixed_indices();
    ComputeVector u = solve(K_g, F, fixed);
    print_displacements(model, u);

    std::cout << "  Knoten (2,1) deaktiviert:" << std::endl;
    model.node_at(2, 1).set_active(false);
    K_g = model.assemble_global_stiffness();
    fixed = model.build_fixed_indices();
    u = solve(K_g, F, fixed);
    print_displacements(model, u);
    std::cout << "  Loesung endlich: " << (u.allFinite() ? "ja" : "nein") << std::endl << std::endl;
}

int main() {
    test_single_spring();
    test_cantilever();
    return 0;
}
