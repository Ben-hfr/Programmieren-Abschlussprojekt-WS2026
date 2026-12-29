#include "optimizer.hpp"

#include <iostream>
#include <vector>
// Liste an Referenzen, sonst wird mit kopien gearbeitet
Optimizer::Optimizer(Model& model) : model_(model) {}

// Setzt die schritte zusammen und löst diese
// Zwischenergebenis wird in u_ gespeichert für compute_energies
// u_ kann später für GUI genutzt werden
void Optimizer::solve_displacements() {
    ComputeMatrix K_g = model_.assemble_global_stiffness();
    ComputeVector F = model_.build_force_vector();
    std::vector<int> fixed = model_.build_fixed_indices();
    u_ = solve(K_g, F, fixed);
}

void Optimizer::compute_energies() {
    // lokale Referenzen -> kürzer zu schreiben :)
    std::vector<Node>& nodes = model_.nodes();
    std::vector<Spring>& springs = model_.springs();

    // Ohne passendes u (z. B. solve_displacements() vergessen) kann nichts berechnet werden
    if (u_.size() != 2 * static_cast<int>(nodes.size())) {
        std::cerr << "Fehler: zuerst solve_displacements() aufrufen." << std::endl;
        return;
    }

    // Energien aus der vorherigen Iteration zuruecksetzen
    for (Node& n : nodes) {
        n.set_energy(0.0);
    }
    total_energy_ = 0.0;

    for (Spring& s : springs) {
        s.set_energy(0.0);
        if (!model_.is_spring_active(s)) {
            continue;
        }

        const int i = s.get_i();
        const int j = s.get_j();

        // Verschiebungen der beiden Endknoten: [ux_i, uz_i, ux_j, uz_j]
        ComputeVector u_e(4);
        u_e << u_(2 * i), u_(2 * i + 1), u_(2 * j), u_(2 * j + 1);

        // c = 1/2 * u_e^T * K_e * u_e
        ComputeMatrix K_e = model_.element_stiffness(s);
        const double c = 0.5 * u_e.dot(K_e * u_e);

        s.set_energy(c);
        total_energy_ += c;

        // Verformungsenergie gleichmaessig auf beide Endknoten aufteilen
        nodes[i].add_energy(0.5 * c);
        nodes[j].add_energy(0.5 * c);
    }
}
