#include "optimizer.hpp"

#include <algorithm>
#include <iostream>
#include <utility>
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

// Lager und Lastknoten 
// Diese dürfen nicht entfent werden
bool Optimizer::is_protected(int id) const {
    const Node& n = model_.node(id);
    const bool has_support = n.get_support_type() != SupportType::None;
    // Gleitkomma wird mit 0.0 Verglichen. Hier in ordnung weil nichtz gerechnet wird. Entweder Null oder =! 0
    const bool has_force = n.getFx() != 0.0 || n.getFz() != 0.0;
    return has_support || has_force;
}

std::vector<int> Optimizer::find_removal_candidates() const {
    // lokale Referenzen -> kürzer zu schreiben :)
    const std::vector<Node>& nodes = model_.nodes();
    const int n_nodes = static_cast<int>(nodes.size());

    // Paare (Energie, ID) sammeln. std::sort sortiert Paare nach dem ersten Eintrag,
    // bei gleicher Energie nach der ID.
    std::vector<std::pair<double, int>> energy_id;
    for (int id = 0; id < n_nodes; ++id) {
        if (!nodes[id].get_active() || is_protected(id)) {
            continue;
        }
        energy_id.push_back(std::make_pair(nodes[id].getEnergy(), id));
    }

    //vergleicht nach Energie(.first), wenn diese gleich, dann nach der ID (.second)
    // den ganzen Vektor sortieren 
    std::sort(energy_id.begin(), energy_id.end());

    // Nur die IDs zurueckgeben, kleinste Energie zuerst
    std::vector<int> candidates;
    for (const std::pair<double, int>& entry : energy_id) {
        candidates.push_back(entry.second);
    }
    return candidates;
}

int Optimizer::compute_removal_count(int iteration, int nodes_to_remove) const {
    if (nodes_to_remove <= 0) {
        return 0;
    }

    // Maximal entfernte Knoten pro Iteration, mindestens 1
    const int n_nodes = static_cast<int>(model_.nodes().size());
    int max_count = static_cast<int>(removal_fraction_ * n_nodes);
    if (max_count < 1) {
        max_count = 1;
    }

    // In den ersten Iterationen linear hochfahren, damit sich die Struktur setzen kann
    int count = max_count * (iteration + 1) / ramp_iterations_;
    if (count < 1) {
        count = 1;
    }
    if (count > max_count) {
        count = max_count;
    }

    // Nicht ueber die Soll-Masse hinaus entfernen
    if (count > nodes_to_remove) {
        count = nodes_to_remove;
    }
    return count;
}
