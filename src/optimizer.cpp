#include "optimizer.hpp"

#include <algorithm>
#include <cmath>
#include <iostream>
#include <queue>
#include <utility>
#include <vector>
// Liste an Referenzen, sonst wird mit kopien gearbeitet
// Im Rumpf wird einmalig die Nachbarschaftsliste aus den Federn aufgebaut.
// Die Federn aendern sich nie (nur aktiv/inaktiv ueber die Knoten), daher reicht das einmal.
Optimizer::Optimizer(Model& model) : model_(model) {
    neighbors_.resize(model_.nodes().size());
    blocked_.assign(model_.nodes().size(), false);
    for (const Spring& s : model_.springs()) {
        neighbors_[s.get_i()].push_back(s.get_j());
        neighbors_[s.get_j()].push_back(s.get_i());
    }
}

// Loest K_g * u = F mit dem schnellen Sparse-Solver und prueft danach das Kraeftegleichgewicht.
// Zwischenergebnis wird in u_ gespeichert fuer compute_energies und die GUI.
void Optimizer::solve_displacements() {
    u_ = solve_model_sparse(model_);

    const ComputeVector F = model_.build_force_vector();
    const std::vector<int> fixed = model_.build_fixed_indices();

    // Kraeftegleichgewicht an allen freien DOFs direkt ueber die Federkraefte pruefen (K_g * u = F),
    // ohne die grosse dichte 2N x 2N Matrix aufzubauen.
    if (u_.size() == F.size() && u_.allFinite()) {
        ComputeVector internal_forces = ComputeVector::Zero(F.size());
        for (const Spring& s : model_.springs()) {
            if (!model_.is_spring_active(s)) {
                continue;
            }
            const int i = s.get_i();
            const int j = s.get_j();
            ComputeVector u_e(4);
            u_e << u_(2 * i), u_(2 * i + 1), u_(2 * j), u_(2 * j + 1);

            const ComputeVector f_e = model_.element_stiffness(s) * u_e;
            internal_forces(2 * i)     += f_e(0);
            internal_forces(2 * i + 1) += f_e(1);
            internal_forces(2 * j)     += f_e(2);
            internal_forces(2 * j + 1) += f_e(3);
        }

        ComputeVector residual = internal_forces - F;
        for (int d : fixed) {
            residual(d) = 0.0;
        }
        const double force_scale = std::max(1.0, F.norm());
        equilibrium_error_ = residual.norm() / force_scale;
    }
    else {
        equilibrium_error_ = 1.0;
    }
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

// Kegel-Filter ueber einen kleinen Nachbarschaftsradius (Standard gegen Schachbrettmuster).
// Inaktive Gitterplaetze zaehlen mit Energie 0.0 in die Gewichtung, damit bestehende Loecher
// glatt wachsen statt ausgefranste 1-Knoten-Faeden stehen zu lassen.
std::vector<double> Optimizer::compute_filtered_energies() const {
    const int width = model_.get_width();
    const int height = model_.get_height();
    const int n_nodes = width * height;

    std::vector<double> raw(n_nodes, 0.0);
    for (int id = 0; id < n_nodes; ++id) {
        if (model_.node(id).get_active()) {
            raw[id] = model_.node(id).getEnergy();
        }
    }

    // Bei sehr kleinen Testgittern (z. B. 5x3) wuerde der Filter Ober- und Untergurt
    // vermischen -> dort ungefilterte Knotenenergien verwenden.
    if (width < 6 || height < 6 || filter_radius_ <= 1.0) {
        return raw;
    }

    std::vector<double> filtered(n_nodes, 0.0);
    const int max_offset = static_cast<int>(std::ceil(filter_radius_));

    for (int row = 0; row < height; ++row) {
        for (int col = 0; col < width; ++col) {
            const int id = model_.node_index(col, row);
            if (!model_.node(id).get_active()) {
                continue;
            }

            double weighted_sum = 0.0;
            double weight_total = 0.0;

            for (int dr = -max_offset; dr <= max_offset; ++dr) {
                const int nr = row + dr;
                if (nr < 0 || nr >= height) {
                    continue;
                }
                for (int dc = -max_offset; dc <= max_offset; ++dc) {
                    const int nc = col + dc;
                    if (nc < 0 || nc >= width) {
                        continue;
                    }
                    const double dist = std::hypot(static_cast<double>(dc), static_cast<double>(dr));
                    if (dist < filter_radius_) {
                        const double weight = filter_radius_ - dist;
                        weighted_sum += weight * raw[model_.node_index(nc, nr)];
                        weight_total += weight;
                    }
                }
            }

            filtered[id] = (weight_total > 0.0) ? (weighted_sum / weight_total) : raw[id];
        }
    }

    return filtered;
}

std::vector<int> Optimizer::find_removal_candidates() const {
    // lokale Referenzen -> kürzer zu schreiben :)
    const std::vector<Node>& nodes = model_.nodes();
    const int n_nodes = static_cast<int>(nodes.size());
    const std::vector<double> criterion = compute_filtered_energies();

    // Paare (Filterenergie, ID) sammeln. std::sort sortiert Paare nach dem ersten Eintrag,
    // bei gleicher Energie nach der ID.
    std::vector<std::pair<double, int>> energy_id;
    for (int id = 0; id < n_nodes; ++id) {
        if (!nodes[id].get_active() || is_protected(id) || blocked_[id]) {
            continue;
        }
        energy_id.push_back(std::make_pair(criterion[id], id));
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

bool Optimizer::is_connected_without(int removed_id) const {
    const std::vector<Node>& nodes = model_.nodes();
    const int n_nodes = static_cast<int>(nodes.size());

    // Aktive Knoten zaehlen (ohne den Kandidaten) und ein Lager als Startpunkt suchen
    // Kandidat wird nicht deaktiviert, sondern nur ausgeblendet. 
    // Dadurch ändert dieser nichts am Model
    int active_count = 0;
    int start = -1;
    for (int id = 0; id < n_nodes; ++id) {
        if (id == removed_id || !nodes[id].get_active()) {
            continue;
        }
        ++active_count;
        if (start == -1 && nodes[id].get_support_type() != SupportType::None) {
            start = id;
        }
    }
    if (start == -1) {
        return false; // ohne Lager kann keine Last abgetragen werden
    }

    // Breitensuche: alle Knoten markieren, die ueber aktive Federn erreichbar sind
    // Struktur = queue
    // alle knoten in queue 
    std::vector<bool> visited(n_nodes, false);
    std::queue<int> queue;
    queue.push(start);
    visited[start] = true;
    int reached = 1;
    // solange queue noch nicht leer
    while (!queue.empty()) {
        const int current = queue.front();
        queue.pop();

        for (int next : neighbors_[current]) {
            if (next == removed_id || visited[next] || !nodes[next].get_active()) {
                continue;
            }
            visited[next] = true; // verhindert, dass knoten mehrmals gezählt werden können
            ++reached;
            queue.push(next);
        }
    }

    // Zusammenhaengend, wenn jeder aktive Knoten erreicht wurde. Damit haengen auch alle
    // Lastknoten (immer aktiv) ueber einen Lastpfad an einem Lager.
    return reached == active_count;
}

bool Optimizer::has_two_independent_springs(int id, int removed_id) const {
    const std::vector<Node>& nodes = model_.nodes();

    // Alle Nachbarn sammeln, zu denen nach dem Entfernen noch eine aktive Feder fuehrt
    std::vector<int> others;
    for (int other : neighbors_[id]) {
        if (other != removed_id && nodes[other].get_active()) {
            others.push_back(other);
        }
    }

    // Zwei Federn sind unabhaengig, wenn ihre Richtungen nicht parallel sind
    // (2D-Kreuzprodukt ungleich 0). Eine Feder allein oder nur parallele Federn
    // koennen den Knoten nicht in beide Richtungen halten.
    const int n_others = static_cast<int>(others.size());
    for (int a = 0; a < n_others; ++a) {
        for (int b = a + 1; b < n_others; ++b) {
            const double dx_a = nodes[others[a]].getX() - nodes[id].getX();
            const double dz_a = nodes[others[a]].getZ() - nodes[id].getZ();
            const double dx_b = nodes[others[b]].getX() - nodes[id].getX();
            const double dz_b = nodes[others[b]].getZ() - nodes[id].getZ();
            const double cross = dx_a * dz_b - dz_a * dx_b;
            if (std::fabs(cross) > 1e-9) {
                return true;
            }
        }
    }
    return false;
}

bool Optimizer::are_neighbors(int a, int b) const {
    for (int nb : neighbors_[a]) {
        if (nb == b) {
            return true;
        }
    }
    return false;
}

// Prueft, ob nach dem Entfernen von removed_id jede aktive Feder im Umfeld noch
// zu mindestens einem aktiven Dreieck gehoert (verhindert Schachbrett-Scherengitter und lose Ketten).
bool Optimizer::springs_stay_triangulated(int removed_id) const {
    const std::vector<Node>& nodes = model_.nodes();

    for (int u : neighbors_[removed_id]) {
        if (u == removed_id || !nodes[u].get_active()) {
            continue;
        }
        for (int v : neighbors_[u]) {
            if (v == removed_id || !nodes[v].get_active()) {
                continue;
            }

            // Gemeinsamen aktiven Nachbarn w suchen, sodass (u, v, w) ein Dreieck bildet
            bool has_triangle = false;
            for (int w : neighbors_[u]) {
                if (w == removed_id || w == v || !nodes[w].get_active()) {
                    continue;
                }
                if (are_neighbors(v, w)) {
                    has_triangle = true;
                    break;
                }
            }
            if (!has_triangle) {
                return false;
            }
        }
    }
    return true;
}

    // fuehrt den stabilitäts check für die nachbarn aus 
    // 
bool Optimizer::neighbors_stay_stable(int removed_id) const {
    const std::vector<Node>& nodes = model_.nodes();

    for (int nb : neighbors_[removed_id]) {
        if (!nodes[nb].get_active() || nodes[nb].get_support_type() == SupportType::Fixed) {
            continue; // inaktive Knoten und Festlager muessen nicht gehalten werden
        }
        if (!has_two_independent_springs(nb, removed_id)) {
            return false;
        }
    }
    return springs_stay_triangulated(removed_id);
}

bool Optimizer::can_remove(int id) const {
    if (!model_.node(id).get_active() || is_protected(id)) {
        return false;
    }
    // Lokale Pruefung zuerst, weil sie viel billiger ist als die BFS ueber alle Knoten
    return neighbors_stay_stable(id) && is_connected_without(id);
}
    
std::vector<int> Optimizer::remove_nodes(const std::vector<int>& candidates, int max_count, int max_with_ties) {
    std::vector<int> removed;
    if (max_with_ties < max_count) {
        max_with_ties = max_count;
    }

    const std::vector<double> criterion = compute_filtered_energies();

    for (int id : candidates) {
        if (static_cast<int>(removed.size()) >= max_count) {
            if (static_cast<int>(removed.size()) >= max_with_ties || removed.empty()) {
                break;
            }
            // Symmetriepartner mit praktisch identischer Filterenergie noch mitnehmen,
            // damit eine ungerade Chargengroesse die Symmetrie nicht kuenstlich bricht.
            const double last_val = criterion[removed.back()];
            const double tol = 1e-9 * (1.0 + std::fabs(last_val));
            if (std::fabs(criterion[id] - last_val) > tol) {
                break;
            }
        }
        // Sofort deaktivieren, damit der naechste Kandidat gegen den neuen Zustand geprueft wird
        if (can_remove(id)) {
            model_.node(id).set_active(false);
            removed.push_back(id);
        }
    }
    return removed; // list der tatsächlich entfernten IDs 
}

bool Optimizer::has_valid_displacements() const {
    if (u_.size() == 0 || !u_.allFinite()) { //allFinite prüft auf inf oder NaN
        return false;
    }
    if (u_.cwiseAbs().maxCoeff() >= max_displacement_) { //cwiseAbs().maxCoeff() ergibt den groeßten Betrag aller Verschiebungen.
        return false;
    }
    return equilibrium_error_ < 1e-5;
}
// loest problem mit freien armen, welche umklappen konnten 
bool Optimizer::has_folding_mechanism(double prev_energy, int prev_mass, int removed_count) const {
    const std::vector<Node>& nodes = model_.nodes();
    const int n_nodes = static_cast<int>(nodes.size());

    double max_node_disp = 0.0;
    double max_load_disp = 0.0;

    for (int id = 0; id < n_nodes; ++id) {
        if (!nodes[id].get_active()) {
            continue;
        }
        const double disp = std::hypot(u_(2 * id), u_(2 * id + 1));
        max_node_disp = std::max(max_node_disp, disp);
        if (nodes[id].getFx() != 0.0 || nodes[id].getFz() != 0.0) {
            max_load_disp = std::max(max_load_disp, disp);
        }
    }

    // 1. Wenn unbelastete innere Stabelemente deutlich weiter ausschlagen als die Lastknoten,
    //    klappt im Inneren eine Gelenkkette seitlich oder nach oben weg.
    if (max_load_disp > 1e-12 && max_node_disp > 1.45 * max_load_disp) {
        return true;
    }

    // 2. Sprunghafter Anstieg der Gesamtenergie (1/2 * F^T * u) in einem einzigen Schritt
    //    deutet auf einen durchtrennten Hauptlastpfad oder ein Fast-Gelenk hin.
    if (prev_energy > 1e-12 && prev_mass > 0) {
        const double new_energy = 0.5 * model_.build_force_vector().dot(u_);
        const double mass_ratio = static_cast<double>(removed_count) / static_cast<double>(prev_mass);
        const double max_allowed_factor = 1.0 + std::max(0.35, 4.0 * mass_ratio);
        if (new_energy > prev_energy * max_allowed_factor) {
            return true;
        }
    }

    return false;
}

int Optimizer::get_mass() const {
    int mass = 0;
    for (const Node& n : model_.nodes()) {
        if (n.get_active()) {
            ++mass;
        }
    }
    return mass;
}

void Optimizer::undo_last_removal() {
    for (int id : last_removed_) {
        model_.node(id).set_active(true);
    }
}


// Prüft die eingabe
bool Optimizer::start(double mass_fraction) {
    if (mass_fraction <= 0.0 || mass_fraction >= 1.0) {
        status_ = "Massenfaktor muss zwischen 0 und 1 liegen";
        std::cerr << "Fehler: " << status_ << " (eingegeben: " << mass_fraction << ")" << std::endl;
        finished_ = true;
        return false;
    }

    const int initial_mass = get_mass();
    // Soll-Masse aufrunden, damit nie mehr als gewuenscht entfernt wird
    target_mass_ = static_cast<int>(std::ceil(mass_fraction * initial_mass));

    iteration_ = 0;
    batch_scale_ = 1.0;
    last_removed_.clear();
    blocked_.assign(model_.nodes().size(), false);
    energy_history_.clear();
    mass_history_.clear();

    // Ausgangsstruktur (Iteration 0) loesen, damit Verschiebungen und Energien
    // schon vor dem ersten Entfernungsschritt konsistent vorliegen (z. B. fuer die GUI)
    solve_displacements();
    if (!has_valid_displacements()) {
        status_ = "Ausgangsstruktur ist instabil, Lager pruefen";
        finished_ = true;
        return false;
    }
    compute_energies();
    energy_history_.push_back(total_energy_);
    mass_history_.push_back(initial_mass);

    if (initial_mass <= target_mass_) {
        status_ = "Soll-Masse bereits erreicht";
        finished_ = true;
        return true;
    }

    finished_ = false;
    status_ = "Optimierung bereit";
    return true;
}
// wichtig! am ende jedes aufrufes von Step ist die sturkur stabil
// gut für GUI damit werden nur stabile zustände gezeichnet 
void Optimizer::step() {
    if (finished_) {
        return;
    }

    const int prev_mass = get_mass();
    const double prev_energy = total_energy_;
    const int nodes_to_remove = prev_mass - target_mass_;
    if (nodes_to_remove <= 0) {
        status_ = "Soll-Masse erreicht";
        finished_ = true;
        return;
    }

    // Kandidaten entfernen und sofort pruefen, ob die neue Struktur stabil loesbar ist.
    // Falls ein Gelenk entsteht, wird die Charge zurueckgenommen und kleiner wiederholt.
    bool had_rollback = false;
    while (true) {
        const std::vector<int> candidates = find_removal_candidates();
        int count = static_cast<int>(compute_removal_count(iteration_, nodes_to_remove) * batch_scale_);
        if (count < 1) {
            count = 1;
        }

        const int tie_limit = had_rollback ? count : nodes_to_remove;
        last_removed_ = remove_nodes(candidates, count, tie_limit);
        if (last_removed_.empty()) {
            // Nach eventuellen Fehlversuchen gueltige Verschiebungen wiederherstellen
            solve_displacements();
            compute_energies();
            status_ = "Keine entfernbaren Knoten mehr, Soll-Masse nicht erreichbar";
            finished_ = true;
            return;
        }

        solve_displacements();
        const int removed_count = static_cast<int>(last_removed_.size());
        if (has_valid_displacements() && !has_folding_mechanism(prev_energy, prev_mass, removed_count)) {
            if (!had_rollback && batch_scale_ < 1.0) {
                batch_scale_ = std::min(1.0, batch_scale_ * 2.0);
            }
            break;
        }

        // Gelenk erkannt: letzte Charge rueckgaengig machen.
        // Die Knotenenergien im Model stammen noch aus dem letzten gueltigen Stand.
        had_rollback = true;
        undo_last_removal();
        if (last_removed_.size() == 1) {
            blocked_[last_removed_[0]] = true; // einzelner Knoten erzeugt Gelenk, dann dauerhaft sperren
        }
        else {
            const double min_scale = 1.0 / std::max(1.0, static_cast<double>(model_.nodes().size()));
            batch_scale_ = std::max(min_scale, batch_scale_ * 0.5); // naechster Versuch mit halb so vielen Knoten
        }
        last_removed_.clear();
    }

    // Energien passend zur neuen Struktur aktualisieren und Verlauf speichern
    compute_energies();
    ++iteration_;
    const int current_mass = get_mass();
    energy_history_.push_back(total_energy_);
    mass_history_.push_back(current_mass);

    if (current_mass <= target_mass_) {
        status_ = "Soll-Masse erreicht";
        finished_ = true;
    }
    else if (had_rollback) {
        status_ = "Gelenk abgefangen, kleinere Charge entfernt";
    }
    else {
        status_ = "Optimierung laeuft";
    }
}

void Optimizer::run(double mass_fraction) {
    if (!start(mass_fraction)) {
        return;
    }
    std::cout << "  Start (Iteration 0): Masse " << get_mass()
              << " kg, Soll " << target_mass_ << " kg, Energie " << total_energy_ << " J" << std::endl;

    while (!finished_) {
        step();
        std::cout << "  Iteration " << iteration_ << ": Masse " << get_mass()
                  << " kg, Energie " << total_energy_ << " J (" << status_ << ")" << std::endl;
    }
}
