#ifndef OPTIMIZER_HPP
#define OPTIMIZER_HPP

#include <vector>

#include "model.hpp"
#include "solver.hpp"

// Optimizer fuehrt die Topologieoptimierung auf einem bestehenden Model aus.
// Er haelt nur eine Referenz auf das Model, das Model muss also laenger leben als der Optimizer.
class Optimizer
{
public:
    Optimizer(Model& model);

    // K_g * u = F aufstellen und nach den Verschiebungen u loesen
    void solve_displacements();

    // Verformungsenergie [J] jeder aktiven Feder berechnen und je zur Haelfte
    // auf die beiden Endknoten verteilen. Setzt ein vorher geloestes u voraus.
    void compute_energies();

    // Alle entfernbaren Knoten-IDs, aufsteigend nach Knotenenergie sortiert.
    // Entfernbar = aktiv und weder Lager- noch Lastknoten.
    std::vector<int> find_removal_candidates() const;

    // Anzahl Knoten, die in dieser Iteration entfernt werden sollen.
    // iteration: Nummer der Iteration ab 0, nodes_to_remove: fehlende Knoten bis zur Soll-Masse
    int compute_removal_count(int iteration, int nodes_to_remove) const;

    // Integritaetspruefung: darf der Knoten entfernt werden, ohne dass die Struktur
    // zerfaellt oder ein Nachbarknoten instabil wird?
    bool can_remove(int id) const;

    // Geht die Kandidatenliste der Reihe nach durch und deaktiviert bis zu max_count
    // Knoten, die die Integritaetspruefung bestehen. Rueckgabe: entfernte Knoten-IDs
    std::vector<int> remove_nodes(const std::vector<int>& candidates, int max_count);

    // Sicherheitsnetz gegen Gelenke/Mechanismen: false, wenn u nicht endlich oder
    // unplausibel gross ist (K_g war dann (fast) singulaer)
    bool has_valid_displacements() const;

    // getter
    const ComputeVector& get_displacements() const { return u_; }
    double get_total_energy() const { return total_energy_; }

private:
    // true, wenn der Knoten ein Lager oder eine Kraft hat (darf nie entfernt werden)
    bool is_protected(int id) const;

    // true, wenn ohne removed_id alle aktiven Knoten von einem Lager aus erreichbar sind (BFS)
    bool is_connected_without(int removed_id) const;

    // true, wenn jeder aktive Nachbar von removed_id (ausser Festlagern) danach noch
    // mindestens zwei nicht parallele Federn hat
    bool neighbors_stay_stable(int removed_id) const;
    bool has_two_independent_springs(int id, int removed_id) const;

    Model& model_;              // Model, auf dem gearbeitet wird
    std::vector<std::vector<int>> neighbors_; // neighbors_[id] = alle per Feder verbundenen Knoten
    ComputeVector u_;           // Verschiebungsvektor [m], Laenge 2N
    double total_energy_ = 0.0; // Summe aller Federenergien [J]

    double removal_fraction_ = 0.02; // max. Anteil aller Knoten, der pro Iteration entfernt wird
    int ramp_iterations_ = 5;        // Iterationen, bis dieser Maximalwert erreicht ist
    double max_displacement_ = 1e6;  // ab dieser Verschiebung [m] gilt die Struktur als Mechanismus
};

#endif // OPTIMIZER_HPP
