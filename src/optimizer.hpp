#ifndef OPTIMIZER_HPP
#define OPTIMIZER_HPP

#include <string>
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
    // Knoten, die die Integritaetspruefung bestehen. Falls max_with_ties > max_count,
    // werden symmetrische Partner mit exakt gleicher Filterenergie noch mitgenommen.
    std::vector<int> remove_nodes(const std::vector<int>& candidates, int max_count, int max_with_ties = -1);

    // Sicherheitsnetz gegen Gelenke/Mechanismen: false, wenn u nicht endlich,
    // unplausibel gross oder das Kraeftegleichgewicht K_g * u = F verletzt ist
    bool has_valid_displacements() const;

    // Optimierung vorbereiten und Ausgangsstruktur (Iteration 0) berechnen.
    // mass_fraction in (0, 1): Anteil der aktuellen Masse, der stehen bleiben soll
    // (0.5 -> halbe Masse). Rueckgabe false bei ungueltiger Eingabe oder instabiler Lagerung.
    bool start(double mass_fraction);

    // Genau eine Iteration: Knoten entfernen, neu loesen, Gelenke ggf. zuruecknehmen
    // und Energien aktualisieren (fuer die GUI: ein Schritt pro Frame)
    void step();

    // Komplette Optimierung in der Konsole: start() und dann step() bis fertig
    void run(double mass_fraction);

    // getter
    const ComputeVector& get_displacements() const { return u_; }
    double get_total_energy() const { return total_energy_; }
    int get_mass() const; // aktuelle Masse [kg] = Anzahl aktiver Knoten (je 1 kg)
    int get_target_mass() const { return target_mass_; }
    int get_iteration() const { return iteration_; }
    bool is_finished() const { return finished_; }
    const std::string& get_status() const { return status_; }
    const std::vector<double>& get_energy_history() const { return energy_history_; }
    const std::vector<int>& get_mass_history() const { return mass_history_; }

private:
    // true, wenn der Knoten ein Lager oder eine Kraft hat (darf nie entfernt werden)
    bool is_protected(int id) const;

    // true, wenn ohne removed_id alle aktiven Knoten von einem Lager aus erreichbar sind (BFS)
    bool is_connected_without(int removed_id) const;

    // true, wenn jeder aktive Nachbar von removed_id (ausser Festlagern) danach noch
    // mindestens zwei nicht parallele Federn hat und alle Federn im Umfeld Teil eines Dreiecks bleiben
    bool neighbors_stay_stable(int removed_id) const;
    bool has_two_independent_springs(int id, int removed_id) const;
    bool are_neighbors(int a, int b) const;
    bool springs_stay_triangulated(int removed_id) const;

    // Raeumlich geglaettete Knotenenergien (Kegel-Filter) gegen Schachbrettmuster/Ausfransen.
    // Die echten physikalischen Energien [J] im Model bleiben dabei unveraendert.
    std::vector<double> compute_filtered_energies() const;

    // Prueft in step(), ob durch die letzte Entfernung ein lokales Klappgelenk / Fast-Mechanismus
    // entstanden ist (unbelastete Stabelemente schlagen aus oder Nachgiebigkeit springt extrem).
    bool has_folding_mechanism(double prev_energy, int prev_mass, int removed_count) const;

    // Zuletzt entfernte Knoten wieder aktivieren (nach erkanntem Gelenk)
    void undo_last_removal();

    Model& model_;              // Model, auf dem gearbeitet wird
    std::vector<std::vector<int>> neighbors_; // neighbors_[id] = alle per Feder verbundenen Knoten
    ComputeVector u_;           // Verschiebungsvektor [m], Laenge 2N
    double total_energy_ = 0.0; // Summe aller Federenergien [J]
    double equilibrium_error_ = 0.0; // relativer Gleichgewichtsfehler ||(K_g*u - F)_frei|| / ||F||

    double removal_fraction_ = 0.02; // max. Anteil aller Knoten, der pro Iteration entfernt wird
    int ramp_iterations_ = 5;        // Iterationen, bis dieser Maximalwert erreicht ist
    double filter_radius_ = 2.0;     // Radius [Gitterzellen] fuer den Kegel-Nachbarschaftsfilter
    double max_displacement_ = 1e6;  // ab dieser Verschiebung [m] gilt die Struktur als Mechanismus

    // Zustand der laufenden Optimierung
    int target_mass_ = 0;            // Soll-Masse [kg]
    int iteration_ = 0;              // Anzahl erfolgreicher Entfernungsschritte
    bool finished_ = true;           // true, solange keine Optimierung laeuft
    std::string status_ = "bereit";  // Meldung fuer Konsole/GUI
    double batch_scale_ = 1.0;       // wird nach einem Gelenk halbiert -> kleinere Chargen
    std::vector<int> last_removed_;  // Knoten der letzten Charge (fuer die Ruecknahme)
    std::vector<bool> blocked_;      // blocked_[id] = true -> Knoten erzeugt allein ein Gelenk
    std::vector<double> energy_history_; // Gesamtenergie [J] pro Iteration
    std::vector<int> mass_history_;      // Masse [kg] pro Iteration
};

#endif // OPTIMIZER_HPP
