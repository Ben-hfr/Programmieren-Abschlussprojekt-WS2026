#ifndef OPTIMIZER_HPP
#define OPTIMIZER_HPP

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

    // getter
    const ComputeVector& get_displacements() const { return u_; }
    double get_total_energy() const { return total_energy_; }

private:
    Model& model_;              // Model, auf dem gearbeitet wird
    ComputeVector u_;           // Verschiebungsvektor [m], Laenge 2N
    double total_energy_ = 0.0; // Summe aller Federenergien [J]
};

#endif // OPTIMIZER_HPP
