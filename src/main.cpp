#include <iomanip>
#include <iostream>
#include <string>
#include <vector>

#include "model.hpp"
#include "optimizer.hpp"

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

// Knotenenergien als Gitter ausgeben (eine Zeile pro Gitterzeile)
void print_node_energies(const Model& model) {
    for (int row = 0; row < model.get_height(); ++row) {
        std::cout << "  ";
        for (int col = 0; col < model.get_width(); ++col) {
            std::cout << std::setw(9) << std::fixed << std::setprecision(3)
                      << model.node_at(col, row).getEnergy();
        }
        std::cout << std::endl;
    }
    std::cout.unsetf(std::ios::fixed);
}

// Test 3: Verformungsenergie.
// Kontrolle ueber die Energiebilanz: Summe aller Federenergien = 1/2 * F^T * u
void test_energies() {
    std::cout << "--- Test 3a: Energie einzelne Feder ---" << std::endl;
    Model spring_model(2, 1);
    spring_model.node(0).set_support(SupportType::Fixed);
    spring_model.node(1).set_support(SupportType::Roller_x);
    spring_model.node(1).set_force(1.0, 0.0);

    Optimizer spring_opt(spring_model);
    spring_opt.solve_displacements();
    spring_opt.compute_energies();
    std::cout << "  Federenergie = " << spring_model.springs()[0].get_energy()
              << " (erwartet 1/2 * k * u^2 = 0.5)" << std::endl;
    std::cout << "  Knotenenergien = " << spring_model.node(0).getEnergy() << ", "
              << spring_model.node(1).getEnergy() << " (erwartet je 0.25)" << std::endl << std::endl;

    std::cout << "--- Test 3b: Energie Kragbalken 5x3 ---" << std::endl;
    Model model(5, 3);
    for (int row = 0; row < model.get_height(); ++row) {
        model.node_at(0, row).set_support(SupportType::Fixed);
    }
    model.node_at(4, 2).set_force(0.0, 1.0);

    Optimizer opt(model);
    opt.solve_displacements();
    opt.compute_energies();

    const ComputeVector F = model.build_force_vector();
    const double work = 0.5 * F.dot(opt.get_displacements());
    std::cout << "  Summe Federenergien = " << opt.get_total_energy()
              << ", 1/2 * F^T * u = " << work << std::endl;
    std::cout << "  Knotenenergien [J]:" << std::endl;
    print_node_energies(model);
    std::cout << std::endl;
}

// Test 4: Kandidatenauswahl am Kragbalken 5x3 (Energien siehe Test 3b).
// Erwartung: kleinste Energie zuerst, Lagerknoten (linke Spalte) und Lastknoten 14 fehlen.
void test_candidates() {
    std::cout << "--- Test 4: Kandidaten Kragbalken 5x3 ---" << std::endl;
    Model model(5, 3);
    for (int row = 0; row < model.get_height(); ++row) {
        model.node_at(0, row).set_support(SupportType::Fixed);
    }
    model.node_at(4, 2).set_force(0.0, 1.0);

    Optimizer opt(model);
    opt.solve_displacements();
    opt.compute_energies();

    std::vector<int> candidates = opt.find_removal_candidates();
    std::cout << "  " << candidates.size() << " Kandidaten (erwartet 15 - 3 Lager - 1 Last = 11):" << std::endl;
    for (int id : candidates) {
        std::cout << "    Knoten " << id << ": " << model.node(id).getEnergy() << " J" << std::endl;
    }

    // Entfernungsmenge fuer ein MBB-grosses Gitter (60x20 = 1200 Knoten, 2 % = 24 pro Iteration)
    Model big_model(60, 20);
    Optimizer big_opt(big_model);
    std::cout << "  Entfernungsmenge 60x20, Iteration 0..6:";
    for (int it = 0; it <= 6; ++it) {
        std::cout << " " << big_opt.compute_removal_count(it, 600);
    }
    std::cout << " (erwartet 4 9 14 19 24 24 24)" << std::endl;
    std::cout << "  nur noch 10 Knoten bis zur Soll-Masse: " << big_opt.compute_removal_count(6, 10)
              << " (erwartet 10)" << std::endl << std::endl;
}

// Kragbalken als Testmodell: linke Spalte eingespannt, Kraft F = 1 N nach unten (+z) unten rechts
Model make_cantilever(int width, int height) {
    Model model(width, height);
    for (int row = 0; row < height; ++row) {
        model.node_at(0, row).set_support(SupportType::Fixed);
    }
    model.node_at(width - 1, height - 1).set_force(0.0, 1.0);
    return model;
}

// Ausgabe ja/nein fuer bool
std::string yes_no(bool value) {
    return value ? "ja" : "nein";
}

// Test 5: Integritaetspruefung
void test_integrity() {
    std::cout << "--- Test 5: Integritaetspruefung ---" << std::endl;

    // a) gesunde Struktur: Ecke oben rechts darf entfernt werden
    Model model_a = make_cantilever(5, 3);
    Optimizer opt_a(model_a);
    std::cout << "  a) Knoten 4 entfernbar: " << yes_no(opt_a.can_remove(4)) << " (erwartet ja)" << std::endl;

    // b) lokale Stabilitaet: Knoten 3 fehlt bereits. Ohne Knoten 9 haette Knoten 4
    //    nur noch eine einzige (diagonale) Feder und wuerde pendeln.
    Model model_b = make_cantilever(5, 3);
    model_b.node(3).set_active(false);
    Optimizer opt_b(model_b);
    std::cout << "  b) Knoten 9 entfernbar: " << yes_no(opt_b.can_remove(9)) << " (erwartet nein, Nachbar instabil)" << std::endl;

    // c) Zusammenhang: Spalte 2 ist bis auf Knoten 7 leer. Ohne Knoten 7 zerfaellt die Struktur.
    Model model_c = make_cantilever(5, 3);
    model_c.node(2).set_active(false);
    model_c.node(12).set_active(false);
    Optimizer opt_c(model_c);
    std::cout << "  c) Knoten 7 entfernbar: " << yes_no(opt_c.can_remove(7)) << " (erwartet nein, Struktur zerfaellt)" << std::endl;

    // d) Lager- und Lastknoten sind geschuetzt
    std::cout << "  d) Lager 0 / Last 14 entfernbar: " << yes_no(opt_a.can_remove(0)) << " / "
              << yes_no(opt_a.can_remove(14)) << " (erwartet nein / nein)" << std::endl;

    // e) remove_nodes: drei Knoten mit kleinster Energie nacheinander pruefen und entfernen
    Model model_e = make_cantilever(5, 3);
    Optimizer opt_e(model_e);
    opt_e.solve_displacements();
    opt_e.compute_energies();
    std::vector<int> removed = opt_e.remove_nodes(opt_e.find_removal_candidates(), 3);
    std::cout << "  e) entfernt:";
    for (int id : removed) {
        std::cout << " " << id;
    }
    opt_e.solve_displacements();
    std::cout << " (erwartet 4 3 9), danach gueltig: " << yes_no(opt_e.has_valid_displacements()) << std::endl;

    // f) Gelenk: im 4x2-Balken haengt ohne Knoten 2 ein Dreieck nur noch an Knoten 6.
    //    Zusammenhang und Nachbarn sind ok, aber K_g ist singulaer -> Sicherheitsnetz greift.
    Model model_f = make_cantilever(4, 2);
    Optimizer opt_f(model_f);
    std::cout << "  f) Knoten 2 laut can_remove entfernbar: " << yes_no(opt_f.can_remove(2)) << std::endl;
    model_f.node(2).set_active(false);
    opt_f.solve_displacements();
    std::cout << "     max |u| = " << opt_f.get_displacements().cwiseAbs().maxCoeff()
              << ", gueltig: " << yes_no(opt_f.has_valid_displacements()) << " (erwartet nein)" << std::endl
              << std::endl;
}

int main() {
    test_single_spring();
    test_cantilever();
    test_energies();
    test_candidates();
    test_integrity();
    return 0;
}
