#include <iostream>

#include "gui.hpp"
#include "model.hpp"
#include "optimizer.hpp"
#include "tests.hpp"

int main() {
    // Voller MBB-Balken mit ungerader Knotenbreite (61 Knoten = 60 Felder),
    // damit die Kraft bei width / 2 = 30 exakt auf der Symmetrieachse sitzt.
    const int width = 61;
    const int height = 15;
    Model model(width, height);

    // Klassischer Einfeld-Balken (MBB-artig):
    // Festlager links unten, Loslager (in x beweglich) rechts unten, Kraft mittig oben nach unten
    model.node_at(0, height - 1).set_support(SupportType::Fixed);
    model.node_at(width - 1, height - 1).set_support(SupportType::Roller_x);
    model.node_at(width / 2, 0).set_force(0.0, 10.0);

    std::cout << "Initialisiere Optimierung fuer " << width << "x" << height << "-Balken..." << std::endl;
    Optimizer optimizer(model);
    optimizer.start(0.5);

    Gui gui(model, optimizer);
    gui.run();

    run_all_tests();
    return 0;
}
