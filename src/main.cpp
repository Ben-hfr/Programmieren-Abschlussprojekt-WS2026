#include <iostream>

#include "gui.hpp"
#include "model.hpp"
#include "optimizer.hpp"
#include "tests.hpp"

int main() {
    // Bei Programmstart automatisch einen Balken aus 30x10 Massenpunkten erzeugen
    const int width = 30;
    const int height = 10;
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
