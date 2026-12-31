#define IGNORE_MISSING_TILES_FOLDER

#include "gui.hpp"

#include <algorithm>
#include <cmath>
#include <iomanip>
#include <iostream>
#include <sstream>

// raylib.h definiert eine eigene C-Struct namens "Model".
// Lokales Umbenennen verhindert den Namenskonflikt mit unserer class Model aus model.hpp.
#define Model RaylibModel
#include "mcigraph.hpp"
#undef Model

void Gui::draw_force_arrow(int x, int y, int length) const {
    // Schaft (etwas dicker durch 3 parallele Linien)
    draw_line(x - 1, y - length, x - 1, y, 210, 40, 40);
    draw_line(x,     y - length, x,     y, 210, 40, 40);
    draw_line(x + 1, y - length, x + 1, y, 210, 40, 40);
    // Pfeilspitze
    draw_line(x, y, x - 7, y - 10, 210, 40, 40);
    draw_line(x, y, x + 7, y - 10, 210, 40, 40);
}

void Gui::draw_support_symbol(int x, int y, SupportType type) const {

}

void Gui::draw_beam(double cell_size, double offset_x, double offset_y) const {

}

void Gui::run() {
    
}
