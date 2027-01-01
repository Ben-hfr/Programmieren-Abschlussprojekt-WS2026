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

// Konstruktor der Gui-Klasse, der Referenzen auf Model und Optimizer speichert.
Gui::Gui(Model& model, Optimizer& optimizer)
    : model_(model), optimizer_(optimizer) {
    update_display_info();
}

// Berechnet maximale Verschiebung, Darstellungs-Skalierung und Kopfzeilen-Text neu
void Gui::update_display_info() {
    const ComputeVector& displacements = optimizer_.get_displacements();
    max_disp_ = 0.0;
    int active_nodes = 0;
    const int n_nodes = static_cast<int>(model_.nodes().size());

    for (int i = 0; i < n_nodes; ++i) {
        if (!model_.nodes()[i].get_active()) {
            continue;
        }
        ++active_nodes;
        if (2 * i + 1 < displacements.size()) {
            const double ux = displacements(2 * i);
            const double uz = displacements(2 * i + 1);
            max_disp_ = std::max(max_disp_, std::hypot(ux, uz));
        }
    }

    int active_springs = 0;
    for (const Spring& s : model_.springs()) {
        if (model_.is_spring_active(s)) {
            ++active_springs;
        }
    }
    // verformungs-skalierung
    // nicht jedes mal neue normieren. sonst bleibt durchbiegung optisch ident 
    const double height = static_cast<double>(model_.get_height());
    if (optimizer_.get_iteration() == 0) {
        const double target_sag_cells = 0.14 * height;
        disp_scale_ = (max_disp_ > 1e-12) ? (target_sag_cells / max_disp_) : 1.0;
    } else {
        // Skalierung aus Iteration 0 beibehalten, damit groessere Verformung sichtbar wird,
        // aber begrenzen, falls der Balken sonst aus dem Fenster ragen wuerde.
        const double max_sag_cells = 0.35 * height;
        if (max_disp_ * disp_scale_ > max_sag_cells && max_disp_ > 1e-12) {
            disp_scale_ = max_sag_cells / max_disp_;
        }
    }

    std::ostringstream info_stream;
    info_stream << std::fixed << std::setprecision(2)
                << "Balken " << model_.get_width() << "x" << model_.get_height()
                << " | Knoten: " << active_nodes << "/" << n_nodes
                << " | Federn: " << active_springs
                << " | max |u| = " << max_disp_
                << " (Skalierung x" << disp_scale_ << ")";
    info_text_ = info_stream.str();
}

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
     if (type == SupportType::Fixed) {
        draw_line(x, y, x - 11, y + 16, 20, 140, 60);
        draw_line(x, y, x + 11, y + 16, 20, 140, 60);
        draw_line(x - 14, y + 16, x + 14, y + 16, 20, 140, 60);
        for (int s = -12; s <= 12; s += 6) {
            draw_line(x + s, y + 16, x + s - 4, y + 22, 20, 140, 60);
        }
    } else if (type == SupportType::Roller_x) {
        draw_line(x, y, x - 11, y + 14, 0, 130, 150);
        draw_line(x, y, x + 11, y + 14, 0, 130, 150);
        draw_line(x - 11, y + 14, x + 11, y + 14, 0, 130, 150);
        draw_circle(x - 6, y + 18, 3, true, 0, 130, 150);
        draw_circle(x + 6, y + 18, 3, true, 0, 130, 150);
        draw_line(x - 14, y + 22, x + 14, y + 22, 0, 130, 150);
    } else if (type == SupportType::Roller_z) {
        draw_line(x, y, x - 14, y - 9, 0, 130, 150);
        draw_line(x, y, x - 14, y + 9, 0, 130, 150);
        draw_line(x - 14, y - 9, x - 14, y + 9, 0, 130, 150);
        draw_line(x - 19, y - 12, x - 19, y + 12, 0, 130, 150);
    }
}

void Gui::draw_beam(double cell_size, double offset_x, double offset_y) const {
    // Hilfsfunktionen, um die Bildschirmkoordinaten eines Knotens zu berechnen
    const auto& nodes = model_.nodes();
    const auto& springs = model_.springs();
    const ComputeVector& displacements = optimizer_.get_displacements();
    const double active_scale = show_deformed_ ? disp_scale_ : 0.0;
    // Lambda-Funktionen, um die Bildschirmkoordinaten eines Knotens zu berechnen
    // Diese verwenden die aktuellen Verschiebungen, um die verformte Position zu berechnen
    auto screen_x = [&](int idx) -> int {
        const double ux = (2 * idx < displacements.size()) ? displacements(2 * idx) : 0.0;
        return static_cast<int>(std::lround(offset_x + (nodes[idx].getX() + active_scale * ux) * cell_size));
    };
    auto screen_y = [&](int idx) -> int {
        const double uz = (2 * idx + 1 < displacements.size()) ? displacements(2 * idx + 1) : 0.0;
        return static_cast<int>(std::lround(offset_y + (nodes[idx].getZ() + active_scale * uz) * cell_size));
    };

    // Im verformten Modus eine dezente Referenz-Umrisslinie der Ausgangslage zeichnen
    if (show_deformed_) {
        const int rx = static_cast<int>(std::lround(offset_x));
        const int ry = static_cast<int>(std::lround(offset_y));
        const int rw = static_cast<int>(std::lround((model_.get_width() - 1) * cell_size));
        const int rh = static_cast<int>(std::lround((model_.get_height() - 1) * cell_size));
        draw_rect(rx, ry, rw, rh, true, 185, 190, 200);
    }

    // 1. Alle aktiven Federn als Linien zeichnen
    const int spring_r = show_deformed_ ? 35 : 65;
    const int spring_g = show_deformed_ ? 95 : 75;
    const int spring_b = show_deformed_ ? 165 : 90;

    // es wird eine Schleife ueber alle Federn gemacht und fuer jede Feder wird geprueft, ob sie aktiv ist.
    for (const Spring& s : springs) {
        if (!model_.is_spring_active(s)) {
            continue;
        }
        const int i = s.get_i();
        const int j = s.get_j();
        draw_line(screen_x(i), screen_y(i), screen_x(j), screen_y(j), spring_r, spring_g, spring_b);
    }

    // 2. Alle aktiven Massenpunkte zeichnen (Groesse passt sich an den Gitterabstand an)
    const int node_r = show_deformed_ ? 15 : 25;
    const int node_g = show_deformed_ ? 45 : 30;
    const int node_b = show_deformed_ ? 95 : 40;
    const int node_radius = std::clamp(static_cast<int>(std::lround(cell_size * 0.12)), 1, 5);

    // es wird eine Schleife ueber alle Knoten gemacht und fuer jeden Knoten wird geprueft, ob er aktiv ist.
    // Wenn ja, werden die Bildschirmkoordinaten berechnet und der Knoten wird gezeichnet.
    for (int i = 0; i < static_cast<int>(nodes.size()); ++i) {
        if (!nodes[i].get_active()) {
            continue;
        }
        const int px = screen_x(i);
        const int py = screen_y(i);
        if (node_radius <= 1) {
            draw_rect(px - 1, py - 1, 2, 2, false, node_r, node_g, node_b);
        } else {
            draw_circle(px, py, node_radius, false, node_r, node_g, node_b);
        }
    }

    // 3. Lager und Kraefte hervorheben
    //es wird eine Schleife ueber alle Knoten gemacht und fuer jeden Knoten wird geprueft, ob er aktiv ist.
    //wenn ja, werden die Bildschirmkoordinaten berechnet und das Lager oder die Kraft wird gezeichnet.
    for (int i = 0; i < static_cast<int>(nodes.size()); ++i) {
        const Node& n = nodes[i];
        if (!n.get_active()) {
            continue;
        }
        const int px = screen_x(i);
        const int py = screen_y(i);

        if (n.get_support_type() != SupportType::None) {
            draw_support_symbol(px, py, n.get_support_type());
        }
        if (n.getFz() > 0.0) {
            draw_force_arrow(px, py, 34);
        }
    }
}

void Gui::run() {
    while (running()) {
        if (was_pressed(KEY_SPACE)) {
            show_deformed_ = !show_deformed_;
        }
        // kein is_pressed verwenden. Fragt einmal pro frame ab, würde also bei längerem drücken zu vielen Itterationen fuehren 
        if (was_pressed(KEY_S) && !optimizer_.is_finished()) {
            optimizer_.step();
            update_display_info();
        }

        const int win_w = get_screen_width();
        const int win_h = get_screen_height();

        // Skalierung berechnen, damit der Balken inkl. Durchbiegung, Lager und Kraftpfeil sauber ins Fenster passt
        const double margin_x = 90.0;
        const double margin_top = 115.0;
        const double margin_bottom = 115.0;
        const double span_x = std::max(1.0, static_cast<double>(model_.get_width() - 1));
        const double span_z = std::max(1.0, static_cast<double>(model_.get_height() - 1));

        const double scale_x = (win_w - 2.0 * margin_x) / span_x;
        const double scale_z = (win_h - margin_top - margin_bottom) / span_z;
        const double cell_size = std::min(scale_x, scale_z);

        const double offset_x = (win_w - span_x * cell_size) * 0.5;
        const double offset_y = margin_top + ((win_h - margin_top - margin_bottom) - span_z * cell_size) * 0.5;

        begin_drawing();

        // Kopfzeile
        draw_text(info_text_, 24, 18, 18, 25, 25, 25);
        if (show_deformed_) {
            draw_text("Ansicht: VERFORMT", 24, 44, 20, 35, 95, 165);
        } else {
            draw_text("Ansicht: UNVERFORMT", 24, 44, 20, 50, 50, 50);
        }
        draw_text("[S] Einzelschritt   |   [LEERTASTE] Unverformt / Verformt   |   [ESC] Beenden",
                  24, win_h - 32, 16, 80, 80, 80);

        draw_beam(cell_size, offset_x, offset_y);

        end_drawing();
    }   
}
