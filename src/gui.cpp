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

namespace {

// Zeichnet einen einfachen Pfeil nach unten fuer Kraftangriffspunkte
void draw_force_arrow(int x, int y, int length) {
    // Schaft (etwas dicker durch 3 parallele Linien)
    draw_line(x - 1, y - length, x - 1, y, 210, 40, 40);
    draw_line(x,     y - length, x,     y, 210, 40, 40);
    draw_line(x + 1, y - length, x + 1, y, 210, 40, 40);
    // Pfeilspitze
    draw_line(x, y, x - 7, y - 10, 210, 40, 40);
    draw_line(x, y, x + 7, y - 10, 210, 40, 40);
}

// Zeichnet ein Symbol fuer Festlager / Loslager
void draw_support_symbol(int x, int y, SupportType type) {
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

void draw_beam(const Model& model,
               const ComputeVector& displacements,
               bool deformed,
               double disp_scale,
               double cell_size,
               double offset_x,
               double offset_y) {
    const auto& nodes = model.nodes();
    const auto& springs = model.springs();
    const double active_scale = deformed ? disp_scale : 0.0;

    auto screen_x = [&](int idx) -> int {
        const double ux = displacements(2 * idx);
        return static_cast<int>(std::lround(offset_x + (nodes[idx].getX() + active_scale * ux) * cell_size));
    };
    auto screen_y = [&](int idx) -> int {
        const double uz = displacements(2 * idx + 1);
        return static_cast<int>(std::lround(offset_y + (nodes[idx].getZ() + active_scale * uz) * cell_size));
    };

    // Im verformten Modus eine dezente Referenz-Umrisslinie der Ausgangslage zeichnen
    if (deformed) {
        const int rx = static_cast<int>(std::lround(offset_x));
        const int ry = static_cast<int>(std::lround(offset_y));
        const int rw = static_cast<int>(std::lround((model.get_width() - 1) * cell_size));
        const int rh = static_cast<int>(std::lround((model.get_height() - 1) * cell_size));
        draw_rect(rx, ry, rw, rh, true, 185, 190, 200);
    }

    // 1. Alle aktiven Federn als Linien zeichnen
    const int spring_r = deformed ? 35 : 65;
    const int spring_g = deformed ? 95 : 75;
    const int spring_b = deformed ? 165 : 90;

    for (const Spring& s : springs) {
        if (!model.is_spring_active(s)) {
            continue;
        }
        const int i = s.get_i();
        const int j = s.get_j();
        draw_line(screen_x(i), screen_y(i), screen_x(j), screen_y(j), spring_r, spring_g, spring_b);
    }

    // 2. Alle aktiven Massenpunkte zeichnen (Groesse passt sich an den Gitterabstand an)
    const int node_r = deformed ? 15 : 25;
    const int node_g = deformed ? 45 : 30;
    const int node_b = deformed ? 95 : 40;
    const int node_radius = std::clamp(static_cast<int>(std::lround(cell_size * 0.12)), 1, 5);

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

}  // namespace

void run_gui(const Model& model, const ComputeVector& displacements) {
    bool show_deformed = false;

    // Maximale Verschiebung bestimmen, um die Durchbiegung gut sichtbar zu skalieren
    double max_disp = 0.0;
    const int n_nodes = static_cast<int>(model.nodes().size());
    for (int i = 0; i < n_nodes; ++i) {
        const double ux = displacements(2 * i);
        const double uz = displacements(2 * i + 1);
        max_disp = std::max(max_disp, std::hypot(ux, uz));
    }

    const double target_sag_cells = 0.14 * static_cast<double>(model.get_height());
    const double disp_scale = (max_disp > 1e-12) ? (target_sag_cells / max_disp) : 1.0;

    std::ostringstream info_stream;
    info_stream << std::fixed << std::setprecision(2)
                << "Balken " << model.get_width() << "x" << model.get_height()
                << " | Knoten: " << n_nodes
                << " | Federn: " << model.springs().size()
                << " | max |u| = " << max_disp
                << " (Skalierung x" << disp_scale << ")";
    const std::string info_text = info_stream.str();

    std::cout << info_text << std::endl;

    while (running()) {
        if (was_pressed(KEY_SPACE) || was_pressed(KEY_D)) {
            show_deformed = !show_deformed;
        }

        const int win_w = get_screen_width();
        const int win_h = get_screen_height();

        // Skalierung berechnen, damit der Balken inkl. Durchbiegung, Lager und Kraftpfeil sauber ins Fenster passt
        const double margin_x = 90.0;
        const double margin_top = 115.0;
        const double margin_bottom = 115.0;
        const double span_x = std::max(1.0, static_cast<double>(model.get_width() - 1));
        const double span_z = std::max(1.0, static_cast<double>(model.get_height() - 1));

        const double scale_x = (win_w - 2.0 * margin_x) / span_x;
        const double scale_z = (win_h - margin_top - margin_bottom) / span_z;
        const double cell_size = std::min(scale_x, scale_z);

        const double offset_x = (win_w - span_x * cell_size) * 0.5;
        const double offset_y = margin_top + ((win_h - margin_top - margin_bottom) - span_z * cell_size) * 0.5;

        begin_drawing();

        // Kopfzeile
        draw_text(info_text, 24, 18, 18, 25, 25, 25);
        if (show_deformed) {
            draw_text("Ansicht: VERFORMT", 24, 44, 20, 35, 95, 165);
        } else {
            draw_text("Ansicht: UNVERFORMT", 24, 44, 20, 50, 50, 50);
        }
        draw_text("[LEERTASTE / D] Zwischen unverformter und verformter Lage umschalten   |   [ESC] Beenden",
                  24, win_h - 32, 16, 80, 80, 80);

        draw_beam(model, displacements, show_deformed, disp_scale, cell_size, offset_x, offset_y);

        end_drawing();
    }
}
