#ifndef GUI_HPP
#define GUI_HPP

#include <string>

#include "model.hpp"
#include "solver.hpp"

class Gui {
public:
    Gui(const Model& model, const ComputeVector& displacements);

    // Oeffnet das MCIGraph-Fenster und zeigt den Balken (unverformt / verformt per Taste umschaltbar).
    void run();

private:
    void update_display_info();
    void draw_force_arrow(int x, int y, int length) const;
    void draw_support_symbol(int x, int y, SupportType type) const;
    void draw_beam(double cell_size, double offset_x, double offset_y) const;

    const Model& model_;
    const ComputeVector& displacements_;
    bool show_deformed_ = false;
    double max_disp_ = 0.0;
    double disp_scale_ = 1.0;
    std::string info_text_;
};

#endif  // GUI_HPP
