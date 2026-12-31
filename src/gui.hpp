#ifndef GUI_HPP
#define GUI_HPP

#include "model.hpp"
#include "solver.hpp"

// Oeffnet das MCIGraph-Fenster und zeigt den Balken (unverformt / verformt per Taste umschaltbar).
void run_gui(const Model& model, const ComputeVector& displacements);

#endif  // GUI_HPP
