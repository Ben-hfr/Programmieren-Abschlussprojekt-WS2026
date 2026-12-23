#ifndef MODEL_HPP
#define MODEL_HPP

enum class SupportType
{
    None,
    Fixed,    // Festlager
    Roller_x, // Loslager in x-Richtung
    Roller_z  // Loslager in z-Richtung
};

// verschieden Klassen für die Modellierung des Balkens
class Node
{
public:
    Node(double x = 0.0, double y = 0.0);

    // getter
    double getX() const { return x_; };
    double getZ() const { return z_; };
    double getFx() const { return fx_; };
    double getFz() const { return fz_; };
    double getEnergy() const { return energy_; };
    bool get_active() const { return active_; };
    SupportType get_support_type() const { return support_type_; };

    // setter
    void set_active(bool active) { active_ = active; }
    void set_support(SupportType support) { support_type_ = support; }
    void set_force(double fx, double fz)
    {
        fx_ = fx;
        fz_ = fz;
    }
    void set_energy(double energy) { energy_ = energy; }
    void add_energy(double delta) { energy_ += delta; }

private:
    double x_;
    double z_;
    double fx_;
    double fz_;
    double energy_;
    bool active_;
    SupportType support_type_ = SupportType::None;
};

class Spring
{
public:
private:
};

class Model
{
public:
    Model(int width, int height);
    int get_width() const { return width_; }
    int get_height() const { return height_; }
private:
    //build the model based on width and height. private method to be called in the constructor to ensure the model is built correctly
    void build_model();

    int width_;
    int height_;
};

#endif // MODEL_HPP