#pragma once
#include <vector>

constexpr double speed0 = 2000, bounce0 = 1.0;
constexpr int hz0 = 60, substeps = 4;
constexpr int width = 800, height = 420;
enum Mode { Discrete, CCD, MultiRate };
enum Group { Fixed, Normal, Fast };

struct Vec {
    double x = 0, y = 0;
    Vec operator+(Vec b) const { return {x + b.x, y + b.y}; }
    Vec operator-(Vec b) const { return {x - b.x, y - b.y}; }
    Vec operator*(double k) const { return {x * k, y * k}; }
    double dot(Vec b) const { return x * b.x + y * b.y; }
};
struct Body {
    Vec p, half, v;
    Group group;
    double invMass;
};
struct World {
    std::vector<Body> bodies;
    std::vector<int> normal, fast;
    double gravity = 0, bounce = bounce0;
    int hits = 0, events = 0;
    void add(Vec p, Vec size, Group group, Vec v = {});
    void step(double dt, Mode mode);
};
World scene(int number, double speed = speed0);
void shoot(World& w, double speed);
