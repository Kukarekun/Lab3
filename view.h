#pragma once
#include "physics.h"
#include <algorithm>
#include <array>
#include <cmath>
#include <deque>

struct Trail {
    std::deque<std::vector<Vec>> history;
    void record(const World& w) {
        std::vector<Vec> dots;
        for (const auto& b : w.bodies)
            if (b.half.x == 5 && b.group != Fixed) dots.push_back(b.p);
        history.push_back(dots);
        if (history.size() > 14) history.pop_front();
    }
};

// И окно, и экспорт кадров получают цвет из одного буфера RGBA.
using Pixel = std::array<unsigned char, 4>;
inline void drawFrame(const World& w, const Trail& trail, std::vector<Pixel>& pixels) {
    pixels.assign(width * height, {26, 30, 37, 255});
    auto rect = [&](Vec p, Vec half, Pixel color) {
        double left = std::max(0.0, p.x - half.x), right = std::min(double(width), p.x + half.x);
        double top = std::max(0.0, p.y - half.y), bottom = std::min(double(height), p.y + half.y);
        if (left >= right || top >= bottom) return;
        for (int y = int(top); y < int(bottom); ++y)
            std::fill(pixels.begin() + y * width + int(left),
                      pixels.begin() + y * width + int(right), color);
    };
    for (const auto& dots : trail.history)
        for (Vec p : dots) rect(p, {2, 2}, {132, 145, 158, 255});
    const Pixel colors[] = {{210, 216, 222, 255}, {92, 178, 232, 255}, {255, 158, 52, 255}};
    for (const auto& b : w.bodies) {
        rect(b.p, b.half, colors[b.group]);
        if (b.group == Normal && b.half.x >= 10)
            rect(b.p, b.half - Vec{1, 1}, {55, 121, 171, 255});
    }
}
