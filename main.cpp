#include "view.h"
#include <SFML/Graphics.hpp>
#include <iostream>
#include <string>

int main() {
    sf::RenderWindow window(sf::VideoMode(width, height), "Mechanics Lab 3", sf::Style::Close);
    window.setFramerateLimit(60);
    window.setKeyRepeatEnabled(false);
    sf::Texture texture;
    if (!texture.create(width, height)) return 1;
    sf::Sprite picture(texture);
    std::vector<Pixel> pixels;
    int number = 1, hz = hz0, frame = 0;
    double speed = speed0, bounce = bounce0, lag = 0;
    Mode mode = Discrete;
    World world;
    Trail trail;
    bool paused = false;
    auto reset = [&] {
        world = scene(number, speed);
        world.bounce = bounce;
        trail = {}; trail.record(world);
        frame = 0; lag = 0; paused = false;
    };
    auto tick = [&] {
        world.step(1.0 / hz, mode);
        trail.record(world);
        ++frame;
        if (number <= 2 && frame == hz * 22 / 60) paused = true;
    };
    reset();
    std::cout << "1 wall | 2 lanes | 3 arena | 4 tower | M mode | F shoot (tower)\n"
                 "R restart | P pause | N step | H 60/120/240 Hz | Up/Down speed\n"
                 "Left/Right restitution | F12 save frame.png | Esc exit\n";
    sf::Clock clock;
    while (window.isOpen()) {
        double elapsed = std::min(0.1, double(clock.restart().asSeconds()));
        bool save = false;
        sf::Event ev{};
        while (window.pollEvent(ev)) {
            if (ev.type == sf::Event::Closed) window.close();
            if (ev.type != sf::Event::KeyPressed) continue;
            auto key = ev.key.code;
            using K = sf::Keyboard;
            if (key == K::Escape) window.close();
            if (key >= K::Num1 && key <= K::Num4) {
                number = 1 + key - K::Num1;
                mode = number == 1 ? Discrete : MultiRate;
                reset();
            }
            if (key == K::M) { mode = Mode((mode + 1) % 3); reset(); }
            if (key == K::R) reset();
            if (key == K::F && number == 4) shoot(world, speed);
            if (key == K::P) { paused = !paused; lag = 0; }
            if (key == K::N) { paused = true; lag = 0; tick(); }
            if (key == K::H) { hz = hz == 60 ? 120 : (hz == 120 ? 240 : 60); reset(); }
            if (key == K::Up || key == K::Down) {
                speed = std::clamp(speed + (key == K::Up ? 250 : -250), 250.0, 10000.0); reset();
            }
            if (key == K::Left || key == K::Right) {
                bounce = std::clamp(bounce + (key == K::Right ? 0.1 : -0.1), 0.0, 1.0); reset();
            }
            if (key == K::F12) save = true;
        }
        if (!window.isOpen()) break;
        if (!paused) lag += elapsed;
        while (!paused && lag >= 1.0 / hz) { lag -= 1.0 / hz; tick(); }
        const char* names[] = {"Discrete", "CCD", "Multi-rate"};
        std::string title = "Scene " + std::to_string(number) + " | " + names[mode] +
            " | " + std::to_string(hz) + " Hz | tick " + std::to_string(frame) +
            " | v=" + std::to_string(int(speed)) + " e=" + std::to_string(bounce).substr(0, 3) +
            (paused ? " | PAUSED" : "") + " | 1-4 scenes, M mode, R restart, F shoot";
        window.setTitle(title);
        drawFrame(world, trail, pixels);
        texture.update(pixels.front().data());
        if (save && !texture.copyToImage().saveToFile("frame.png"))
            std::cerr << "Could not save frame.png\n";
        window.clear(); window.draw(picture); window.display();
    }
}
