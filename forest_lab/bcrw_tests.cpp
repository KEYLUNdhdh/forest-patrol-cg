#include "controllers.hpp"
#include <cmath>
#include <iostream>
#include <stdexcept>

namespace {
void check(bool ok, const char* message) {
    if (!ok) throw std::runtime_error(message);
}

float wrap(float angle) {
    return std::remainder(angle, 2.f * fl::pi);
}

struct Summary {
    float mean;
    float concentration;
};

Summary summarize(float previous, float bias, float persistence, float spread,
                  unsigned seed) {
    std::mt19937 rng(seed);
    double x = 0, y = 0;
    constexpr int samples = 40000;
    for (int i = 0; i < samples; ++i) {
        const float angle = fl::sampleBcrwHeading(previous, bias, persistence, spread, rng);
        x += std::cos(angle);
        y += std::sin(angle);
    }
    return {static_cast<float>(std::atan2(y, x)),
            static_cast<float>(std::hypot(x, y) / samples)};
}

void verify() {
    constexpr float previous = -.4f, bias = 1.2f, persistence = .72f;
    const float expected = std::atan2(persistence * std::sin(previous) +
                                          (1.f - persistence) * std::sin(bias),
                                      persistence * std::cos(previous) +
                                          (1.f - persistence) * std::cos(bias));
    const auto concentrated = summarize(previous, bias, persistence, 12.f, 41);
    check(std::abs(wrap(concentrated.mean - expected)) < .035f,
          "BCRW mean does not follow its weighted heading bias");
    check(concentrated.concentration > .90f,
          "high concentration produced excessive turning noise");

    const auto exploratory = summarize(previous, bias, persistence, 2.f, 42);
    check(exploratory.concentration < concentrated.concentration - .15f,
          "lower concentration did not increase directional exploration");
    check(exploratory.concentration > .45f,
          "low concentration lost directional persistence");

    std::mt19937 a(2026), b(2026);
    for (int i = 0; i < 100; ++i)
        check(fl::sampleBcrwHeading(previous, bias, persistence, 5.f, a) ==
                  fl::sampleBcrwHeading(previous, bias, persistence, 5.f, b),
              "BCRW is not reproducible from a fixed seed");
}
}

int main() {
    try {
        verify();
        std::cout << "PASS: BCRW bias, persistence, exploration and seeded replay\n";
    } catch (const std::exception& e) {
        std::cerr << e.what() << '\n';
        return 1;
    }
}
