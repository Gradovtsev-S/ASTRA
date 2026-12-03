#include "actuators/motor_motion.h"

#include <array>
#include <cassert>
#include <cmath>
#include <cstdio>
#include <limits>
#include <vector>

using namespace motor_motion;

namespace {
constexpr int kAzStep = 26, kAzDir = 25, kAzEnable = 33, kAzHall = 4;
constexpr int kAltStep = 5, kAltDir = 18, kAltEnable = 19, kAltHall = 15;

struct Stub final : Pins {
    uint64_t time = 0;
    std::array<int, 40> values{};
    std::array<uint64_t, 40> changed{};
    int az = 8, alt = -8;
    int azHallOverride = -1, altHallOverride = -1;
    std::vector<uint64_t> azRises, altRises;
    int enableWrites = 0;

    void output(int pin, int level) override { values.at(pin) = level; }
    void input(int) override {}
    uint64_t now() override { return time; }

    int read(int pin) override {
        if (pin == kAzHall) return azHallOverride < 0 ? az > 0 : azHallOverride;
        assert(pin == kAltHall);
        return altHallOverride < 0 ? alt >= 0 : altHallOverride;
    }

    void write(int pin, int level) override {
        if (pin == kAzEnable || pin == kAltEnable) ++enableWrites;
        if (pin == kAzStep || pin == kAltStep) {
            const bool isAz = pin == kAzStep;
            const int dir = isAz ? kAzDir : kAltDir;
            const int en = isAz ? kAzEnable : kAltEnable;
            auto& position = isAz ? az : alt;
            auto& rises = isAz ? azRises : altRises;
            assert(values.at(pin) != level);
            assert(time - changed.at(pin) >= 10);
            if (level) {
                assert(values.at(en) == !isAz);
                assert(time - changed.at(en) >= 1000);
                assert(time - changed.at(dir) >= 10);
                if (!rises.empty()) assert(time - rises.back() >= 1250);
                rises.push_back(time);
                position += values.at(dir) == isAz ? 1 : -1;
            }
        }
        values.at(pin) = level;
        changed.at(pin) = time;
    }
};

Config config() {
    return {{kAzStep, kAzDir, kAzEnable, kAzHall, 0, 0, 1, -1, 3600, -180, 180, 0, 5},
            {kAltStep, kAltDir, kAltEnable, kAltHall, 1, 1, -1, 1, 3600, 0, 180, 90, 5},
            true, 800, 400, 400, 100, 2000};
}

void service(Stub& pins, Motion& motion, unsigned ticks) {
    for (unsigned tick = 0; tick < ticks; ++tick) {
        pins.time += tick % 7 == 0 ? 510 : 250;
        motion.update();
    }
}

void home(Stub& pins, Motion& motion) {
    assert(motion.init());
    const auto writes = pins.enableWrites;
    motion.home();
    assert(pins.enableWrites == writes);
    service(pins, motion, 2400);
    assert(motion.state() == State::Homed);
    assert(motion.reached());
    assert(pins.az == 0 && pins.alt == 0);
    assert(pins.azRises.back() < pins.altRises.front());
    assert(motion.azimuth() == 0 && motion.altitude() == 90);
}

void disabled() {
    Stub pins;
    auto c = config();
    c.alt.en = -1;
    c.commissioned = false;
    Motion motion(pins, c);
    assert(!motion.init());
    assert(pins.values[kAzEnable] == 1 && pins.values[kAzStep] == 0);
    motion.home();
    assert(!motion.target(0, 90));
    service(pins, motion, 4000);
    assert(pins.enableWrites == 0 && pins.azRises.empty());
    assert(std::isnan(motion.azimuth()) && std::isnan(motion.altitude()));
}

void invalidConfig() {
    Stub pins;
    auto c = config();
    c.alt.en = c.az.step;
    Motion collision(pins, c);
    assert(!collision.init());

    c = config();
    c.alt.homeAngle = c.alt.maximum;
    Motion invalidAngle(pins, c);
    assert(!invalidAngle.init());

    c = config();
    c.alt.hallActive = -1;
    Motion unknownPolarity(pins, c);
    assert(!unknownPolarity.init());
}

void hallFailures() {
    for (int fixedLevel : {0, 1, 2}) {
        Stub pins;
        pins.azHallOverride = fixedLevel;
        Motion motion(pins, config());
        assert(motion.init());
        motion.home();
        service(pins, motion, 8000);
        assert(motion.state() == State::Fault);
        assert(pins.values[kAzEnable] == 1 && pins.values[kAltEnable] == 0);
        assert(pins.azRises.size() <= 50 && pins.altRises.empty());
    }

    Stub pins;
    auto c = config();
    c.timeoutMs = 100;
    c.az.homeTravel = 30;
    pins.azHallOverride = 1;
    Motion motion(pins, c);
    assert(motion.init());
    motion.home();
    service(pins, motion, 500);
    assert(motion.state() == State::Fault);
    assert(pins.azRises.size() < 40);
}

void motionAndLimits() {
    Stub pins;
    Motion motion(pins, config());
    home(pins, motion);
    pins.azRises.clear();
    assert(motion.target(359, 100));
    assert(!motion.target(30, 181));
    assert(!motion.target(-1, 90));
    assert(!motion.target(std::numeric_limits<double>::quiet_NaN(), 90));
    assert(!motion.target(0, std::numeric_limits<double>::infinity()));
    service(pins, motion, 5000);
    assert(motion.reached() && pins.az == -10 && pins.alt == 100);
    assert(motion.azimuth() == 359 && motion.altitude() == 100);
    assert(motion.target(360, 90));
    service(pins, motion, 5000);
    assert(motion.reached() && pins.az == 0);

    pins.azRises.clear();
    assert(motion.target(170, 90));
    service(pins, motion, 1500);
    assert(!motion.reached());
    assert(pins.azRises[2] - pins.azRises[1] >
           pins.azRises.back() - pins.azRises[pins.azRises.size() - 2]);
    assert(motion.target(320, 90));  // Reverse while moving.
    service(pins, motion, 12000);
    assert(motion.reached() && pins.az == -400);
    const size_t end = pins.azRises.size();
    assert(pins.azRises[end - 1] - pins.azRises[end - 2] >
           pins.azRises[end - 10] - pins.azRises[end - 11]);
    assert(motion.target(0, 100));
    service(pins, motion, 500);
    motion.stop(true);
    const auto count = pins.azRises.size();
    service(pins, motion, 100);
    assert(motion.reached() && pins.azRises.size() == count);
    assert(pins.values[kAzEnable] == 0);
    motion.stop(false);
    assert(motion.state() == State::Ready && std::isnan(motion.azimuth()));
    assert(pins.values[kAzEnable] == 1 && pins.values[kAltEnable] == 0);
}

void restrictedTravel() {
    Stub pins;
    pins.az = -2; // Initially active: first require a physical release.
    auto c = config();
    c.az.minimum = -10;
    c.az.maximum = 380;
    Motion motion(pins, c);
    home(pins, motion);
    assert(motion.target(350, 90));
    service(pins, motion, 5000);
    assert(motion.reached() && pins.az == -100);
    assert(motion.target(340, 90)); // -20 is forbidden, so the path passes through zero.
    service(pins, motion, 40000);
    assert(motion.reached() && pins.az == 3400);
    assert(motion.target(0, 90));
    service(pins, motion, 6000);
    assert(motion.reached() && pins.az == 3600);
    assert(motion.azimuth() == 0);

    Stub limitedPins;
    c.az.maximum = 30;
    Motion limited(limitedPins, c);
    home(limitedPins, limited);
    assert(!limited.target(50, 90));
    assert(limited.reached());
}
}

int main() {
    disabled();
    invalidConfig();
    hallFailures();
    motionAndLimits();
    restrictedTravel();
    std::puts("Motor tests passed");
}
