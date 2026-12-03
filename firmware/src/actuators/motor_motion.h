#pragma once

#include <stdint.h>

namespace motor_motion {

struct AxisConfig {
    int step, dir, en, hall;
    int enActive, hallActive, dirSign, homeDirection;
    double stepsPerTurn, minimum, maximum, homeAngle, homeTravel;
};

struct Config {
    AxisConfig az, alt;
    bool commissioned;
    double maxSpeed, acceleration, homeSpeed, latchSpeed;
    uint32_t timeoutMs;
};

class Pins {
public:
    virtual void output(int pin, int level) = 0;
    virtual void write(int pin, int level) = 0;
    virtual void input(int pin) = 0;
    virtual int read(int pin) = 0;
    virtual uint64_t now() = 0;
protected:
    ~Pins() = default;
};

enum class State { Disabled, Ready, HomingAz, HomingAlt, Homed, Fault };

class Motion {
public:
    Motion(Pins& pins, const Config& config);
    bool init();
    void home();
    bool target(double az, double alt);
    void update();
    void stop(bool hold);
    State state() const { return state_; }
    bool reached() const;
    double azimuth() const;
    double altitude() const;

private:
    enum class Phase { Sample, Seek, Release, Latch };

    struct Axis {
        AxisConfig cfg;
        int32_t position = 0, goal = 0, low = 0, high = 0;
        int32_t homeSteps = 0, budget = 0, homeStepsTaken = 0;
        int direction = 0, raw = -1;
        bool enabled = false, highPulse = false, phaseMoved = false;
        uint64_t rawSince = 0, edgeAt = 0, riseAt = 0, directionAt = 0, enabledAt = 0;
        double speedSquared = 0;
        Phase phase = Phase::Sample;
        explicit Axis(const AxisConfig& config) : cfg(config) {}
    };

    bool configure(Axis& axis, bool az);
    void disable(Axis& axis);
    bool pulse(Axis& axis, int direction, double speedSquared, uint64_t now);
    void finishPulse(Axis& axis, uint64_t now);
    void beginHome(Axis& axis);
    void updateHome(Axis& axis, uint64_t now);
    void updateMove(Axis& axis, uint64_t now);
    void fault();
    static double degrees(const Axis& axis);

    Pins& pins_;
    Config config_;
    Axis az_, alt_;
    State state_ = State::Disabled;
    bool ready_ = false;
    uint64_t homeStarted_ = 0;
};

}
