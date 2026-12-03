#include "motor_motion.h"

#include <algorithm>
#include <cmath>
#include <limits>

namespace motor_motion {
namespace {
constexpr uint64_t kEdgeUs = 10;
constexpr uint64_t kEnableUs = 1000;
constexpr uint64_t kDebounceUs = 20000;
constexpr double kTurn = 360.0;
constexpr double kUsPerSecond = 1000000.0;

bool level(int value) { return value == 0 || value == 1; }
bool sign(int value) { return value == -1 || value == 1; }

double wrap(double angle) {
    angle = std::fmod(angle, kTurn);
    return angle < 0 ? angle + kTurn : angle;
}

bool validPin(int pin, bool output) {
    return (pin >= 0 && pin <= 5) || (pin >= 12 && pin <= 19) ||
           (pin >= 21 && pin <= 23) || (pin >= 25 && pin <= 27) ||
           (pin >= 32 && pin <= (output ? 33 : 39) && pin != 37 && pin != 38);
}
}

Motion::Motion(Pins& pins, const Config& config)
    : pins_(pins), config_(config), az_(config.az), alt_(config.alt) {}

bool Motion::configure(Axis& axis, bool az) {
    const auto& c = axis.cfg;
    if (!level(c.enActive) || !level(c.hallActive) || !sign(c.dirSign) ||
        !sign(c.homeDirection) || !std::isfinite(c.stepsPerTurn) ||
        c.stepsPerTurn < 360 || c.stepsPerTurn > 10000000 ||
        !std::isfinite(c.minimum) || !std::isfinite(c.maximum) ||
        !std::isfinite(c.homeAngle) || !std::isfinite(c.homeTravel) ||
        c.minimum < (az ? -720 : 0) || c.maximum > (az ? 720 : 180) ||
        c.minimum >= c.maximum || c.homeAngle <= c.minimum ||
        c.homeAngle >= c.maximum || c.homeTravel <= 0 ||
        c.homeTravel > c.maximum - c.minimum) {
        return false;
    }

    const double scale = c.stepsPerTurn / kTurn;
    axis.low = std::ceil(c.minimum * scale);
    axis.high = std::floor(c.maximum * scale);
    axis.homeSteps = std::lround(c.homeAngle * scale);
    axis.budget = std::floor(c.homeTravel * scale);
    return axis.low < axis.homeSteps && axis.homeSteps < axis.high && axis.budget >= 3;
}

bool Motion::init() {
    if (ready_) return true;

    const int gpios[] = {az_.cfg.en, alt_.cfg.en, az_.cfg.step, az_.cfg.dir,
                         alt_.cfg.step, alt_.cfg.dir, az_.cfg.hall, alt_.cfg.hall};
    bool complete = true;
    for (unsigned i = 0; i < 8; ++i) {
        if (gpios[i] == -1) {
            complete = false;
            continue;
        }
        if (!validPin(gpios[i], i < 6)) return false;
        for (unsigned j = 0; j < i; ++j) {
            if (gpios[i] == gpios[j]) return false;
        }
    }

    for (Axis* axis : {&az_, &alt_}) {
        const auto& c = axis->cfg;
        if (c.en >= 0 && level(c.enActive)) pins_.output(c.en, !c.enActive);
        if (c.step >= 0) pins_.output(c.step, 0);
        if (c.dir >= 0) pins_.output(c.dir, 0);
        if (c.hall >= 0) pins_.input(c.hall);
    }

    ready_ = complete && config_.commissioned &&
             configure(az_, true) && configure(alt_, false) &&
             config_.maxSpeed >= 10 && config_.maxSpeed <= 1000 &&
             config_.acceleration >= 1 && config_.acceleration <= 10000 &&
             config_.homeSpeed >= 10 && config_.homeSpeed <= config_.maxSpeed &&
             config_.latchSpeed >= 10 && config_.latchSpeed <= config_.homeSpeed &&
             config_.timeoutMs >= 100 && config_.timeoutMs <= 300000;
    state_ = ready_ ? State::Ready : State::Disabled;
    return ready_;
}

void Motion::disable(Axis& axis) {
    if (axis.enabled) pins_.write(axis.cfg.en, !axis.cfg.enActive);
    axis.enabled = false;
}

void Motion::finishPulse(Axis& axis, uint64_t now) {
    if (axis.highPulse && now - axis.edgeAt >= kEdgeUs) {
        pins_.write(axis.cfg.step, 0);
        axis.edgeAt = pins_.now();
        axis.highPulse = false;
    }
}

bool Motion::pulse(Axis& axis, int direction, double speedSquared, uint64_t now) {
    if (axis.highPulse || now < axis.edgeAt || now - axis.edgeAt < kEdgeUs) return false;
    if (axis.direction != direction) {
        pins_.write(axis.cfg.dir, direction == axis.cfg.dirSign);
        axis.direction = direction;
        axis.directionAt = pins_.now();
        return false;
    }
    if (!axis.enabled) {
        pins_.write(axis.cfg.en, axis.cfg.enActive);
        axis.enabledAt = pins_.now();
        axis.enabled = true;
        return false;
    }
    const auto period = static_cast<uint64_t>(std::ceil(kUsPerSecond / std::sqrt(speedSquared)));
    if (now - axis.directionAt < kEdgeUs || now - axis.enabledAt < kEnableUs ||
        now - axis.riseAt < period) return false;

    pins_.write(axis.cfg.step, 1);
    axis.riseAt = axis.edgeAt = pins_.now();
    axis.highPulse = true;
    return true;
}

void Motion::beginHome(Axis& axis) {
    axis.phase = Phase::Sample;
    axis.raw = -1;
    axis.homeStepsTaken = 0;
    axis.phaseMoved = false;
    homeStarted_ = pins_.now();
}

void Motion::home() {
    if (state_ != State::Ready && state_ != State::Fault && state_ != State::Homed) return;
    stop(false);
    beginHome(az_);
    state_ = State::HomingAz;
}

void Motion::fault() {
    stop(false);
    state_ = State::Fault;
}

void Motion::updateHome(Axis& axis, uint64_t now) {
    if (now - homeStarted_ >= uint64_t(config_.timeoutMs) * 1000) {
        fault();
        return;
    }

    const int raw = pins_.read(axis.cfg.hall);
    if (!level(raw)) {
        fault();
        return;
    }
    if (raw != axis.raw) {
        axis.raw = raw;
        axis.rawSince = now;
    }

    const bool active = raw == axis.cfg.hallActive;
    if (now - axis.rawSince < kDebounceUs) return;
    if (axis.phase == Phase::Sample) {
        axis.phase = active ? Phase::Release : Phase::Seek;
        return;
    }

    const bool release = axis.phase == Phase::Release;
    if (active != release) {
        // Stop stepping on the first candidate edge, then verify it at rest.
        if (!axis.phaseMoved) {
            fault();
            return;
        }
        axis.phaseMoved = false;
        switch (axis.phase) {
        case Phase::Seek:
            axis.phase = Phase::Release;
            return;
        case Phase::Release:
            axis.phase = Phase::Latch;
            return;
        case Phase::Latch:
            axis.position = axis.goal = axis.homeSteps;
            axis.speedSquared = 0;
            if (state_ == State::HomingAz) {
                beginHome(alt_);
                state_ = State::HomingAlt;
            } else {
                state_ = State::Homed;
            }
            return;
        case Phase::Sample:
            return;
        }
    }

    if (axis.homeStepsTaken >= axis.budget) {
        fault();
        return;
    }
    const auto speed = axis.phase == Phase::Seek ? config_.homeSpeed : config_.latchSpeed;
    if (pulse(axis, axis.cfg.homeDirection * (release ? -1 : 1), speed * speed, now)) {
        ++axis.homeStepsTaken;
        axis.phaseMoved = true;
    }
}

bool Motion::target(double az, double alt) {
    if (state_ != State::Homed || !std::isfinite(az) || !std::isfinite(alt) ||
        az < 0 || az > kTurn || alt < alt_.cfg.minimum || alt > alt_.cfg.maximum) return false;

    az = wrap(az);
    int32_t selected = 0;
    int32_t bestDistance = std::numeric_limits<int32_t>::max();
    for (int turn = -2; turn <= 2; ++turn) {
        const double angle = az + turn * kTurn;
        if (angle < az_.cfg.minimum || angle > az_.cfg.maximum) continue;
        const int32_t steps = std::lround(angle * az_.cfg.stepsPerTurn / kTurn);
        const int32_t bounded = std::max(az_.low, std::min(az_.high, steps));
        const int32_t distance = std::abs(bounded - az_.position);
        if (distance < bestDistance ||
            (distance == bestDistance && bounded == az_.goal)) {
            selected = bounded;
            bestDistance = distance;
        }
    }
    if (bestDistance == std::numeric_limits<int32_t>::max()) return false;
    const int32_t altSteps = std::lround(alt * alt_.cfg.stepsPerTurn / kTurn);
    az_.goal = selected;
    alt_.goal = std::max(alt_.low, std::min(alt_.high, altSteps));
    return true;
}

void Motion::updateMove(Axis& axis, uint64_t now) {
    const int32_t remaining = axis.goal - axis.position;
    const double increment = 2 * config_.acceleration;
    int direction = remaining > 0 ? 1 : -1;
    double speedSquared;
    if (axis.speedSquared > increment && (remaining == 0 || direction != axis.direction)) {
        direction = axis.direction;
        speedSquared = axis.speedSquared - increment;
    } else {
        if (remaining == 0) {
            axis.speedSquared = 0;
            return;
        }
        const double speedLimit = std::min(config_.maxSpeed * config_.maxSpeed,
                                           increment * std::abs(remaining));
        const double previousSpeed = direction == axis.direction ? axis.speedSquared : 0;
        speedSquared = std::max(previousSpeed - increment,
                                std::min(previousSpeed + increment, speedLimit));
    }

    const auto next = axis.position + direction;
    if (next < axis.low || next > axis.high) {
        axis.speedSquared = 0;
        return;
    }
    if (pulse(axis, direction, speedSquared, now)) {
        axis.position = next;
        axis.speedSquared = speedSquared;
    }
}

void Motion::update() {
    const auto now = pins_.now();
    finishPulse(az_, now);
    finishPulse(alt_, now);
    switch (state_) {
    case State::HomingAz:
        updateHome(az_, now);
        break;
    case State::HomingAlt:
        updateHome(alt_, now);
        break;
    case State::Homed:
        updateMove(az_, now);
        updateMove(alt_, now);
        break;
    default:
        break;
    }
}

void Motion::stop(bool hold) {
    if (!ready_) return;
    const bool keep = hold && state_ == State::Homed;
    for (Axis* axis : {&az_, &alt_}) {
        axis->speedSquared = 0;
        axis->goal = axis->position;
        if (!keep) disable(*axis);
    }
    state_ = keep ? State::Homed : State::Ready;
}

bool Motion::reached() const {
    return state_ == State::Homed &&
           az_.position == az_.goal && alt_.position == alt_.goal &&
           !az_.highPulse && !alt_.highPulse &&
           az_.speedSquared == 0 && alt_.speedSquared == 0;
}

double Motion::degrees(const Axis& axis) {
    return axis.position * kTurn / axis.cfg.stepsPerTurn;
}

double Motion::azimuth() const {
    return state_ == State::Homed ? wrap(degrees(az_)) : std::numeric_limits<double>::quiet_NaN();
}

double Motion::altitude() const {
    return state_ == State::Homed ? degrees(alt_) : std::numeric_limits<double>::quiet_NaN();
}

}
