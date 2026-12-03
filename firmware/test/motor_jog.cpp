#include <Arduino.h>
#include <driver/gpio.h>
#include <cstring>
#include "config.h"

namespace {
struct Axis {
    gpio_num_t step, dir, en;
};

constexpr Axis az{GPIO_NUM_26, GPIO_NUM_25, GPIO_NUM_33};
constexpr Axis alt{GPIO_NUM_5, GPIO_NUM_18, GPIO_NUM_19};
static_assert(az.step == MOTOR_AZ_STEP_PIN && az.dir == MOTOR_AZ_DIR_PIN &&
              az.en == MOTOR_AZ_EN_PIN && alt.step == MOTOR_ALT_STEP_PIN &&
              alt.dir == MOTOR_ALT_DIR_PIN && alt.en == MOTOR_ALT_EN_PIN,
              "Check bench wiring against the motor configuration");

// Direct HR4988SQ /ENABLE input, active low. Bench only.
constexpr uint32_t kEdgeUs = 2500;
constexpr unsigned kSteps = 160;
const Axis* running = nullptr;
uint32_t lastEdge;
unsigned steps;
bool high;
char line[24];
size_t length;
bool discard;

void output(gpio_num_t pin, int level) {
    gpio_set_level(pin, level);
    gpio_set_direction(pin, GPIO_MODE_OUTPUT);
}

void stop() {
    if (!running) return;
    gpio_set_level(running->en, 1);
    gpio_set_level(running->step, 0);
    running = nullptr;
}

void tick() {
    if (!running || micros() - lastEdge < kEdgeUs) return;
    high = !high;
    gpio_set_level(running->step, high);
    lastEdge = micros();
    if (!high && ++steps == kSteps) {
        stop();
        Serial.println("DONE");
    }
}

void command() {
    if (strcmp(line, "STOP") == 0) {
        stop();
        Serial.println("STOPPED");
        return;
    }
    if (running) return;
    const Axis* selected = nullptr;
    if (strcmp(line, "AZ+") == 0 || strcmp(line, "AZ-") == 0) selected = &az;
    if (strcmp(line, "ALT+") == 0 || strcmp(line, "ALT-") == 0) selected = &alt;
    if (!selected) {
        Serial.println("Commands: AZ+ AZ- ALT+ ALT- STOP");
        return;
    }
    gpio_set_level(selected->dir, line[length - 1] == '+');
    gpio_set_level(selected->en, 0);
    steps = 0;
    high = false;
    lastEdge = micros();
    running = selected;
}
}

void setup() {
    output(az.en, 1);
    output(alt.en, 1);
    output(az.step, 0);
    output(alt.step, 0);
    output(az.dir, 0);
    output(alt.dir, 0);
    Serial.begin(115200);
    Serial.println("ASTRA free-shaft bench: AZ+ AZ- ALT+ ALT- STOP");
}

void loop() {
    tick();
    if (!Serial.available()) return;
    const auto ch = Serial.read();
    if (ch == '\r') return;
    if (ch == '\n') {
        line[length] = '\0';
        if (!discard && length) command();
        length = 0;
        discard = false;
    } else if (ch != 0 && length < sizeof(line) - 1) {
        line[length++] = static_cast<char>(ch);
    } else {
        discard = true;
    }
}
