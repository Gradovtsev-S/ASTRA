#include <Arduino.h>
#include <driver/gpio.h>
#include <cmath>
#include <cstdlib>
#include <cstring>
#include "actuators/motors.h"
#include "config.h"

namespace {
bool ready;
char line[80];
size_t length = 0;
bool discard = false;

int hallLevel(int pin) {
    return pin < 0 ? -1 : gpio_get_level(static_cast<gpio_num_t>(pin));
}

void command(const char* input) {
    if (strcmp(input, "STATUS") == 0) {
        Serial.printf("ready=%d homed=%d reached=%d az=%.3f alt=%.3f hall_raw=%d/%d\n",
                      ready, motors_is_homed(), motors_is_target_reached(),
                      motors_get_current_az(), motors_get_current_alt(),
                      hallLevel(HALL_AZ_PIN), hallLevel(HALL_ALT_PIN));
    } else if (strcmp(input, "HOME") == 0 && ready) {
        motors_home();
        Serial.println("Home requested");
    } else if (strcmp(input, "STOP") == 0) {
        motors_stop(false);
        Serial.println("Drivers released");
    } else if (strcmp(input, "HOLD") == 0) {
        motors_stop(true);
        Serial.println("Motion stopped");
    } else if (strncmp(input, "MOVE ", 5) == 0) {
        char* endAz;
        char* endAlt;
        const auto az = strtod(input + 5, &endAz);
        const auto alt = strtod(endAz, &endAlt);
        const bool accepted = endAz != input + 5 && *endAz == ' ' &&
                              endAlt != endAz && *endAlt == '\0' &&
                              motors_set_target(az, alt);
        Serial.println(accepted ? "Target accepted" : "Target rejected");
    } else {
        Serial.println("Command unavailable");
    }
}
}

void setup() {
    ready = motors_init();
    Serial.begin(115200);
    Serial.println("ASTRA motor bench: STATUS, HOME, MOVE <az> <alt>, HOLD, STOP");
    Serial.printf("Commissioned and ready: %d\n", ready);
}

void loop() {
    while (Serial.available()) {
        const char ch = static_cast<char>(Serial.read());
        if (ch == '\r') continue;
        if (ch == '\n') {
            line[length] = '\0';
            if (length && !discard) command(line);
            length = 0;
            discard = false;
        } else if (length < sizeof(line) - 1 && ch != '\0') {
            line[length++] = ch;
        } else {
            discard = true;
        }
    }
    delay(1);
}
