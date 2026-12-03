
#include <Arduino.h>
#include <Wire.h>
#include <driver/gpio.h>
#include <math.h>
#include "../src/config.h"
#include "../src/sensors/sensor_chips.h"

namespace {

void disableDriver(int pin, int activeLevel) {
    if (pin < 0 || (activeLevel != 0 && activeLevel != 1))
        return;

    const auto gpio = static_cast<gpio_num_t>(pin);
    gpio_set_level(gpio, !activeLevel);
    gpio_set_direction(gpio, GPIO_MODE_OUTPUT);
}
constexpr float RAD_TO_DEG_F = 57.29577951308232f;

struct Diagnostics {
    bool adxlReady = false;
    bool hmcReady = false;
    uint32_t lastReport = 0;
};

Diagnostics& diagnostics() {
    static Diagnostics state;
    return state;
}

// ---------------- Mathematics ----------------

float magnitude(const SensorVector& v) {
    return sqrtf(
        v.x * v.x +
        v.y * v.y +
        v.z * v.z
    );
}

float normalizeAngle(float degrees) {
    while (degrees < 0.0f)
        degrees += 360.0f;

    while (degrees >= 360.0f)
        degrees -= 360.0f;

    return degrees;
}

void printAcceleration(const SensorVector& a) {
    const float norm = magnitude(a);

    // These angles assume sensor axes as defined
    // in the ADXL345 coordinate frame.
    const float roll = atan2f(
        a.y,
        a.z
    ) * RAD_TO_DEG_F;

    const float pitch = atan2f(
        -a.x,
        sqrtf(a.y * a.y + a.z * a.z)
    ) * RAD_TO_DEG_F;

    Serial.printf(
        "ACC: x=%.3f y=%.3f z=%.3f g | norm=%.3f g\n",
        a.x, a.y, a.z, norm
    );

    Serial.printf(
        "TILT: roll=%.2f deg pitch=%.2f deg\n",
        roll, pitch
    );
}

void printMagnetic(const SensorVector& b) {
    const float norm = magnitude(b);

    // Only an uncalibrated sensor XY-plane angle.
    const float heading = normalizeAngle(
        atan2f(b.y, b.x) * RAD_TO_DEG_F
    );

    Serial.printf(
        "MAG: Bx=%.2f By=%.2f Bz=%.2f uT | norm=%.2f uT\n",
        b.x, b.y, b.z, norm
    );

    Serial.printf(
        "MAG XY ANGLE (uncalibrated): %.2f deg\n",
        heading
    );
}

void scanBus(TwoWire& bus, const char* name, int sda, int scl) {
    Serial.printf("%s SDA=%d SCL=%d:", name, sda, scl);
    bool found = false;
    for (uint8_t address = 0x08; address <= 0x77; ++address) {
        bus.beginTransmission(address);
        if (bus.endTransmission() == 0) {
            Serial.printf(" 0x%02X", address);
            found = true;
        }
    }
    Serial.println(found ? "" : " no devices");
}

} // namespace

void setup() {
    // Keep motor power physically disconnected.
    disableDriver(MOTOR_AZ_EN_PIN, MOTOR_AZ_EN_ACTIVE);
    disableDriver(MOTOR_ALT_EN_PIN, MOTOR_ALT_EN_ACTIVE);

    Serial.begin(115200);

    Serial.println();
    Serial.println("ASTRA SENSOR FUSION BENCH TEST");
    Serial.println("MOTOR POWER MUST BE OFF");

    Wire.setTimeOut(10);
    Wire1.setTimeOut(10);
    const bool accelBusReady = Wire.begin(I2C_SDA_PIN, I2C_SCL_PIN, I2C_FREQ_HZ);
    const bool magBusReady = Wire1.begin(MAG_I2C_SDA_PIN, MAG_I2C_SCL_PIN, I2C_FREQ_HZ);

    if (accelBusReady)
        scanBus(Wire, "I2C ADXL", I2C_SDA_PIN, I2C_SCL_PIN);
    if (magBusReady)
        scanBus(Wire1, "I2C MAG", MAG_I2C_SDA_PIN, MAG_I2C_SCL_PIN);

    Diagnostics& state = diagnostics();
    state.adxlReady = accelBusReady && adxl345_init();
    state.hmcReady = magBusReady && hmc5883l_init();

    Serial.printf(
        "ADXL345: %s\n",
        state.adxlReady ? "READY" : "FAILED"
    );

    Serial.printf(
        "HMC5883L: %s\n",
        state.hmcReady ? "READY" : "FAILED"
    );

    delay(100);
}

void loop() {
    Diagnostics& state = diagnostics();

    const uint32_t now = millis();

    if (now - state.lastReport < 500) {
        delay(1);
        return;
    }

    state.lastReport = now;

    SensorVector acceleration;
    SensorVector magnetic;

    if (state.adxlReady) {
        if (adxl345_read(acceleration)) {
            printAcceleration(acceleration);
        } else {
            Serial.println("ADXL345 read failed");
        }
    }

    if (state.hmcReady) {
        if (hmc5883l_read(magnetic)) {
            printMagnetic(magnetic);
        } else {
            Serial.println("HMC5883L read failed");
        }
    }

    Serial.println("-------------------------");

    delay(1);
}
