#include "motors.h"
#include "motor_motion.h"
#include "../config.h"

#include <driver/gpio.h>
#include <esp_timer.h>
#include <mutex>

namespace {
class EspPins final : public motor_motion::Pins {
public:
    void output(int pin, int level) override {
        write(pin, level);
        gpio_set_direction(static_cast<gpio_num_t>(pin), GPIO_MODE_OUTPUT);
    }

    void write(int pin, int level) override {
        gpio_set_level(static_cast<gpio_num_t>(pin), level);
    }

    void input(int pin) override {
        gpio_set_direction(static_cast<gpio_num_t>(pin), GPIO_MODE_INPUT);
    }

    int read(int pin) override { return gpio_get_level(static_cast<gpio_num_t>(pin)); }
    uint64_t now() override { return esp_timer_get_time(); }
};

constexpr double kMotorSteps = double(MOTOR_STEPS_PER_REV) * MOTOR_MICROSTEPS;
constexpr uint64_t kServiceUs = 250;
EspPins pins;
motor_motion::Motion motion(pins, {
    {MOTOR_AZ_STEP_PIN, MOTOR_AZ_DIR_PIN, MOTOR_AZ_EN_PIN, HALL_AZ_PIN,
     MOTOR_AZ_EN_ACTIVE, MOTOR_AZ_HALL_ACTIVE, MOTOR_AZ_DIR_SIGN, MOTOR_AZ_HOME_DIRECTION,
     kMotorSteps * MOTOR_AZ_GEAR_RATIO, MOTOR_AZ_MIN_DEG, MOTOR_AZ_MAX_DEG,
     HOME_AZ_OFFSET_DEG, MOTOR_AZ_HOME_TRAVEL_DEG},
    {MOTOR_ALT_STEP_PIN, MOTOR_ALT_DIR_PIN, MOTOR_ALT_EN_PIN, HALL_ALT_PIN,
     MOTOR_ALT_EN_ACTIVE, MOTOR_ALT_HALL_ACTIVE, MOTOR_ALT_DIR_SIGN, MOTOR_ALT_HOME_DIRECTION,
     kMotorSteps * MOTOR_ALT_GEAR_RATIO, MOTOR_ALT_MIN_DEG, MOTOR_ALT_MAX_DEG,
     HOME_ALT_OFFSET_DEG, MOTOR_ALT_HOME_TRAVEL_DEG},
    MOTOR_COMMISSIONED == 1, MOTOR_MAX_SPEED, MOTOR_ACCEL, HOMING_SPEED,
    HOMING_LATCH_SPEED, HOMING_TIMEOUT_MS
});
constexpr bool available(int pin) {
    return pin == -1 || (pin != I2C_SDA_PIN && pin != I2C_SCL_PIN &&
                         pin != MAG_I2C_SDA_PIN && pin != MAG_I2C_SCL_PIN &&
                         pin != GPS_RX_PIN && pin != GPS_TX_PIN && pin != LASER_PIN);
}

static_assert(available(MOTOR_AZ_STEP_PIN) && available(MOTOR_AZ_DIR_PIN) &&
              available(MOTOR_AZ_EN_PIN) && available(MOTOR_ALT_STEP_PIN) &&
              available(MOTOR_ALT_DIR_PIN) && available(MOTOR_ALT_EN_PIN) &&
              available(HALL_AZ_PIN) && available(HALL_ALT_PIN),
              "Motor or Hall GPIO conflicts with another peripheral");

std::mutex guard;
esp_timer_handle_t timer = nullptr;

void tick(void*) {
    std::unique_lock<std::mutex> lock(guard, std::try_to_lock);
    if (lock.owns_lock()) motion.update();
}
}

bool motors_init() {
    std::lock_guard<std::mutex> lock(guard);
    if (timer) return true;
    if (!motion.init()) return false;
    esp_timer_create_args_t args{};
    args.callback = tick;
    args.dispatch_method = ESP_TIMER_TASK;
    args.name = "motor_service";
    args.skip_unhandled_events = true;
    if (esp_timer_create(&args, &timer) != ESP_OK) return false;
    if (esp_timer_start_periodic(timer, kServiceUs) != ESP_OK) {
        esp_timer_delete(timer);
        timer = nullptr;
        return false;
    }
    return true;
}

void motors_home() {
    std::lock_guard<std::mutex> lock(guard);
    if (timer) motion.home();
}

bool motors_is_homed() {
    std::lock_guard<std::mutex> lock(guard);
    return motion.state() == motor_motion::State::Homed;
}

bool motors_set_target(double az, double alt) {
    std::lock_guard<std::mutex> lock(guard);
    return motion.target(az, alt);
}

bool motors_is_target_reached() {
    std::lock_guard<std::mutex> lock(guard);
    return motion.reached();
}

double motors_get_current_az() {
    std::lock_guard<std::mutex> lock(guard);
    return motion.azimuth();
}

double motors_get_current_alt() {
    std::lock_guard<std::mutex> lock(guard);
    return motion.altitude();
}

void motors_stop(bool hold) {
    std::lock_guard<std::mutex> lock(guard);
    motion.stop(hold);
}
