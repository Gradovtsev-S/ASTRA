#pragma once
#include "../logic/orientation.h"

// Вызываются из одного цикла опроса после инициализации Wire для ADXL345 и Wire1 для HMC5883L.
bool adxl345_init();
bool adxl345_read(SensorVector& acceleration);
bool hmc5883l_init();
bool hmc5883l_read(SensorVector& magnetic);
