// Library
#include "Particle.h"
#include "LIS3DH.h"
#include <math.h>

SYSTEM_THREAD(ENABLED);
SerialLogHandler logHandler;

// accel
LIS3DHI2C accel(Wire, 0x18);
double result = 0.0;
char run = 0;

void setup() {
    Serial.begin(9600);
    Wire.begin();
    Particle.function("run", ledToggle);

    LIS3DHConfig config;
    config.setAccelMode(LIS3DH::RATE_100_HZ);
    bool ok = accel.setup(config);
    Serial.printlnf("setup = %d", ok);
}

void loop() {
    if (run) {
        LIS3DHSample sample;
        if (accel.getSample(sample)) {
            int x = sample.x;
            int y = sample.y;
            int z = sample.z;
            result = sqrt(x * x + y * y + z * z);
            Serial.printlnf("\"%.0f\",\"%d\",\"%d\",\"%d\"", result, x, y, z);
        }

        delay(100);
    }
}

int ledToggle(String command) {
    if (command == "on") {
        run = 1;
        return 1;
    } else if (command == "off") {
        run = 0;
        return 0;
    } else {
        return -1;
    }
}