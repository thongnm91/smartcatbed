#include "Particle.h"

const pin_t ANALOG_PIN = A2;

// Timing variables for the 3-second hold
unsigned long lastResetTime = 0;
const unsigned long HOLD_DURATION = 3000; // 3000 ms = 3 seconds
float peakVoltage = 0.0;

// Function to automatically format and print the voltage with the right units
void printAutoRanged(const char* label, float volts) {
    // If the voltage is less than 1V, display it in millivolts (mV)
    if (volts < 1.0) {
        float mV = volts * 1000.0;
        Serial.printf("%s: %.1f mV | ", label, mV);
    } else {
        // Otherwise, display it in Volts (V)
        Serial.printf("%s: %.3f V | ", label, volts);
    }
}

void setup() {
    Serial.begin(9600);
    pinMode(ANALOG_PIN, INPUT);
    lastResetTime = millis();
}

void loop() {
    // 1. Read the current instantaneous voltage
    int rawADC = analogRead(ANALOG_PIN);
    float currentVoltage = (rawADC * 3.3) / 4095.0;

    // 2. Update peak voltage if the current reading is higher
    if (currentVoltage > peakVoltage) {
        peakVoltage = currentVoltage;
    }

    // 3. Check if 3 seconds have passed to reset the hold value
    if (millis() - lastResetTime >= HOLD_DURATION) {
        // Print the final peak held during this 3-second window
        printAutoRanged("CURRENT", currentVoltage);
        printAutoRanged("3S PEAK HOLD (Resetting)", peakVoltage);
        Serial.println();

        // Reset for the next 3-second cycle
        peakVoltage = currentVoltage; // Start next window with current value
        lastResetTime = millis();
    } else {
        // Regular periodic printout (every 300ms) just to see live updates
        static unsigned long lastLog = 0;
        if (millis() - lastLog >= 300) {
            printAutoRanged("CURRENT", currentVoltage);
            printAutoRanged("3S PEAK HOLD", peakVoltage);
            Serial.println();
            lastLog = millis();
        }
    }
}