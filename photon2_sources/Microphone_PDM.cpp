// This #include statement was automatically added by the Particle IDE.
#include <PlainFFT.h>
// This #include statement was automatically added by the Particle IDE.
#include <PlainFFT.h>
// This #include statement was automatically added by the Particle IDE.
#include <Microphone_PDM.h>
#include "Particle.h"
//#include "Microphone_PDM.h"
//#include "EasyFFT.h"
#include <math.h>

SYSTEM_MODE(AUTOMATIC);
SYSTEM_THREAD(ENABLED);

// FFT Configuration
#define SAMPLE_RATE 8000
#define FFT_SIZE 512  // Must be a power of 2

// Audio Buffers
int16_t pdmBuffer[FFT_SIZE];
float fftInput[FFT_SIZE];
float fftOutput[FFT_SIZE / 2];

// Servo Configuration
const int servoPin = D2;
const int servoTriggerAngle = 90;
const int servoIdleAngle = 0;

// Energy & Timing Detection thresholds
unsigned long lastPurrTime = 0;
unsigned long lastMeowTime = 0;
const unsigned long detectionWindow = 3000; // 3 seconds window

void setup() {
    Serial.begin(9600);
    pinMode(servoPin, OUTPUT);
    analogWrite(servoPin, servoIdleAngle); // Initialize servo position

    // Configure PDM Microphone
    Microphone_PDM::instance()
        .withOutputSize(Microphone_PDM::OutputSize::SIGNED_16)
        .withRange(2048) // Optimized for 12-bit Adafruit PDM 
        .withSampleRate(SAMPLE_RATE)
        .init();
    Microphone_PDM::instance().start();
    Serial.println("Cat Sound Detector Initialized.");
}

void loop() {
    // Read raw samples from the PDM DMA buffer into our processing array
    int samplesRead = Microphone_PDM::instance().read(pdmBuffer, FFT_SIZE);

    if (samplesRead >= FFT_SIZE) {
        float totalEnergy = 0;

        // Apply Hamming Window and compute basic audio energy
        for (int i = 0; i < FFT_SIZE; i++) {
            // Calculate Hamming multiplier
            float window = 0.54 - 0.46 * cos((2 * M_PI * i) / (FFT_SIZE - 1));
            fftInput[i] = (float)pdmBuffer[i] * window;

            totalEnergy += abs(pdmBuffer[i]);
        }
        totalEnergy /= FFT_SIZE; // Average signal amplitude

        // Only run FFT analysis if there is substantial sound energy 
        if (totalEnergy > 50.0) { 
            // Execute Fast Fourier Transform
            EasyFFT::run(fftInput, fftOutput, FFT_SIZE);

            // 1. Analyze for Purring (~25Hz to 50Hz -> Bins 1 to 3)
            float purrEnergy = 0;
            for (int bin = 1; bin <= 3; bin++) {
                purrEnergy += fftOutput[bin];
            }

            // 2. Analyze for Meowing (~700Hz to 2000Hz -> Bins 45 to 128)
            float meowEnergy = 0;
            for (int bin = 45; bin <= 128; bin++) {
                meowEnergy += fftOutput[bin];
            }

            unsigned long currentTime = millis();

            // Threshold checks (adjust these values based on empirical testing)
            if (purrEnergy > 1500.0 && (currentTime - lastPurrTime > detectionWindow)) {
                Serial.println("Detected: [Purring] - Heavy Low Frequency!");
                triggerServo();
                lastPurrTime = currentTime;
            } 
            else if (meowEnergy > 800.0 && (currentTime - lastMeowTime > detectionWindow)) {
                Serial.println("Detected: [Meowing]  - Mid-High Vocalization Spectrum!");
                triggerServo();
                lastMeowTime = currentTime;
            }
        }
    }
}

void triggerServo() {
    Serial.println("Activating Servo Trigger...");
    analogWrite(servoPin, servoTriggerAngle);
    delay(500);
    analogWrite(servoPin, servoIdleAngle);
}