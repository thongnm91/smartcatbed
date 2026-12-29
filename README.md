# SMART CAT BED

![Smart Cat Bed Illustration](./img/smart_cat_bed_illustration.png)

* Smart cat bed for taking measurement from the cat: temperature, happiness of the cat (purring), heartbeat, and weight.
* The data will also be transferred to CRM system.

## FUNCTION

| Feature | Status |
| :--- | :---: |
| Microphone to detect cat sound | ☐ |
| Accelerometer | ☐ |
| Measure weight | ☐ |

---

## PCB DESIGN

### Schematic

![Figure 1: Main PCB Schematic](./img/schematic_main_pcb.png)
*Figure 1: Main pcb*

![Figure 2: FSR Sensor Schematic](./img/schematic_fsr_sensor.png)
*Figure 2: FSR sensor*

### Footprint

![PCB Footprint](./img/pcb_footprint.png)

### 3D View

![3D PCB View - Bottom](./img/pcb_3d_bottom.png)

![3D PCB View - Top](./img/pcb_3d_top.png)

---

## FSR SENSOR

Force Sensing Resistor use for scale is lower accuracy.

### Hardware Design

![FSR Layer Structure](./img/fsr_layer_structure.png)

**Reference:** [Interlink Electronics FSR Integration Guide (PDF)](https://media.digikey.com/pdf/Data%20Sheets/Interlink%20Electronics.PDF/FSR_Integration_Guide.pdf)

![Physical FSR Sensors](./img/fsr_sensors_photo.png)

### Test Resistance with Force

* **No force:**
  ![Multimeter reading OL MΩ](./img/multimeter_no_force.png)
* **With force (around 1kg):**
  ![Multimeter reading 96.4 kΩ](./img/multimeter_1kg_force.png)

![Resistance vs. Force Graph](./img/resistance_vs_force_graph.png)

### Firmware

```cpp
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
```

---

## Accelerometer LIS3DH

Using FSR sensor to measure heartbeat rate is ballistocardiography (BCG). It is not accurate because of noise and hard to filter low amplitude frequency.

![Biosignals: PAT and PTT calculation](./img/biosignals_pat_ptt.png)

**Reference:** [Biosignals Image Source](https://ars.els-cdn.com/content/image/3-s2.0-B9780128225486001242-f00124-04-9780128225486.jpg)

By XYZ from accelerometer measurement, I convert it to total vector and draw a sin wave. Then this raw data will be calculated on server later.

* **Raw data:**
  ![RealTerm Serial Capture](./img/raw_data_realterm.png)
* **Sine wave:**
  ![Sine Wave Chart](./img/sine_wave_chart.png)

This raw sine wave is a superposition of many types of waves; therefore an algorithm is needed for filtering. Some algorithms that can be used include Fast Fourier Transform (FFT) algorithm converts a complex time-domain signal into its fundamental frequency components. And some other digital signal algorithms which I will research further.

### Firmware Code

```cpp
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
```

---

## MP34DT01

It is a microphone, it can convert acoustic waves into a digital signal using Pulse Density Modulation (PDM).

### Firmware

```cpp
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
```

## RFID Antenna

In the first experiment, I tried mounting the antenna on the door to read the cat's ID whenever it passed through. However, this was ineffective because it did not align with the implanted tag on the cat's skin. Therefore, I designed a larger coil and wrapped it around the door frame. With $L = 452\,\mu\text{H}$, I need to adjust the capacitance $C = 3.07\,\text{nF}$ in the circuit to resonate at $135\,\text{kHz}$.

![alt text](./img/20260727_150001.png) 
![alt text](./img/2026-12-29_081649.png) 
![alt text](./img/2026-12-29_082254.png) 
![alt text](./img/2026-12-29_082949.png)