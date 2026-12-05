#include <Arduino.h>
#include <SPI.h>

// ==================== VSPI PINOUT (BOOT-SAFE WIRING) ====================
#define PIN_IMU_SCK   18    // LSM6DSO SCL
#define PIN_IMU_MISO  19    // LSM6DSO SDO
#define PIN_IMU_MOSI  23    // LSM6DSO SDA
#define PIN_IMU_CS    5     // LSM6DSO CS

// Onboard Controls
#define PIN_LED3      4
#define PIN_KEY3      16

// ==================== LSM6DSO REGISTER MAP ====================
#define REG_WHO_AM_I    0x0F    // Expected: 0x6C
#define REG_CTRL1_XL    0x10    // Accelerometer ODR & Full-Scale
#define REG_CTRL2_G     0x11    // Gyroscope ODR & Full-Scale
#define REG_CTRL3_C     0x12    // BDU & Auto-Increment
#define REG_OUTX_L_G    0x22    // Gyro X, Y, Z (6 bytes: 0x22..0x27)
#define REG_OUTX_L_A    0x28    // Accel X, Y, Z (6 bytes: 0x28..0x2D)

// Sensitivity Factors
const float GYRO_SENS_DPS = 0.070f;     // ±2000 dps -> 70 mdps/LSB
const float ACCEL_SENS_G  = 0.000244f;  // ±8 g      -> 0.244 mg/LSB

SPIClass imuSPI(VSPI);
SPISettings spiSettings(10000000, MSBFIRST, SPI_MODE3); // 10 MHz Hardware VSPI

float gyroBiasX = 0.0f, gyroBiasY = 0.0f, gyroBiasZ = 0.0f;
float yawAngleDeg = 0.0f;
unsigned long lastMicros = 0;

// ==================== LOW-LEVEL SPI HELPERS ====================
void writeReg(uint8_t reg, uint8_t val) {
    imuSPI.beginTransaction(spiSettings);
    digitalWrite(PIN_IMU_CS, LOW);
    imuSPI.transfer(reg & 0x7F); // MSB = 0 for Write
    imuSPI.transfer(val);
    digitalWrite(PIN_IMU_CS, HIGH);
    imuSPI.endTransaction();
}

uint8_t readReg(uint8_t reg) {
    imuSPI.beginTransaction(spiSettings);
    digitalWrite(PIN_IMU_CS, LOW);
    imuSPI.transfer(reg | 0x80); // MSB = 1 for Read
    uint8_t val = imuSPI.transfer(0x00);
    digitalWrite(PIN_IMU_CS, HIGH);
    imuSPI.endTransaction();
    return val;
}

void readBurst(uint8_t startReg, uint8_t* buf, uint8_t len) {
    imuSPI.beginTransaction(spiSettings);
    digitalWrite(PIN_IMU_CS, LOW);
    imuSPI.transfer(startReg | 0x80);
    for (uint8_t i = 0; i < len; i++) {
        buf[i] = imuSPI.transfer(0x00);
    }
    digitalWrite(PIN_IMU_CS, HIGH);
    imuSPI.endTransaction();
}

// ==================== INIT & CALIBRATION ====================
bool initLSM6DSO() {
    uint8_t who = readReg(REG_WHO_AM_I);
    if (who != 0x6C) {
        Serial.printf("[ERROR] LSM6DSO not detected! WHO_AM_I = 0x%02X (Expected 0x6C)\n", who);
        return false;
    }

    // CTRL3_C: Block Data Update (BDU=1) + Auto-Increment (IF_INC=1) -> 0x44
    writeReg(REG_CTRL3_C, 0x44);

    // CTRL1_XL: Accel ODR = 833 Hz (0111) + Full-Scale = ±8g (1100) -> 0x7C
    writeReg(REG_CTRL1_XL, 0x7C);

    // CTRL2_G: Gyro ODR = 833 Hz (0111) + Full-Scale = ±2000 dps (1100) -> 0x7C
    writeReg(REG_CTRL2_G, 0x7C);

    Serial.println("[OK] LSM6DSO Connected via 10 MHz Hardware VSPI (WHO_AM_I = 0x6C)");
    return true;
}

void calibrateGyro(int samples = 1000) {
    Serial.println(">>> [CALIBRATING] Keep breadboard STILL on flat table for 2s...");
    digitalWrite(PIN_LED3, HIGH);

    double sumX = 0.0, sumY = 0.0, sumZ = 0.0;
    uint8_t raw[6];

    for (int i = 0; i < samples; i++) {
        readBurst(REG_OUTX_L_G, raw, 6);
        int16_t gx = (int16_t)((raw[1] << 8) | raw[0]);
        int16_t gy = (int16_t)((raw[3] << 8) | raw[2]);
        int16_t gz = (int16_t)((raw[5] << 8) | raw[4]);

        sumX += gx;
        sumY += gy;
        sumZ += gz;
        delay(2);
    }

    gyroBiasX = (float)(sumX / samples);
    gyroBiasY = (float)(sumY / samples);
    gyroBiasZ = (float)(sumZ / samples);

    yawAngleDeg = 0.0f;
    lastMicros = micros();
    digitalWrite(PIN_LED3, LOW);

    Serial.printf(">>> [DONE] Gyro Z-Bias = %.2f LSB (%.3f dps)\n\n",
                  gyroBiasZ, gyroBiasZ * GYRO_SENS_DPS);
}

void setup() {
    Serial.begin(115200);
    delay(500);

    pinMode(PIN_LED3, OUTPUT);
    pinMode(PIN_KEY3, INPUT_PULLUP);
    digitalWrite(PIN_LED3, LOW);

    pinMode(PIN_IMU_CS, OUTPUT);
    digitalWrite(PIN_IMU_CS, HIGH);

    // Start 10 MHz Hardware VSPI on SCK=18, MISO=19, MOSI=23, CS=5
    imuSPI.begin(PIN_IMU_SCK, PIN_IMU_MISO, PIN_IMU_MOSI, PIN_IMU_CS);

    Serial.println("\n=========================================================");
    Serial.println(" [IMU TEST] LSM6DSO 10 MHz VSPI — Yaw, Turn Rate & Accel");
    Serial.println("=========================================================");

    if (!initLSM6DSO()) {
        Serial.println("[HALT] Check SCK(18), MISO(19), MOSI(23), CS(5), 3V3, GND!");
        while (true) {
            digitalWrite(PIN_LED3, !digitalRead(PIN_LED3));
            delay(150);
        }
    }

    calibrateGyro(1000);
    Serial.println("Rotate flat 90° / 180° to verify Yaw. Press KEY3 (IO16) to reset Yaw to 0°.\n");
}

void loop() {
    // Reset Yaw to 0° on KEY3 press
    if (digitalRead(PIN_KEY3) == LOW) {
        yawAngleDeg = 0.0f;
        lastMicros = micros();
        digitalWrite(PIN_LED3, HIGH);
        Serial.println("\n>>> [RESET] Yaw Angle = 0.00 deg\n");
        delay(250);
        digitalWrite(PIN_LED3, LOW);
    }

    // 1. Time delta (dt)
    unsigned long nowUs = micros();
    float dt = (nowUs - lastMicros) / 1000000.0f;
    lastMicros = nowUs;

    // 2. Burst-read all 12 bytes (Gyro XYZ + Accel XYZ) in one SPI transaction
    unsigned long tStart = micros();
    uint8_t data[12];
    readBurst(REG_OUTX_L_G, data, 12);
    unsigned long spiReadUs = micros() - tStart;

    int16_t rawGz = (int16_t)((data[5]  << 8) | data[4]);
    int16_t rawAx = (int16_t)((data[7]  << 8) | data[6]);
    int16_t rawAy = (int16_t)((data[9]  << 8) | data[8]);
    int16_t rawAz = (int16_t)((data[11] << 8) | data[10]);

    // 3. Convert to physical units
    float rateZ = (rawGz - gyroBiasZ) * GYRO_SENS_DPS; // Yaw turn rate (dps)

    // Deadband filter against stationary thermal drift
    if (fabs(rateZ) < 0.15f) rateZ = 0.0f;

    // Integrate Yaw Angle: θ = ∫ ω_z dt
    yawAngleDeg += rateZ * dt;

    float accX_g = rawAx * ACCEL_SENS_G; // Forward / Braking G
    float accY_g = rawAy * ACCEL_SENS_G; // Lateral cornering G
    float accZ_g = rawAz * ACCEL_SENS_G; // Vertical (~1.00 g flat)

    // 4. Print clean telemetry at 20 Hz (every 50 ms)
    static unsigned long lastPrintMs = 0;
    if (millis() - lastPrintMs >= 500) {
        lastPrintMs = millis();
        Serial.printf("YAW: %7.2f deg | RateZ: %7.2f dps | Accel(g) X:%5.2f Y:%5.2f Z:%5.2f | SPI: %2lu us\n",
                      yawAngleDeg, rateZ, accX_g, accY_g, accZ_g, spiReadUs);
    }
}