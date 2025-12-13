#include "Adafruit_MAX31865.h"
#include "HX711.h"

// =================== Konfigurasi PT100 ====================
#define RREF 430.0
#define RNOMINAL 100.0
#define VBIAS 1.03

// ================= Konfigurasi Pin HX711 ==================
#define DT 25 // Pin data HX711
#define SCK 23 // Pin clock HX711

// ==================== Konfigurasi Pin =====================
#define PIN_SSR_BLOWER 3
#define PIN_SSR_FAN 4
#define PIN_START_BUTTON 9
#define PIN_STOP_BUTTON 8
#define PIN_TX 16
#define PIN_RX 17

// ================== Inisialisasi Objek ====================
HX711 scale;
Adafruit_MAX31865 thermo = Adafruit_MAX31865(53, 51, 50, 52);

// ==================== Variabel Global =====================
float calibration_factor = 1880.0;
int lastStartButtonState = LOW;
int lastStopButtonState = LOW;
unsigned long lastDebounceStartTime = 0;
unsigned long lastDebounceStopTime = 0;
const unsigned long debounceDelay = 50; // ms
bool systemActive = false;
float berat_final = 0.0;
float berat_asli = 0.0;
float suhu_final = 0.0;
float suhu_lowpass = 0.0;
float suhu_display = 0.0;
const float setpoint_suhu = 60.0;
uint8_t statusSSR_BLOWER = 0;
uint8_t statusSSR_FAN = 0;
// float berat_sistem = 299;
float berat_sistem = 541.9;

uint8_t normal = false;
const uint8_t waktu_averaging = 1; // menit
float buffer_berat[60 * waktu_averaging];
int buffer_index = 0;
int buffer_count = 0;
float berat_avg = 0.0;
float berat_lowpass = 0.0;

const float target_berat = 29.411764705882;
float berat_sesuai = target_berat;

unsigned long offsetMillis = 0;
unsigned long frozen_time = 0;
unsigned long detik_full = 0;

// =================== Prototipe Fungsi =====================
void reset_device()
{
    const uint8_t reset_command[] = { 0x5A, 0xA5, 0x07, 0x82, 0x00, 0x04, 0x55, 0xAA, 0x5A, 0xA5 };
    Serial2.write(reset_command, sizeof(reset_command));
}

void write_float(float data, uint16_t hex_address)
{
    uint8_t buffer[10];
    buffer[0] = 0x5A;
    buffer[1] = 0xA5;
    buffer[2] = 0x07;
    buffer[3] = 0x82;
    buffer[4] = (hex_address >> 8) & 0xFF;
    buffer[5] = hex_address & 0xFF;

    union {
        float f;
        uint8_t bytes[4];
    } floatUnion;

    floatUnion.f = data;
    for (int i = 0; i < 4; ++i) {
        buffer[6 + i] = floatUnion.bytes[3 - i]; // big-endian
    }

    Serial2.write(buffer, sizeof(buffer));
}

void write_data(uint8_t data, uint16_t hex_address)
{
    uint8_t buffer[8];
    buffer[0] = 0x5A;
    buffer[1] = 0xA5;
    buffer[2] = 0x05;
    buffer[3] = 0x82;
    buffer[4] = (hex_address >> 8) & 0xFF;
    buffer[5] = hex_address & 0xFF;
    buffer[6] = 0x00;
    buffer[7] = data;

    Serial2.write(buffer, sizeof(buffer));
}

void read_data()
{
    uint16_t hex_address_on = 0x101A;
    uint16_t hex_address_op = 0x2000;
    static uint8_t buffer[100];
    static int bufferIndex = 0;

    // Read all available data into buffer
    while (Serial2.available()) {
        if (bufferIndex < sizeof(buffer) - 1) {
            buffer[bufferIndex++] = Serial2.read();
        } else {
            Serial2.read();
            // Serial.println("Warning: Buffer overflow, data discarded.");
            memset(buffer, 0, sizeof(buffer));
            bufferIndex = 0;
            buffer[bufferIndex++] = Serial2.read();
        }
    }

    // Process complete messages in buffer
    for (int i = 0; i <= bufferIndex - 9; i++) {
        // Serial.print(hex_address & 0xFF);
        // Serial.print(buffer[i + 4]);
        // Serial.print(hex_address >> 8);
        // Serial.println(buffer[i + 5]);
        if (buffer[i] == 0x5A && buffer[i + 1] == 0xA5 && buffer[i + 3] == 0x83) {

            // Serial.print("Response: ");
            // for (int j = 0; j < 9; j++) {
            //     Serial.print("0x");
            //     if (buffer[i + j] < 0x10) {
            //         Serial.print("0");
            //     }
            //     Serial.print(buffer[i + j], HEX);
            //     Serial.print(" ");
            // }
            // Serial.println();

            if (buffer[i + 8] == 0x01) {
                // Serial.println("Data: TRUE");
                if (buffer[i + 4] == (hex_address_on >> 8) && buffer[i + 5] == (hex_address_on & 0xFF)) {
                    systemActive = true;
                } else if (buffer[i + 4] == (hex_address_op >> 8) && buffer[i + 5] == (hex_address_op & 0xFF)) {
                    berat_sesuai = target_berat;
                }
            } else if (buffer[i + 8] == 0x00) {
                // Serial.println("Data: FALSE");
                if (buffer[i + 4] == (hex_address_on >> 8) && buffer[i + 5] == (hex_address_on & 0xFF)) {
                    systemActive = false;
                } else if (buffer[i + 4] == (hex_address_op >> 8) && buffer[i + 5] == (hex_address_op & 0xFF)) {
                    berat_sesuai = target_berat * 0.5;
                }
            }

            // Remove processed data from buffer
            memmove(buffer, buffer + i + 9, bufferIndex - i - 9);
            bufferIndex -= (i + 9);
            return;
        }
    }
}

double regress(double x)
{
    double terms[] = {
        2.5432143738661361e-001,
        8.4662301263582385e-001,
        -4.1997948610210817e-006
    };

    size_t csz = sizeof terms / sizeof *terms;

    double t = 1;
    double r = 0;
    for (int i = 0; i < csz; i++) {
        r += terms[i] * t;
        t *= x;
    }
    return r;
}

void getSensorPT100()
{
    uint16_t rtd = thermo.readRTD();
    float ratio = rtd / 32768.0;
    float resistance = RREF * ratio;
    float vRTD = ratio * VBIAS;
    float temperature = thermo.temperature(RNOMINAL, RREF);

    float suhu = (vRTD - 0.2437) / 0.0007 - 1;

    static float prev_suhu = suhu;
    suhu_lowpass = lowPassFilter(suhu, prev_suhu, 0.3);
    prev_suhu = suhu;

    // Serial.print("PT100 Resistance: ");
    // Serial.print(resistance);
    // Serial.print(" Ohm, Temperature: ");
    // Serial.print(temperature);
    // Serial.print(" C, Suhu Calculated: ");
    // Serial.print(suhu);
    // Serial.print(" C, Suhu Low-pass: ");
    // Serial.println(suhu_lowpass);

    suhu_final = suhu_lowpass;

    if (suhu_final > 74.0) {
        suhu_final = 74.0;
    }

    // Serial.print("RTD: ");
    // Serial.print(suhu_final);
    // Serial.println(" C");

    return;
}

void getLoadCell()
{
    float weight = scale.get_units(10);
    berat_final = -regress(weight) - berat_sistem;
    berat_asli = -regress(weight);
    if (berat_final < 0)
        berat_final = 0;

    // Serial.print("Berat: ");
    // Serial.print(berat_asli, 2);
    // Serial.println(" kg");

    berat_avg = getAveragingLoadCell(berat_final);
    berat_lowpass = lowPassFilter(berat_final, berat_lowpass, 0.2);

    return;
}

float getAveragingLoadCell(float berat)
{
    int buffer_size = waktu_averaging * 60;

    buffer_berat[buffer_index] = berat;

    buffer_index = (buffer_index + 1) % buffer_size;

    if (buffer_count < buffer_size)
        buffer_count++;

    float total = 0.0f;
    for (int i = 0; i < buffer_count; i++) {
        total += buffer_berat[i];
    }

    return total / buffer_count;
}

float lowPassFilter(float input, float prevOutput, float alpha)
{
    return alpha * input + (1 - alpha) * prevOutput;
}

void controlSystem()
{
    getSensorPT100();
    getLoadCell();

    bool startPressed = digitalRead(PIN_START_BUTTON) == LOW;
    bool stopPressed = digitalRead(PIN_STOP_BUTTON) == HIGH;

    if (startPressed && (millis() - lastDebounceStartTime) > debounceDelay) {
        write_data(1, 0x101A);
        lastDebounceStartTime = millis();
        // Serial.println("Sistem AKTIF");
        systemActive = true;
        // digitalWrite(PIN_SSR_BLOWER, HIGH);
        // digitalWrite(PIN_SSR_FAN, HIGH);
    }

    if (stopPressed && (millis() - lastDebounceStopTime) > debounceDelay) {
        write_data(0, 0x101A);
        lastDebounceStopTime = millis();
        // Serial.println("SISTEM DIMATIKAN (Emergency Stop)");
        systemActive = false;
        // digitalWrite(PIN_SSR_BLOWER, LOW);
        // digitalWrite(PIN_SSR_FAN, LOW);
    }

    static uint8_t first_70_deg = false;
    // if (not first_70_deg) {
    //     offsetMillis = millis();
    //     first_70_deg = true;
    // }

    static uint8_t prev_active = systemActive;

    if (prev_active == 0 && systemActive == 1) {
        first_70_deg = false;
    }

    if (prev_active == 1 && systemActive == 0) {
        frozen_time = (millis() - offsetMillis) / 1000;
    }

    if (systemActive) {
        detik_full = (millis() - offsetMillis) / 1000;
    } else {
        detik_full = frozen_time;
    }

    if (systemActive) {
        if (berat_final <= berat_sesuai and normal) {
            // Serial.println("Berat di bawah 29.4 kg, sistem dimatikan.");
            digitalWrite(PIN_SSR_BLOWER, LOW);
            digitalWrite(PIN_SSR_FAN, LOW);
            systemActive = false;
            statusSSR_BLOWER = 0;
            statusSSR_FAN = 0;
        } else {
            digitalWrite(PIN_SSR_FAN, HIGH);
            if (suhu_final <= setpoint_suhu - 1) {
                // Serial.println("Suhu di bawah 69 C, blower dihidupkan.");
                digitalWrite(PIN_SSR_BLOWER, HIGH);
                statusSSR_BLOWER = 1;
            } else if (suhu_final >= setpoint_suhu + 1) {
                if (not first_70_deg) {
                    offsetMillis = millis();
                    frozen_time = 0;
                    first_70_deg = true;
                }
                // Serial.println("Suhu di atas 71 C, blower dimatikan.");
                digitalWrite(PIN_SSR_BLOWER, LOW);
                statusSSR_BLOWER = 0;
            }
        }
        statusSSR_FAN = 1;
    } else {
        // Serial.println("Sistem tidak aktif, semua SSR dimatikan.");
        digitalWrite(PIN_SSR_BLOWER, LOW);
        digitalWrite(PIN_SSR_FAN, LOW);
        statusSSR_BLOWER = 0;
        statusSSR_FAN = 0;
    }

    prev_active = systemActive;
    return;
}

void logger()
{
    uint8_t relay_1 = statusSSR_BLOWER;
    uint8_t relay_2 = statusSSR_FAN;
    static float berat_sampling = berat_avg;
    static int counter = 0;
    if (counter < 60 * waktu_averaging) {
        counter++;
    } else {
        counter = 0;
        berat_sampling = berat_avg;
    }

    float kadar_air = (berat_sampling - 100 * (1 - 0.75)) / berat_sampling * 100;
    if (kadar_air < 0) {
        kadar_air = 0;
    }

    write_float(suhu_final, 0x1000);
    write_float(berat_lowpass, 0x1004);
    write_float(kadar_air, 0x1008);
    write_data(relay_1, 0x1012);
    write_data(relay_2, 0x1016);

    static uint8_t digit_1 = 0;
    static uint8_t digit_2 = 0;
    static uint8_t digit_3 = 0;
    static uint8_t digit_4 = 0;
    static uint8_t digit_5 = 0;
    static uint8_t digit_6 = 0;

    if (offsetMillis > 0) {
        uint16_t detik = detik_full % 60;
        uint16_t menit = (detik_full / 60) % 60;
        uint16_t jam = (detik_full / 3600);

        // Serial.println("========");
        // Serial.println(millis());
        // Serial.println(offsetMillis);
        // Serial.println(offsetMillisStop);
        // Serial.println(millis() - offsetMillis);
        // Serial.println(millis() - offsetMillisStop);

        digit_1 = detik % 10;
        digit_2 = (detik / 10) % 10;
        digit_3 = menit % 10;
        digit_4 = (menit / 10) % 10;
        digit_5 = jam % 10;
        digit_6 = (jam / 10) % 10;

        // uint8_t digit_1 = 1;
        // uint8_t digit_2 = 2;
        // uint8_t digit_3 = 3;
        // uint8_t digit_4 = 4;
        // uint8_t digit_5 = 5;
        // uint8_t digit_6 = 6;

        // Serial.println("=========");
        // Serial.println(detik_full);
        // Serial.println(detik);
        // Serial.println(menit);
        // Serial.println(jam);
        // Serial.print(digit_6);
        // Serial.print(digit_5);
        // Serial.print(":");
        // Serial.print(digit_4);
        // Serial.print(digit_3);
        // Serial.print(":");
        // Serial.print(digit_2);
        // Serial.println(digit_1);
    }

    write_data(digit_1, 0x3000);
    write_data(digit_2, 0x3004);
    write_data(digit_3, 0x3008);
    write_data(digit_4, 0x3020);
    write_data(digit_5, 0x3024);
    write_data(digit_6, 0x3028);

    // Serial.print(millis() / 1000);
    // Serial.print(", ");
    // Serial.print(berat_final, 2);
    // Serial.print(", ");
    // Serial.print(berat_avg, 2);
    // Serial.print(", ");
    // Serial.print(berat_lowpass, 2);
    // Serial.print(", ");
    // Serial.print(berat_sampling, 2);
    // Serial.print(", ");
    // Serial.print(suhu_final, 2);
    // Serial.print(", ");
    // Serial.print(kadar_air, 2);
    // Serial.print(" %");
    // Serial.print(", ");
    // Serial.print(statusSSR_BLOWER);
    // Serial.print(", ");
    // Serial.print(statusSSR_FAN);
    // Serial.print(", ");
    // Serial.println(berat_sesuai, 2);

    Serial.print(millis() / 1000);
    Serial.print(", ");
    Serial.print(digit_6);
    Serial.print(digit_5);
    Serial.print(":");
    Serial.print(digit_4);
    Serial.print(digit_3);
    Serial.print(":");
    Serial.print(digit_2);
    Serial.print(digit_1);
    Serial.print(", ");
    Serial.print(suhu_final, 2);
    Serial.print(", ");
    Serial.print(kadar_air, 2);
    Serial.print(", ");
    Serial.print(statusSSR_BLOWER);
    Serial.print(", ");
    Serial.print(statusSSR_FAN);
    Serial.print(", ");
    Serial.println(berat_lowpass, 2);
}

void setup()
{
    Serial.begin(115200);
    Serial2.begin(9600);

    pinMode(PIN_SSR_BLOWER, OUTPUT);
    pinMode(PIN_SSR_FAN, OUTPUT);
    pinMode(PIN_START_BUTTON, INPUT_PULLUP);
    pinMode(PIN_STOP_BUTTON, INPUT);

    digitalWrite(PIN_SSR_BLOWER, LOW);
    digitalWrite(PIN_SSR_FAN, LOW);

    thermo.begin(MAX31865_3WIRE);

    scale.begin(DT, SCK);
    scale.set_scale(calibration_factor);
    // scale.tare();
    delay(1000);
    // Serial.println("detik, berat asli (kg), berat rata-rata (kg), berat low-pass (kg), berat sampling (kg), suhu (C), kadar air (%), relay blower, relay fan, berat_final");
    Serial.println("detik, timer, temperatur (C), kadar air (%), blower, fan, berat (Kg)");
}

void loop()
{
    unsigned long startTime = millis();

    controlSystem();
    logger();

    read_data();

    if (millis() - startTime < 1000)
        delay(1000 - (millis() - startTime));
    else
        delay(1);
}