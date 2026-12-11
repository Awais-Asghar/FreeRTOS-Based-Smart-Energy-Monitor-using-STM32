#include "mbed.h"
#include <cmath>
#include <cstdio>
#include <cstring>

// ================= SERIAL =================
BufferedSerial pc(USBTX, USBRX, 115200);
BufferedSerial esp32(PC_6, PC_7, 115200);

// ================= ADC ====================
AnalogIn voltage_adc(PA_0);   // ZMPT101B output
AnalogIn current_adc(PA_1);   // ACS712 output

// ================= PARAMETERS =============
#define NUM_SAMPLES          400
#define ADC_REF              3.3f
#define VOLTAGE_GAIN         100.0f
#define VOLTAGE_CAL          4.16f     // tune against a reference meter
#define CURRENT_SENSITIVITY  0.100f    // ACS712 20A part: 100 mV per amp
#define HPF_ALPHA            0.001f    // slow DC offset tracking

#define VRMS_NOISE_FLOOR     0.5f      // volts
#define IRMS_NOISE_FLOOR     0.02f     // amps

// ================= BUFFERS =================
float v_buf[NUM_SAMPLES];
float i_buf[NUM_SAMPLES];

// ================= SHARED DATA =============
float g_vrms = 0.0f;
float g_irms = 0.0f;
Mutex data_mutex;

// ================= FUNCTIONS ==============

float calculate_rms(const float *buf)
{
    float sum = 0.0f;
    for (int i = 0; i < NUM_SAMPLES; i++) {
        sum += buf[i] * buf[i];
    }
    return sqrtf(sum / NUM_SAMPLES);
}

void sample_adc(float &vrms, float &irms)
{
    // Running DC estimates (ADC read() returns 0.0 to 1.0, midpoint is 0.5)
    static float v_dc = 0.5f;
    static float i_dc = 0.5f;

    for (int i = 0; i < NUM_SAMPLES; i++) {

        float v_raw = voltage_adc.read();
        float i_raw = current_adc.read();

        // Track the DC offset with a slow filter
        v_dc += HPF_ALPHA * (v_raw - v_dc);
        i_dc += HPF_ALPHA * (i_raw - i_dc);

        // Keep only the AC part
        v_buf[i] = v_raw - v_dc;
        i_buf[i] = i_raw - i_dc;

        wait_us(100);   // about 10 kHz sampling, 400 samples is about 2 mains cycles
    }

    // Convert normalised ADC values to real units
    vrms = calculate_rms(v_buf) * ADC_REF * VOLTAGE_GAIN * VOLTAGE_CAL;
    irms = calculate_rms(i_buf) * ADC_REF / CURRENT_SENSITIVITY;
}

// Sends the REAL measured voltage and current to the ESP32 and the PC.
// Packet format: <VRMS=229.85,IRMS=0.4123>
void send_packet(float vrms, float irms)
{
    char msg[64];
    int len = snprintf(msg, sizeof(msg), "<VRMS=%.2f,IRMS=%.4f>\n", vrms, irms);
    if (len <= 0) {
        return;
    }
    pc.write(msg, (size_t)len);
    esp32.write(msg, (size_t)len);
}

// ================= THREADS =================

// High priority: acquisition and RMS calculation
void adc_thread()
{
    while (true) {

        float vrms = 0.0f;
        float irms = 0.0f;
        sample_adc(vrms, irms);

        // Clamp tiny readings that are just sensor noise
        if (vrms < VRMS_NOISE_FLOOR) vrms = 0.0f;
        if (irms < IRMS_NOISE_FLOOR) irms = 0.0f;

        data_mutex.lock();
        g_vrms = vrms;
        g_irms = irms;
        data_mutex.unlock();

        // Give lower priority threads a chance to run
        ThisThread::sleep_for(10ms);
    }
}

// Normal priority: send the latest values once per second
void uart_thread()
{
    while (true) {

        float vrms;
        float irms;

        data_mutex.lock();
        vrms = g_vrms;
        irms = g_irms;
        data_mutex.unlock();

        send_packet(vrms, irms);

        ThisThread::sleep_for(1s);
    }
}

// ================= MAIN ===================
int main()
{
    const char *banner = "\r\nSTM32 Energy Monitor (Mbed OS RTOS)\r\n";
    pc.write(banner, strlen(banner));

    Thread t_adc(osPriorityHigh, 2048);
    Thread t_uart(osPriorityNormal, 2048);

    t_adc.start(adc_thread);
    t_uart.start(uart_thread);

    while (true) {
        ThisThread::sleep_for(5s);
    }
}
