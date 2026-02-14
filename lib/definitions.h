#ifndef DEF_H
#define DEF_H


#define DEBUG 0
#define SLEEP 0

// Common I2C bus pins (for both sensors)
#define SDA 3 // Default pins for no argument Wire.begin(), but want to be certain
#define SCL 4
#define I2C_SPEED_FAST 400000

// AD8232 -> ESP32S3 pin definitions
#define PIN_LOP 14
#define PIN_LON 15

// ADS1219 -> ESP32S3 pin definitions
#define PIN_RDY 6
#define ECG_LEN 20 // 20 samples max in fifo

// WiFi Credentials:
#define ssid "Casa de Willis"
#define password ""

// MQTT Credentials:
#define broker_id "192.168.30.122"
#define broker_port 1883

// Event group bits for event tasks
#define DATA_TRANSMIT_BIT   (1 << 0)
#define RECONNECTION_BIT    (1 << 1)
#define BLE_ADVERTISE_BIT   (1 << 2)
#define HOUSEKEEPING_BIT    (1 << 3)
#define PROCESSING_BIT      (1 << 4)
#define BLE_BIT             (1 << 5)



// ECG -------------------------------------------------------
#define SERIAL_LENGTH 18
#define HRV_WIN 20
#define FS 1000 // CHANGE HERE
#define TS 1/FS
#define FS_PT 200
#define TS_PT 5
// PT Algorithm preprocessor defines (ALL @ 267 Hz)
#define INIT_SAMPLES FS_PT*2 // # of learning phase samples @ 267 Hz
#define DERIVATIVE_HISTORY 5
#define MWI_WINDOW_SIZE 30
#define BPF_SIZE 76 // may change
#define SQUARED_SIZE 76
#define INITIAL_AVG FS_PT // Init to 60bpm to begin with
#define RR_BUF_SIZE 8
#define MIN_RR_SAMPLES 200/TS_PT // minimum amount of samples before searching again (200ms @ 267 Hz)
#define SOFT_RR_SAMPLES 360/TS_PT // If RR interval detected is <= 360ms, could be a T-wave. this tracks # samples for that
// ------------------------------------------------------------

// PPG
#define NBMAX 28

// BLE UUIDs
#define SERVICE_UUID        "6e400001-b5a3-f393-e0a9-e50e24dcca9e"
#define HR_CHAR_UUID        "6e400010-b5a3-f393-e0a9-e50e24dcca9e"
#define HRV_CHAR_UUID       "6e400011-b5a3-f393-e0a9-e50e24dcca9e"
#define BATTERY_SERVICE_UUID "180F"
#define BATTERY_CHARACTERISTIC_UUID "2A19"  // Standard BLE UUID for battery level

// BLE beacon manufacturing data: fixed 3-byte layout for mobile app.
// App reads the full packet every advertisement; bytes are filled asynchronously
#define BLE_MFG_DATA_LEN 3
enum ble_packet_type {
    BLE_ECG,   // HR + HRV (bytes 0, 1)
    BLE_HK     // Battery (byte 2)
};
struct ble_packet {
    enum ble_packet_type packet_type;
    float hrv;
    int32_t hr;
    float battery_level;
};

#endif