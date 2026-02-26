#ifndef DEF_H
#define DEF_H


#define DEBUG 1
#define SLEEP 0
#define PPG_CSV_LOG 1   // Emit CSV to Serial: wavelength,sample_num,timestamp_ms,filtered_value,peak_flag,derivative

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
#define ssid "Student5"
#define password "Go Chargers!"

// MQTT Credentials:
#define broker_id "10.86.24.213"
#define broker_port 1883

// Event group bits for event tasks
#define DATA_TRANSMIT_BIT   (1 << 0)
#define RECONNECTION_BIT    (1 << 1)
#define BLE_ADVERTISE_BIT   (1 << 2)
#define HOUSEKEEPING_BIT    (1 << 3)
#define PROCESSING_BIT      (1 << 4)
#define BLE_BIT             (1 << 5)

#define BASELINE_UNSTABLE_THRESH_ECG 2500000
#define BASELINE_UNSTABLE_THRESH_PPG 2000000 // NEED TO CHANGE THIS

// ECG -------------------------------------------------------
#define FS_H 1000 // Oversampled from sensor
#define FS_L 200  // Downsampled for R-Peak and ML

#define HRV_WIN 20
#define RAW_WINDOW_SIZE 400 // 2s at 200Hz (raw buf size x)
#define BASELINE_WINDOW_ECG 50  // window size for baseline (mean), non-circular
// ------------------------------------------------------------

// PPG
#define NBMAX 28

#define BASELINE_WINDOW_PPG 25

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


enum rpeak_state_t { INIT, LEARNING, SEARCH_PEAK, UNSTABLE, WAKE };
#endif