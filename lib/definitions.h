#ifndef DEF_H
#define DEF_H


#define DEBUG 0
#define SLEEP 0
#define PPG_CSV_LOG 0   // Emit CSV to Serial: wavelength,sample_num,timestamp_ms,filtered_value,peak_flag,start_flag,end_flag,dicrotic_notch_flag,derivative,bl_diff

// Common I2C bus pins (for both sensors)
#define SDA 3 // Default pins for no argument Wire.begin(), but want to be certain
#define SCL 4
#define I2C_SPEED_FAST 400000

// AD8232 -> ESP32S3 pin definitions
#define PIN_LOP 14
#define PIN_LON 15

// ADS1219 -> ESP32S3 pin definitions
#define PIN_ECG_RDY 6
#define ECG_LEN 20 // 20 samples max in fifo

#define PIN_PPG_RDY A2

// WiFi Credentials:
#define ssid "Student5"
#define password "Go Chargers!"

// MQTT Credentials:
#define broker_id "10.86.24.213"
#define broker_port 1883

/* Event group bits for event tasks */
// sysEvent
#define DATA_TRANSMIT_BIT   (1 << 0)
#define RECONNECTION_BIT    (1 << 1)
#define BLE_ADVERTISE_BIT   (1 << 2)
#define HOUSEKEEPING_BIT    (1 << 3)
#define PROCESSING_BIT      (1 << 4)
#define BLE_BIT             (1 << 5)
// wifiEvent
#define WIFI_TIME_SYNC_BIT         (1 << 0)
#define WIFI_DATA_TRANSMISSION_BIT (1 << 1)

#define BASELINE_UNSTABLE_THRESH_ECG 2500000
#define BASELINE_UNSTABLE_THRESH_PPG 2000000 // NEED TO CHANGE THIS

// ECG -------------------------------------------------------
#define FS_H 1000 // Oversampled from sensor
#define FS_L 250  // Downsampled for R-Peak and ML

#define HRV_WIN 20
#define RAW_WINDOW_SIZE 250 // 1s at 250Hz (raw buf size x)
#define BASELINE_WINDOW_ECG 50  // window size for baseline (mean), non-circular
// ------------------------------------------------------------

// PPG
#define NBMAX 28

#define BASELINE_WINDOW_PPG 25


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