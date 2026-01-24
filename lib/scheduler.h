#ifndef SCHEDULER_H
#define SCHEDULER_H

#include <Arduino.h>
#include <vector>
#include "WiFi.h"
#include "driver/touch_pad.h"
#include "esp32/rtc.h"
//#include "Adafruit_MAX1704X.h"
#include "time.h"


enum eventType{
    WIFI_SEND_DATA,
    WIFI_RECONNECT,
    BLE_RECONNECT,
    BATTERY_SAMPLE,
    TIME_SYNC
};

struct time {
    uint32_t ms = 0;
    uint32_t sec = 0;
    uint32_t min = 0;
    uint32_t hr = 0;
};

class Scheduler {

    public:
        Scheduler(); // Constructor
        void schedule_event(eventType type, uint32_t delay_ms, bool periodic);
        void handle_scheduled_events();
        void calibrate(); // Sets drift factor
        void consolidate_time();
        
        struct event {
            eventType type;
            uint32_t scheduled_time_ms; // Time in milliseconds when the event is scheduled
            uint64_t absolute_time_us; // Absolute time for scheduling
            const char* description;
            void (Scheduler::*callback)(); // Function to call when the event is handled
            bool periodic;
        };

        // Event Callbacks
        void time_sync(); 
        void wifi_send_data();
        void wifi_reconnect();
        void ble_reconnect(); // Should just restart advertising
        void battery_sample();

        double drift_factor; // Drift factor
        struct time timer;
        
        // Time consolidation
        uint64_t start_time; // Start time variable for time consolidation
        uint64_t current_time;
        uint32_t total_time_period;
        uint32_t sleep_time;
    private:
        std::vector<event> eventQueue;
        
        
};


struct event_entry_t { // Type for lookup table
    eventType type;
    void (Scheduler::*callback)();
    const char* description;
};

#endif // SCHEDULER_H