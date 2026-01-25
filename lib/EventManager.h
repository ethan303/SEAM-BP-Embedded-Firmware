#ifndef SCHEDULER_H
#define SCHEDULER_H

#include <Arduino.h>
#include <vector>
#include "WiFi.h"
#include "driver/touch_pad.h"
#include "esp32/rtc.h"
//#include "Adafruit_MAX1704X.h"
#include "time.h"
#include "definitions.h"


enum eventType{
    DATA_TRANSMIT,  // PERIODIC (5-10 minutes): Handles sending buffered data, syncing with timeserver
    RECONNECTION,   // DYNAMIC: Only scheduled when a connection is lostHandles all reconnection, checks status of all connections
    BLE_ADVERTISE,  // PERIODIC: (For 1 minute every 30 minutes?? idk)
    HOUSEKEEPING    // PERIODIC: (10 minutes): Quick event that checks battery (sends alert if low), etc?
};

class EventManager {

    public:
        EventManager(){} // Constructor
        void schedule_event(eventType type, uint32_t delay_ms, bool periodic);
        void handle_scheduled_events();
        
        struct event {
            eventType type;
            uint64_t scheduled_time_ms; // Time in milliseconds when the event is scheduled
            const char* description;
            void (EventManager::*callback)(); // Function to call when the event is handled
            bool periodic;
            uint32_t period_ms;
        };

        // Event Callbacks
        void housekeeping();
        void data_transmit();
        void reconnection();
        void ble_advertise(); // Should just restart advertising

        uint64_t get_time_until_next_event();
        void dump_queue();

        struct timeval time;

        uint64_t next_event_time_ms = UINT64_MAX;
    private:
        std::vector<event> eventQueue; // Max 20 events 
};


struct event_entry_t { // Type for lookup table
    eventType type;
    void (EventManager::*callback)();
    const char* description;
};

#endif // SCHEDULER_H