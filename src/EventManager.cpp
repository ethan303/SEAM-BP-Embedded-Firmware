#include "../lib/EventManager.h"

uint64_t accurate_time_us;

// External task handles from main.cpp
extern TaskHandle_t procTask_h;
extern TaskHandle_t connTask_h;
extern TaskHandle_t ecgAcqTask_h;

const event_entry_t eventTable[] = {
    {DATA_TRANSMIT,    &EventManager::data_transmit, "[Event] Data transmission"},
    {RECONNECTION,    &EventManager::reconnection, "[Event] Reconnection"},
    {BLE_ADVERTISE,    &EventManager::ble_advertise, "[Event] BLE reconnect"},
    {HOUSEKEEPING,    &EventManager::housekeeping, "[Event] Housekeeping"}
}; // For ease of looking up event type

void EventManager::handle_scheduled_events() {
    // Iterate through event queue (WE WILL ALWAYS HAVE EVENTS TO EXECUTE!)
    next_event_time_ms = UINT64_MAX;
    gettimeofday(&time, NULL); // Get current time
    uint16_t i = 0;
    uint32_t eventQueueSize = eventQueue.size();
    for(i = 0; i < eventQueueSize; i++) {
        
        // Loop through all current pending events, handle them if it's time to execute
        if(eventQueue[i].scheduled_time_ms <= time.tv_sec*1000 + time.tv_usec/1000){ // It's time for this event to run
            (this->*eventQueue[i].callback)(); // Execute callback (class member function pointer... weird syntax)
            if(eventQueue[i].periodic){ // Reschedule if periodic
                // Just don't remove it and it will still be there
                Serial.printf("Rescheduling ->  %s\n", eventQueue[i].description);
            } else {
                eventQueue.erase(eventQueue.begin() + i); // Remove from queue
            }
            if(next_event_time_ms == UINT64_MAX){ // First iteration
                next_event_time_ms = eventQueue[i].period_ms;
            } else if(next_event_time_ms > eventQueue[i].period_ms){
                next_event_time_ms = eventQueue[i].period_ms;
                
            }
        }
    }
    Serial.printf("Next event execution in %d ms\n\n\n", next_event_time_ms);

}

void EventManager::schedule_event(eventType type, uint32_t delay_ms, bool periodic) {
    // Add the event to the eventQueue, assign callback, etc.
    gettimeofday(&time, NULL); // Update time variable to current time
    event new_event; // Create new event for addition into eventQueue
    new_event.type = type;
    new_event.callback = eventTable[type].callback;
    new_event.description = eventTable[type].description;
    new_event.scheduled_time_ms = time.tv_sec*1000 + time.tv_usec/1000 + delay_ms; // Current time + delay time
    new_event.periodic = periodic;
    new_event.period_ms = delay_ms; // Set periodic value
    if(new_event.periodic){
        Serial.printf("Scheduled periodic event: %s in %d ms\n", new_event.description, new_event.period_ms);
    } else {
        Serial.printf("Scheduled non-periodic event: %s in %d ms\n", new_event.description, new_event.period_ms);
    }
    eventQueue.push_back(new_event);
}

void EventManager::data_transmit(){ // -> Callback
    xTaskNotify(connTask_h, 0, eSetValueWithOverwrite); // Overwrite value even if task hasn't read it
}

void EventManager::reconnection(){ // -> Callback
    xTaskNotify(connTask_h, 1, eSetValueWithOverwrite);
}

void EventManager::ble_advertise(){ // -> Callback 
}

void EventManager::housekeeping(){ // -> Callback

}
