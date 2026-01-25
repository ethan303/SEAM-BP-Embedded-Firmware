#include "../lib/EventManager.h"

uint64_t accurate_time_us;

// External task handles from main.cpp
extern TaskHandle_t procTask_h;
extern TaskHandle_t connTask_h;
extern TaskHandle_t ecgAcqTask_h;
extern EventGroupHandle_t sysEvent_h;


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
    auto curr_ev = eventQueue.begin(); // Instead of for loop, use pointer to traverse eventQueue
    while(curr_ev != eventQueue.end()){
        // Loop through all current pending events, handle them if it's time to execute
        if(curr_ev->scheduled_time_ms <= time.tv_sec*1000 + time.tv_usec/1000){ // It's time for this event to run
            (this->*curr_ev->callback)(); // Execute callback (class member function pointer... weird syntax)
            // DO THIS AT VERY END VVVVVVV
            if(curr_ev->periodic){ // Reschedule if periodic
                // Just don't remove it and it will still be there
                Serial.printf("Rescheduling ->  %s\n", curr_ev->description);
            } else {
                Serial.printf("Removing ->  %s\n", curr_ev->description);
                eventQueue.erase(curr_ev); // Remove current item from list
            }
        }
        curr_ev++; // Increment pointer to next item
    }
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
    dump_queue(); // For debugging
}

uint64_t EventManager::get_time_until_next_event(){
    // Go through event queue and calculate time for next event
    // We'll always have events to execute due to periodic events, so this should never cause problems.
    gettimeofday(&time, NULL); // Update time variable to current time
    int64_t curr_time = time.tv_sec*1000 + time.tv_usec/1000;
    int64_t temp_time = INT64_MAX;
    for( event e : eventQueue){
        if((curr_time - e.scheduled_time_ms) < temp_time){
            temp_time = curr_time - e.scheduled_time_ms;
        }
    }
    // What if temp_time returns negative? -> CPU needs to keep working, don't shut anything down yet
    if(temp_time < 0){
        temp_time = 0;
    }
    Serial.printf("Events in queue currently: %d\n", eventQueue.size());
    return temp_time;
}

void EventManager::dump_queue() {
    struct timeval tv;
    gettimeofday(&tv, NULL);
    
    // Get current time in ms
    uint64_t now_ms = ((uint64_t)tv.tv_sec * 1000) + ((uint64_t)tv.tv_usec / 1000);

    Serial.println("\n================ EVENT QUEUE DUMP ================");
    Serial.printf("%-25s | %-5s | %-12s | %-10s\n", "Description", "ID", "Due In (ms)", "Type");
    Serial.println("-------------------------------------------------------------");

    if (eventQueue.empty()) {
        Serial.println("   (Queue is Empty)");
    } else {
        for (const auto& evt : eventQueue) {
            // Calculate difference (Signed int so we can see negative "overdue" numbers)
            int64_t diff = (int64_t)evt.scheduled_time_ms - (int64_t)now_ms;
            
            Serial.printf("%-25s | %-5d | %-12lld | %s\n", 
                          evt.description, 
                          evt.type, 
                          diff, 
                          evt.periodic ? "PERIODIC" : "ONE-SHOT");
        }
    }
    Serial.println("=============================================================\n");
}

void EventManager::data_transmit(){ // -> Callback
    Serial.printf("RUNNING DATA TRANSMIT CALLBACK, SETTING BIT\n");
    xEventGroupSetBits(sysEvent_h, DATA_TRANSMIT_BIT); // Set bit to 1 to signal to task manager that it's running
    xTaskNotify(connTask_h, 0, eSetValueWithOverwrite); // Overwrite value even if task hasn't read it
}

void EventManager::reconnection(){ // -> Callback
    Serial.printf("RUNNING RECONNECTION CALLBACK, SETTING BIT\n");
    xEventGroupSetBits(sysEvent_h, RECONNECTION_BIT);
    xTaskNotify(connTask_h, 1, eSetValueWithOverwrite);
}

void EventManager::ble_advertise(){ // -> Callback 
}

void EventManager::housekeeping(){ // -> Callback
    xEventGroupSetBits(sysEvent_h, RECONNECTION_BIT);
    //xTaskNotify(connTask_h, 1, eSetValueWithOverwrite);
}
