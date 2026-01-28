#include "../lib/EventManager.h"

uint64_t accurate_time_us;

// External task handles from main.cpp
extern TaskHandle_t procTask_h;
extern TaskHandle_t connTask_h;
extern TaskHandle_t ecgcAcqTask_h;
extern TaskHandle_t housekeepTask_h;
extern EventGroupHandle_t sysEvent_h;
extern QueueHandle_t connWork_h;



const event_entry_t eventTable[] = {
    {DATA_TRANSMIT,    &EventManager::data_transmit, "[Event] Data transmission"},
    {RECONNECTION,    &EventManager::reconnection, "[Event] Reconnection"},
    {BLE_ADVERTISE,    &EventManager::ble_advertise, "[Event] BLE reconnect"},
    {HOUSEKEEPING,    &EventManager::housekeeping, "[Event] Housekeeping"}
}; // For ease of looking up event type

void EventManager::handle_scheduled_events() {
    // Iterate through event queue (WE WILL ALWAYS HAVE EVENTS TO EXECUTE!)
    gettimeofday(&time, NULL); // Get current time
    uint16_t i = 0;
    int64_t curr_time_ms = (int64_t)time.tv_sec*1000LL + (int64_t)time.tv_usec/1000LL;
    auto curr_ev = eventQueue.begin(); // Instead of for loop, use pointer to traverse eventQueue
    while(curr_ev != eventQueue.end()){
        // Loop through all current pending events, handle them if it's time to execute
        if(curr_ev->scheduled_time_ms <= curr_time_ms){ // It's time for this event to run
            (this->*curr_ev->callback)();                       // Execute callback (class member function pointer... weird syntax)
            if(curr_ev->periodic){                              // Reschedule if periodic
                // Just don't remove it and it will still be there
                //Serial.printf("Rescheduling ->  %s\n", curr_ev->description);
                curr_ev->scheduled_time_ms = (int64_t)curr_time_ms + (int64_t)curr_ev->period_ms; // Reschedule
                curr_ev++;                                      // Get next item
            } else {
                //Serial.printf("Removing ->  %s\n", curr_ev->description);
                curr_ev = eventQueue.erase(curr_ev);            // Remove current item from list, curr_ev gets next element returned
            }
        } else {
            // Else, not ready yet, just move on
            curr_ev++;
        }
    }
}

void EventManager::schedule_event(eventType type, uint32_t delay_ms, bool periodic) {
    // Add the event to the eventQueue, assign callback, etc.
    gettimeofday(&time, NULL); // Update time variable to current time
    event new_event; // Create new event for addition into eventQueue
    new_event.type = type;
    new_event.callback = eventTable[type].callback;
    new_event.description = eventTable[type].description;
    new_event.scheduled_time_ms = (int64_t)time.tv_sec*1000LL + (int64_t)time.tv_usec/1000LL + delay_ms; // Current time + delay time
    new_event.periodic = periodic;
    new_event.period_ms = delay_ms; // Set periodic value
    if(new_event.periodic){
        //Serial.printf("Scheduled periodic event: %s in %d ms\n", new_event.description, new_event.period_ms);
    } else {
        //Serial.printf("Scheduled non-periodic event: %s in %d ms\n", new_event.description, new_event.period_ms);
    }
    
    eventQueue.push_back(new_event);
    //dump_queue(); // For debugging
}

int64_t EventManager::get_time_until_next_event(){
    // Go through event queue and calculate time for next event
    // We'll always have events to execute due to periodic events, so this should never cause problems.
    if(eventQueue.empty()){ 
        //Serial.printf("No events to be executed, going back to sleep...\n");
        return 20000; 
    } // Default sleep 20s if we don't have any events
    
    gettimeofday(&time, NULL); // Update time variable to current time
    int64_t curr_time = (int64_t)time.tv_sec*1000LL + (int64_t)time.tv_usec/1000LL;
    int64_t soonest_event = INT64_MAX;
    for(event e : eventQueue){
        if(e.scheduled_time_ms < soonest_event){
            soonest_event = e.scheduled_time_ms; // Cast since scheduled_time_ms is uint64_t
        }
    }

    // What if temp_time returns negative? -> CPU needs to keep working, don't shut anything down yet
    int64_t time_left;
    if(soonest_event > curr_time){
        time_left = soonest_event - curr_time; // It's in a future a ways
    } else {
        time_left = 0; // Else, already passed or need to do it RIGHT NOW
    }
    //Serial.printf("TASK MANAGER: Scheduled time for next event: %lld\n", (time_left));
    return time_left;
}




// For DATA_TRANSMIT and RECONNECTION, use a queue, much cleaner since using the same task
void EventManager::data_transmit(){ // -> Callback
    uint8_t val1 = 0;
    xEventGroupSetBits(sysEvent_h, DATA_TRANSMIT_BIT); // Set bit to 1 to signal to task manager that it's running
    xQueueSend(connWork_h, &val1, 0);
}

void EventManager::reconnection(){ // -> Callback
    uint8_t val2 = 1;
    xEventGroupSetBits(sysEvent_h, RECONNECTION_BIT);
    xQueueSend(connWork_h, &val2, 0);
}

void EventManager::ble_advertise(){ // -> Callback 
}

void EventManager::housekeeping(){ // -> Callback
    xEventGroupSetBits(sysEvent_h, HOUSEKEEPING_BIT);
    xTaskNotifyGive(housekeepTask_h);
}
