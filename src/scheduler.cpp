#include "../lib/scheduler.h"

uint64_t accurate_time_us;

const event_entry_t eventTable[] = {
    {WIFI_SEND_DATA,    &Scheduler::wifi_send_data, "[Event] WiFi send data"},
    {WIFI_RECONNECT,    &Scheduler::wifi_reconnect, "[Event] WiFi reconnect"},
    {BLE_RECONNECT,     &Scheduler::ble_reconnect, "[Event] BLE reconnect"},
    {BATTERY_SAMPLE,    &Scheduler::battery_sample, "[Event] Battery sample"},
    {TIME_SYNC,         &Scheduler::time_sync, "[Event] Time sync"}
}; // For ease of looking up event type


Scheduler::Scheduler(){
    // Default constructor
    // Initialization: Calibrate clock, handle timing!
    calibrate();
}

void Scheduler::consolidate_time(){
    // Get the current time and get what current time it is based on the last start_time

    current_time = esp_rtc_get_time_us();
    total_time_period = (current_time - start_time) * drift_factor + sleep_time; // Always add sleep time, but this will be 0 except when set by wakeup loop
    //Serial.printf("Total time for this period (us): %d\n", total_time_period);
    timer.sec += total_time_period / 1000000;
    timer.ms += (total_time_period % 1000000) / 1000;
    if(timer.ms >= 1000){ // If ms_timer rollover
        timer.sec++;
        if(timer.sec >= 60){
            // Rollover
            timer.min++;
            if(timer.min >= 60){
                timer.min = 0;
                timer.hr++;
                timer.hr = timer.hr % 12;
            }
            timer.sec = timer.sec % 60;
        }
        timer.ms = timer.ms % 1000;        
    }
    Serial.printf("Time now: %d:%02d:%02d:%d\n", timer.hr, timer.min, timer.sec, timer.ms); 
    sleep_time = 0; // Mid wakeup calls of this function will add 0 for this, first consolidation after wakeup will add accordingly
    start_time = esp_rtc_get_time_us(); // Set new start_time (new period)
}

void Scheduler::calibrate(){
    // Runs a 5 second calibration to set the drift factor
    // Depending on temperature and other factors, drift of
    // 150kHz low frequency RTC clock can drift, so calibrate sometimes
    // On time sync event?? not sure yet
    Serial.printf("Calibrating low power clock for 10 seconds...\n");
    uint64_t time = esp_timer_get_time();
    uint64_t lp_time = esp_rtc_get_time_us();
    delay(10000);
    drift_factor = (double)(esp_timer_get_time() - time) / (double)(esp_rtc_get_time_us() - lp_time);
    Serial.printf("Using drift calibration factor: %.5f\n", drift_factor);
}


void Scheduler::handle_scheduled_events() {
    // Iterate through event queue 
    
    uint16_t i = 0;
    for(event e : eventQueue) {
        // Check if the event is due
        // Events are scheduled based on elapsed time overall, so time scheduled
        // is the current time + time desired in microseconds
        double elapsed_time = (double)esp_rtc_get_time_us() * drift_factor; // Get current time from RTC
        double accurate_elapsed_time = (double)esp_timer_get_time();
        if (elapsed_time >= e.absolute_time_us) {
            // Call the associated callback function
            double rtc_total_time = (elapsed_time - e.absolute_time_us);
            double accurate_total_time = accurate_elapsed_time - accurate_time_us;
            Serial.printf("Time of event execution - %d:%02d:%02d\n", timer.hr, timer.min, timer.sec);
            Serial.print("Difference in time (Drift, accurate minus rtc): ");
            Serial.println(accurate_total_time - rtc_total_time);
            if(e.periodic){
                e.absolute_time_us = elapsed_time + e.scheduled_time_ms * 1000; // Reschedule
                accurate_time_us = accurate_elapsed_time + e.scheduled_time_ms * 1000;
                eventQueue[i] = e; // Update event in queue
                Serial.print("Rescheduled - ");
                Serial.print(e.description);
                Serial.print(" for ");
                Serial.print(e.scheduled_time_ms/1000);
            Serial.println(" seconds from now");
            } else {
                eventQueue.erase(eventQueue.begin() + i); // Remove event from queue
            }  
            (this->*(e.callback))(); // Execute callback last (Weird way of calling this callback...)
            
        }
        i++;
    }
}

void Scheduler::schedule_event(eventType type, uint32_t time_ms, bool periodic) {
    // Add the event to the queue
    event new_event;
    new_event.absolute_time_us = (esp_rtc_get_time_us()*drift_factor) + time_ms * 1000; // Calculate actual time for event in ms with drift_factor
    accurate_time_us = esp_timer_get_time() + time_ms * 1000;
    new_event.scheduled_time_ms = time_ms;
    new_event.periodic = periodic;
    for (event_entry_t entry : eventTable) { // Assign callback based on lookup table based on type
        if (entry.type == type) {
            Serial.print("Scheduled - ");
            Serial.print(entry.description);
            Serial.print(" for ");
            Serial.print(new_event.scheduled_time_ms/1000);
            Serial.println(" seconds from now");
            new_event.type = type;
            new_event.callback = entry.callback;
            new_event.description = entry.description;
            break;
        }
    }
    eventQueue.push_back(new_event);

    // Now, re-schedule a wakeup if this one is sooner than any others
    uint32_t min_scheduled_time = new_event.scheduled_time_ms;
    for(event e : eventQueue){
        if(e.scheduled_time_ms < min_scheduled_time){
            min_scheduled_time = e.scheduled_time_ms;
        }
    }
    esp_sleep_enable_timer_wakeup(min_scheduled_time*1000);
}

void Scheduler::wifi_send_data(){
}

void Scheduler::wifi_reconnect(){
}

void Scheduler::ble_reconnect(){
}

void Scheduler::battery_sample(){
    static float percentage;
    percentage = battery_monitor.cellPercent();
    digitalWrite(13, HIGH);
    log_info("Sampling battery", timer);
    Serial.print("%");
    Serial.println(percentage);
    if(percentage < 25){
        Serial.println("Battery percentage low, please recharge device");
    }
    delay(500);
    digitalWrite(13, LOW);

}

void Scheduler::time_sync(){
    Serial.println("Resyncing time...");
    this->calibrate();

    // This is a periodic event, should sync time with NTP server
    delay(500);
}