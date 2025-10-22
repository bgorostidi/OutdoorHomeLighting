#ifndef EVENTS_H
#define EVENTS_H

#include "esp_event.h"


/*=====================================================================================
 * Charge events:
 *====================================================================================*/
ESP_EVENT_DECLARE_BASE(REMOTE_CONTROL_EVENTS);        
enum 
{
    REMOTE_CONTROL_EVENT_CONNECTED = 0,
    REMOTE_CONTROL_EVENT_DISCONNECTED,
};


#endif // EVENTS_H
