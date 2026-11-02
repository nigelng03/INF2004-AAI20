/*
 * telemetry.h - Buddy 1: WiFi + MQTT with compact binary payloads (frame.h).
 * Disabled (no fault raised) when wifi_secrets.h does not exist in this folder.
 *   robocar/<id>/t   14-byte telemetry frame every TELEMETRY_PERIOD_MS + on state change
 *   robocar/<id>/hb  4-byte heartbeat every HEARTBEAT_PERIOD_MS
 *   robocar/<id>/e   4-byte event frames (barcode, hump, collision, junction, ...)
 *   robocar/<id>/s   1 byte, retained: 1 = online, 0 = offline (last will)
 *   robocar/<id>/c   1-byte commands in (START, STOP, SPEED, NAV)
 */
#ifndef TELEMETRY_H
#define TELEMETRY_H

#include "packed.h"

void telemetry_start_task(void);
void telemetry_notify_state(void);                  /* publish a frame now */
void telemetry_forward_event(controller_event_t e); /* non-blocking, may drop */

#endif
