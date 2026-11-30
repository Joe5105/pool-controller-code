#ifndef MQTT_COMMANDS_H
#define MQTT_COMMANDS_H

#include <stdint.h>
#include <stdbool.h>

// Sends a validated Viron chemistry command; true means transmitted, not accepted.
bool chlorinator_setpoint_send(bool ph, const char *data, int len);

// Handle incoming MQTT command
// This function parses the topic and payload and sends appropriate UART commands
void mqtt_handle_command(const char *topic, int topic_len, const char *data, int data_len);

#endif // MQTT_COMMANDS_H
