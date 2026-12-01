#ifndef CARGOBOB_NETWORK_H
#define CARGOBOB_NETWORK_H

#include "sensor_samples.h"

enum { CARGOBOB_COMMAND_ID_MAX = 36 };

typedef enum {
    ALARM_COMMAND_INVALID,
    ALARM_COMMAND_ARM,
    ALARM_COMMAND_DISARM,
    ALARM_COMMAND_MUTE
} AlarmAction;

typedef struct {
    char id[CARGOBOB_COMMAND_ID_MAX + 1];
    AlarmAction action;
} AlarmCommand;

typedef enum {
    WAITING_FOR_COVER,
    OPENING_ARMED,
    OPENING_ALERT,
    OPENING_DISARMED
} OpeningState;

typedef struct {
    OpeningState state;
    bool muted;
    bool buzzer_enabled;
} AlarmStatus;

typedef enum {
    ALARM_COMMAND_APPLIED,
    ALARM_COMMAND_NO_ALERT,
    ALARM_COMMAND_INVALID_ACTION
} AlarmResult;

bool cargobob_command_queues_init(void);
bool cargobob_receive_command(AlarmCommand *command);
void cargobob_acknowledge_command(const AlarmCommand *command, AlarmResult result, AlarmStatus status);
void cargobob_network_init(void);
void cargobob_network_poll(void);
void cargobob_network_publish(const SensorSnapshot *sample, AlarmStatus status);

#endif
