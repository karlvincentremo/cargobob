#ifndef CARGOBOB_NETWORK_H
#define CARGOBOB_NETWORK_H

#include "sensor_samples.h"

void cargobob_network_init(void);
void cargobob_network_poll(void);
void cargobob_network_publish(const SensorSnapshot *sample, bool armed, bool opening, bool muted);

#endif
