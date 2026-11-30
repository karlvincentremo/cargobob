#ifndef CARGOBOB_RW007_H
#define CARGOBOB_RW007_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

typedef void (*Rw007Receive)(const uint8_t *frame, size_t size);

bool rw007_join(const char *ssid, const char *password, uint8_t mac[6]);
void rw007_poll(void);
bool rw007_link_up(void);
bool rw007_send(const uint8_t *frame, size_t size);
void rw007_set_receiver(Rw007Receive receive);

#endif
