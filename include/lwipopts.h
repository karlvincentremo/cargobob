#ifndef CARGOBOB_LWIPOPTS_H
#define CARGOBOB_LWIPOPTS_H

// All lwIP calls belong to the CargoBob communications task.
#define NO_SYS 1
#define SYS_LIGHTWEIGHT_PROT 0
#define LWIP_NETCONN 0
#define LWIP_SOCKET 0
#define LWIP_IPV4 1
#define LWIP_IPV6 0
#define LWIP_DHCP 1
#define LWIP_DNS 0
#define LWIP_IGMP 0
#define LWIP_NETIF_HOSTNAME 1
#define LWIP_STATS 0
#define MEM_ALIGNMENT 4
#define MEM_SIZE (12 * 1024)
#define PBUF_POOL_SIZE 8
#define TCP_MSS 1460
#define TCP_WND (3 * TCP_MSS)
#define TCP_SND_BUF (3 * TCP_MSS)
// lwIP's default timeout pool only accounts for core protocol timers.
#define MEMP_NUM_SYS_TIMEOUT (LWIP_NUM_SYS_TIMEOUT_INTERNAL + 1)
#define MQTT_OUTPUT_RINGBUF_SIZE 1024

#endif
