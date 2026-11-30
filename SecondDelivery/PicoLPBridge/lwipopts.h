// Configuración mínima de lwIP para recibir UDP con pico_cyw43_arch_lwip_sys_freertos
// (basada en pico-examples/pico_w/wifi/lwipopts_examples_common.h y freertos/iperf).
#ifndef LWIPOPTS_H
#define LWIPOPTS_H

// lwIP corre en su propia tarea de FreeRTOS (tcpip_thread); las demás tareas la usan
// entre cyw43_arch_lwip_begin() y cyw43_arch_lwip_end() (candado del núcleo de lwIP).
#define NO_SYS                      0
#define LWIP_TCPIP_CORE_LOCKING     1
#define LWIP_TCPIP_CORE_LOCKING_INPUT 1
#define TCPIP_THREAD_STACKSIZE      4096   // bytes: el callback del JSON usa strtof
#define TCPIP_THREAD_PRIO           4
#define TCPIP_MBOX_SIZE             8
#define DEFAULT_THREAD_STACKSIZE    1024
#define LWIP_TIMEVAL_PRIVATE        0
#define LWIP_SOCKET                 0
#define LWIP_NETCONN                0
#define MEM_LIBC_MALLOC             0
#define MEM_ALIGNMENT               4
#define MEM_SIZE                    4000
#define MEMP_NUM_TCP_SEG            32
#define MEMP_NUM_ARP_QUEUE          10
#define PBUF_POOL_SIZE              24
#define LWIP_ARP                    1
#define LWIP_ETHERNET               1
#define LWIP_ICMP                   1
#define LWIP_RAW                    1
#define LWIP_UDP                    1
#define LWIP_TCP                    1
#define TCP_WND                     (8 * TCP_MSS)
#define TCP_MSS                     1460
#define TCP_SND_BUF                 (8 * TCP_MSS)
#define TCP_SND_QUEUELEN            ((4 * (TCP_SND_BUF) + (TCP_MSS - 1)) / (TCP_MSS))
#define LWIP_NETIF_STATUS_CALLBACK  1
#define LWIP_NETIF_LINK_CALLBACK    1
#define LWIP_NETIF_HOSTNAME         1
#define LWIP_NETIF_TX_SINGLE_PBUF   1
#define DHCP_DOES_ARP_CHECK         0
#define LWIP_DHCP_DOES_ACD_CHECK    0
#define LWIP_DHCP                   1
#define LWIP_IPV4                   1
#define LWIP_DNS                    1
#define LWIP_CHKSUM_ALGORITHM       3
#define MEM_STATS                   0
#define SYS_STATS                   0
#define MEMP_STATS                  0
#define LINK_STATS                  0
#define LWIP_STATS                  0
#define LWIP_DEBUG                  0

#endif
