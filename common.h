// SD Controller for Computer "Radio 86RK" / "Apogee BK01"
// (c) 10-05-2014 vinxru (aleksey.f.morozov@gmail.com)

#pragma once
typedef unsigned int uint;

#include <pico.h>
#include <pico/platform.h>
#include <machine/_default_types.h>
#include <sys/_stdint.h>
#include <pico/types.h>
#include <sys/cdefs.h>
#include <pico/platform/sections.h>
#include <hardware/address_mapped.h>
#include <hardware/sync.h>
#include "pico/lock_core.h"
#include <pico/sync.h>
#include <lwip/ip_addr.h>

#define CONST
#define USE_DMA 1
//#define KBD_EMU 1
//#define DMA_TEST 1
#define USE_ETHERNET 1
#define USE_SERIAL_DEBUG 1

enum
{
    SPI_RX  = 12,
    SPI_CSn = 13,
    SPI_SCK = 10,
    SPI_TX  = 11
}; 
#define _SPI spi1
#define BAUD (1000*1000)

typedef uint8_t   BYTE;
typedef uint16_t  WORD;
typedef uint32_t  DWORD;

typedef struct TCP_SERVER_T_
{
    struct tcp_pcb *server_pcb;
    struct tcp_pcb *client_pcb;
    ip_addr_t remote_addr;
    uint16_t remote_port;
    bool complete;
    //uint8_t buffer_sent[BUF_SIZE];
    //uint8_t buffer_recv[BUF_SIZE];
    int sent_len;
    int recv_len;
    int run_count;
    uint8_t sock_state;
} TCP_SERVER_T;


extern recursive_mutex_t sd_mutex2;
#define get_sd_mutex() &sd_mutex2
#define MTX_ENTER() recursive_mutex_enter_blocking(&sd_mutex2)
#define MTX_TRY_ENTER() recursive_mutex_try_enter(&sd_mutex2, NULL)
#define MTX_EXIT() recursive_mutex_exit(&sd_mutex2)

extern bool bKbdEmu;
extern bool lastLedVal;

#define LedUpdate() gpio_put(PIN_LED, lastLedVal^(!bKbdEmu))  
#define Led(value)  lastLedVal = value; LedUpdate()
#define LedOff() Led(false)
#define LedOn()  Led(true)

#define dmaWriteSm 0
#define fifoKbdRdSm 2
#define dmaReadSm  1
#define fifoReadSm 0
#define fifoWrite2Sm 1
#define dmaKbdWrSm 3

#ifdef __cplusplus
extern "C" {
#endif
void  updateTX();
#ifdef __cplusplus
}
#endif
