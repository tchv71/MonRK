#ifndef _GPIOS_H
#define _GPIOS_H

#define PIN_CD7     14
#define PIN_CSR     26
#define PIN_CSW     27
#define PIN_A0_28   28
#define PIN_A1_29   29
// #define PIN_nWAIT 2
// #define PIN_PDC_nIOW  2
#define PIN_DRQ     4
#define PIN_nDACK   5
// #define PIN_ADDRWR 5
#define PIN_nIOWR   2
#define PIN_nIORD   3
// #define PIN_nFFFF_R 23
// #define PIN_nFFFF_W 2
// #define PIN_PDC_nIOR  23
// #define PIN_HOLD2 9
// #define PIN_HLDA 22
#define PIN_DIR     8 // 0 - out, 1 - in
#define PIN_LED     25

#define PIN_nCS2    1
#define PIN_nWR     6
#define PIN_nRD     7
#define PIN_USR_KEY 24

#define GPIO_CD_MASK (0xff << PIN_CD7)
//#define GPIO_MASK(PIN_CSR) (0x01 << PIN_CSR)
//#define GPIO_MASK(PIN_CSW) (0x01 << PIN_CSW)
//#define GPIO_MASK(PIN_A0) (0x01 << PIN_A0_28)
//#define GPIO_MASK(PIN_A1_29) (0x01 << PIN_A1_29)
//#define PDC_nIOR_MASK (1 << PIN_PDC_nIOR)
//#define PDC_nIOW_MASK (1 << PIN_PDC_nIOW)
//#define HOLD2_MASK   (1 << PIN_HOLD2)
//#define HLDA_MASK    (1 << PIN_HLDA)
//#define ADDRWR_MASK  (1 << PIN_ADDRWR)


#define _SPI spi1
#define BAUD (1000 * 1000)


enum { PIN_SPI_RX = 12, PIN_SPI_CSn = 13, PIN_SPI_SCK = 10, PIN_SPI_TX = 11 };

#define GPIO_MASK(x) (1 << x)
// #define GPIO_MASK(PIN_A1)   (1 << PIN_A0_28)
// #define GPIO_MASK(PIN_A1) (1 << PIN_A1_29)
// #define GPIO_MASK(PIN_nCS2) (1 << PIN_nCS2)
// #define GPIO_MASK(PIN_nWR) (1 << PIN_nWR)
// #define GPIO_MASK(PIN_nRD) (1 << PIN_nRD)

// #define nWAIT_MASK (1 << PIN_nWAIT)
// #define GPIO_MASK(PIN_DRQ) (1 << PIN_DRQ)
// #define nDACK_MASK (1 << PIN_nDACK)
//#define GPIO_MASK(PIN_nIOWR) (1 << PIN_nIOWR)
//#define GPIO_MASK(PIN_nIORD) (1 << PIN_nIORD)
//#define GPIO_MASK(PIN_DIR) (1 << PIN_DIR)
//#define GPIO_MASK(PIN_USR_KEY) (1 << PIN_USR_KEY)

#define FIFO_PIO pio0
#define DMA_PIO pio1

#define FIFO_IRQ PIO0_IRQ_0

#endif
