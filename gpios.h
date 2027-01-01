#ifndef _GPIOS_H
#define _GPIOS_H

#define PIN_nIOWR       2
#define PIN_nIORD       3
#define PIN_DRQ         4
#define PIN_nDACK       5
#define PIN_nCSW3       6
#define PIN_nCSR3       7
#define PIN_A0_28       8//28
#define PIN_A1_29       9//29
#define PIN_CD7         14
#define PIN_CSR         26
#define PIN_CSW         27

// #define PIN_nWAIT      2
// #define PIN_PDC_nIOW   2
// #define PIN_ADDRWR     5
//#define PIN_nFFFF_R     23
//#define PIN_nFFFF_W     2
//#define PIN_PDC_nIOR    23
//#define PIN_HOLD2       9
//#define PIN_HLDA        22
//#define PIN_DIR         8 // 0 - out, 1 - in // DIR is useless without levels shifter
//#define PIN_LED           25
//#define PIN_nCS2        1
//#define PIN_USR_KEY 24

#define GPIO_CD_MASK (0xff << PIN_CD7)

#define _SPI spi1
#define BAUD (1000 * 1000)


enum { PIN_SPI_RX = 12, PIN_SPI_CSn = 13, PIN_SPI_SCK = 10, PIN_SPI_TX = 11 };

#define GPIO_MASK(x) (1 << x)

#define FIFO_PIO pio0
#define DMA_PIO pio1
#define ADD_PIO pio2

#define FIFO_IRQ PIO0_IRQ_0

#endif
