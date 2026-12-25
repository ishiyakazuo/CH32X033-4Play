/******************************************************************************
 * Unified 4-Port NES/SNES & PSX/DualShock USB HID Adapter for WCH CH32X033F8P6
 * Toolchain: MounRiver Studio / riscv-none-embed-gcc with CH32X035 EVT SDK.
 * Based originally on 4NES4SNES from Raphnet (Original: https://github.com/raphnet/4nes4snes)
 * License: GPLv2
 ******************************************************************************/
/******************************************************************************
 * CH32X033F8P6 Pinout Mapping
 * 
 * TSSOP-20 Pin   CH32X033 Pin     SNES / NES Mode (5V)            PSX / PS2 Mode (3.3V)
 *    Pin 1          PB11             Status LED (active low/high)    Status LED
 *    Pin 2          PB12             Mode Select (High = SNES)       Mode Select (Tie GND = PSX)
 *    Pin 5          VSS              GND                             GND
 *    Pin 6          VDD              +5V USB VBUS (+0.1µF cap)       +3.3V LDO (+0.1µF cap)
 *    Pin 7          PA0              Latch (Output)                  Command / MOSI (Output)
 *    Pin 8          PA1              Clock (Output)                  Clock (Output)
 *    Pin 9          PA2              Data #1 (Input Pull-Up)         ATT / CS #1 (Output)
 *    Pin 10         PA3              Data #2 (Input Pull-Up)         ATT / CS #2 (Output)
 *    Pin 11         PA4              Data #3 (Input Pull-Up)         ATT / CS #3 (Output)
 *    Pin 12         PA5              Data #4 (Input Pull-Up)         ATT / CS #4 (Output)
 *    Pin 13         PA6              Multitap IO (Output)            Data / MISO (Input Pull-Up)
 *    Pin 14         PC16             USB D-                          USB D-
 *    Pin 15         PC17             USB D+                          USB D+
 *    Pin 18         PB1              Unused                          ACK (Input Pull-Up)
 * IMPORTANT!
 *  Voltage Selection:
 *   When running in SNES/NES mode (PB12 floating), power VDD directly from 5V USB VBUS.
 *   When running in PSX/PS2 mode (PB12 tied to GND), power VDD from a 3.3V LDO so the 3.3V DualShock controllers avoid damage.
 ******************************************************************************/
#include "ch32x035.h"
#include "debug.h"
#include <string.h>

#define NUM_GAMEPADS    4
#define POLL_INTERVAL   1   // 1ms (1000Hz) Full-Speed USB polling

/* ============================================================================
 * GPIO Pin Definitions (CH32X033F8P6 TSSOP-20)
 * ============================================================================ */
#define PIN_LATCH_CMD   GPIO_Pin_0   // PA0
#define PIN_CLOCK       GPIO_Pin_1   // PA1
#define PIN_DATA0_CS1   GPIO_Pin_2   // PA2
#define PIN_DATA1_CS2   GPIO_Pin_3   // PA3
#define PIN_DATA2_CS3   GPIO_Pin_4   // PA4
#define PIN_DATA3_CS4   GPIO_Pin_5   // PA5
#define PIN_MTAP_PSXDAT GPIO_Pin_6   // PA6

#define PIN_PSX_ACK     GPIO_Pin_1   // PB1
#define PIN_LED         GPIO_Pin_11  // PB11
#define PIN_MODE_SEL    GPIO_Pin_12  // PB12 (High/Float = SNES, Low/GND = PSX)

/* Atomic Bit Set/Reset Macros for Zero-Overhead Bit-Banging */
#define PA_SET(pin)     (GPIOA->BSHR = (pin))
#define PA_CLR(pin)     (GPIOA->BCR  = (pin))
#define PA_READ(pin)    ((GPIOA->INDR & (pin)) != 0)
#define PB_READ(pin)    ((GPIOB->INDR & (pin)) != 0)

/* ============================================================================
 * Operating Mode & Report Sizing
 * ============================================================================ */
typedef enum {
    MODE_SNES = 0,
    MODE_PSX  = 1
} AdapterMode_t;

static AdapterMode_t g_mode = MODE_SNES;

/* SNES Report: [ReportID(1), X(1), Y(1), Buttons1..12(2)] = 5 bytes
 * PSX  Report: [ReportID(1), X(1), Y(1), LX(1), LY(1), RX(1), RY(1), L2(1), R2(1), Buttons1..13(2)] = 11 bytes */
#define SNES_REPORT_LEN     5
#define PSX_REPORT_LEN      11
#define MAX_REPORT_LEN      16

static uint8_t g_report_len = SNES_REPORT_LEN;
static uint8_t HIDCtrl[NUM_GAMEPADS][MAX_REPORT_LEN];

/* ============================================================================
 * USB Descriptors
 * ============================================================================ */
static const uint8_t DevDesc[18] = {
    18, 0x01,
    0x10, 0x01,             // USB 1.1
    0x00, 0x00, 0x00,
    0x40,                   // EP0 Max Packet Size = 64 bytes
    0x50, 0x1D,             // VID: 0x1D50 (OpenMoko)
    0x2D, 0x60,             // PID: 0x602D
    0x00, 0x02,             // Device v2.00 (CH32X033 Unified)
    0x03, 0x02, 0x00, 0x01
};

#define SNES_REP_DESC_LEN   49
#define PSX_REP_DESC_LEN    55

#define SNES_REPORT_DESC(id) \
    0x05, 0x01, 0x09, 0x04, 0xA1, 0x01, \
        0x09, 0x01, 0xA1, 0x00, \
            0x85, (id), \
            0x09, 0x30, 0x09, 0x31, 0x15, 0x00, 0x26, 0xFF, 0x00, 0x75, 0x08, 0x95, 0x02, 0x81, 0x02, \
            0x05, 0x09, 0x19, 0x01, 0x29, 0x0C, 0x15, 0x00, 0x25, 0x01, 0x75, 0x01, 0x95, 0x0C, 0x81, 0x02, \
            0x95, 0x04, 0x81, 0x03, \
        0xC0, \
    0xC0

#define PSX_REPORT_DESC(id) \
    0x05, 0x01, 0x09, 0x04, 0xA1, 0x01, \
        0x85, (id), \
        0x09, 0x01, 0xA1, 0x00, \
            0x09, 0x30, 0x09, 0x31, 0x09, 0x32, 0x09, 0x33, 0x09, 0x34, 0x09, 0x35, 0x09, 0x36, 0x09, 0x37, \
            0x15, 0x00, 0x26, 0xFF, 0x00, 0x75, 0x08, 0x95, 0x08, 0x81, 0x02, \
        0xC0, \
        0x05, 0x09, 0x19, 0x01, 0x29, 0x0D, 0x15, 0x00, 0x25, 0x01, 0x75, 0x01, 0x95, 0x0D, 0x81, 0x02, \
        0x95, 0x03, 0x81, 0x03, \
    0xC0

static const uint8_t SnesRepDesc[NUM_GAMEPADS][SNES_REP_DESC_LEN] = {
    { SNES_REPORT_DESC(1) },
    { SNES_REPORT_DESC(2) },
    { SNES_REPORT_DESC(3) },
    { SNES_REPORT_DESC(4) }
};

static const uint8_t PsxRepDesc[NUM_GAMEPADS][PSX_REP_DESC_LEN] = {
    { PSX_REPORT_DESC(1) },
    { PSX_REPORT_DESC(2) },
    { PSX_REPORT_DESC(3) },
    { PSX_REPORT_DESC(4) }
};

#define CFG_DESC_LEN (9 + ((9 + 9 + 7) * NUM_GAMEPADS))
static uint8_t CfgDesc[CFG_DESC_LEN] = {
    9, 0x02, CFG_DESC_LEN, 0x00, NUM_GAMEPADS, 1, 0, 0xA0, 50,
    /* Interface 0 -> EP1 IN (0x81) */
    9, 0x04, 0, 0, 1, 0x03, 0, 0, 1,
    9, 0x21, 0x11, 0x01, 0, 1, 0x22, SNES_REP_DESC_LEN, 0,
    7, 0x05, 0x81, 0x03, 0x10, 0x00, POLL_INTERVAL,
    /* Interface 1 -> EP2 IN (0x82) */
    9, 0x04, 1, 0, 1, 0x03, 0, 0, 1,
    9, 0x21, 0x11, 0x01, 0, 1, 0x22, SNES_REP_DESC_LEN, 0,
    7, 0x05, 0x82, 0x03, 0x10, 0x00, POLL_INTERVAL,
    /* Interface 2 -> EP3 IN (0x83) */
    9, 0x04, 2, 0, 1, 0x03, 0, 0, 1,
    9, 0x21, 0x11, 0x01, 0, 1, 0x22, SNES_REP_DESC_LEN, 0,
    7, 0x05, 0x83, 0x03, 0x10, 0x00, POLL_INTERVAL,
    /* Interface 3 -> EP4 IN (0x84) */
    9, 0x04, 3, 0, 1, 0x03, 0, 0, 1,
    9, 0x21, 0x11, 0x01, 0, 1, 0x22, SNES_REP_DESC_LEN, 0,
    7, 0x05, 0x84, 0x03, 0x10, 0x00, POLL_INTERVAL
};

static const uint8_t LangDesc[]    = { 4, 0x03, 0x09, 0x04 };
static const uint8_t SnesDevStr[]  = { 34, 0x03, 'N',0,'E',0,'S',0,'/',0,'S',0,'N',0,'E',0,'S',0,' ',0,'G',0,'a',0,'m',0,'e',0,'p',0,'a',0,'d',0 };
static const uint8_t PsxDevStr[]   = { 24, 0x03, 'P',0,'S',0,'X',0,' ',0,'G',0,'a',0,'m',0,'e',0,'p',0,'a',0,'d',0 };
static const uint8_t ProdStr[]     = { 32, 0x03, '4',0,'P',0,'o',0,'r',0,'t',0,' ',0,'R',0,'e',0,'t',0,'r',0,'o',0,'2',0,'U',0,'S',0,'B',0 };
static const uint8_t ManuStr[]     = { 16, 0x03, 'R',0,'a',0,'p',0,'h',0,'n',0,'e',0,'t',0 };

/* ============================================================================
 * USBFS DMA Buffers & State (4-byte aligned for RISC-V DMA)
 * ============================================================================ */
__attribute__((aligned(4))) static uint8_t Ep0Buffer[64];
__attribute__((aligned(4))) static uint8_t Ep1Buffer[64];
__attribute__((aligned(4))) static uint8_t Ep2Buffer[64];
__attribute__((aligned(4))) static uint8_t Ep3Buffer[64];
__attribute__((aligned(4))) static uint8_t Ep4Buffer[64];

static uint8_t * const EpBuffers[4] = { Ep1Buffer, Ep2Buffer, Ep3Buffer, Ep4Buffer };

static volatile uint8_t ep_busy[4] = { 0, 0, 0, 0 };
static volatile uint8_t usb_ready  = 0;
static uint8_t  SetupReq, UsbConfig;
static uint16_t SetupLen;
static const uint8_t *pDescr;

typedef struct __attribute__((packed)) {
    uint8_t  bRequestType;
    uint8_t  bRequest;
    uint16_t wValue;
    uint16_t wIndex;
    uint16_t wLength;
} USB_SETUP_PACKET;

#define SetupPkt ((USB_SETUP_PACKET *)Ep0Buffer)

/* ============================================================================
 * NES / SNES Protocol Implementation
 * ============================================================================ */
static uint8_t snes_raw[8];
static uint8_t snes_nes_mask = 0;
static uint8_t snes_fourscore = 0;
static uint8_t snes_multitap = 0;

static void snes_poll_raw(void)
{
    uint8_t i, t1 = 0, t2 = 0, t3 = 0, t4 = 0;

    if (snes_fourscore) {
        PA_SET(PIN_LATCH_CMD); Delay_Us(12); PA_CLR(PIN_LATCH_CMD);
        for (i = 0; i < 8; i++) {
            Delay_Us(6); PA_CLR(PIN_CLOCK);
            t1 = (t1 << 1) | (!PA_READ(PIN_DATA0_CS1));
            t2 = (t2 << 1) | (!PA_READ(PIN_DATA1_CS2));
            Delay_Us(6); PA_SET(PIN_CLOCK);
        }
        for (i = 0; i < 8; i++) {
            Delay_Us(6); PA_CLR(PIN_CLOCK);
            t3 = (t3 << 1) | (!PA_READ(PIN_DATA0_CS1));
            t4 = (t4 << 1) | (!PA_READ(PIN_DATA1_CS2));
            Delay_Us(6); PA_SET(PIN_CLOCK);
        }
        for (i = 0; i < 8; i++) { Delay_Us(6); PA_CLR(PIN_CLOCK); Delay_Us(6); PA_SET(PIN_CLOCK); }
        snes_raw[0] = t1; snes_raw[2] = t2; snes_raw[4] = t3; snes_raw[6] = t4;
        snes_raw[1] = snes_raw[3] = snes_raw[5] = snes_raw[7] = 0;
        return;
    }

    if (snes_multitap) {
        PA_SET(PIN_LATCH_CMD); Delay_Us(12); PA_CLR(PIN_LATCH_CMD); Delay_Us(12);
        PA_SET(PIN_MTAP_PSXDAT); Delay_Us(6);
        for (i = 0; i < 8; i++) {
            PA_CLR(PIN_CLOCK); Delay_Us(6);
            t1 = (t1 << 1) | (!PA_READ(PIN_DATA0_CS1));
            t2 = (t2 << 1) | (!PA_READ(PIN_DATA1_CS2));
            PA_SET(PIN_CLOCK); Delay_Us(6);
        }
        snes_raw[0] = t1; snes_raw[2] = t2;
        for (i = 0; i < 8; i++) {
            PA_CLR(PIN_CLOCK); Delay_Us(6);
            t1 = (t1 >> 1) | ((!PA_READ(PIN_DATA0_CS1)) ? 0x80 : 0);
            t2 = (t2 >> 1) | ((!PA_READ(PIN_DATA1_CS2)) ? 0x80 : 0);
            PA_SET(PIN_CLOCK); Delay_Us(6);
        }
        snes_raw[1] = t1; snes_raw[3] = t2;

        PA_CLR(PIN_MTAP_PSXDAT); Delay_Us(6);
        for (i = 0; i < 8; i++) {
            PA_CLR(PIN_CLOCK); Delay_Us(6);
            t3 = (t3 << 1) | (!PA_READ(PIN_DATA0_CS1));
            t4 = (t4 << 1) | (!PA_READ(PIN_DATA1_CS2));
            PA_SET(PIN_CLOCK); Delay_Us(6);
        }
        snes_raw[4] = t3; snes_raw[6] = t4;
        for (i = 0; i < 8; i++) {
            PA_CLR(PIN_CLOCK); Delay_Us(6);
            t3 = (t3 >> 1) | ((!PA_READ(PIN_DATA0_CS1)) ? 0x80 : 0);
            t4 = (t4 >> 1) | ((!PA_READ(PIN_DATA1_CS2)) ? 0x80 : 0);
            PA_SET(PIN_CLOCK); Delay_Us(6);
        }
        snes_raw[5] = t3; snes_raw[7] = t4;
        return;
    }

    /* Standard 4-Port Simultaneous SNES/NES Read */
    PA_SET(PIN_LATCH_CMD);
    Delay_Us(12);
    PA_CLR(PIN_LATCH_CMD);

    for (i = 0; i < 8; i++) {
        Delay_Us(6);
        PA_CLR(PIN_CLOCK);
        t1 = (t1 << 1) | (!PA_READ(PIN_DATA0_CS1));
        t2 = (t2 << 1) | (!PA_READ(PIN_DATA1_CS2));
        t3 = (t3 << 1) | (!PA_READ(PIN_DATA2_CS3));
        t4 = (t4 << 1) | (!PA_READ(PIN_DATA3_CS4));
        Delay_Us(6);
        PA_SET(PIN_CLOCK);
    }
    snes_raw[0] = t1; snes_raw[2] = t2; snes_raw[4] = t3; snes_raw[6] = t4;

    t1 = t2 = t3 = t4 = 0;
    for (i = 0; i < 8; i++) {
        Delay_Us(6);
        PA_CLR(PIN_CLOCK);
        t1 = (t1 >> 1) | ((!PA_READ(PIN_DATA0_CS1)) ? 0x80 : 0);
        t2 = (t2 >> 1) | ((!PA_READ(PIN_DATA1_CS2)) ? 0x80 : 0);
        t3 = (t3 >> 1) | ((!PA_READ(PIN_DATA2_CS3)) ? 0x80 : 0);
        t4 = (t4 >> 1) | ((!PA_READ(PIN_DATA3_CS4)) ? 0x80 : 0);
        Delay_Us(6);
        PA_SET(PIN_CLOCK);
    }

    snes_nes_mask = ((t1 == 0xFF) ? 1 : 0) | ((t2 == 0xFF) ? 2 : 0) |
                    ((t3 == 0xFF) ? 4 : 0) | ((t4 == 0xFF) ? 8 : 0);

    snes_raw[1] = (snes_nes_mask & 1) ? 0x00 : t1;
    snes_raw[3] = (snes_nes_mask & 2) ? 0x00 : t2;
    snes_raw[5] = (snes_nes_mask & 4) ? 0x00 : t3;
    snes_raw[7] = (snes_nes_mask & 8) ? 0x00 : t4;
}

static void snes_init(void)
{
    GPIO_InitTypeDef cfg = {0};
    cfg.GPIO_Pin   = PIN_LATCH_CMD | PIN_CLOCK | PIN_MTAP_PSXDAT;
    cfg.GPIO_Mode  = GPIO_Mode_Out_PP;
    cfg.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_Init(GPIOA, &cfg);

    cfg.GPIO_Pin   = PIN_DATA0_CS1 | PIN_DATA1_CS2 | PIN_DATA2_CS3 | PIN_DATA3_CS4;
    cfg.GPIO_Mode  = GPIO_Mode_IPU;
    GPIO_Init(GPIOA, &cfg);

    PA_SET(PIN_CLOCK);
    PA_CLR(PIN_LATCH_CMD);
    snes_poll_raw();

    /* Detect FourScore */
    uint8_t dat18 = 0, hc = 0;
    PA_SET(PIN_LATCH_CMD); Delay_Us(12); PA_CLR(PIN_LATCH_CMD);
    for (uint8_t i = 0; i < 24; i++) {
        Delay_Us(6); PA_CLR(PIN_CLOCK);
        if (!PA_READ(PIN_DATA0_CS1)) { if (i == 19) dat18 = 1; } else { hc++; }
        Delay_Us(6); PA_SET(PIN_CLOCK);
    }
    if (dat18 && hc == 23) {
        snes_fourscore = 1;
        snes_nes_mask  = 0x0F;
    }

    /* Detect SNES Multitap */
    PA_CLR(PIN_MTAP_PSXDAT);
    if (PA_READ(PIN_DATA1_CS2)) {
        PA_SET(PIN_LATCH_CMD); Delay_Us(12);
        if (!PA_READ(PIN_DATA1_CS2)) {
            PA_CLR(PIN_LATCH_CMD); Delay_Us(12);
            if (PA_READ(PIN_DATA1_CS2)) snes_multitap = 1;
        }
    }
    PA_CLR(PIN_LATCH_CMD);
}

static void snes_build_reports(void)
{
    snes_poll_raw();
    for (uint8_t idx = 0; idx < NUM_GAMEPADS; idx++) {
        uint8_t b0 = snes_raw[idx * 2];
        uint8_t b1 = snes_raw[idx * 2 + 1];
        uint8_t *rep = HIDCtrl[idx];

        rep[0] = idx + 1;
        rep[1] = (b0 & 0x01) ? 255 : ((b0 & 0x02) ? 0 : 128);
        rep[2] = (b0 & 0x04) ? 255 : ((b0 & 0x08) ? 0 : 128);

        if (snes_nes_mask & (1 << idx)) {
            uint8_t v = ((b0 & 0x80) >> 3) | ((b0 & 0x40) >> 6) | ((b0 & 0x20) >> 3) | ((b0 & 0x10) >> 1);
            rep[3] = v;
            rep[4] = 0;
        } else {
            uint8_t v = ((b0 & 0x80) >> 7) | ((b0 & 0x40) >> 5) | ((b0 & 0x20) >> 3) | ((b0 & 0x10) >> 1) | ((b1 & 0x0F) << 4);
            rep[3] = v;
            rep[4] = (b1 & 0xF0) >> 4;
        }
    }
}

/* ============================================================================
 * PSX / DualShock Protocol Implementation (With Multi-Controller Fixes)
 * ============================================================================ */
static uint8_t psx_raw[NUM_GAMEPADS * 9];
static uint8_t psx_connected_mask = 0;
static const uint16_t psx_cs_pins[4] = { PIN_DATA0_CS1, PIN_DATA1_CS2, PIN_DATA2_CS3, PIN_DATA3_CS4 };

static const uint8_t psx_enter_cfg[] = { 0x01, 0x43, 0x00, 0x01, 0x00 };
static const uint8_t psx_set_mode[]  = { 0x01, 0x44, 0x00, 0x01, 0x03, 0x00, 0x00, 0x00, 0x00 };
static const uint8_t psx_exit_cfg[]  = { 0x01, 0x43, 0x00, 0x00, 0x5A, 0x5A, 0x5A, 0x5A, 0x5A };
static const uint8_t psx_poll_cmd[]  = { 0x01, 0x42, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00 };

static uint8_t psx_xfer_byte(uint8_t out)
{
    uint8_t in = 0;
    for (uint8_t bit = 0; bit < 8; bit++) {
        PA_CLR(PIN_CLOCK);
        if (out & 0x01) PA_SET(PIN_LATCH_CMD); else PA_CLR(PIN_LATCH_CMD);
        out >>= 1;
        Delay_Us(4);
        PA_SET(PIN_CLOCK);
        in >>= 1;
        if (PA_READ(PIN_MTAP_PSXDAT)) in |= 0x80;
        Delay_Us(4);
    }
    return in;
}

static uint8_t psx_wait_ack(void)
{
    uint8_t timeout = 100;
    while (timeout--) {
        if (!PB_READ(PIN_PSX_ACK)) {
            while (timeout && !PB_READ(PIN_PSX_ACK)) {
                timeout--;
                Delay_Us(1);
            }
            return 1;
        }
        Delay_Us(1);
    }
    return 0;
}

static void psx_cmd(const uint8_t *cmd, uint8_t *resp, uint8_t len, uint8_t ack_bytes)
{
    for (uint8_t i = 0; i < len; i++) {
        uint8_t b = psx_xfer_byte(cmd[i]);
        if (resp) resp[i] = b;
        if (i < ack_bytes) {
            if (!psx_wait_ack()) return;
        }
    }
}

static void psx_set_analog(uint8_t port)
{
    uint16_t cs = psx_cs_pins[port];
    PA_CLR(cs); Delay_Us(4); psx_cmd(psx_enter_cfg, NULL, sizeof(psx_enter_cfg), sizeof(psx_enter_cfg) - 1); PA_SET(cs); Delay_Us(12);
    PA_CLR(cs); Delay_Us(4); psx_cmd(psx_set_mode,  NULL, sizeof(psx_set_mode),  sizeof(psx_set_mode)  - 1); PA_SET(cs); Delay_Us(12);
    PA_CLR(cs); Delay_Us(4); psx_cmd(psx_exit_cfg,  NULL, sizeof(psx_exit_cfg),  sizeof(psx_exit_cfg)  - 1); PA_SET(cs); Delay_Us(12);
}

static void psx_init(void)
{
    GPIO_InitTypeDef cfg = {0};
    cfg.GPIO_Pin   = PIN_LATCH_CMD | PIN_CLOCK | PIN_DATA0_CS1 | PIN_DATA1_CS2 | PIN_DATA2_CS3 | PIN_DATA3_CS4;
    cfg.GPIO_Mode  = GPIO_Mode_Out_PP;
    cfg.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_Init(GPIOA, &cfg);

    cfg.GPIO_Pin   = PIN_MTAP_PSXDAT;
    cfg.GPIO_Mode  = GPIO_Mode_IPU;
    GPIO_Init(GPIOA, &cfg);

    cfg.GPIO_Pin   = PIN_PSX_ACK;
    cfg.GPIO_Mode  = GPIO_Mode_IPU;
    GPIO_Init(GPIOB, &cfg);

    PA_SET(PIN_CLOCK | PIN_LATCH_CMD | PIN_DATA0_CS1 | PIN_DATA1_CS2 | PIN_DATA2_CS3 | PIN_DATA3_CS4);
    psx_connected_mask = 0;
}

static void psx_build_reports(void)
{
    for (uint8_t i = 0; i < NUM_GAMEPADS; i++) {
        uint8_t port_bit = (1 << i);
        uint8_t off = i * 9;
        uint16_t cs = psx_cs_pins[i];

        if (!(psx_connected_mask & port_bit)) {
            psx_set_analog(i);
        }

        PA_CLR(cs);
        Delay_Us(4);
        psx_cmd(psx_poll_cmd, &psx_raw[off], 3, 3);
        uint8_t type = psx_raw[off + 1];

        if ((type == 0xFF) || ((type & 0x40) != 0x40)) {
            psx_connected_mask &= ~port_bit;
            memset(&psx_raw[off], 0xFF, 5);
            memset(&psx_raw[off + 5], 0x7F, 4);
            psx_raw[off] = 0;
            psx_raw[off + 2] = 0;
        } else {
            psx_connected_mask |= port_bit;
            if (type & 0x10) {
                psx_cmd(&psx_poll_cmd[3], &psx_raw[off + 3], 6, 5);
                if (type == 0x79) {
                    for (uint8_t j = 0; j < 10; j++) {
                        if (!psx_wait_ack()) break;
                        psx_xfer_byte(0);
                    }
                    psx_raw[off]     = psx_wait_ack() ? psx_xfer_byte(0) : 0; // L2 analog
                    psx_raw[off + 2] = psx_wait_ack() ? psx_xfer_byte(0) : 0; // R2 analog
                } else {
                    psx_raw[off]     = 0;
                    psx_raw[off + 2] = 0;
                }
            } else {
                psx_cmd(&psx_poll_cmd[3], &psx_raw[off + 3], 2, 1);
                memset(&psx_raw[off + 5], 0x7F, 4);
                psx_raw[off]     = 0;
                psx_raw[off + 2] = 0;
            }
        }
        PA_SET(cs);
        Delay_Us(10);

        /* Format USB HID Report */
        uint8_t *rep = HIDCtrl[i];
        uint8_t b0 = psx_raw[off + 3];
        uint8_t b1 = psx_raw[off + 4];

        rep[0] = i + 1;
        rep[1] = !(b0 & 0x80) ? 0 : (!(b0 & 0x20) ? 255 : 128); // D-Pad X
        rep[2] = !(b0 & 0x40) ? 255 : (!(b0 & 0x10) ? 0 : 128); // D-Pad Y

        if ((type & 0xF0) == 0x70) {
            rep[3] = psx_raw[off + 7]; // LX
            rep[4] = psx_raw[off + 8]; // LY
            rep[5] = psx_raw[off + 5]; // RX
            rep[6] = psx_raw[off + 6]; // RY
            rep[7] = psx_raw[off];     // L2
            rep[8] = psx_raw[off + 2]; // R2
        } else {
            rep[3] = rep[4] = rep[5] = rep[6] = 0x7F;
            rep[7] = rep[8] = 0;
        }

        rep[9]  = (!(b1 & 0x40) ? 0x01 : 0) | (!(b1 & 0x20) ? 0x02 : 0) |
                  (!(b1 & 0x80) ? 0x04 : 0) | (!(b1 & 0x10) ? 0x08 : 0) |
                  (!(b1 & 0x04) ? 0x10 : 0) | (!(b1 & 0x08) ? 0x20 : 0) |
                  (!(b0 & 0x01) ? 0x40 : 0) | (!(b0 & 0x08) ? 0x80 : 0);
        rep[10] = (!(b0 & 0x02) ? 0x02 : 0) | (!(b0 & 0x04) ? 0x04 : 0) |
                  (!(b1 & 0x01) ? 0x08 : 0) | (!(b1 & 0x02) ? 0x10 : 0);
    }
}

/* ============================================================================
 * CH32X033 USBFS Initialization & Interrupt Handler
 * ============================================================================ */
static void USBFS_Init_Device(void)
{
    /* Enable USBFS clock and configure PC16 (D-) / PC17 (D+) */
    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOC, ENABLE);
    RCC_AHBPeriphClockCmd(RCC_AHBPeriph_USBFS, ENABLE);

    GPIO_InitTypeDef gpio = {0};
    gpio.GPIO_Pin   = GPIO_Pin_16 | GPIO_Pin_17;
    gpio.GPIO_Mode  = GPIO_Mode_IN_FLOATING;
    GPIO_Init(GPIOC, &gpio);

    /* Configure internal USB pull-up and 5V/3.3V PHY transceiver */
    AFIO->CTLR = (AFIO->CTLR & ~(AFIO_CTLR_UDP_PUE | AFIO_CTLR_UDM_PUE | AFIO_CTLR_USB_PHY_V33))
               | AFIO_CTLR_UDP_PUE_1K5 | AFIO_CTLR_USB_IOEN;

    USBFSD->BASE_CTRL = 0x00;
    USBFSD->UEP4_1_MOD = USBFS_UEP1_TX_EN | USBFS_UEP4_TX_EN;
    USBFSD->UEP2_3_MOD = USBFS_UEP2_TX_EN | USBFS_UEP3_TX_EN;

    USBFSD->UEP0_DMA = (uint32_t)Ep0Buffer;
    USBFSD->UEP1_DMA = (uint32_t)Ep1Buffer;
    USBFSD->UEP2_DMA = (uint32_t)Ep2Buffer;
    USBFSD->UEP3_DMA = (uint32_t)Ep3Buffer;
    USBFSD->UEP4_DMA = (uint32_t)Ep4Buffer;

    USBFSD->UEP0_CTRL_H = USBFS_UEP_R_RES_ACK | USBFS_UEP_T_RES_NAK;
    USBFSD->UEP1_CTRL_H = USBFS_UEP_T_RES_NAK | USBFS_UEP_AUTO_TOG;
    USBFSD->UEP2_CTRL_H = USBFS_UEP_T_RES_NAK | USBFS_UEP_AUTO_TOG;
    USBFSD->UEP3_CTRL_H = USBFS_UEP_T_RES_NAK | USBFS_UEP_AUTO_TOG;
    USBFSD->UEP4_CTRL_H = USBFS_UEP_T_RES_NAK | USBFS_UEP_AUTO_TOG;

    USBFSD->DEV_ADDR  = 0x00;
    USBFSD->INT_FG    = 0xFF;
    USBFSD->INT_EN    = USBFS_UIE_SUSPEND | USBFS_UIE_TRANSFER | USBFS_UIE_BUS_RST;
    USBFSD->UDEV_CTRL = USBFS_UD_PD_DIS | USBFS_UD_PORT_EN;
    USBFSD->BASE_CTRL = USBFS_UC_DEV_PU_EN | USBFS_UC_INT_BUSY | USBFS_UC_DMA_EN;

    NVIC_EnableIRQ(USBFS_IRQn);
}

static void USB_Queue_Gamepad(uint8_t idx)
{
    if (!usb_ready || ep_busy[idx]) return;

    NVIC_DisableIRQ(USBFS_IRQn);
    ep_busy[idx] = 1;
    memcpy(EpBuffers[idx], HIDCtrl[idx], g_report_len);

    switch (idx) {
        case 0:
            USBFSD->UEP1_TX_LEN  = g_report_len;
            USBFSD->UEP1_CTRL_H  = (USBFSD->UEP1_CTRL_H & ~USBFS_UEP_T_RES_MASK) | USBFS_UEP_T_RES_ACK;
            break;
        case 1:
            USBFSD->UEP2_TX_LEN  = g_report_len;
            USBFSD->UEP2_CTRL_H  = (USBFSD->UEP2_CTRL_H & ~USBFS_UEP_T_RES_MASK) | USBFS_UEP_T_RES_ACK;
            break;
        case 2:
            USBFSD->UEP3_TX_LEN  = g_report_len;
            USBFSD->UEP3_CTRL_H  = (USBFSD->UEP3_CTRL_H & ~USBFS_UEP_T_RES_MASK) | USBFS_UEP_T_RES_ACK;
            break;
        case 3:
            USBFSD->UEP4_TX_LEN  = g_report_len;
            USBFSD->UEP4_CTRL_H  = (USBFSD->UEP4_CTRL_H & ~USBFS_UEP_T_RES_MASK) | USBFS_UEP_T_RES_ACK;
            break;
    }
    NVIC_EnableIRQ(USBFS_IRQn);
}

void USBFS_IRQHandler(void) __attribute__((interrupt("WCH-Interrupt-fast")));
void USBFS_IRQHandler(void)
{
    uint8_t intflag = USBFSD->INT_FG;
    uint8_t intst   = USBFSD->INT_ST;

    if (intflag & USBFS_UIF_TRANSFER) {
        uint8_t token = intst & USBFS_UIS_TOKEN_MASK;
        uint8_t endp  = intst & USBFS_UIS_ENDP_MASK;

        if (token == USBFS_UIS_TOKEN_IN) {
            switch (endp) {
                case 1:
                    USBFSD->UEP1_TX_LEN = 0;
                    USBFSD->UEP1_CTRL_H = (USBFSD->UEP1_CTRL_H & ~USBFS_UEP_T_RES_MASK) | USBFS_UEP_T_RES_NAK;
                    ep_busy[0] = 0;
                    break;
                case 2:
                    USBFSD->UEP2_TX_LEN = 0;
                    USBFSD->UEP2_CTRL_H = (USBFSD->UEP2_CTRL_H & ~USBFS_UEP_T_RES_MASK) | USBFS_UEP_T_RES_NAK;
                    ep_busy[1] = 0;
                    break;
                case 3:
                    USBFSD->UEP3_TX_LEN = 0;
                    USBFSD->UEP3_CTRL_H = (USBFSD->UEP3_CTRL_H & ~USBFS_UEP_T_RES_MASK) | USBFS_UEP_T_RES_NAK;
                    ep_busy[2] = 0;
                    break;
                case 4:
                    USBFSD->UEP4_TX_LEN = 0;
                    USBFSD->UEP4_CTRL_H = (USBFSD->UEP4_CTRL_H & ~USBFS_UEP_T_RES_MASK) | USBFS_UEP_T_RES_NAK;
                    ep_busy[3] = 0;
                    break;
                case 0:
                    switch (SetupReq) {
                        case USB_GET_DESCRIPTOR: {
                            uint16_t len = (SetupLen >= 64) ? 64 : SetupLen;
                            memcpy(Ep0Buffer, pDescr, len);
                            SetupLen -= len;
                            pDescr   += len;
                            USBFSD->UEP0_TX_LEN  = len;
                            USBFSD->UEP0_CTRL_H ^= USBFS_UEP_T_TOG;
                            break;
                        }
                        case USB_SET_ADDRESS:
                            USBFSD->DEV_ADDR    = (USBFSD->DEV_ADDR & USBFS_UDA_GP_BIT) | (SetupLen & 0x7F);
                            USBFSD->UEP0_CTRL_H = USBFS_UEP_R_RES_ACK | USBFS_UEP_T_RES_NAK;
                            break;
                        default:
                            USBFSD->UEP0_TX_LEN = 0;
                            USBFSD->UEP0_CTRL_H = USBFS_UEP_R_RES_ACK | USBFS_UEP_T_RES_NAK;
                            break;
                    }
                    break;
            }
        } else if (token == USBFS_UIS_TOKEN_SETUP && endp == 0) {
            uint16_t len = 0;
            SetupLen = SetupPkt->wLength;
            SetupReq = SetupPkt->bRequest;

            if ((SetupPkt->bRequestType & USB_REQ_TYP_MASK) != USB_REQ_TYP_STANDARD) {
                /* HID Class Requests (GetReport, SetIdle, SetProtocol, etc.) */
                switch (SetupReq) {
                    case 0x01: { /* GetReport */
                        uint8_t idx = SetupPkt->wIndex & 0x03;
                        memcpy(Ep0Buffer, HIDCtrl[idx], g_report_len);
                        len = g_report_len;
                        break;
                    }
                    case 0x02: /* GetIdle */
                    case 0x03: /* GetProtocol */
                        Ep0Buffer[0] = 0;
                        len = 1;
                        break;
                    case 0x09: /* SetReport */
                    case 0x0A: /* SetIdle */
                    case 0x0B: /* SetProtocol */
                        len = 0;
                        break;
                    default:
                        len = 0xFFFF;
                        break;
                }
            } else {
                switch (SetupReq) {
                    case USB_GET_DESCRIPTOR:
                        switch (SetupPkt->wValue >> 8) {
                            case 1:
                                pDescr = DevDesc;
                                len = sizeof(DevDesc);
                                break;
                            case 2:
                                pDescr = CfgDesc;
                                len = sizeof(CfgDesc);
                                break;
                            case 3: {
                                uint8_t str_idx = SetupPkt->wValue & 0xFF;
                                if (str_idx == 0)      { pDescr = LangDesc; len = LangDesc[0]; }
                                else if (str_idx == 1) { pDescr = (g_mode == MODE_PSX) ? PsxDevStr : SnesDevStr; len = pDescr [0]; }
                                else if (str_idx == 2) { pDescr = ProdStr;  len = ProdStr [0]; }
                                else if (str_idx == 3) { pDescr = ManuStr;  len = ManuStr [0]; }
                                else len = 0xFFFF;
                                break;
                            }
                            case 0x22: { /* HID Report Descriptor */
                                uint8_t iface = SetupPkt->wIndex & 0xFF;
                                if (iface < NUM_GAMEPADS) {
                                    if (g_mode == MODE_PSX) {
                                        pDescr = PsxRepDesc[iface];
                                        len    = PSX_REP_DESC_LEN;
                                    } else {
                                        pDescr = SnesRepDesc[iface];
                                        len    = SNES_REP_DESC_LEN;
                                    }
                                    if (iface == (NUM_GAMEPADS - 1)) usb_ready = 1;
                                } else {
                                    len = 0xFFFF;
                                }
                                break;
                            }
                            default:
                                len = 0xFFFF;
                                break;
                        }
                if (len != 0xFFFF) {
                if (SetupLen > len) SetupLen = len;
                len = (SetupLen >= 64) ? 64 : SetupLen;
                memcpy(Ep0Buffer, pDescr, len);
                SetupLen -= len;
                pDescr   += len;
                }
                break;
            case USB_SET_ADDRESS:
                SetupLen = SetupPkt->wValue & 0x7F;
                break;

            case USB_GET_CONFIGURATION:
                Ep0Buffer[0] = UsbConfig;
                len = (SetupLen >= 1) ? 1 : 0;
                break;

            case USB_SET_CONFIGURATION:
                UsbConfig = SetupPkt->wValue & 0xFF;
                if (UsbConfig) {
                    ep_busy[0] = ep_busy[1] = ep_busy[2] = ep_busy[3] = 0;
                    usb_ready  = 1;
                }
                break;

            case USB_CLEAR_FEATURE:
                if ((SetupPkt->bRequestType & USB_REQ_RECIP_MASK) == USB_REQ_RECIP_ENDP) {
                    switch (SetupPkt->wIndex & 0xFF) {
                        case 0x81: USBFSD->UEP1_CTRL_H = (USBFSD->UEP1_CTRL_H & ~(USBFS_UEP_T_TOG | USBFS_UEP_T_RES_MASK)) | USBFS_UEP_T_RES_NAK; ep_busy[0] = 0; break;
                        case 0x82: USBFSD->UEP2_CTRL_H = (USBFSD->UEP2_CTRL_H & ~(USBFS_UEP_T_TOG | USBFS_UEP_T_RES_MASK)) | USBFS_UEP_T_RES_NAK; ep_busy[1] = 0; break;
                        case 0x83: USBFSD->UEP3_CTRL_H = (USBFSD->UEP3_CTRL_H & ~(USBFS_UEP_T_TOG | USBFS_UEP_T_RES_MASK)) | USBFS_UEP_T_RES_NAK; ep_busy[2] = 0; break;
                        case 0x84: USBFSD->UEP4_CTRL_H = (USBFSD->UEP4_CTRL_H & ~(USBFS_UEP_T_TOG | USBFS_UEP_T_RES_MASK)) | USBFS_UEP_T_RES_NAK; ep_busy[3] = 0; break;
                        default: len = 0xFFFF; break;
                    }
                }
                break;

            case USB_GET_STATUS:
                Ep0Buffer[0] = 0;
                Ep0Buffer[1] = 0;
                len = (SetupLen >= 2) ? 2 : SetupLen;
                break;

            default:
                len = 0xFFFF;
                break;
            }
        }

        if (len == 0xFFFF) {
            SetupReq = 0xFF;
            USBFSD->UEP0_CTRL_H = USBFS_UEP_R_TOG | USBFS_UEP_T_TOG | USBFS_UEP_R_RES_STALL | USBFS_UEP_T_RES_STALL;
        } else {
            USBFSD->UEP0_TX_LEN = len;
            USBFSD->UEP0_CTRL_H = USBFS_UEP_R_TOG | USBFS_UEP_T_TOG | USBFS_UEP_R_RES_ACK | USBFS_UEP_T_RES_ACK;
        }
    } else if (token == USBFS_UIS_TOKEN_OUT && endp == 0) {
        USBFSD->UEP0_CTRL_H ^= USBFS_UEP_R_TOG;
    }
    USBFSD->INT_FG = USBFS_UIF_TRANSFER;
    }
    if (intflag & USBFS_UIF_BUS_RST) {
        USBFSD->DEV_ADDR    = 0x00;
        USBFSD->UEP0_CTRL_H = USBFS_UEP_R_RES_ACK | USBFS_UEP_T_RES_NAK;
        USBFSD->UEP1_CTRL_H = USBFS_UEP_T_RES_NAK | USBFS_UEP_AUTO_TOG;
        USBFSD->UEP2_CTRL_H = USBFS_UEP_T_RES_NAK | USBFS_UEP_AUTO_TOG;
        USBFSD->UEP3_CTRL_H = USBFS_UEP_T_RES_NAK | USBFS_UEP_AUTO_TOG;
        USBFSD->UEP4_CTRL_H = USBFS_UEP_T_RES_NAK | USBFS_UEP_AUTO_TOG;
        ep_busy[0] = ep_busy[1] = ep_busy[2] = ep_busy[3] = 0;
        usb_ready = 0;
        USBFSD->INT_FG = USBFS_UIF_BUS_RST;
    }
    if (intflag & USBFS_UIF_SUSPEND) {
        USBFSD->INT_FG = USBFS_UIF_SUSPEND;
    }
}

/* ============================================================================
• Main Application Entry
• ============================================================================ */
int main(void)
{
    NVIC_PriorityGroupConfig(NVIC_PriorityGroup_1);
    SystemCoreClockUpdate();
    Delay_Init();
    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOA | RCC_APB2Periph_GPIOB | RCC_APB2Periph_AFIO, ENABLE);/* Configure Status LED (PB11) and Mode Select Jumper (PB12, internal pull-up) */
    GPIO_InitTypeDef gpio = {0};
    gpio.GPIO_Pin   = PIN_LED;
    gpio.GPIO_Mode  = GPIO_Mode_Out_PP;
    gpio.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_Init(GPIOB, &gpio);
    gpio.GPIO_Pin   = PIN_MODE_SEL;
    gpio.GPIO_Mode  = GPIO_Mode_IPU;
    GPIO_Init(GPIOB, &gpio);
    Delay_Ms(5);/* Sample PB12 at boot: Low (GND) = PSX Mode, High (Float) = SNES/NES Mode */
    if (!PB_READ(PIN_MODE_SEL)) {
        g_mode       = MODE_PSX;
        g_report_len = PSX_REPORT_LEN;
        /* Patch HID Report Descriptor lengths inside CfgDesc for PSX (55 bytes) */
        CfgDesc [16] = PSX_REP_DESC_LEN;
        CfgDesc [41] = PSX_REP_DESC_LEN;
        CfgDesc [66] = PSX_REP_DESC_LEN;
        CfgDesc [91] = PSX_REP_DESC_LEN;
        psx_init();
    } else {
        g_mode       = MODE_SNES;
        g_report_len = SNES_REPORT_LEN;
        snes_init();
    } /* Pre-populate neutral HID reports before USB enumeration */
    memset(HIDCtrl, 0, sizeof(HIDCtrl));
    for (uint8_t i = 0; i < NUM_GAMEPADS; i++) {
        HIDCtrl[i] [0] = i + 1;
        HIDCtrl[i] [1] = 128;
        HIDCtrl[i] [2] = 128;
        if (g_mode == MODE_PSX) {
            HIDCtrl[i][3] = HIDCtrl[i][4] = HIDCtrl[i][5] = HIDCtrl[i][6] = 0x7F;
        }
    }
    USBFS_Init_Device();
    uint32_t led_counter = 0;
    while (1) {
        if (++led_counter >= 40) {
            GPIOB->OUTDR ^= PIN_LED;
            led_counter = 0;
        }
        if (g_mode == MODE_PSX) {
            psx_build_reports();
        } else {
            snes_build_reports();
        }
        for (uint8_t i = 0; i < NUM_GAMEPADS; i++) {
            USB_Queue_Gamepad(i);
        }
        Delay_Ms(1);
    }
}
