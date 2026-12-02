/*
 * 8-channel EGT board firmware for STM32F103C8T6 (Blue Pill), board rev 1.2.
 *
 * This sketch is a cleaned-up, C8-specific version of the original 8xEGT
 * sketch. The original folders are intentionally left untouched.
 *
 * Main changes compared with the original:
 *   - MAX31855 results are read at 10 Hz without restarting/waiting for a
 *     conversion on every read. All eight chips convert in parallel.
 *   - A channel that is not installed, or that stops responding, is reported
 *     with a defined value instead of a false 0 C reading.
 *   - Faults are debounced, and recovery is debounced.
 *   - The Speeduino request parser is frame-safe and tolerates junk/partial
 *     frames.
 *   - CAN transmission is non-blocking and uses separate mailboxes for the
 *     two temperature frames and the status frame.
 *   - A status CAN frame (0x20C by default) reports channel health.
 *   - CAN initialization has an INAK wait and timeouts, and the IWDG watchdog
 *     is enabled.
 */

#include <Arduino.h>
#include "config.h"
#include "MAX31855.h"

/* This sketch is wired for the STM32F103C8T6 Blue Pill (CS pin PB12, status
 * LED PC13). Refuse to build for an unrelated MCU/pin map. */
#if !defined(STM32F103xB)
#error "8xEGT_C8 targets the STM32F103C8T6 (BluePill F103C8) only."
#endif

/* ------------------------------------------------------------------------- */
/* Serial ports                                                              */
/* ------------------------------------------------------------------------- */

#if EGT_DEBUG
/* Debug output always uses USART1 (PA9/PA10), independent of the generic
 * Serial selection in the Arduino IDE. */
Uart DebugSerial(USART1);
#endif

#if defined(HAVE_HWSERIAL3)
/* The core already defines Serial3 when SERIAL_UART_INSTANCE == 3. */
#else
Uart Serial3(USART3);  // Speeduino secondary serial, USART3 (PB10/PB11)
#endif

/* ------------------------------------------------------------------------- */
/* CAN types                                                                 */
/* ------------------------------------------------------------------------- */

enum BITRATE {
  CAN_50KBPS,
  CAN_100KBPS,
  CAN_125KBPS,
  CAN_250KBPS,
  CAN_500KBPS,
  CAN_1000KBPS
};

struct CAN_msg_t {
  uint16_t id;
  uint8_t data[8];
  uint8_t len;
};

struct CANBitTiming {
  uint8_t TS2;
  uint8_t TS1;
  uint8_t BRP;
};

/* Bit timing for APB1 = 36 MHz. */
static const CANBitTiming CAN_CONFIGS[6] = {
  { 2, 13, 45 },  // 50 kbps
  { 2, 15, 20 },  // 100 kbps
  { 2, 13, 18 },  // 125 kbps
  { 2, 13, 9 },   // 250 kbps
  { 2, 15, 4 },   // 500 kbps
  { 2, 15, 2 }    // 1000 kbps
};

/* ------------------------------------------------------------------------- */
/* Hardware                                                                  */
/* ------------------------------------------------------------------------- */

/* Chip-select pins for EGT channels 1-8. PB12 is CS 8 on this board, which
 * is why the on-board LED (PC13) is used for status instead. */
static MAX31855 chips[8] = {
  MAX31855(PA0),
  MAX31855(PA1),
  MAX31855(PA2),
  MAX31855(PA3),
  MAX31855(PB0),
  MAX31855(PB1),
  MAX31855(PB13),
  MAX31855(PB12)
};

/* ------------------------------------------------------------------------- */
/* Channel state                                                             */
/* ------------------------------------------------------------------------- */

enum ChannelState : uint8_t {
  CH_ABSENT = 0,
  CH_OK,
  CH_FAULT_OPEN,
  CH_FAULT_SHORT_GND,
  CH_FAULT_SHORT_VCC,
  CH_FAULT_SPI,
  CH_FAULT_UNKNOWN
};

struct Channel {
  int32_t raw;
  float temperature;       // value published to CAN / Speeduino
  float filtered;          // EMA state
  float coldJunction;
  ChannelState state;
  uint8_t faultCount;
  uint8_t goodCount;
  bool filterInitialized;
  bool chipPresent;
};

static Channel channels[8];

/* ------------------------------------------------------------------------- */
/* CAN state                                                                 */
/* ------------------------------------------------------------------------- */

static CAN_msg_t canMsg14 = { CAN_ID_SENSORS_1_4, { 0 }, 8 };
static CAN_msg_t canMsg58 = { CAN_ID_SENSORS_5_8, { 0 }, 8 };
#if CAN_STATUS_ENABLE
static CAN_msg_t canMsgStatus = { CAN_ID_STATUS, { 0 }, 8 };
#endif

static bool group14Present = false;
static bool group58Present = false;
static bool canReady = false;

static uint32_t canTxOk = 0;
static uint32_t canTxErr = 0;
static uint32_t canTxBusy = 0;
static uint32_t canTxAborts = 0;
static uint32_t mailboxBusySince[3] = { 0, 0, 0 };

static const uint32_t CAN_TME_BIT[3]  = { CAN_TSR_TME0,  CAN_TSR_TME1,  CAN_TSR_TME2 };
static const uint32_t CAN_TXOK_BIT[3] = { CAN_TSR_TXOK0, CAN_TSR_TXOK1, CAN_TSR_TXOK2 };
static const uint32_t CAN_TERR_BIT[3] = { CAN_TSR_TERR0, CAN_TSR_TERR1, CAN_TSR_TERR2 };
static const uint32_t CAN_RQCP_BIT[3] = { CAN_TSR_RQCP0, CAN_TSR_RQCP1, CAN_TSR_RQCP2 };
static const uint32_t CAN_ABRQ_BIT[3] = { CAN_TSR_ABRQ0, CAN_TSR_ABRQ1, CAN_TSR_ABRQ2 };

/* ------------------------------------------------------------------------- */
/* Speeduino secondary-serial parser state                                   */
/* ------------------------------------------------------------------------- */

static uint8_t canin_channel = 0;
static uint16_t CanAddress = 0;

enum RxState : uint8_t {
  RX_IDLE = 0,
  RX_COLLECT
};

static RxState rxState = RX_IDLE;
static uint8_t rxBuf[3];
static uint8_t rxCount = 0;
static uint32_t rxLastMs = 0;

/* ------------------------------------------------------------------------- */
/* Scheduler state                                                           */
/* ------------------------------------------------------------------------- */

static uint32_t lastSampleMs = 0;
static uint32_t lastCanSendMs = 0;
static uint32_t lastDebugPrintMs = 0;
static uint32_t lastAbsentScanMs = 0;
#if STATUS_LED_ENABLE
static uint32_t lastLedMs = 0;
#endif
#if CAN_STATUS_ENABLE
static uint32_t lastStatusSendMs = 0;
#endif

/* ------------------------------------------------------------------------- */
/* Prototypes                                                                */
/* ------------------------------------------------------------------------- */

static enum BITRATE bitrateFromKbps(uint16_t kbps);
static bool CANInit(enum BITRATE bitrate);
static bool canSend(uint8_t mbx, const CAN_msg_t *msg);
static void canPollTxStatus(void);
#if CAN_STATUS_ENABLE
static void buildStatusFrame(void);
#endif

static void CheckDataRequest(void);
static void SendDataToSpeeduino(void);

static void updateGroupPresence(void);
static bool probeChannel(uint8_t i, int32_t *rawOut);
static void detectChannelAtBoot(uint8_t i);
static void initializeChannel(uint8_t i, int32_t raw);
static void sampleChannels(void);
static void scanAbsentChannels(void);
static void processSample(uint8_t i, int32_t raw);
static void handleGood(uint8_t i, float temp);
static void handleFault(uint8_t i, ChannelState fault);

static void stageChannel(uint8_t i, uint16_t value);
static uint16_t packTemperature(float temp);
static float faultValue(ChannelState state);
static ChannelState mapFault(uint8_t status);
static const char *stateName(ChannelState state);

static void debugEvent(uint8_t ch, const char *msg);
static void printDebugStatus(void);
static void watchdogInit(void);
static inline void watchdogFeed(void);
#if EGT_DEBUG
static const char *resetCauseString(uint32_t csr);
#endif

static inline bool rawValid(int32_t raw);
static inline bool validTemperature(float temp);

/* ------------------------------------------------------------------------- */
/* Small helpers                                                             */
/* ------------------------------------------------------------------------- */

static inline bool rawValid(int32_t raw) {
  /* An absent chip usually floats to 0x00000000 or 0xFFFFFFFF. A real
   * MAX31855 always has bits 17 and 3 low, so 0xFFFFFFFF is impossible. */
  if (raw == 0 || raw == (int32_t)0xFFFFFFFF) return false;

  /* The individual fault bits D2..D0 are only valid when the fault bit D16
   * is set. A pattern with D16 low but D2..D0 high cannot come from a real
   * conversion and is treated as a bus/SPI problem. */
  if ((raw & 0x00010000L) == 0 && (raw & 0x00000007L) != 0) return false;

  return true;
}

static inline bool validTemperature(float temp) {
  return (temp >= EGT_MIN_VALID_C) && (temp <= EGT_MAX_VALID_C);
}

static enum BITRATE bitrateFromKbps(uint16_t kbps) {
  switch (kbps) {
    case 50:   return CAN_50KBPS;
    case 100:  return CAN_100KBPS;
    case 125:  return CAN_125KBPS;
    case 250:  return CAN_250KBPS;
    case 500:  return CAN_500KBPS;
    case 1000: return CAN_1000KBPS;
    default:   return CAN_500KBPS;
  }
}

#if EGT_DEBUG
static const char *resetCauseString(uint32_t csr) {
  if (csr & RCC_CSR_IWDGRSTF) return "IWDG";
  if (csr & RCC_CSR_WWDGRSTF) return "WWDG";
  if (csr & RCC_CSR_SFTRSTF)  return "SOFT";
  if (csr & RCC_CSR_PORRSTF)  return "POR";
  if (csr & RCC_CSR_PINRSTF)  return "PIN";
  return "UNKNOWN";
}
#endif

/* ------------------------------------------------------------------------- */
/* Watchdog                                                                  */
/* ------------------------------------------------------------------------- */

static void watchdogInit(void) {
#if EGT_WDT_ENABLE
  IWDG->KR = 0xCCCC;              // start the independent watchdog
  IWDG->KR = 0x5555;              // enable write access to PR/RLR
  IWDG->PR = EGT_WDT_PRESCALER;
  IWDG->RLR = EGT_WDT_RELOAD;
  while (IWDG->SR) { }            // wait for the registers to be updated
  IWDG->KR = 0xAAAA;              // reload
#endif
}

static inline void watchdogFeed(void) {
#if EGT_WDT_ENABLE
  IWDG->KR = 0xAAAA;
#endif
}

/* ------------------------------------------------------------------------- */
/* CAN                                                                       */
/* ------------------------------------------------------------------------- */

static bool CANInit(enum BITRATE bitrate) {
  RCC->APB1ENR |= RCC_APB1ENR_CAN1EN;
  RCC->APB2ENR |= RCC_APB2ENR_AFIOEN | RCC_APB2ENR_IOPAEN;

  AFIO->MAPR &= ~AFIO_MAPR_CAN_REMAP;  // CAN on PA11/PA12

  /* PA11 = CAN_RX (input pull-up), PA12 = CAN_TX (alternate push-pull). */
  GPIOA->CRH &= 0xFFF00FFF;
  GPIOA->CRH |= 0x000B8000UL;  // PA12 = AF push-pull, PA11 = input
  GPIOA->ODR |= 0x0800UL;      // PA11 pull-up (active when PA11 is an input)

  CAN1->MCR = CAN_MCR_INRQ | CAN_MCR_NART | CAN_MCR_ABOM;

  uint32_t start = millis();
  while (!(CAN1->MSR & CAN_MSR_INAK)) {
    if (millis() - start > CAN_INIT_TIMEOUT_MS) return false;
  }

  CAN1->BTR &= ~(((0x03UL) << 24) | ((0x07UL) << 20) | ((0x0FUL) << 16) | (0x1FFUL));
  CAN1->BTR |= (((CAN_CONFIGS[bitrate].TS2 - 1) & 0x07UL) << 20) |
               (((CAN_CONFIGS[bitrate].TS1 - 1) & 0x0FUL) << 16) |
               ((CAN_CONFIGS[bitrate].BRP - 1) & 0x1FFUL);

  CAN1->FMR |= 0x1UL;        // filter initialization mode
  CAN1->FMR &= 0xFFFFC0FFUL; // clear CAN2 start bank
  CAN1->FMR |= 0x1CUL << 8;  // assign all filters to CAN1

  CAN1->FA1R &= ~(0x1UL);    // deactivate filter 0
  CAN1->FS1R |= 0x1UL;       // 32-bit filter
  CAN1->sFilterRegister[0].FR1 = 0x0UL;
  CAN1->sFilterRegister[0].FR2 = 0x0UL;
  CAN1->FM1R &= ~(0x1UL);    // mask mode
  CAN1->FFA1R &= ~(0x1UL);   // FIFO 0
  CAN1->FA1R |= 0x1UL;       // activate filter 0

  CAN1->FMR &= ~(0x1UL);     // leave filter initialization mode
  CAN1->MCR &= ~CAN_MCR_INRQ;

  start = millis();
  while (CAN1->MSR & CAN_MSR_INAK) {
    if (millis() - start > CAN_INIT_TIMEOUT_MS) return false;
  }

  return true;
}

static bool canSend(uint8_t mbx, const CAN_msg_t *msg) {
  if (!canReady || mbx > 2 || msg == nullptr) return false;

  if (!(CAN1->TSR & CAN_TME_BIT[mbx])) {
    canTxBusy++;
    if (mailboxBusySince[mbx] == 0) {
      mailboxBusySince[mbx] = millis();
    } else if (millis() - mailboxBusySince[mbx] > CAN_BUSY_TIMEOUT_MS) {
      CAN1->TSR = CAN_ABRQ_BIT[mbx];
      mailboxBusySince[mbx] = 0;
      canTxAborts++;
    }
    return false;
  }
  mailboxBusySince[mbx] = 0;

  CAN1->sTxMailBox[mbx].TIR = ((uint32_t)(msg->id & 0x7FFUL) << 21);
  CAN1->sTxMailBox[mbx].TDTR = (msg->len & 0xFUL);

  CAN1->sTxMailBox[mbx].TDLR = (((uint32_t)msg->data[3] << 24) |
                                ((uint32_t)msg->data[2] << 16) |
                                ((uint32_t)msg->data[1] << 8)  |
                                ((uint32_t)msg->data[0]));

  CAN1->sTxMailBox[mbx].TDHR = (((uint32_t)msg->data[7] << 24) |
                                ((uint32_t)msg->data[6] << 16) |
                                ((uint32_t)msg->data[5] << 8)  |
                                ((uint32_t)msg->data[4]));

  CAN1->sTxMailBox[mbx].TIR |= CAN_TI0R_TXRQ;
  return true;
}

static void canPollTxStatus(void) {
  if (!canReady) return;

  for (uint8_t mbx = 0; mbx < 3; mbx++) {
    uint32_t clear = 0;

    if (CAN1->TSR & CAN_TXOK_BIT[mbx]) {
      canTxOk++;
      clear |= CAN_TXOK_BIT[mbx];
    }
    if (CAN1->TSR & CAN_TERR_BIT[mbx]) {
      canTxErr++;
      clear |= CAN_TERR_BIT[mbx];
    }
    if (CAN1->TSR & CAN_RQCP_BIT[mbx]) {
      clear |= CAN_RQCP_BIT[mbx];
    }
    if (clear) {
      CAN1->TSR = clear;  // write 1 to clear the completed flags
    }
  }
}

#if CAN_STATUS_ENABLE
static void buildStatusFrame(void) {
  uint8_t present = 0;
  uint8_t ok = 0;
  uint8_t open = 0;
  uint8_t shortGnd = 0;
  uint8_t shortVcc = 0;
  uint8_t spi = 0;
  bool anyFault = false;

  for (uint8_t i = 0; i < 8; i++) {
    if (channels[i].chipPresent) present |= (1U << i);

    switch (channels[i].state) {
      case CH_OK:
        ok |= (1U << i);
        break;
      case CH_FAULT_OPEN:
        open |= (1U << i);
        anyFault = true;
        break;
      case CH_FAULT_SHORT_GND:
        shortGnd |= (1U << i);
        anyFault = true;
        break;
      case CH_FAULT_SHORT_VCC:
        shortVcc |= (1U << i);
        anyFault = true;
        break;
      case CH_FAULT_SPI:
      case CH_FAULT_UNKNOWN:
        spi |= (1U << i);
        anyFault = true;
        break;
      default:
        break;
    }
  }

  canMsgStatus.data[0] = present;
  canMsgStatus.data[1] = ok;
  canMsgStatus.data[2] = open;
  canMsgStatus.data[3] = shortGnd;
  canMsgStatus.data[4] = shortVcc;
  canMsgStatus.data[5] = spi;
  canMsgStatus.data[6] = ((FW_VERSION_MAJOR & 0x0F) << 4) | (FW_VERSION_MINOR & 0x0F);

  uint8_t flags = 0;
  if (canReady) flags |= 0x01;
  if (group14Present) flags |= 0x02;
  if (group58Present) flags |= 0x04;
  if (anyFault) flags |= 0x08;
  if (present != 0xFF) flags |= 0x10;
  canMsgStatus.data[7] = flags;
}
#endif

/* ------------------------------------------------------------------------- */
/* Channel helpers                                                           */
/* ------------------------------------------------------------------------- */

static float faultValue(ChannelState state) {
  switch (state) {
    case CH_FAULT_SHORT_VCC: return EGT_FAULT_SHORT_VCC;
    case CH_FAULT_SHORT_GND: return EGT_FAULT_SHORT_GND;
    case CH_FAULT_OPEN:      return EGT_FAULT_OPEN;
    default:                 return EGT_FAULT_UNKNOWN;
  }
}

static ChannelState mapFault(uint8_t status) {
  switch (status) {
    case MAX31855_THERMOCOUPLE_SHORT_TO_VCC:  return CH_FAULT_SHORT_VCC;
    case MAX31855_THERMOCOUPLE_SHORT_TO_GND:  return CH_FAULT_SHORT_GND;
    case MAX31855_THERMOCOUPLE_NOT_CONNECTED: return CH_FAULT_OPEN;
    default:                                  return CH_FAULT_UNKNOWN;
  }
}

static const char *stateName(ChannelState state) {
  switch (state) {
    case CH_OK:              return "OK";
    case CH_ABSENT:          return "ABSENT";
    case CH_FAULT_OPEN:      return "OPEN";
    case CH_FAULT_SHORT_GND: return "SHORT_GND";
    case CH_FAULT_SHORT_VCC: return "SHORT_VCC";
    case CH_FAULT_SPI:       return "SPI_ERR";
    case CH_FAULT_UNKNOWN:   return "FAULT";
    default:                 return "?";
  }
}

static uint16_t packTemperature(float temp) {
  if (temp <= 0.0f) return 0;
  if (temp >= 65535.0f) return 65535;
  return (uint16_t)(temp + 0.5f);
}

static void stageChannel(uint8_t i, uint16_t value) {
  if (i < 4) {
    canMsg14.data[2 * i]     = lowByte(value);
    canMsg14.data[2 * i + 1] = highByte(value);
  } else {
    uint8_t j = i - 4;
    canMsg58.data[2 * j]     = lowByte(value);
    canMsg58.data[2 * j + 1] = highByte(value);
  }
}

static void debugEvent(uint8_t ch, const char *msg) {
#if EGT_DEBUG
  DebugSerial.print("CH");
  DebugSerial.print(ch + 1);
  DebugSerial.print(": ");
  DebugSerial.println(msg);
#else
  (void)ch;
  (void)msg;
#endif
}

static void updateGroupPresence(void) {
  uint8_t present = 0;
  for (uint8_t i = 0; i < 8; i++) {
    if (channels[i].chipPresent) present |= (1U << i);
  }
  group14Present = (present & 0x0F) != 0;
  group58Present = (present & 0xF0) != 0;
}

static void initializeChannel(uint8_t i, int32_t raw) {
  Channel &c = channels[i];

  c.raw = raw;
  c.coldJunction = chips[i].getColdJunctionTemperature(raw);
  c.filterInitialized = false;
  c.faultCount = 0;
  c.goodCount = 0;

  uint8_t status = chips[i].detectThermocouple(raw);
  if (status != MAX31855_THERMOCOUPLE_OK) {
    c.state = mapFault(status);
    c.faultCount = FAULT_DEBOUNCE_COUNT;
    c.temperature = faultValue(c.state);
    stageChannel(i, (uint16_t)c.temperature);
    return;
  }

  float temp = chips[i].getTemperature(raw);
  if (!validTemperature(temp)) {
    c.state = CH_FAULT_UNKNOWN;
    c.faultCount = FAULT_DEBOUNCE_COUNT;
    c.temperature = EGT_FAULT_UNKNOWN;
    stageChannel(i, EGT_FAULT_UNKNOWN);
    return;
  }

  c.state = CH_OK;
  c.filtered = temp;
  c.filterInitialized = true;
  c.temperature = temp;
  stageChannel(i, packTemperature(temp));
}

/* A real MAX31855 keeps returning the same latched conversion for 70-100 ms,
 * while a floating MISO line is very unlikely to produce the chip-ID pattern
 * twice in a row. Requiring two consecutive valid reads keeps empty channels
 * from being detected by noise. */
static bool probeChannel(uint8_t i, int32_t *rawOut) {
  int32_t raw = 0;

  for (uint8_t pass = 0; pass < 2; pass++) {
    raw = chips[i].readRawData();
    if (!rawValid(raw) || chips[i].getChipID(raw) != MAX31855_ID) return false;
  }

  if (rawOut) *rawOut = raw;
  return true;
}

static void detectChannelAtBoot(uint8_t i) {
  int32_t raw = 0;
  bool found = false;

  for (uint8_t attempt = 0; attempt < BOOT_DETECT_RETRIES; attempt++) {
    if (probeChannel(i, &raw)) {
      found = true;
      break;
    }
    delay(BOOT_DETECT_RETRY_DELAY_MS);
  }

  if (!found) {
    channels[i].chipPresent = false;
    channels[i].state = CH_ABSENT;
    channels[i].faultCount = 0;
    channels[i].goodCount = 0;
    channels[i].filterInitialized = false;
    channels[i].temperature = EGT_ABSENT_VALUE;
    channels[i].coldJunction = 0;
    stageChannel(i, EGT_ABSENT_VALUE);
    debugEvent(i, "ABSENT");
    return;
  }

  channels[i].chipPresent = true;
  initializeChannel(i, raw);
  debugEvent(i, stateName(channels[i].state));
}

static void handleGood(uint8_t i, float temp) {
  Channel &c = channels[i];

  c.faultCount = 0;

  if (c.state == CH_OK) {
    if (!c.filterInitialized) {
      c.filtered = temp;
      c.filterInitialized = true;
    } else {
      c.filtered = (EGT_FILTER_ALPHA * temp) + ((1.0f - EGT_FILTER_ALPHA) * c.filtered);
    }
    c.temperature = c.filtered;
    stageChannel(i, packTemperature(c.temperature));
    c.goodCount = 0;
    return;
  }

  if (c.goodCount < 255) c.goodCount++;

  if (c.goodCount >= RECOVERY_DEBOUNCE_COUNT) {
    c.state = CH_OK;
    c.filtered = temp;
    c.filterInitialized = true;
    c.temperature = temp;
    c.goodCount = 0;
    stageChannel(i, packTemperature(c.temperature));
    debugEvent(i, "OK");
  }
}

static void handleFault(uint8_t i, ChannelState fault) {
  Channel &c = channels[i];

  c.goodCount = 0;
  if (c.faultCount < 255) c.faultCount++;

  if (c.faultCount < FAULT_DEBOUNCE_COUNT) {
    /* Keep the last good value until the fault is confirmed. */
    return;
  }

  if (c.state != fault) {
    c.state = fault;
    c.filterInitialized = false;
    c.temperature = faultValue(fault);
    stageChannel(i, (uint16_t)c.temperature);
    debugEvent(i, stateName(fault));
  }
}

static void processSample(uint8_t i, int32_t raw) {
  Channel &c = channels[i];

  if (!rawValid(raw) || chips[i].getChipID(raw) != MAX31855_ID) {
    handleFault(i, CH_FAULT_SPI);
    return;
  }

  c.raw = raw;
  c.coldJunction = chips[i].getColdJunctionTemperature(raw);

  uint8_t status = chips[i].detectThermocouple(raw);
  if (status != MAX31855_THERMOCOUPLE_OK) {
    handleFault(i, mapFault(status));
    return;
  }

  float temp = chips[i].getTemperature(raw);
  if (!validTemperature(temp)) {
    handleFault(i, CH_FAULT_UNKNOWN);
    return;
  }

  handleGood(i, temp);
}

static void sampleChannels(void) {
  for (uint8_t i = 0; i < 8; i++) {
    if (!channels[i].chipPresent) continue;

    int32_t raw = chips[i].readRawData();
    processSample(i, raw);
  }
}

static void scanAbsentChannels(void) {
  bool changed = false;

  for (uint8_t i = 0; i < 8; i++) {
    if (channels[i].chipPresent) continue;

    int32_t raw = 0;
    if (!probeChannel(i, &raw)) continue;

    channels[i].chipPresent = true;
    initializeChannel(i, raw);
    changed = true;
    debugEvent(i, "DETECTED");
  }

  if (changed) updateGroupPresence();
}

/* ------------------------------------------------------------------------- */
/* Speeduino secondary serial                                                */
/* ------------------------------------------------------------------------- */

static void SendDataToSpeeduino(void) {
  const CAN_msg_t *msg = (CanAddress == CAN_ID_SENSORS_1_4) ? &canMsg14 : &canMsg58;

  Serial3.write((uint8_t)'G');       // reply "G" cmd
  Serial3.write((uint8_t)1);         // confirm cmd received and valid
  Serial3.write(canin_channel);      // confirm the destination channel

  for (uint8_t i = 0; i < 8; i++) {
    Serial3.write(msg->data[i]);
  }
}

static void CheckDataRequest(void) {
  while (Serial3.available() > 0) {
    uint8_t b = (uint8_t)Serial3.read();

    if (rxState == RX_IDLE) {
      if (b == 'R') {
        rxState = RX_COLLECT;
        rxCount = 0;
        rxLastMs = millis();
      }
      continue;
    }

    /* Resynchronise if a new start byte arrives. The valid channel values
     * (1..8) and the two CAN addresses never contain 'R'. */
    if (b == 'R') {
      rxCount = 0;
      rxLastMs = millis();
      continue;
    }

    rxBuf[rxCount++] = b;
    rxLastMs = millis();

    if (rxCount >= 3) {
      rxState = RX_IDLE;
      canin_channel = rxBuf[0];
      CanAddress = (uint16_t)rxBuf[1] | ((uint16_t)rxBuf[2] << 8);

      if (CanAddress == CAN_ID_SENSORS_1_4 || CanAddress == CAN_ID_SENSORS_5_8) {
        SendDataToSpeeduino();
      }
    }
  }

  if (rxState != RX_IDLE && (millis() - rxLastMs) > SERIAL_RX_TIMEOUT_MS) {
    rxState = RX_IDLE;
    rxCount = 0;
  }
}

/* ------------------------------------------------------------------------- */
/* Diagnostics                                                               */
/* ------------------------------------------------------------------------- */

static void printDebugStatus(void) {
#if EGT_DEBUG
  for (uint8_t i = 0; i < 8; i++) {
    DebugSerial.print("CH");
    DebugSerial.print(i + 1);
    DebugSerial.print(":");
    DebugSerial.print(stateName(channels[i].state));

    if (channels[i].state == CH_OK) {
      DebugSerial.print(" ");
      DebugSerial.print(channels[i].temperature, 1);
      DebugSerial.print("C");
    }

    if (i < 7) DebugSerial.print(" | ");
  }
  DebugSerial.println();

  uint8_t present = 0;
  for (uint8_t i = 0; i < 8; i++) {
    if (channels[i].chipPresent) present |= (1U << i);
  }

  DebugSerial.print("CAN ok=");
  DebugSerial.print(canTxOk);
  DebugSerial.print(" err=");
  DebugSerial.print(canTxErr);
  DebugSerial.print(" busy=");
  DebugSerial.print(canTxBusy);
  DebugSerial.print(" abort=");
  DebugSerial.print(canTxAborts);
  DebugSerial.print(" present=0x");
  DebugSerial.println(present, HEX);
#endif
}

/* ------------------------------------------------------------------------- */
/* Setup / loop                                                              */
/* ------------------------------------------------------------------------- */

void setup() {
#if STATUS_LED_ENABLE
  pinMode(STATUS_LED_PIN, OUTPUT);
  digitalWrite(STATUS_LED_PIN, HIGH);  // Blue Pill LED is active low: start off
#endif

#if EGT_DEBUG
  DebugSerial.begin(DEBUG_BAUD);
#endif
  Serial3.begin(SPEEDUINO_BAUD);

#if EGT_DEBUG
  uint32_t csr = RCC->CSR;
  RCC->CSR |= RCC_CSR_RMVF;

  DebugSerial.println();
  DebugSerial.print("8Ch EGT fw ");
  DebugSerial.print(FW_VERSION_STRING);
  DebugSerial.print(" board Rev ");
  DebugSerial.println(BOARD_REV_STRING);
  DebugSerial.print("CAN ");
  DebugSerial.print(CAN_BITRATE_KBPS);
  DebugSerial.print(" kbps IDs 0x");
  DebugSerial.print(CAN_ID_SENSORS_1_4, HEX);
  DebugSerial.print("/0x");
  DebugSerial.print(CAN_ID_SENSORS_5_8, HEX);
#if CAN_STATUS_ENABLE
  DebugSerial.print("/0x");
  DebugSerial.print(CAN_ID_STATUS, HEX);
#endif
  DebugSerial.print(" reset=");
  DebugSerial.println(resetCauseString(csr));
#endif

  canReady = CANInit(bitrateFromKbps(CAN_BITRATE_KBPS));
#if EGT_DEBUG
  DebugSerial.println(canReady ? "CAN init OK" : "CAN init FAILED");
#endif

  for (uint8_t i = 0; i < 8; i++) {
    chips[i].begin();
  }
  SPI.begin();
  delay(MAX31855_CONVERSION_POWER_UP_TIME);

  for (uint8_t i = 0; i < 8; i++) {
    detectChannelAtBoot(i);
  }
  updateGroupPresence();

#if EGT_DEBUG
  uint8_t present = 0;
  for (uint8_t i = 0; i < 8; i++) {
    if (channels[i].chipPresent) present |= (1U << i);
  }

  DebugSerial.print("Present mask: 0x");
  DebugSerial.print(present, HEX);
  DebugSerial.print(" group 1-4: ");
  DebugSerial.print(group14Present ? "yes" : "no");
  DebugSerial.print(", group 5-8: ");
  DebugSerial.println(group58Present ? "yes" : "no");
#endif

  watchdogInit();

  uint32_t now = millis();
  lastSampleMs = now;
  lastCanSendMs = now;
  lastDebugPrintMs = now;
  lastAbsentScanMs = now;
#if STATUS_LED_ENABLE
  lastLedMs = now;
#endif
#if CAN_STATUS_ENABLE
  lastStatusSendMs = now;
#endif
}

void loop() {
  watchdogFeed();

  uint32_t now = millis();

  /* Service the Speeduino request stream every pass, including the
   * timeout handling for a partial frame. */
  CheckDataRequest();

  /* Sample all installed MAX31855 chips at 10 Hz. */
  if (now - lastSampleMs >= SAMPLE_INTERVAL_MS) {
    lastSampleMs = now;
    sampleChannels();
  }

  /* Look for chips that were not installed at boot. */
  if (now - lastAbsentScanMs >= ABSENT_SCAN_INTERVAL_MS) {
    lastAbsentScanMs = now;
    scanAbsentChannels();
  }

  canPollTxStatus();

  /* Broadcast the two temperature frames. The frame is sent whenever the
   * group has at least one detected MAX31855; channels without a chip carry
   * the absent value (0). */
  if (now - lastCanSendMs >= CAN_SEND_INTERVAL_MS) {
    lastCanSendMs = now;

    if (group14Present) canSend(0, &canMsg14);
    if (group58Present) canSend(1, &canMsg58);
  }

#if STATUS_LED_ENABLE
  /* Independent 1 Hz heartbeat, so the LED still shows that the firmware is
   * running when CAN is not connected. */
  if (now - lastLedMs >= STATUS_LED_TOGGLE_MS) {
    lastLedMs = now;
    digitalWrite(STATUS_LED_PIN, !digitalRead(STATUS_LED_PIN));
  }
#endif

#if CAN_STATUS_ENABLE
  if (now - lastStatusSendMs >= CAN_STATUS_INTERVAL_MS) {
    lastStatusSendMs = now;
    buildStatusFrame();
    canSend(2, &canMsgStatus);
  }
#endif

  if (now - lastDebugPrintMs >= DEBUG_INTERVAL_MS) {
    lastDebugPrintMs = now;
    printDebugStatus();
  }
}
