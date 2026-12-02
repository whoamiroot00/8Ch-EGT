/*
 * config.h - compile-time configuration for the 8-channel EGT board.
 *
 * Target: STM32F103C8T6 "Blue Pill", board revision 1.2.
 *
 * Every setting can be overridden with a -D build flag (for example from
 * build_opt.h) because all options are wrapped in #ifndef.
 */

#ifndef EGT_CONFIG_H
#define EGT_CONFIG_H

/* ------------------------------------------------------------------------- */
/* Firmware / board identification                                           */
/* ------------------------------------------------------------------------- */

#ifndef FW_VERSION_MAJOR
#define FW_VERSION_MAJOR 2
#endif
#ifndef FW_VERSION_MINOR
#define FW_VERSION_MINOR 0
#endif
#ifndef FW_VERSION_PATCH
#define FW_VERSION_PATCH 0
#endif

#define EGT_STRINGIFY_(x) #x
#define EGT_STRINGIFY(x) EGT_STRINGIFY_(x)
#define FW_VERSION_STRING \
  EGT_STRINGIFY(FW_VERSION_MAJOR) "." EGT_STRINGIFY(FW_VERSION_MINOR) "." EGT_STRINGIFY(FW_VERSION_PATCH)

#ifndef BOARD_REV_STRING
#define BOARD_REV_STRING "1.2"
#endif

/* ------------------------------------------------------------------------- */
/* Serial ports                                                              */
/* ------------------------------------------------------------------------- */

#ifndef DEBUG_BAUD
#define DEBUG_BAUD 115200
#endif
#ifndef SPEEDUINO_BAUD
#define SPEEDUINO_BAUD 115200
#endif

/* ------------------------------------------------------------------------- */
/* CAN                                                                       */
/* ------------------------------------------------------------------------- */

/* Rev 1.2 has no CAN_ID DIP switch: these values are fixed in firmware. */
#ifndef CAN_BITRATE_KBPS
#define CAN_BITRATE_KBPS 500
#endif
#ifndef CAN_ID_SENSORS_1_4
#define CAN_ID_SENSORS_1_4 0x20A
#endif
#ifndef CAN_ID_SENSORS_5_8
#define CAN_ID_SENSORS_5_8 0x20B
#endif
#ifndef CAN_ID_STATUS
#define CAN_ID_STATUS 0x20C
#endif

#ifndef CAN_STATUS_ENABLE
#define CAN_STATUS_ENABLE 1
#endif
#ifndef CAN_STATUS_INTERVAL_MS
#define CAN_STATUS_INTERVAL_MS 1000
#endif

#ifndef CAN_INIT_TIMEOUT_MS
#define CAN_INIT_TIMEOUT_MS 100
#endif
#ifndef CAN_BUSY_TIMEOUT_MS
#define CAN_BUSY_TIMEOUT_MS 100
#endif

/* ------------------------------------------------------------------------- */
/* Scheduling                                                                */
/* ------------------------------------------------------------------------- */

/* MAX31855 conversion time is 70 ms typical / 100 ms maximum. Sampling at
 * 100 ms matches the sensor and avoids reading a conversion that has not
 * finished. */
#ifndef SAMPLE_INTERVAL_MS
#define SAMPLE_INTERVAL_MS 100
#endif

/* ECU broadcast rate for the two temperature frames. */
#ifndef CAN_SEND_INTERVAL_MS
#define CAN_SEND_INTERVAL_MS 100
#endif

#ifndef DEBUG_INTERVAL_MS
#define DEBUG_INTERVAL_MS 1000
#endif

/* How often to look for a chip that was not installed at boot (hot-plug). */
#ifndef ABSENT_SCAN_INTERVAL_MS
#define ABSENT_SCAN_INTERVAL_MS 5000
#endif

/* ------------------------------------------------------------------------- */
/* Filtering and limits                                                      */
/* ------------------------------------------------------------------------- */

/* At 10 Hz, alpha 0.25 gives roughly a 0.4 s response. */
#ifndef EGT_FILTER_ALPHA
#define EGT_FILTER_ALPHA 0.25f
#endif

#ifndef EGT_MIN_VALID_C
#define EGT_MIN_VALID_C (-200.0f)
#endif
#ifndef EGT_MAX_VALID_C
#define EGT_MAX_VALID_C (1400.0f)
#endif

/* ------------------------------------------------------------------------- */
/* Fault handling                                                            */
/* ------------------------------------------------------------------------- */

/* A fault must be seen on this many consecutive samples before it is
 * published to the ECU. This rejects single-sample SPI glitches. */
#ifndef FAULT_DEBOUNCE_COUNT
#define FAULT_DEBOUNCE_COUNT 3
#endif

/* A channel must produce this many consecutive good samples before it is
 * reported as healthy again. */
#ifndef RECOVERY_DEBOUNCE_COUNT
#define RECOVERY_DEBOUNCE_COUNT 2
#endif

/* Value sent for a channel whose MAX31855 is not installed. */
#ifndef EGT_ABSENT_VALUE
#define EGT_ABSENT_VALUE 0
#endif

/* Values sent to the ECU for a probe that is installed but faulty. These
 * are above the K-type maximum of 1372 C so they cannot be confused with a
 * real temperature. */
#ifndef EGT_FAULT_SHORT_VCC
#define EGT_FAULT_SHORT_VCC 2000
#endif
#ifndef EGT_FAULT_SHORT_GND
#define EGT_FAULT_SHORT_GND 3000
#endif
#ifndef EGT_FAULT_OPEN
#define EGT_FAULT_OPEN 4000
#endif
#ifndef EGT_FAULT_UNKNOWN
#define EGT_FAULT_UNKNOWN 5000
#endif

/* ------------------------------------------------------------------------- */
/* Boot detection                                                            */
/* ------------------------------------------------------------------------- */

#ifndef BOOT_DETECT_RETRIES
#define BOOT_DETECT_RETRIES 3
#endif
#ifndef BOOT_DETECT_RETRY_DELAY_MS
#define BOOT_DETECT_RETRY_DELAY_MS 20
#endif

/* ------------------------------------------------------------------------- */
/* Serial request parser                                                     */
/* ------------------------------------------------------------------------- */

#ifndef SERIAL_RX_TIMEOUT_MS
#define SERIAL_RX_TIMEOUT_MS 50
#endif

/* ------------------------------------------------------------------------- */
/* Watchdog                                                                  */
/* ------------------------------------------------------------------------- */

#ifndef EGT_WDT_ENABLE
#define EGT_WDT_ENABLE 1
#endif

/* LSI is nominally 40 kHz. Prescaler 4 = /64, reload 1250 = ~2 s. */
#ifndef EGT_WDT_PRESCALER
#define EGT_WDT_PRESCALER 4
#endif
#ifndef EGT_WDT_RELOAD
#define EGT_WDT_RELOAD 1250
#endif

/* ------------------------------------------------------------------------- */
/* Debug output                                                              */
/* ------------------------------------------------------------------------- */

#ifndef EGT_DEBUG
#define EGT_DEBUG 1
#endif

#ifndef STATUS_LED_ENABLE
#define STATUS_LED_ENABLE 1
#endif
#ifndef STATUS_LED_PIN
#define STATUS_LED_PIN PC13
#endif
/* The Blue Pill LED is active low. Toggling every 500 ms gives a 1 Hz
 * heartbeat that is independent of the CAN schedule. */
#ifndef STATUS_LED_TOGGLE_MS
#define STATUS_LED_TOGGLE_MS 500
#endif

#endif /* EGT_CONFIG_H */
