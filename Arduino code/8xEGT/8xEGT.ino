#include "MAX31855.h"

Uart DebugSerial(USART1);
Uart Serial3(USART3);  //for some reason this isn't defined in arduino_core_stm32

#define Sensor1_4_CAN_ADDRESS 0x20A  //the data from sensers 1-4 will be sent using this address
#define Sensor5_8_CAN_ADDRESS 0x20B  //the data from sensers 5-8 will be sent using this address

enum BITRATE { CAN_50KBPS,
               CAN_100KBPS,
               CAN_125KBPS,
               CAN_250KBPS,
               CAN_500KBPS,
               CAN_1000KBPS };

typedef struct
{
  uint16_t id;
  uint8_t data[8];
  uint8_t len;
} CAN_msg_t;

typedef const struct
{
  uint8_t TS2;
  uint8_t TS1;
  uint8_t BRP;
} CAN_bit_timing_config_t;
CAN_bit_timing_config_t can_configs[6] = { { 2, 13, 45 }, { 2, 15, 20 }, { 2, 13, 18 }, { 2, 13, 9 }, { 2, 15, 4 }, { 2, 15, 2 } };

extern CAN_bit_timing_config_t can_configs[6];

uint8_t cs[8] = { PA0, PA1, PA2, PA3, PB0, PB1, PB13, PB12 };  //chip select pins for the MAX31855 chips
int32_t rawData[8] = { 0 };                                    //raw data from all 8 MAX31855 chips
float EGT[8] = { 0 };                                          //calculated EGT values from all 8 MAX31855 chips
float ColdJunction[8] = { 0 };                                 //calculated cold junction temperatures from all 8 MAX31855 chips, not needed for any other than debugging
CAN_msg_t CAN_msg_14;                                          // data from EGT 1-4 that will be sent to CAN bus
CAN_msg_t CAN_msg_58;                                          // data from EGT 5-8 that will be sent to CAN bus
uint16_t CanAddress;
byte canin_channel;
byte MAX31855_OK_bits;  // this is used to check if all MAX31855 chips are working or even installed and code skips the ones that don't work.

MAX31855 MAX31855_chips[8] = {
  MAX31855(cs[0]),
  MAX31855(cs[1]),
  MAX31855(cs[2]),
  MAX31855(cs[3]),
  MAX31855(cs[4]),
  MAX31855(cs[5]),
  MAX31855(cs[6]),
  MAX31855(cs[7])
};

void CANInit(enum BITRATE bitrate) {
  RCC->APB1ENR |= 0x2000000UL;  // Enable CAN clock
  RCC->APB2ENR |= 0x1UL;        // Enable AFIO clock

  AFIO->MAPR &= 0xFFFF9FFF;  // reset CAN remap
  AFIO->MAPR |= 0x00000000;  //  et CAN remap, use PA11, PA12

  RCC->APB2ENR |= 0x4UL;  // Enable GPIOA clock (bit2 to 1)
  GPIOA->CRH &= 0xFFF00FFF;
  GPIOA->CRH |= 0xB8000UL;  // Configure PA11 and PA12
  GPIOA->ODR |= 0x1000UL;

  CAN1->MCR = 0x51UL;  // Set CAN to initialization mode

  // Set bit rates
  CAN1->BTR &= ~(((0x03) << 24) | ((0x07) << 20) | ((0x0F) << 16) | (0x1FF));
  CAN1->BTR |= (((can_configs[bitrate].TS2 - 1) & 0x07) << 20) | (((can_configs[bitrate].TS1 - 1) & 0x0F) << 16) | ((can_configs[bitrate].BRP - 1) & 0x1FF);

  // Configure Filters to default values
  CAN1->FMR |= 0x1UL;       // Set to filter initialization mode
  CAN1->FMR &= 0xFFFFC0FF;  // Clear CAN2 start bank
  CAN1->FMR |= 0x1C << 8;   // Assign all filters to CAN1
  CAN1->FA1R &= ~(0x1UL);   // Deactivate filter 0
  CAN1->FS1R |= 0x1UL;      // Set first filter to single 32 bit configuration


  CAN1->sFilterRegister[0].FR1 = 0x0UL;  // Set filter registers to 0
  CAN1->sFilterRegister[0].FR2 = 0x0UL;  // Set filter registers to 0
  CAN1->FM1R &= ~(0x1UL);                // Set filter to mask mode

  CAN1->FFA1R &= ~(0x1UL);  // Apply filter to FIFO 0
  CAN1->FA1R |= 0x1UL;      // Activate filter 0

  CAN1->FMR &= ~(0x1UL);  // Deactivate initialization mode
  CAN1->MCR &= ~(0x1UL);  // Set CAN to normal mode

  while (CAN1->MSR & 0x1UL)
    ;
}

// Track which CAN message groups have active sensors installed
bool hasGroup14 = false;
bool hasGroup58 = false;

void setup() {
  pinMode(LED_BUILTIN, OUTPUT);
  MAX31855_OK_bits = 0;
  DebugSerial.begin(115200);  //debug
  Serial3.begin(115200);      //data to speeduino

  DebugSerial.println("8CH EGT - USART TEST");



  CANInit(CAN_500KBPS);  //init can at 500KBPS speed
  CAN_msg_14.len = 8;    //8 bytes in can message
  CAN_msg_58.len = 8;
  CAN_msg_14.id = Sensor1_4_CAN_ADDRESS;
  CAN_msg_58.id = Sensor5_8_CAN_ADDRESS;
  DebugSerial.println("8CH EGT - USART TEST2");
  // begin communication to MAX31855 chips
  for (int i = 0; i < 8; i++) {
    MAX31855_chips[i].begin();
  }

  // check that all MAX31855 chips work or are even installed
  for (int i = 0; i < 8; i++) {
    if (MAX31855_chips[i].readRawData() != 0) {          //we will just get 0 if there is no chip at all.
      if (MAX31855_chips[i].getChipID() != MAX31855_ID)  //if there is something there, check that it responds like MAX31855 (maybe useless step)
      {
        DebugSerial.print("MAX31855 ");
        DebugSerial.print(i + 1);
        DebugSerial.println(" Error");
      } else {
        DebugSerial.print("MAX31855 ");
        DebugSerial.print(i + 1);
        DebugSerial.println(" Ok");
        bitSet(MAX31855_OK_bits, i);  //set corresponding bit to 1
      }
    } else {
      DebugSerial.print("Can't find MAX31855 ");  //nothing in this CS line
      DebugSerial.println(i + 1);
    }
  }

  // Add at the end of setup() after detecting installed chips:
  hasGroup14 = (MAX31855_OK_bits & 0x0F) != 0;  // Bits 0..3 (Channels 1-4)
  hasGroup58 = (MAX31855_OK_bits & 0xF0) != 0;  // Bits 4..7 (Channels 5-8)
}

void CheckDataRequest() {
  if (Serial3.read() == 'R') {
    byte tmp0;
    byte tmp1;
    if (Serial3.available() >= 3) {
      canin_channel = Serial3.read();
      tmp0 = Serial3.read();  //read in lsb of source can address
      tmp1 = Serial3.read();  //read in msb of source can address
      CanAddress = tmp1 << 8 | tmp0;
      if (CanAddress == Sensor1_4_CAN_ADDRESS || CanAddress == Sensor5_8_CAN_ADDRESS) {  //check if the speeduino request includes adresses for EGTs
        SendDataToSpeeduino();                                                           //request ok, send the data to speeduino
      }
    }
  }
}

void SendDataToSpeeduino() {
  Serial3.write("G");            // reply "G" cmd
  Serial3.write(1);              //send 1 to confirm cmd received and valid
  Serial3.write(canin_channel);  //confirms the destination channel
  if (CanAddress == Sensor1_4_CAN_ADDRESS) {
    for (int i = 0; i < 8; i++) {
      Serial3.write(CAN_msg_14.data[i]);
    }
  }
  if (CanAddress == Sensor5_8_CAN_ADDRESS) {
    for (int i = 0; i < 8; i++) {
      Serial3.write(CAN_msg_58.data[i]);
    }
  }
}

// Add at global scope
unsigned long lastCanSendMs = 0;
const unsigned long CAN_INTERVAL_MS = 100;  // 10 Hz update rate (matches MAX31855 conversion time)

void CANSend(CAN_msg_t* CAN_tx_msg) {
  // Ensure transmit mailbox 0 is empty before loading (TME0 bit 26 in TSR)
  if (!(CAN1->TSR & CAN_TSR_TME0)) {
    return;
  }

  CAN1->sTxMailBox[0].TIR = (CAN_tx_msg->id) << 21;

  CAN1->sTxMailBox[0].TDTR &= ~(0xF);
  CAN1->sTxMailBox[0].TDTR |= CAN_tx_msg->len & 0xFUL;

  CAN1->sTxMailBox[0].TDLR = (((uint32_t)CAN_tx_msg->data[3] << 24) |
                              ((uint32_t)CAN_tx_msg->data[2] << 16) |
                              ((uint32_t)CAN_tx_msg->data[1] << 8)  |
                              ((uint32_t)CAN_tx_msg->data[0]));

  CAN1->sTxMailBox[0].TDHR = (((uint32_t)CAN_tx_msg->data[7] << 24) |
                              ((uint32_t)CAN_tx_msg->data[6] << 16) |
                              ((uint32_t)CAN_tx_msg->data[5] << 8)  |
                              ((uint32_t)CAN_tx_msg->data[4]));

  // Request transmission
  CAN1->sTxMailBox[0].TIR |= 0x1UL;

  // Wait briefly for transmission completion
  uint32_t timeout = 0;
  while ((CAN1->sTxMailBox[0].TIR & 0x1UL) && (timeout++ < 50000)) {
    // Wait for TXRQ to clear
  }

  // If transmission failed (e.g. no ACK on bus), abort mailbox instead of hanging forever
  if (CAN1->sTxMailBox[0].TIR & 0x1UL) {
    CAN1->TSR |= CAN_TSR_ABRQ0;  // Abort mailbox 0 request
    DebugSerial.print("CAN TX Timeout - ESR: 0x");
    DebugSerial.println(CAN1->ESR, HEX);
  }
}

unsigned long lastDebugPrintMs = 0;

// At 10 Hz (100 ms), 0.25 gives a ~0.4 second smoothing response—ideal for EGTs
const float EGT_FILTER_ALPHA = 0.10f;
float filteredEGT[8] = { 0 };
bool filterInitialized[8] = { false };

// Independent timing intervals
const unsigned long SAMPLE_INTERVAL_MS = 20;    // 40 Hz SPI sampling for faster filter convergence
const unsigned long CAN_SEND_INTERVAL_MS = 100; // 10 Hz steady CAN broadcast rate
const unsigned long DEBUG_INTERVAL_MS = 1000;   // 1 Hz serial telemetry

unsigned long lastSampleMs = 0;


void loop() {
  unsigned long now = millis();

  // Task 1: Service incoming Serial3 requests immediately
  while (Serial3.available() > 0) {
    CheckDataRequest();
  }

  // Task 2: Sample MAX31855 chips, update EMA filter, and stage CAN payload bytes
  if (now - lastSampleMs >= SAMPLE_INTERVAL_MS) {
    lastSampleMs = now;

    for (int i = 0; i < 8; i++) {
      if (bitRead(MAX31855_OK_bits, i) == 1) {
        rawData[i] = MAX31855_chips[i].readRawData();
        uint8_t status = MAX31855_chips[i].detectThermocouple(rawData[i]);

        if (status == MAX31855_THERMOCOUPLE_OK) {
          float rawTemp = MAX31855_chips[i].getTemperature(rawData[i]);

          if (!filterInitialized[i]) {
            filteredEGT[i] = rawTemp;
            filterInitialized[i] = true;
          } else {
            filteredEGT[i] = (EGT_FILTER_ALPHA * rawTemp) + ((1.0f - EGT_FILTER_ALPHA) * filteredEGT[i]);
          }
          EGT[i] = filteredEGT[i];
        } else {
          filterInitialized[i] = false;
          switch (status) {
            case MAX31855_THERMOCOUPLE_SHORT_TO_VCC:    EGT[i] = 2000; break;
            case MAX31855_THERMOCOUPLE_SHORT_TO_GND:    EGT[i] = 3000; break;
            case MAX31855_THERMOCOUPLE_NOT_CONNECTED: EGT[i] = 4000; break;
            default:                                    EGT[i] = 5000; break;
          }
        }
        ColdJunction[i]  = (MAX31855_chips[i].getColdJunctionTemperature(rawData[i]));

        // Stage the latest filtered value into the CAN message buffer
        uint16_t packedTemp = (EGT[i] < 0.0f) ? 0 : (uint16_t)(EGT[i] + 0.5f);

        if (i < 4) {
          CAN_msg_14.data[2 * i]     = lowByte(packedTemp);
          CAN_msg_14.data[2 * i + 1] = highByte(packedTemp);
        } else {
          CAN_msg_58.data[2 * (i - 4)]     = lowByte(packedTemp);
          CAN_msg_58.data[2 * (i - 4) + 1] = highByte(packedTemp);
        }
      }
    }
  }

  // Task 3: Transmit staged CAN frames on a strict, independent schedule
  if (now - lastCanSendMs >= CAN_SEND_INTERVAL_MS) {
    lastCanSendMs = now;

    if (hasGroup14) {
      CANSend(&CAN_msg_14);
    }
    if (hasGroup58) {
      CANSend(&CAN_msg_58);
    }

    digitalWrite(LED_BUILTIN, !digitalRead(LED_BUILTIN));
  }

  // Task 4: Print serial diagnostics once per second
  if (now - lastDebugPrintMs >= DEBUG_INTERVAL_MS) {
    lastDebugPrintMs = now;

    for (int i = 0; i < 8; i++) {
      if (bitRead(MAX31855_OK_bits, i) == 1) {
        DebugSerial.print("CH");
        DebugSerial.print(i + 1);
        DebugSerial.print(": ");
        DebugSerial.print(EGT[i]);
        DebugSerial.print(" C (CJ: ");
        DebugSerial.print(ColdJunction[i]);
        DebugSerial.print(" C) | ");
      }
    }
    DebugSerial.println();
  }
}