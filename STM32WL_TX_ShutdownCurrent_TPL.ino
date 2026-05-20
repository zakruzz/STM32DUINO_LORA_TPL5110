// ======================================================
// Wio-E5 LE / STM32WL LoRa TX - TPL5110 Version
//
// Sensor  : AJSR04M / JSN-SR04T compatible
// Battery : Internal VREFINT, virtual smooth 2.8V - 4.2V
// Radio   : STM32WL internal LoRa via RadioLib
// Power   : External TPL5110, no internal deepSleep
//
// Packet 3 byte:
// Byte 0-1 : distance_cm x 100, little endian
// Byte 2   : batteryLevel 0-254
//
// Debug UART:
// TX = PB6
// RX = PB7
// ======================================================

#include <Arduino.h>
#include <RadioLib.h>
#include <STM32RTC.h>

#include "stm32wlxx_hal.h"

// ======================================================
// DEBUG SERIAL MANUAL
// ======================================================

HardwareSerial DebugSerial(PB7, PB6);
#define DBG DebugSerial

// Kalau PB6/PB7 tidak tampil, coba ganti menjadi:
// HardwareSerial DebugSerial(PA10, PA9);

// ======================================================
// PIN CONFIG
// ======================================================

#define LED             PB5

#define TRIG_PIN        PB15
#define ECHO_PIN        PA14

// Pin DONE ke TPL5110.
// GANTI sesuai wiring kamu.
#define TPL_DONE_PIN    PB4

// ======================================================
// SMOOTH VIRTUAL BATTERY CONFIG
// ======================================================

// Tegangan internal STM32/VDDA yang benar-benar dibaca
#define INTERNAL_MIN_V       2.80f
#define INTERNAL_MID_V       3.00f
#define INTERNAL_FULL_V      3.30f

// Tegangan virtual yang ingin dianggap sebagai baterai
#define VIRTUAL_MIN_V        2.80f
#define VIRTUAL_FULL_V       4.20f

#define LORAWAN_MAX_BAT      254

// ======================================================
// RTC
// ======================================================

STM32RTC& rtc = STM32RTC::getInstance();

// ======================================================
// RADIO
// ======================================================

STM32WLx radio = new STM32WLx_Module();

static const uint32_t rfswitch_pins[] =
{
  PA4,
  PA5,
  RADIOLIB_NC,
  RADIOLIB_NC,
  RADIOLIB_NC
};

static const Module::RfSwitchMode_t rfswitch_table[] =
{
  {STM32WLx::MODE_IDLE,  {LOW,  LOW}},
  {STM32WLx::MODE_RX,    {HIGH, LOW}},
  {STM32WLx::MODE_TX_LP, {HIGH, HIGH}},
  END_OF_MODE_TABLE,
};

// ======================================================
// GLOBAL DATA
// ======================================================

float distanceCm = -1.0f;

float batteryInternalVolt = 0.0f;
float batteryVirtualVolt = 0.0f;

uint16_t batteryInternalMilliVolt = 0;
uint16_t batteryVirtualMilliVolt = 0;

uint8_t batteryPercent = 0;
uint8_t batteryLevel = 0;

uint16_t vrefRawDebug = 0;

uint8_t txBuffer[3];
uint16_t distanceCmX100 = 0;

// ======================================================
// ADC READ INTERNAL CHANNEL
// ======================================================

static uint16_t adcReadInternalChannel(ADC_HandleTypeDef *hadc, uint32_t channel)
{
  ADC_ChannelConfTypeDef sConfig = {0};

  sConfig.Channel = channel;
  sConfig.Rank = ADC_REGULAR_RANK_1;
  sConfig.SamplingTime = ADC_SAMPLINGTIME_COMMON_1;

  if (HAL_ADC_ConfigChannel(hadc, &sConfig) != HAL_OK)
  {
    return 0;
  }

  // Dummy read
  HAL_ADC_Start(hadc);
  HAL_ADC_PollForConversion(hadc, 100);
  HAL_ADC_GetValue(hadc);
  HAL_ADC_Stop(hadc);

  delay(2);

  uint32_t total = 0;
  const uint8_t samples = 16;

  for (uint8_t i = 0; i < samples; i++)
  {
    HAL_ADC_Start(hadc);

    if (HAL_ADC_PollForConversion(hadc, 100) == HAL_OK)
    {
      total += HAL_ADC_GetValue(hadc);
    }

    HAL_ADC_Stop(hadc);
    delay(2);
  }

  return total / samples;
}

// ======================================================
// READ INTERNAL VDDA VIA VREFINT
// ======================================================

float readInternalBatteryVoltage()
{
  ADC_HandleTypeDef hadc = {0};

  __HAL_RCC_ADC_CLK_ENABLE();

  hadc.Instance = ADC;

  hadc.Init.ClockPrescaler        = ADC_CLOCK_SYNC_PCLK_DIV4;
  hadc.Init.Resolution            = ADC_RESOLUTION_12B;
  hadc.Init.DataAlign             = ADC_DATAALIGN_RIGHT;
  hadc.Init.ScanConvMode          = ADC_SCAN_DISABLE;
  hadc.Init.EOCSelection          = ADC_EOC_SINGLE_CONV;
  hadc.Init.LowPowerAutoWait      = DISABLE;
  hadc.Init.ContinuousConvMode    = DISABLE;
  hadc.Init.NbrOfConversion       = 1;
  hadc.Init.DiscontinuousConvMode = DISABLE;
  hadc.Init.ExternalTrigConv      = ADC_SOFTWARE_START;
  hadc.Init.ExternalTrigConvEdge  = ADC_EXTERNALTRIGCONVEDGE_NONE;
  hadc.Init.DMAContinuousRequests = DISABLE;
  hadc.Init.Overrun               = ADC_OVR_DATA_PRESERVED;
  hadc.Init.SamplingTimeCommon1   = ADC_SAMPLETIME_160CYCLES_5;

  if (HAL_ADC_Init(&hadc) != HAL_OK)
  {
    DBG.println("ADC init failed");
    return -1.0f;
  }

  LL_ADC_SetCommonPathInternalCh(
    __LL_ADC_COMMON_INSTANCE(hadc.Instance),
    LL_ADC_PATH_INTERNAL_VREFINT
  );

  delay(20);

  if (HAL_ADCEx_Calibration_Start(&hadc) != HAL_OK)
  {
    DBG.println("ADC calibration failed");
    HAL_ADC_DeInit(&hadc);
    return -1.0f;
  }

  delay(10);

  uint16_t vrefRaw = adcReadInternalChannel(&hadc, ADC_CHANNEL_VREFINT);

  HAL_ADC_DeInit(&hadc);

  vrefRawDebug = vrefRaw;

  if (vrefRaw == 0)
  {
    batteryInternalMilliVolt = 0;
    return -1.0f;
  }

  uint32_t vdda_mV = __LL_ADC_CALC_VREFANALOG_VOLTAGE(
    vrefRaw,
    LL_ADC_RESOLUTION_12B
  );

  batteryInternalMilliVolt = (uint16_t)vdda_mV;

  return vdda_mV / 1000.0f;
}

// ======================================================
// SMOOTHSTEP FUNCTION
// ======================================================

float smoothstepFloat(float edge0, float edge1, float x)
{
  if (x <= edge0) return 0.0f;
  if (x >= edge1) return 1.0f;

  x = (x - edge0) / (edge1 - edge0);

  return x * x * (3.0f - 2.0f * x);
}

// ======================================================
// INTERNAL VDDA -> SMOOTH BATTERY PERCENT
//
// Internal 2.80V = 0%
// Internal 3.00V = 50%
// Internal 3.30V = 100%
// ======================================================

uint8_t getSmoothVirtualBatteryPercent(float internalVolt)
{
  float percent = 0.0f;

  if (internalVolt <= INTERNAL_MIN_V)
  {
    percent = 0.0f;
  }
  else if (internalVolt >= INTERNAL_FULL_V)
  {
    percent = 100.0f;
  }
  else if (internalVolt <= INTERNAL_MID_V)
  {
    float t = smoothstepFloat(INTERNAL_MIN_V, INTERNAL_MID_V, internalVolt);
    percent = t * 50.0f;
  }
  else
  {
    float t = smoothstepFloat(INTERNAL_MID_V, INTERNAL_FULL_V, internalVolt);
    percent = 50.0f + (t * 50.0f);
  }

  if (percent < 0.0f) percent = 0.0f;
  if (percent > 100.0f) percent = 100.0f;

  return (uint8_t)(percent + 0.5f);
}

// ======================================================
// PERCENT -> VIRTUAL BATTERY VOLTAGE
// ======================================================

float getSmoothVirtualBatteryVoltage(uint8_t percent)
{
  if (percent <= 0)
  {
    return VIRTUAL_MIN_V;
  }

  if (percent >= 100)
  {
    return VIRTUAL_FULL_V;
  }

  float p = percent / 100.0f;

  return VIRTUAL_MIN_V + (p * (VIRTUAL_FULL_V - VIRTUAL_MIN_V));
}

// ======================================================
// PERCENT -> BATTERY LEVEL 0-254
// ======================================================

uint8_t getBatteryLevelFromPercent(uint8_t percent)
{
  if (percent >= 100)
  {
    return LORAWAN_MAX_BAT;
  }

  return ((uint32_t)percent * LORAWAN_MAX_BAT) / 100;
}

// ======================================================
// UPDATE BATTERY
// ======================================================

void updateBatteryVirtual()
{
  batteryInternalVolt = readInternalBatteryVoltage();

  batteryPercent = getSmoothVirtualBatteryPercent(batteryInternalVolt);

  batteryVirtualVolt = getSmoothVirtualBatteryVoltage(batteryPercent);

  batteryVirtualMilliVolt = (uint16_t)(batteryVirtualVolt * 1000.0f);

  batteryLevel = getBatteryLevelFromPercent(batteryPercent);
}

// ======================================================
// READ DISTANCE
// Averaging 5 sample
// ======================================================

float readDistance()
{
  float total = 0;
  int valid = 0;

  for (int i = 0; i < 5; i++)
  {
    digitalWrite(TRIG_PIN, LOW);
    delayMicroseconds(5);

    digitalWrite(TRIG_PIN, HIGH);
    delayMicroseconds(10);

    digitalWrite(TRIG_PIN, LOW);

    delayMicroseconds(20);

    long duration = pulseIn(ECHO_PIN, HIGH, 50000);

    if (duration > 0)
    {
      float distance = duration * 0.0343f / 2.0f;

      if (distance >= 20.0f && distance <= 400.0f)
      {
        total += distance;
        valid++;
      }
    }

    delay(80);
  }

  if (valid > 0)
  {
    return total / valid;
  }

  return -1.0f;
}

// ======================================================
// BUILD COMPACT PACKET
//
// Byte 0-1 : distance cm x100
// Byte 2   : battery level 0-254
// ======================================================

void buildCompactPacket(float distance, uint8_t battLevel)
{
  if (distance < 0)
  {
    distance = 0;
  }

  if (distance > 655.35f)
  {
    distance = 655.35f;
  }

  distanceCmX100 = (uint16_t)(distance * 100.0f + 0.5f);

  txBuffer[0] = distanceCmX100 & 0xFF;
  txBuffer[1] = (distanceCmX100 >> 8) & 0xFF;
  txBuffer[2] = battLevel;
}

// ======================================================
// TPL5110 POWER OFF SIGNAL
// ======================================================

void tplPowerOff()
{
  DBG.println("Send DONE signal to TPL5110...");
  DBG.flush();

  delay(100);

  digitalWrite(TPL_DONE_PIN, HIGH);
  delay(500);
  digitalWrite(TPL_DONE_PIN, LOW);

  // Kalau TPL sudah benar, board akan mati di sini.
  // Kalau belum mati, loop ini mencegah transmit berulang.
  while (1)
  {
    digitalWrite(LED, LOW);
    delay(100);
    digitalWrite(LED, HIGH);
    delay(900);
  }
}

// ======================================================
// SETUP
// ======================================================

void setup()
{
  DBG.begin(115200);
  delay(3000);

  DBG.println();
  DBG.println("==================================");
  DBG.println("Wio-E5 TX Compact Packet + TPL");
  DBG.println("Packet: distance x100 + batt level");
  DBG.println("Packet size: 3 bytes");
  DBG.println("No internal deepSleep");
  DBG.println("==================================");

  pinMode(LED, OUTPUT);
  digitalWrite(LED, HIGH);

  pinMode(TPL_DONE_PIN, OUTPUT);
  digitalWrite(TPL_DONE_PIN, LOW);

  pinMode(TRIG_PIN, OUTPUT);
  pinMode(ECHO_PIN, INPUT);

  digitalWrite(TRIG_PIN, LOW);

  // Sensor kickstart
  digitalWrite(TRIG_PIN, HIGH);
  delay(1);
  digitalWrite(TRIG_PIN, LOW);

  delay(200);

  rtc.begin();

  radio.setRfSwitchTable(
    rfswitch_pins,
    rfswitch_table
  );

  DBG.println("Init LoRa...");

  int state = radio.begin(
    923.0,
    125.0,
    7,
    5,
    0x12,
    13,
    8,
    1.7,
    0
  );

  if (state != RADIOLIB_ERR_NONE)
  {
    DBG.print("Radio Failed : ");
    DBG.println(state);

    while (1)
    {
      digitalWrite(LED, LOW);
      delay(100);
      digitalWrite(LED, HIGH);
      delay(100);
    }
  }

  DBG.println("Radio Init OK");

  digitalWrite(LED, LOW);
  delay(200);
  digitalWrite(LED, HIGH);
}

// ======================================================
// LOOP
// ======================================================

void loop()
{
  // ==========================================
  // READ SENSOR
  // ==========================================

  distanceCm = readDistance();

  updateBatteryVirtual();

  buildCompactPacket(distanceCm, batteryLevel);

  // ==========================================
  // TRANSMIT
  // ==========================================

  digitalWrite(LED, LOW);

  int state = radio.transmit(txBuffer, sizeof(txBuffer));

  digitalWrite(LED, HIGH);

  radio.sleep();

  // ==========================================
  // DEBUG
  // ==========================================

  DBG.println();
  DBG.println("========== TX COMPACT TPL ==========");

  DBG.print("Distance         : ");
  DBG.print(distanceCm, 2);
  DBG.println(" cm");

  DBG.print("Distance x100    : ");
  DBG.println(distanceCmX100);

  DBG.print("VREF RAW         : ");
  DBG.println(vrefRawDebug);

  DBG.print("Internal Volt    : ");
  DBG.print(batteryInternalVolt, 3);
  DBG.println(" V");

  DBG.print("Internal mV      : ");
  DBG.println(batteryInternalMilliVolt);

  DBG.print("Virtual Batt Volt: ");
  DBG.print(batteryVirtualVolt, 3);
  DBG.println(" V");

  DBG.print("Virtual Batt mV  : ");
  DBG.println(batteryVirtualMilliVolt);

  DBG.print("Battery Percent  : ");
  DBG.print(batteryPercent);
  DBG.println(" %");

  DBG.print("Battery Level    : ");
  DBG.print(batteryLevel);
  DBG.println(" / 254");

  DBG.print("Packet Size      : ");
  DBG.print(sizeof(txBuffer));
  DBG.println(" bytes");

  DBG.print("TX State         : ");
  DBG.println(state);

  DBG.println("====================================");

  DBG.flush();

  delay(200);

  // ==========================================
  // POWER OFF VIA TPL5110
  // ==========================================

  tplPowerOff();
}