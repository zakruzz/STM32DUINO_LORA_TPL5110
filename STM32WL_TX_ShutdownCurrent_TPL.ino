// ======================================================
// Wio-E5 LE / STM32WL LoRa TX - TPL MODE FAST
//
// Sensor  : AJSR04M / JSN-SR04T compatible
// Battery : PB13 / ADC_IN0
// Radio   : STM32WL internal LoRa via RadioLib
// Power   : External TPL, NO internal deepSleep
//
// Packet 6 byte:
// Byte 0-1 : distance_cm x100, little endian
// Byte 2-3 : batteryVoltage_mV, little endian
// Byte 4-5 : batteryRawAdc, little endian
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

// ======================================================
// PIN CONFIG
// ======================================================

#define LED             PB5

// Sesuaikan dengan wiring sensor kamu
#define TRIG_PIN        PB14
#define ECHO_PIN        PA15

// Pin DONE ke TPL
#define TPL_DONE_PIN    PB4

// PB13 = ADC_IN0 pada STM32WL
#define VBAT_ADC_CHANNEL ADC_CHANNEL_0

// ======================================================
// BATTERY ADC FORMULA CONFIG
// Rumus:
// batteryVolt = A * ADC_RAW + B
// ======================================================

#define ADC_FORMULA_A       0.001247722f
#define ADC_FORMULA_B       1.807718687f

// ======================================================
// DISTANCE SENSOR CONFIG
// ======================================================

#define STARTUP_DELAY_MS    40UL
#define SENSOR_READY_MS     40UL

// Jumlah sample ultrasonic.
// Semakin kecil semakin cepat, tapi semakin mudah loncat.
#define DIST_SAMPLE_COUNT   1

// Timeout echo.
// 18000 us cukup untuk sekitar 300 cm.
#define ECHO_TIMEOUT_US     22000UL

// Range valid sensor
#define DIST_MIN_CM         20.0f
#define DIST_MAX_CM         450.0f

// Kalibrasi jarak:
// distance_calibrated = DIST_CAL_A * distance_raw + DIST_CAL_B
#define DIST_CAL_A          1.000f
#define DIST_CAL_B          0.000f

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
float distanceRawCm = -1.0f;

uint16_t batteryRawAdc = 0;
float batteryVolt = 0.0f;
uint16_t batteryMilliVolt = 0;

uint8_t txBuffer[6];
uint16_t distanceCmX100 = 0;

// ======================================================
// ADC COMMON INIT
// ======================================================

void adcFillInit(ADC_HandleTypeDef *hadc)
{
  hadc->Instance = ADC;

  hadc->Init.ClockPrescaler        = ADC_CLOCK_SYNC_PCLK_DIV4;
  hadc->Init.Resolution            = ADC_RESOLUTION_12B;
  hadc->Init.DataAlign             = ADC_DATAALIGN_RIGHT;
  hadc->Init.ScanConvMode          = ADC_SCAN_DISABLE;
  hadc->Init.EOCSelection          = ADC_EOC_SINGLE_CONV;
  hadc->Init.LowPowerAutoWait      = DISABLE;
  hadc->Init.ContinuousConvMode    = DISABLE;
  hadc->Init.NbrOfConversion       = 1;
  hadc->Init.DiscontinuousConvMode = DISABLE;
  hadc->Init.ExternalTrigConv      = ADC_SOFTWARE_START;
  hadc->Init.ExternalTrigConvEdge  = ADC_EXTERNALTRIGCONVEDGE_NONE;
  hadc->Init.DMAContinuousRequests = DISABLE;
  hadc->Init.Overrun               = ADC_OVR_DATA_PRESERVED;
  hadc->Init.SamplingTimeCommon1   = ADC_SAMPLETIME_160CYCLES_5;
}

// ======================================================
// ADC READ CHANNEL WITH AVERAGE
// ======================================================

uint16_t adcReadChannelAverage(uint32_t channel, uint16_t samples)
{
  ADC_HandleTypeDef hadc = {0};
  ADC_ChannelConfTypeDef sConfig = {0};

  __HAL_RCC_ADC_CLK_ENABLE();

  adcFillInit(&hadc);

  if (HAL_ADC_Init(&hadc) != HAL_OK)
  {
    DBG.println("ADC init failed");
    return 0;
  }

  if (HAL_ADCEx_Calibration_Start(&hadc) != HAL_OK)
  {
    DBG.println("ADC calibration failed");
    HAL_ADC_DeInit(&hadc);
    return 0;
  }

  sConfig.Channel = channel;
  sConfig.Rank = ADC_REGULAR_RANK_1;
  sConfig.SamplingTime = ADC_SAMPLINGTIME_COMMON_1;

  if (HAL_ADC_ConfigChannel(&hadc, &sConfig) != HAL_OK)
  {
    DBG.println("ADC channel config failed");
    HAL_ADC_DeInit(&hadc);
    return 0;
  }

  // Dummy reads supaya channel settle
  for (uint8_t i = 0; i < 5; i++)
  {
    HAL_ADC_Start(&hadc);
    HAL_ADC_PollForConversion(&hadc, 50);
    HAL_ADC_GetValue(&hadc);
    HAL_ADC_Stop(&hadc);
    delay(1);
  }

  uint32_t total = 0;

  for (uint16_t i = 0; i < samples; i++)
  {
    HAL_ADC_Start(&hadc);

    if (HAL_ADC_PollForConversion(&hadc, 50) == HAL_OK)
    {
      total += HAL_ADC_GetValue(&hadc);
    }

    HAL_ADC_Stop(&hadc);
    delay(1);
  }

  HAL_ADC_DeInit(&hadc);

  if (samples == 0)
  {
    return 0;
  }

  return total / samples;
}

// ======================================================
// READ BATTERY FROM PB13 / ADC_IN0
// ======================================================

float readBatteryVoltage()
{
  batteryRawAdc = adcReadChannelAverage(
    VBAT_ADC_CHANNEL,
    30
  );

  batteryVolt = (ADC_FORMULA_A * (float)batteryRawAdc) + ADC_FORMULA_B;

  batteryMilliVolt = (uint16_t)(batteryVolt * 1000.0f + 0.5f);

  return batteryVolt;
}

void updateBattery()
{
  batteryVolt = readBatteryVoltage();
  batteryMilliVolt = (uint16_t)(batteryVolt * 1000.0f + 0.5f);
}

// ======================================================
// READ DISTANCE - SIMPLE AVERAGE VERSION
// Tanpa median, tanpa sort.
// ======================================================

float readDistance()
{
  float total = 0.0f;
  int valid = 0;

  pinMode(TRIG_PIN, OUTPUT);
  pinMode(ECHO_PIN, INPUT);

  digitalWrite(TRIG_PIN, LOW);

  // Sensor ready delay cepat
  delay(SENSOR_READY_MS);

  for (int i = 0; i < DIST_SAMPLE_COUNT; i++)
  {
    digitalWrite(TRIG_PIN, LOW);
    delayMicroseconds(5);

    digitalWrite(TRIG_PIN, HIGH);
    delayMicroseconds(10);

    digitalWrite(TRIG_PIN, LOW);

    unsigned long duration = pulseIn(ECHO_PIN, HIGH, ECHO_TIMEOUT_US);

    if (duration > 0)
    {
      float distance = duration * 0.0343f / 2.0f;

      if (distance >= DIST_MIN_CM && distance <= DIST_MAX_CM)
      {
        total += distance;
        valid++;
      }
    }

    delay(25);
  }

  if (valid == 0)
  {
    distanceRawCm = -1.0f;
    return -1.0f;
  }

  distanceRawCm = total / valid;

  // Kalibrasi jarak
  float calibrated = (DIST_CAL_A * distanceRawCm) + DIST_CAL_B;

  return calibrated;
}

// ======================================================
// BUILD COMPACT PACKET
//
// Byte 0-1 : distance cm x100
// Byte 2-3 : battery voltage mV
// Byte 4-5 : raw ADC
// ======================================================

void buildCompactPacket(float distance, uint16_t batteryMv, uint16_t rawAdc)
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

  txBuffer[2] = batteryMv & 0xFF;
  txBuffer[3] = (batteryMv >> 8) & 0xFF;

  txBuffer[4] = rawAdc & 0xFF;
  txBuffer[5] = (rawAdc >> 8) & 0xFF;
}

// ======================================================
// SEND DONE TO TPL
// ======================================================

void tplPowerOff()
{
  DBG.println("Send DONE signal to TPL...");
  DBG.flush();

  // Langsung HIGH, tanpa delay pulse
  digitalWrite(TPL_DONE_PIN, HIGH);

  // Kalau TPL benar, board mati sebelum sampai sini.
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
  delay(STARTUP_DELAY_MS);

  DBG.println();
  DBG.println("==================================");
  DBG.println("Wio-E5 TX TPL Mode FAST");
  DBG.println("Startup delay: 30 ms");
  DBG.println("Sensor ready : 30 ms");
  DBG.println("TPL DONE     : direct HIGH");
  DBG.println("Distance     : simple average");
  DBG.println("Battery      : ADC formula direct");
  DBG.println("Packet       : distance + voltage + raw ADC");
  DBG.println("Packet size  : 6 bytes");
  DBG.println("Power        : TPL DONE, no deepSleep");
  DBG.println("==================================");

  pinMode(LED, OUTPUT);
  digitalWrite(LED, HIGH);

  pinMode(TPL_DONE_PIN, OUTPUT);
  digitalWrite(TPL_DONE_PIN, LOW);

  pinMode(TRIG_PIN, OUTPUT);
  pinMode(ECHO_PIN, INPUT);

  digitalWrite(TRIG_PIN, LOW);

  // Sensor kickstart singkat
  digitalWrite(TRIG_PIN, HIGH);
  delay(1);
  digitalWrite(TRIG_PIN, LOW);

  delay(10);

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

    delay(50);
    tplPowerOff();
  }

  DBG.println("Radio Init OK");

  digitalWrite(LED, LOW);
  delay(20);
  digitalWrite(LED, HIGH);
}

// ======================================================
// LOOP
// ======================================================

void loop()
{
  uint32_t activeStart = millis();

  distanceCm = readDistance();

  updateBattery();

  buildCompactPacket(distanceCm, batteryMilliVolt, batteryRawAdc);

  digitalWrite(LED, LOW);

  int state = radio.transmit(txBuffer, sizeof(txBuffer));

  digitalWrite(LED, HIGH);

  radio.sleep();

  uint32_t activeMs = millis() - activeStart;

  DBG.println();
  DBG.println("========== TX TPL ==========");

  DBG.print("Distance Raw  : ");
  DBG.print(distanceRawCm, 2);
  DBG.println(" cm");

  DBG.print("Distance Cal  : ");
  DBG.print(distanceCm, 2);
  DBG.println(" cm");

  DBG.print("Distance x100 : ");
  DBG.println(distanceCmX100);

  DBG.print("VBAT RAW ADC  : ");
  DBG.println(batteryRawAdc);

  DBG.print("Battery Volt  : ");
  DBG.print(batteryVolt, 3);
  DBG.println(" V");

  DBG.print("Battery mV    : ");
  DBG.println(batteryMilliVolt);

  DBG.print("Packet Size   : ");
  DBG.print(sizeof(txBuffer));
  DBG.println(" bytes");

  DBG.print("TX State      : ");
  DBG.println(state);

  DBG.print("Active Loop   : ");
  DBG.print(activeMs);
  DBG.println(" ms");

  DBG.println("Send DONE after this...");
  DBG.println("============================");

  DBG.flush();

  tplPowerOff();
}