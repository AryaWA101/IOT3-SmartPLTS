/**
 * @file main.cpp
 * @brief Smart PLTS: Automated Solar Tracker & Battery Management System (BMS)
 * @version 2.0.0
 * @date 2026-12-06
 *
 * @details
 * Dual-core FreeRTOS firmware for ESP32 DevKit V1 implementing 8 Embedded/IoT
 * curriculum modules:
 *  - Module 1 (SMP / Dual-Core): Explicit task pinning via xTaskCreatePinnedToCore().
 *      * Core 1: Real-time BMS protection, solar tracking, and LCD 16x2 display.
 *      * Core 0: Wi-Fi, MQTT (Pub/Sub + LWT), and HTTPS alerts (Discord/Telegram).
 *  - Module 2 (Task Management): Priority-based tasks (TaskBMS > TaskSolarTracker
 *      == TaskNetwork > TaskDisplay).
 *  - Module 3 (Memory Management & Queue): Mailbox queue (xQueueTelemetry),
 *      command queue (xQueueCommand), alert queue (xQueueAlert), and runtime
 *      heap/stack high-water-mark auditing.
 *  - Module 4 (Deadlock & Synchronization): I2C bus mutex (xMutexI2C), shared
 *      state mutex (xMutexState) with strict lock ordering, and ISR-driven binary
 *      semaphore (xSemEmergency) with 250 ms software debounce.
 *  - Module 5 (Software Timers): Auto-reload 5000 ms tracker timer (xTimerTracker)
 *      and one-shot 2000 ms over-current grace timer (xTimerOverCurrent).
 *  - Module 7 (MQTT, HTTP, Wi-Fi): HiveMQ broker telemetry/control + LWT and
 *      TLS alerts via WiFiClientSecure (Discord Webhook & Telegram Bot API).
 *  - Module 8 (Power Management): Deep Sleep on night detection, critical battery,
 *      or manual SLEEP command with Timer + ext0 (GPIO 27 LOW) wakeup.
 *  - Module 9 (IoT Platform): Bidirectional JSON MQTT interface for Node-RED/Blynk.
 *
 * @note Set USE_WOKWI_SIM to 0 for physical hardware (2x INA219) or 1 for Wokwi
 *       simulation (potentiometers on GPIO 34 & GPIO 35).
 */

#include <Arduino.h>
#include <Wire.h>
#include <WiFi.h>
#include <WiFiClientSecure.h>
#include <HTTPClient.h>
#include <PubSubClient.h>
#include <ESP32Servo.h>
#include <LiquidCrystal_I2C.h>
#include <Adafruit_INA219.h>
#include <esp_sleep.h>
#include <esp_system.h>
#include <ctype.h>

/* ============================================================================
 * 1. COMPILE-TIME CONFIGURATION & USER CREDENTIALS
 * ========================================================================== */

/** @brief 0 = Real Hardware (2x INA219), 1 = Wokwi Simulation (Potentiometers). */
#define USE_WOKWI_SIM 0

/** @brief Wi-Fi credentials (update before flashing). */
static const char *WIFI_SSID = "Bondo Poo";
static const char *WIFI_PASSWORD = "mohmbagi";

/** @brief MQTT Broker configuration (HiveMQ public broker). */
static const char *MQTT_BROKER = "broker.hivemq.com";
static const uint16_t MQTT_PORT = 1883;
static const char *MQTT_CLIENT_PFX = "smartplts-k1-";

/** @brief MQTT Topics (Module 7 & Module 9). */
static const char *TOPIC_TELEMETRY = "smartplts/kelompok1/telemetry";
static const char *TOPIC_COMMAND = "smartplts/kelompok1/command";
static const char *TOPIC_STATUS = "smartplts/kelompok1/status";
static const char *TOPIC_EVENT = "smartplts/kelompok1/event";

/**
 * @brief Optional HTTPS Alert endpoints (leave empty string "" to disable).
 * - Discord: Full Webhook URL (e.g. "https://discord.com/api/webhooks/...")
 * - Telegram: Bot Token and Chat ID
 */
static const char *DISCORD_WEBHOOK_URL = "https://discord.com/api/webhooks/1579089806967705711/9TLNunCUvcVl7wv5ARXWDKUeGugEMeNyplQ-0fLiQHeV4EGPNBvrHA_j95gW339fGU4q";
static const char *TELEGRAM_BOT_TOKEN = "";
static const char *TELEGRAM_CHAT_ID = "";

/* ============================================================================
 * 2. HARDWARE PIN MAPPING (ZERO ADC2 / WI-FI CONFLICT)
 * ========================================================================== */

static constexpr uint8_t PIN_I2C_SDA = 21;       ///< I2C SDA (LCD + 2x INA219)
static constexpr uint8_t PIN_I2C_SCL = 22;       ///< I2C SCL (LCD + 2x INA219)
static constexpr uint8_t PIN_LDR_EAST = 32;      ///< ADC1_CH4 - East LDR
static constexpr uint8_t PIN_LDR_WEST = 33;      ///< ADC1_CH5 - West LDR
static constexpr uint8_t PIN_SIM_POT_V = 34;     ///< ADC1_CH6 - Wokwi V_bat sim
static constexpr uint8_t PIN_SIM_POT_I = 35;     ///< ADC1_CH7 - Wokwi I_bat sim
static constexpr uint8_t PIN_SERVO_PWM = 18;     ///< SG90 Servo PWM signal
static constexpr uint8_t PIN_RELAY_LOAD = 25;    ///< Relay 1 (High Trigger) - Load
static constexpr uint8_t PIN_RELAY_CHARGER = 26; ///< Relay 2 (High Trigger) - Charger
static constexpr uint8_t PIN_BTN_EMERGENCY = 27; ///< RTC_GPIO17 - Emergency/Wakeup

/** @brief I2C Device Addresses. */
static constexpr uint8_t I2C_ADDR_LCD_PRI = 0x27;   ///< Primary LCD 16x2 I2C address
static constexpr uint8_t I2C_ADDR_LCD_ALT = 0x3F;   ///< Alternate LCD 16x2 I2C address
static constexpr uint8_t I2C_ADDR_INA_BAT = 0x40;   ///< INA219 Battery (default)
static constexpr uint8_t I2C_ADDR_INA_PANEL = 0x41; ///< INA219 Solar Panel (A0 bridged)

/** @brief Relay active logic (jumper set to 'H' / High Trigger). */
static constexpr uint8_t RELAY_ON = HIGH;
static constexpr uint8_t RELAY_OFF = LOW;

/* ============================================================================
 * 3. CALIBRATION & PROTECTION THRESHOLDS
 * ========================================================================== */

/** @brief Battery (Li-Ion 18650 LG HG2 3000mAh) protection thresholds. */
static constexpr float V_BAT_UV_CUTOFF = 3.20f;    ///< Immediate under-voltage cut-off (V)
static constexpr float V_BAT_CRIT_SLEEP = 3.30f;   ///< Critical battery sleep threshold (V)
static constexpr float SOC_CRIT_SLEEP = 20.0f;     ///< Critical SoC sleep threshold (%)
static constexpr float V_BAT_RECOVERY = 3.45f;     ///< Hysteresis recovery voltage (V)
static constexpr float V_BAT_OV_CUTOFF = 4.22f;    ///< Over-voltage charger cut-off (V)
static constexpr float V_BAT_OV_RECOVERY = 4.10f;  ///< Charger re-enable voltage (V)
static constexpr float I_OVERCURRENT_MA = 1200.0f; ///< Over-current threshold (mA)

/** @brief Solar Tracker & LDR calibration parameters. */
static constexpr int LDR_NIGHT_THRESH = 400;        ///< ADC threshold below which = dark
static constexpr int LDR_DEADBAND = 120;            ///< ADC diff deadband to stop jitter
static constexpr float PANEL_NIGHT_POWER_MW = 5.0f; ///< Panel power threshold for night (mW)
static constexpr int SERVO_MIN_DEG = 15;            ///< Safe minimum mechanical angle
static constexpr int SERVO_MAX_DEG = 165;           ///< Safe maximum mechanical angle
static constexpr int SERVO_PARK_DEG = 90;           ///< Park angle before Deep Sleep
static constexpr int SERVO_STEP_DEG = 5;            ///< Degrees per tracking adjustment
static constexpr bool SERVO_INVERT_DIR = false;     ///< Set true if tracker moves opposite

/** @brief Timing, Debounce, and Deep Sleep parameters. */
static constexpr uint32_t BMS_PERIOD_MS = 1000;        ///< TaskBMS cycle period
static constexpr uint32_t TRACKER_INTERVAL_MS = 5000;  ///< Software timer tracking interval
static constexpr uint32_t OVERCURRENT_GRACE_MS = 2000; ///< Inrush current grace period
static constexpr uint32_t DISPLAY_PAGE_MS = 3000;      ///< LCD page rotation interval
static constexpr uint32_t MQTT_PUBLISH_MS = 2000;      ///< Telemetry publish period
static constexpr uint32_t MEM_AUDIT_MS = 15000;        ///< Memory audit log interval
static constexpr uint32_t BTN_DEBOUNCE_MS = 250;       ///< Emergency button debounce
static constexpr uint16_t NIGHT_SLEEP_CYCLES = 15;     ///< Consecutive dark cycles -> sleep
static constexpr uint16_t CRIT_BAT_SLEEP_CYCLES = 10;  ///< Consecutive low-bat cycles -> sleep
static constexpr uint64_t SLEEP_DURATION_SEC = 15;     ///< Demo Deep Sleep wakeup timer (s)

/* ============================================================================
 * 4. DATA TYPES & INTER-TASK COMMUNICATION STRUCTURES
 * ========================================================================== */

/** @brief Solar tracker operating mode. */
enum TrackerMode_t : uint8_t
{
  MODE_AUTO = 0,
  MODE_MANUAL = 1
};

/** @brief Protection / fault status flags. */
enum FaultCode_t : uint8_t
{
  FAULT_NONE = 0,
  FAULT_UNDERVOLTAGE = 1,
  FAULT_OVERCURRENT = 2,
  FAULT_EMERGENCY = 3,
  FAULT_OVERVOLTAGE = 4
};

/** @brief Shared system state protected by xMutexState. */
struct SystemState_t
{
  TrackerMode_t mode;
  int servoAngle;
  bool relayLoadOn;
  bool relayChargerOn;
  FaultCode_t fault;
  bool overCurrentPending;
  bool sleepRequested;
  char sleepReason[24];
};

/** @brief Telemetry snapshot sent via xQueueTelemetry (mailbox len 1). */
struct TelemetryData_t
{
  float batVoltageV;
  float batCurrentMa;
  float batPowerMw;
  float batSocPct;
  float panelVoltageV;
  float panelCurrentMa;
  float panelPowerMw;
  int ldrEast;
  int ldrWest;
  int servoAngle;
  bool relayLoadOn;
  bool relayChargerOn;
  TrackerMode_t mode;
  FaultCode_t fault;
  uint32_t uptimeSec;
};

/** @brief Command message sent via xQueueCommand (len 10). */
struct CommandMsg_t
{
  char raw[48];
};

/** @brief Emergency/status alert sent via xQueueAlert (len 5). */
struct AlertMsg_t
{
  char title[32];
  char message[128];
};

/* ============================================================================
 * 5. GLOBAL OBJECTS, HANDLES, AND RTC MEMORY
 * ========================================================================== */

/** @brief Boot counter persisted across Deep Sleep cycles. */
RTC_DATA_ATTR static uint32_t g_bootCount = 0;

/* Hardware drivers */
static LiquidCrystal_I2C *g_lcd = nullptr;
static Adafruit_INA219 g_inaBat(I2C_ADDR_INA_BAT);
static Adafruit_INA219 g_inaPanel(I2C_ADDR_INA_PANEL);
static Servo g_servo;
static WiFiClient g_wifiClient;
static PubSubClient g_mqttClient(g_wifiClient);

static bool g_inaBatReady = false;
static bool g_inaPanelReady = false;
static bool g_lcdReady = false;

/* Shared state */
static SystemState_t g_sysState = {
    MODE_AUTO,
    SERVO_PARK_DEG,
    true,
    true,
    FAULT_NONE,
    false,
    false,
    ""};

/* FreeRTOS Handles */
static TaskHandle_t g_hTaskBMS = nullptr;
static TaskHandle_t g_hTaskTracker = nullptr;
static TaskHandle_t g_hTaskNetwork = nullptr;
static TaskHandle_t g_hTaskDisplay = nullptr;

static QueueHandle_t g_qTelemetry = nullptr;
static QueueHandle_t g_qCommand = nullptr;
static QueueHandle_t g_qAlert = nullptr;

static SemaphoreHandle_t g_mtxI2C = nullptr;
static SemaphoreHandle_t g_mtxState = nullptr;
static SemaphoreHandle_t g_semEmergency = nullptr;

static TimerHandle_t g_tmrTracker = nullptr;
static TimerHandle_t g_tmrOverCurrent = nullptr;

/* ISR debounce timestamp (microseconds) */
static volatile int64_t g_lastBtnIsrUs = 0;

/* Over-current timer expiration flag checked by TaskBMS */
static volatile bool g_ocTimerFired = false;

/* ============================================================================
 * 6. HELPER FUNCTIONS
 * ========================================================================== */

/**
 * @brief Convert FaultCode_t enum to human-readable string.
 */
static const char *faultToString(FaultCode_t f)
{
  switch (f)
  {
  case FAULT_NONE:
    return "NORMAL";
  case FAULT_UNDERVOLTAGE:
    return "UV_CUTOFF";
  case FAULT_OVERCURRENT:
    return "OC_CUTOFF";
  case FAULT_EMERGENCY:
    return "EMERGENCY";
  case FAULT_OVERVOLTAGE:
    return "OV_CHRG";
  default:
    return "UNKNOWN";
  }
}

/**
 * @brief Non-linear OCV-to-SoC estimation for Li-Ion 18650 (LG HG2 3000mAh).
 * @param voltage Battery terminal voltage in Volts.
 * @return Estimated State of Charge in percent [0.0 .. 100.0].
 */
static float calculateLiIonSoC(float voltage)
{
  static const float vTable[] = {
      3.00f, 3.20f, 3.30f, 3.45f, 3.60f,
      3.70f, 3.75f, 3.82f, 3.90f, 4.00f, 4.10f, 4.20f};
  static const float socTable[] = {
      0.0f, 5.0f, 10.0f, 20.0f, 35.0f,
      50.0f, 60.0f, 70.0f, 80.0f, 90.0f, 95.0f, 100.0f};
  constexpr size_t N = sizeof(vTable) / sizeof(vTable[0]);

  if (voltage <= vTable[0])
    return 0.0f;
  if (voltage >= vTable[N - 1])
    return 100.0f;

  for (size_t i = 0; i < N - 1; ++i)
  {
    if (voltage >= vTable[i] && voltage <= vTable[i + 1])
    {
      float ratio = (voltage - vTable[i]) / (vTable[i + 1] - vTable[i]);
      return socTable[i] + ratio * (socTable[i + 1] - socTable[i]);
    }
  }
  return 0.0f;
}

/**
 * @brief Apply relay output states to physical GPIO pins.
 */
static void applyRelayOutputs(bool loadOn, bool chargerOn)
{
  digitalWrite(PIN_RELAY_LOAD, loadOn ? RELAY_ON : RELAY_OFF);
  digitalWrite(PIN_RELAY_CHARGER, chargerOn ? RELAY_ON : RELAY_OFF);
}

/**
 * @brief Push an alert message into xQueueAlert (non-blocking).
 */
static void enqueueAlert(const char *title, const char *msg)
{
  if (g_qAlert == nullptr)
    return;
  AlertMsg_t alert{};
  snprintf(alert.title, sizeof(alert.title), "%s", title);
  snprintf(alert.message, sizeof(alert.message), "%s", msg);
  xQueueSend(g_qAlert, &alert, 0);
}

/**
 * @brief Push a command string into xQueueCommand (non-blocking).
 */
static bool enqueueCommand(const char *cmdStr)
{
  if (g_qCommand == nullptr || cmdStr == nullptr)
    return false;
  CommandMsg_t cmd{};
  snprintf(cmd.raw, sizeof(cmd.raw), "%s", cmdStr);
  return (xQueueSend(g_qCommand, &cmd, pdMS_TO_TICKS(20)) == pdTRUE);
}

/**
 * @brief Read averaged ADC value (reduces noise on LDR/potentiometer).
 */
static int readAdcAverage(uint8_t pin, uint8_t samples = 8)
{
  uint32_t acc = 0;
  for (uint8_t i = 0; i < samples; ++i)
  {
    acc += analogRead(pin);
  }
  return static_cast<int>(acc / samples);
}

/**
 * @brief Read normalized light intensity [0..4095] where higher = brighter.
 * @details For divider 3.3V -> 10k -> GPIO -> LDR -> GND, bright light lowers
 *          LDR resistance and pulls ADC voltage down, so we invert (4095 - raw).
 */
static int readLightLevel(uint8_t pin)
{
  return 4095 - readAdcAverage(pin);
}

/**
 * @brief Print FreeRTOS Heap & Stack High-Water-Mark memory audit (Module 3).
 */
static void printMemoryAudit()
{
  UBaseType_t hwmBms = g_hTaskBMS ? uxTaskGetStackHighWaterMark(g_hTaskBMS) : 0;
  UBaseType_t hwmTrk = g_hTaskTracker ? uxTaskGetStackHighWaterMark(g_hTaskTracker) : 0;
  UBaseType_t hwmNet = g_hTaskNetwork ? uxTaskGetStackHighWaterMark(g_hTaskNetwork) : 0;
  UBaseType_t hwmDisp = g_hTaskDisplay ? uxTaskGetStackHighWaterMark(g_hTaskDisplay) : 0;

  Serial.printf(
      "[MEM] FreeHeap=%u B | MinFreeHeap=%u B | StackHWM(words): BMS=%u TRK=%u NET=%u DISP=%u\n",
      esp_get_free_heap_size(),
      esp_get_minimum_free_heap_size(),
      static_cast<unsigned>(hwmBms),
      static_cast<unsigned>(hwmTrk),
      static_cast<unsigned>(hwmNet),
      static_cast<unsigned>(hwmDisp));
}

/**
 * @brief Print supported CLI / MQTT commands to Serial Monitor.
 */
static void printHelp()
{
  Serial.println(F("\n=== SMART PLTS COMMAND REFERENCE ==="));
  Serial.println(F("  AUTO            - Switch solar tracker to AUTO mode"));
  Serial.println(F("  MANUAL          - Switch solar tracker to MANUAL mode"));
  Serial.println(F("  SERVO:<15..165> - Set servo angle (switches to MANUAL)"));
  Serial.println(F("  RELAY1:<0|1>    - Control Load Relay 1 (0=OFF, 1=ON)"));
  Serial.println(F("  RELAY2:<0|1>    - Control Charger Relay 2 (0=OFF, 1=ON)"));
  Serial.println(F("  RESET           - Clear fault/emergency state & re-enable relays"));
  Serial.println(F("  SLEEP           - Enter Deep Sleep immediately"));
  Serial.println(F("  MEM             - Print Heap & Task Stack High-Water-Mark audit"));
  Serial.println(F("  HELP            - Show this help menu"));
  Serial.println(F("====================================\n"));
}

/**
 * @brief Probe I2C address to check device presence.
 */
static bool i2cProbeAddress(uint8_t addr)
{
  Wire.beginTransmission(addr);
  return (Wire.endTransmission() == 0);
}

/**
 * @brief Minimal URL-encoder for Telegram Bot API GET query strings.
 */
static String urlEncode(const char *str)
{
  String encoded;
  encoded.reserve(strlen(str) * 2);
  char hexBuf[4];
  for (size_t i = 0; str[i] != '\0'; ++i)
  {
    char c = str[i];
    if (isalnum(static_cast<unsigned char>(c)) || c == '-' || c == '_' || c == '.' || c == '~')
    {
      encoded += c;
    }
    else if (c == ' ')
    {
      encoded += "%20";
    }
    else
    {
      snprintf(hexBuf, sizeof(hexBuf), "%%%02X", static_cast<unsigned char>(c));
      encoded += hexBuf;
    }
  }
  return encoded;
}

/* ============================================================================
 * 7. MODULE 4 (ISR) & MODULE 5 (SOFTWARE TIMER CALLBACKS)
 * ========================================================================== */

/**
 * @brief External Interrupt ISR for Emergency Push Button (GPIO 27, FALLING).
 * @details Uses 250 ms software debounce and gives xSemEmergency to wake TaskBMS.
 */
static void IRAM_ATTR isrEmergencyButton()
{
  int64_t nowUs = esp_timer_get_time();
  if ((nowUs - g_lastBtnIsrUs) >= static_cast<int64_t>(BTN_DEBOUNCE_MS) * 1000LL)
  {
    g_lastBtnIsrUs = nowUs;
    BaseType_t xHigherPriorityTaskWoken = pdFALSE;
    if (g_semEmergency != nullptr)
    {
      xSemaphoreGiveFromISR(g_semEmergency, &xHigherPriorityTaskWoken);
    }
    if (xHigherPriorityTaskWoken == pdTRUE)
    {
      portYIELD_FROM_ISR();
    }
  }
}

/**
 * @brief Auto-reload 5000 ms Software Timer callback (Module 5).
 * @details Notifies TaskSolarTracker to evaluate LDRs periodically in AUTO mode.
 */
static void cbTimerTracker(TimerHandle_t /*xTimer*/)
{
  if (g_hTaskTracker != nullptr)
  {
    xTaskNotifyGive(g_hTaskTracker);
  }
}

/**
 * @brief One-shot 2000 ms Over-Current Grace Period callback (Module 5).
 * @details Flags TaskBMS to re-check current after inrush grace window expires.
 */
static void cbTimerOverCurrent(TimerHandle_t /*xTimer*/)
{
  g_ocTimerFired = true;
}

/* ============================================================================
 * 8. MODULE 8: POWER MANAGEMENT (DEEP SLEEP SEQUENCE)
 * ========================================================================== */

/**
 * @brief Gracefully shut down peripherals and enter ESP32 Deep Sleep.
 * @param reason Short human-readable reason displayed on LCD and Serial.
 */
static void enterDeepSleep(const char *reason)
{
  Serial.printf("\n[PWR] Entering Deep Sleep. Reason: %s\n", reason);

  // 1. Stop software timers
  if (g_tmrTracker)
    xTimerStop(g_tmrTracker, 0);
  if (g_tmrOverCurrent)
    xTimerStop(g_tmrOverCurrent, 0);

  // 2. Cut off both relays immediately
  applyRelayOutputs(false, false);

  // 3. Park solar tracker servo to 90 degrees
  if (!g_servo.attached())
  {
    g_servo.attach(PIN_SERVO_PWM, 500, 2400);
  }
  g_servo.write(SERVO_PARK_DEG);
  vTaskDelay(pdMS_TO_TICKS(500));
  g_servo.detach();

  // 4. Display sleep notice on LCD 16x2
  if (g_lcdReady && g_mtxI2C && xSemaphoreTake(g_mtxI2C, pdMS_TO_TICKS(300)) == pdTRUE)
  {
    g_lcd->clear();
    g_lcd->setCursor(0, 0);
    g_lcd->print("DEEP SLEEP MODE ");
    g_lcd->setCursor(0, 1);
    char line2[17];
    snprintf(line2, sizeof(line2), "%-16.16s", reason);
    g_lcd->print(line2);
    vTaskDelay(pdMS_TO_TICKS(1500));
    g_lcd->noBacklight();
    xSemaphoreGive(g_mtxI2C);
  }

  // 5. Notify MQTT broker & power down Wi-Fi radio
  if (g_mqttClient.connected())
  {
    char evBuf[96];
    snprintf(evBuf, sizeof(evBuf), "{\"event\":\"SLEEP\",\"reason\":\"%s\"}", reason);
    g_mqttClient.publish(TOPIC_EVENT, evBuf);
    g_mqttClient.publish(TOPIC_STATUS, "sleeping", true);
    g_mqttClient.loop();
    vTaskDelay(pdMS_TO_TICKS(150));
    g_mqttClient.disconnect();
  }
  WiFi.disconnect(true);
  WiFi.mode(WIFI_OFF);

  // 6. Configure wakeup sources: Timer (15s demo) + External GPIO 27 LOW
  esp_sleep_enable_timer_wakeup(SLEEP_DURATION_SEC * 1000000ULL);
  esp_sleep_enable_ext0_wakeup(static_cast<gpio_num_t>(PIN_BTN_EMERGENCY), 0);

  Serial.printf("[PWR] Wakeup configured: Timer=%llus | EXT0=GPIO%u(LOW)\n",
                static_cast<unsigned long long>(SLEEP_DURATION_SEC),
                PIN_BTN_EMERGENCY);
  Serial.flush();

  esp_deep_sleep_start();
}

/* ============================================================================
 * 9. COMMAND PROCESSOR (INVOKED BY TaskBMS)
 * ========================================================================== */

/**
 * @brief Parse and execute a single command from MQTT or Serial Monitor.
 */
static void processCommand(const char *rawCmd)
{
  String cmd(rawCmd);
  cmd.trim();
  cmd.toUpperCase();
  if (cmd.length() == 0)
    return;

  Serial.printf("[CMD] Received: %s\n", cmd.c_str());

  if (cmd == "HELP")
  {
    printHelp();
    return;
  }

  if (cmd == "MEM")
  {
    printMemoryAudit();
    return;
  }

  bool notifyTracker = false;

  if (xSemaphoreTake(g_mtxState, pdMS_TO_TICKS(100)) == pdTRUE)
  {
    if (cmd == "AUTO")
    {
      g_sysState.mode = MODE_AUTO;
      notifyTracker = true;
      Serial.println(F("[CMD] Tracker mode -> AUTO"));
    }
    else if (cmd == "MANUAL")
    {
      g_sysState.mode = MODE_MANUAL;
      Serial.println(F("[CMD] Tracker mode -> MANUAL"));
    }
    else if (cmd.startsWith("SERVO:"))
    {
      int angle = cmd.substring(6).toInt();
      angle = constrain(angle, SERVO_MIN_DEG, SERVO_MAX_DEG);
      g_sysState.mode = MODE_MANUAL;
      g_sysState.servoAngle = angle;
      notifyTracker = true;
      Serial.printf("[CMD] Manual Servo -> %d deg\n", angle);
    }
    else if (cmd.startsWith("RELAY1:"))
    {
      bool on = (cmd.substring(7).toInt() != 0);
      if (on && (g_sysState.fault == FAULT_EMERGENCY ||
                 g_sysState.fault == FAULT_UNDERVOLTAGE ||
                 g_sysState.fault == FAULT_OVERCURRENT))
      {
        Serial.printf("[CMD] Blocked RELAY1 ON due to active fault: %s (send RESET first)\n",
                      faultToString(g_sysState.fault));
      }
      else
      {
        g_sysState.relayLoadOn = on;
        applyRelayOutputs(g_sysState.relayLoadOn, g_sysState.relayChargerOn);
        Serial.printf("[CMD] Relay 1 (Load) -> %s\n", on ? "ON" : "OFF");
      }
    }
    else if (cmd.startsWith("RELAY2:"))
    {
      bool on = (cmd.substring(7).toInt() != 0);
      g_sysState.relayChargerOn = on;
      applyRelayOutputs(g_sysState.relayLoadOn, g_sysState.relayChargerOn);
      Serial.printf("[CMD] Relay 2 (Charger) -> %s\n", on ? "ON" : "OFF");
    }
    else if (cmd == "RESET")
    {
      g_sysState.fault = FAULT_NONE;
      g_sysState.overCurrentPending = false;
      g_ocTimerFired = false;
      if (g_tmrOverCurrent)
        xTimerStop(g_tmrOverCurrent, 0);
      g_sysState.relayLoadOn = true;
      g_sysState.relayChargerOn = true;
      applyRelayOutputs(true, true);
      Serial.println(F("[CMD] Faults cleared. Relays re-enabled."));
      enqueueAlert("SYSTEM RESET", "Fault cleared via command; relays restored.");
    }
    else if (cmd == "SLEEP")
    {
      g_sysState.sleepRequested = true;
      snprintf(g_sysState.sleepReason, sizeof(g_sysState.sleepReason), "CMD SLEEP");
    }
    else
    {
      Serial.printf("[CMD] Unknown command: %s (type HELP)\n", cmd.c_str());
    }
    xSemaphoreGive(g_mtxState);
  }

  if (notifyTracker && g_hTaskTracker != nullptr)
  {
    xTaskNotifyGive(g_hTaskTracker);
  }
}

/* ============================================================================
 * 10. FREERTOS TASKS (MODULES 1, 2, 3, 4, 5, 7, 8)
 * ========================================================================== */

/**
 * @brief TaskBMS (Core 1, Priority 3 - Highest).
 * @details
 *  - Reads battery & solar panel V/I/P via 2x INA219 (or Wokwi potentiometers).
 *  - Computes Li-Ion 18650 SoC using non-linear OCV curve.
 *  - Enforces Under-Voltage, Over-Current (with 2s grace timer), Over-Voltage,
 *    and ISR Emergency Cut-Off protections.
 *  - Consumes xQueueCommand and publishes latest TelemetryData_t to xQueueTelemetry.
 *  - Evaluates Deep Sleep triggers (night / critical battery / manual command).
 */
static void TaskBMS(void * /*pvParameters*/)
{
  TickType_t xLastWakeTime = xTaskGetTickCount();
  uint16_t nightCycles = 0;
  uint16_t critBatCycles = 0;

  for (;;)
  {
    // 1. Handle Emergency Push Button Semaphore (Module 4)
    if (xSemaphoreTake(g_semEmergency, 0) == pdTRUE)
    {
      if (xSemaphoreTake(g_mtxState, pdMS_TO_TICKS(100)) == pdTRUE)
      {
        if (g_sysState.fault == FAULT_EMERGENCY)
        {
          // Second press resets emergency cut-off
          g_sysState.fault = FAULT_NONE;
          g_sysState.relayLoadOn = true;
          g_sysState.relayChargerOn = true;
          applyRelayOutputs(true, true);
          Serial.println(F("[BMS] Emergency button -> RESET (Relays ON)"));
          enqueueAlert("EMERGENCY RESET", "Physical button cleared Emergency Cut-Off.");
        }
        else
        {
          // First press triggers immediate Emergency Cut-Off
          g_sysState.fault = FAULT_EMERGENCY;
          g_sysState.relayLoadOn = false;
          g_sysState.relayChargerOn = false;
          applyRelayOutputs(false, false);
          Serial.println(F("[BMS] Emergency button -> CUT-OFF (All Relays OFF)"));
          enqueueAlert("EMERGENCY CUT-OFF", "Physical emergency button pressed! Load & Charger OFF.");
        }
        xSemaphoreGive(g_mtxState);
      }
    }

    // 2. Drain all pending commands from xQueueCommand (Module 3)
    CommandMsg_t cmdMsg{};
    while (xQueueReceive(g_qCommand, &cmdMsg, 0) == pdTRUE)
    {
      processCommand(cmdMsg.raw);
    }

    // 3. Read Battery & Panel Sensors
    float batV = 0.0f, batI = 0.0f, batP = 0.0f;
    float panV = 0.0f, panI = 0.0f, panP = 0.0f;

#if USE_WOKWI_SIM
    int rawV = readAdcAverage(PIN_SIM_POT_V);
    int rawI = readAdcAverage(PIN_SIM_POT_I);
    batV = 2.80f + (static_cast<float>(rawV) / 4095.0f) * (4.30f - 2.80f);
    batI = (static_cast<float>(rawI) / 4095.0f) * 1800.0f;
    batP = batV * batI; // mW

    // Simulate solar panel output proportional to LDR brightness in Wokwi
    int simLight = (readLightLevel(PIN_LDR_EAST) + readLightLevel(PIN_LDR_WEST)) / 2;
    if (simLight > LDR_NIGHT_THRESH)
    {
      panV = 4.50f + (static_cast<float>(simLight) / 4095.0f) * 0.70f;
      panI = (static_cast<float>(simLight) / 4095.0f) * 180.0f;
      panP = panV * panI;
    }
#else
    if (xSemaphoreTake(g_mtxI2C, pdMS_TO_TICKS(100)) == pdTRUE)
    {
      if (g_inaBatReady)
      {
        batV = g_inaBat.getBusVoltage_V();
        batI = fabsf(g_inaBat.getCurrent_mA());
        batP = fabsf(g_inaBat.getPower_mW());
      }
      if (g_inaPanelReady)
      {
        panV = g_inaPanel.getBusVoltage_V();
        panI = fabsf(g_inaPanel.getCurrent_mA());
        panP = fabsf(g_inaPanel.getPower_mW());
      }
      xSemaphoreGive(g_mtxI2C);
    }
#endif

    float soc = calculateLiIonSoC(batV);
    int ldrE = readLightLevel(PIN_LDR_EAST);
    int ldrW = readLightLevel(PIN_LDR_WEST);

    // 4. Evaluate BMS Protection Logic (Lock xMutexState only — no nested I2C lock)
    bool triggerSleep = false;
    char sleepReason[24] = "";

    if (xSemaphoreTake(g_mtxState, pdMS_TO_TICKS(100)) == pdTRUE)
    {
      if (g_sysState.fault != FAULT_EMERGENCY)
      {
        // 4a. Under-Voltage Protection
        if (batV > 0.5f && batV < V_BAT_UV_CUTOFF)
        {
          if (g_sysState.fault != FAULT_UNDERVOLTAGE)
          {
            g_sysState.fault = FAULT_UNDERVOLTAGE;
            g_sysState.relayLoadOn = false;
            applyRelayOutputs(g_sysState.relayLoadOn, g_sysState.relayChargerOn);
            char msg[120];
            snprintf(msg, sizeof(msg), "Under-voltage %.2fV (SoC %.1f%%). Load Relay 1 OFF.", batV, soc);
            Serial.printf("[BMS] %s\n", msg);
            enqueueAlert("UNDER-VOLTAGE CUTOFF", msg);
          }
        }
        else if (g_sysState.fault == FAULT_UNDERVOLTAGE && batV >= V_BAT_RECOVERY)
        {
          g_sysState.fault = FAULT_NONE;
          g_sysState.relayLoadOn = true;
          applyRelayOutputs(g_sysState.relayLoadOn, g_sysState.relayChargerOn);
          Serial.printf("[BMS] Battery recovered (%.2fV). Load Relay 1 ON.\n", batV);
        }

        // 4b. Over-Current Protection with 2000 ms Grace Timer (Module 5)
        if (batI > I_OVERCURRENT_MA)
        {
          if (!g_sysState.overCurrentPending && g_sysState.fault != FAULT_OVERCURRENT)
          {
            g_sysState.overCurrentPending = true;
            g_ocTimerFired = false;
            xTimerStart(g_tmrOverCurrent, 0);
            Serial.printf("[BMS] Inrush/Over-current %.1f mA detected; starting 2s grace timer.\n", batI);
          }
          else if (g_ocTimerFired && g_sysState.fault != FAULT_OVERCURRENT)
          {
            g_ocTimerFired = false;
            g_sysState.overCurrentPending = false;
            g_sysState.fault = FAULT_OVERCURRENT;
            g_sysState.relayLoadOn = false;
            applyRelayOutputs(g_sysState.relayLoadOn, g_sysState.relayChargerOn);
            char msg[120];
            snprintf(msg, sizeof(msg), "Sustained over-current %.1f mA (>2s). Load Relay 1 OFF.", batI);
            Serial.printf("[BMS] %s\n", msg);
            enqueueAlert("OVER-CURRENT TRIP", msg);
          }
        }
        else
        {
          if (g_sysState.overCurrentPending)
          {
            g_sysState.overCurrentPending = false;
            g_ocTimerFired = false;
            xTimerStop(g_tmrOverCurrent, 0);
            Serial.println(F("[BMS] Inrush cleared within grace period."));
          }
        }

        // 4c. Over-Voltage Charger Protection (Relay 2)
        if (batV >= V_BAT_OV_CUTOFF && g_sysState.relayChargerOn)
        {
          g_sysState.relayChargerOn = false;
          applyRelayOutputs(g_sysState.relayLoadOn, g_sysState.relayChargerOn);
          Serial.printf("[BMS] Battery full (%.2fV). Charger Relay 2 OFF.\n", batV);
        }
        else if (batV <= V_BAT_OV_RECOVERY && !g_sysState.relayChargerOn &&
                 g_sysState.fault == FAULT_NONE)
        {
          g_sysState.relayChargerOn = true;
          applyRelayOutputs(g_sysState.relayLoadOn, g_sysState.relayChargerOn);
        }
      }

      // 5. Evaluate Deep Sleep Conditions (Module 8)
      bool isNight = (ldrE < LDR_NIGHT_THRESH) && (ldrW < LDR_NIGHT_THRESH) &&
                     (panP < PANEL_NIGHT_POWER_MW);
      nightCycles = isNight ? (nightCycles + 1) : 0;

      bool isCritBat = (batV > 0.5f) && ((batV < V_BAT_CRIT_SLEEP) || (soc < SOC_CRIT_SLEEP));
      critBatCycles = isCritBat ? (critBatCycles + 1) : 0;

      if (g_sysState.sleepRequested)
      {
        triggerSleep = true;
        snprintf(sleepReason, sizeof(sleepReason), "%s", g_sysState.sleepReason);
        g_sysState.sleepRequested = false;
      }
      else if (nightCycles >= NIGHT_SLEEP_CYCLES)
      {
        triggerSleep = true;
        snprintf(sleepReason, sizeof(sleepReason), "NIGHT DETECTED");
      }
      else if (critBatCycles >= CRIT_BAT_SLEEP_CYCLES)
      {
        triggerSleep = true;
        snprintf(sleepReason, sizeof(sleepReason), "CRIT BAT <20%%");
      }

      // 6. Publish Telemetry Snapshot to Mailbox Queue (Module 3)
      TelemetryData_t telem{};
      telem.batVoltageV = batV;
      telem.batCurrentMa = batI;
      telem.batPowerMw = batP;
      telem.batSocPct = soc;
      telem.panelVoltageV = panV;
      telem.panelCurrentMa = panI;
      telem.panelPowerMw = panP;
      telem.ldrEast = ldrE;
      telem.ldrWest = ldrW;
      telem.servoAngle = g_sysState.servoAngle;
      telem.relayLoadOn = g_sysState.relayLoadOn;
      telem.relayChargerOn = g_sysState.relayChargerOn;
      telem.mode = g_sysState.mode;
      telem.fault = g_sysState.fault;
      telem.uptimeSec = millis() / 1000UL;

      xQueueOverwrite(g_qTelemetry, &telem);
      xSemaphoreGive(g_mtxState);
    }

    if (triggerSleep)
    {
      enterDeepSleep(sleepReason);
    }

    vTaskDelayUntil(&xLastWakeTime, pdMS_TO_TICKS(BMS_PERIOD_MS));
  }
}

/**
 * @brief TaskSolarTracker (Core 1, Priority 2 - Medium).
 * @details
 *  - Sleeps until notified by xTimerTracker (every 5000 ms in AUTO mode) or by
 *    a MANUAL servo command.
 *  - Compares East & West LDR ADC1 readings with deadband hysteresis and steps
 *    the SG90 servo smoothly within [15..165] degrees.
 */
static void TaskSolarTracker(void * /*pvParameters*/)
{
  int currentAppliedAngle = SERVO_PARK_DEG;
  g_servo.write(currentAppliedAngle);

  for (;;)
  {
    // Wait for 5s timer notification or manual command trigger
    ulTaskNotifyTake(pdTRUE, portMAX_DELAY);

    TrackerMode_t mode = MODE_AUTO;
    int targetAngle = currentAppliedAngle;

    if (xSemaphoreTake(g_mtxState, pdMS_TO_TICKS(100)) == pdTRUE)
    {
      mode = g_sysState.mode;
      targetAngle = g_sysState.servoAngle;
      xSemaphoreGive(g_mtxState);
    }

    if (mode == MODE_AUTO)
    {
      int ldrEast = readLightLevel(PIN_LDR_EAST);
      int ldrWest = readLightLevel(PIN_LDR_WEST);
      int diff = ldrEast - ldrWest;

      if (abs(diff) > LDR_DEADBAND)
      {
        int step = (diff > 0) ? SERVO_STEP_DEG : -SERVO_STEP_DEG;
        if (SERVO_INVERT_DIR)
          step = -step;

        targetAngle = constrain(currentAppliedAngle + step, SERVO_MIN_DEG, SERVO_MAX_DEG);

        if (xSemaphoreTake(g_mtxState, pdMS_TO_TICKS(100)) == pdTRUE)
        {
          g_sysState.servoAngle = targetAngle;
          xSemaphoreGive(g_mtxState);
        }
      }
    }

    if (targetAngle != currentAppliedAngle)
    {
      g_servo.write(targetAngle);
      currentAppliedAngle = targetAngle;
      Serial.printf("[TRK] Servo moved -> %d deg (%s)\n",
                    currentAppliedAngle,
                    (mode == MODE_AUTO) ? "AUTO" : "MANUAL");
    }
  }
}

/**
 * @brief MQTT subscription callback (runs inside TaskNetwork on Core 0).
 */
static void mqttCallback(char *topic, byte *payload, unsigned int length)
{
  if (strcmp(topic, TOPIC_COMMAND) != 0)
    return;

  char cmdBuf[48];
  unsigned int copyLen = (length < sizeof(cmdBuf) - 1) ? length : (sizeof(cmdBuf) - 1);
  memcpy(cmdBuf, payload, copyLen);
  cmdBuf[copyLen] = '\0';

  enqueueCommand(cmdBuf);
}

/**
 * @brief Send HTTPS alert to Discord Webhook (POST JSON) and/or Telegram Bot API (GET).
 */
static void sendHttpAlerts(const AlertMsg_t &alert)
{
  if (WiFi.status() != WL_CONNECTED)
    return;

  // 1. Discord Webhook (POST JSON)
  if (strlen(DISCORD_WEBHOOK_URL) > 10)
  {
    WiFiClientSecure client;
    client.setInsecure();
    HTTPClient http;
    if (http.begin(client, DISCORD_WEBHOOK_URL))
    {
      http.addHeader("Content-Type", "application/json");
      char body[256];
      snprintf(body, sizeof(body),
               "{\"content\":\"**[SMART PLTS] %s**\\n%s\"}",
               alert.title, alert.message);
      int code = http.POST(reinterpret_cast<uint8_t *>(body), strlen(body));
      Serial.printf("[HTTP] Discord alert HTTP %d\n", code);
      http.end();
    }
  }

  // 2. Telegram Bot API (GET)
  if (strlen(TELEGRAM_BOT_TOKEN) > 10 && strlen(TELEGRAM_CHAT_ID) > 0)
  {
    WiFiClientSecure client;
    client.setInsecure();
    HTTPClient http;
    char textBuf[192];
    snprintf(textBuf, sizeof(textBuf), "[SMART PLTS] %s: %s", alert.title, alert.message);
    String url = "https://api.telegram.org/bot";
    url += TELEGRAM_BOT_TOKEN;
    url += "/sendMessage?chat_id=";
    url += TELEGRAM_CHAT_ID;
    url += "&text=";
    url += urlEncode(textBuf);

    if (http.begin(client, url))
    {
      int code = http.GET();
      Serial.printf("[HTTP] Telegram alert HTTP %d\n", code);
      http.end();
    }
  }
}

/**
 * @brief TaskNetwork (Core 0, Priority 2 - Medium).
 * @details
 *  - Maintains Wi-Fi and MQTT connections with Last Will & Testament (LWT).
 *  - Publishes JSON telemetry every 2000 ms to smartplts/kelompok1/telemetry.
 *  - Processes outgoing emergency alerts from xQueueAlert via MQTT & HTTPS.
 */
static void TaskNetwork(void * /*pvParameters*/)
{
  WiFi.mode(WIFI_STA);
  WiFi.setAutoReconnect(true);

  g_mqttClient.setServer(MQTT_BROKER, MQTT_PORT);
  g_mqttClient.setBufferSize(512);
  g_mqttClient.setCallback(mqttCallback);

  uint32_t lastWifiAttemptMs = 0;
  uint32_t lastMqttAttemptMs = 0;
  uint32_t lastPublishMs = 0;

  for (;;)
  {
    uint32_t nowMs = millis();

    // 1. Ensure Wi-Fi connection (skip if placeholder SSID is unchanged)
    if (WiFi.status() != WL_CONNECTED)
    {
      if (strcmp(WIFI_SSID, "YOUR_WIFI_SSID") != 0 &&
          (nowMs - lastWifiAttemptMs >= 10000UL || lastWifiAttemptMs == 0))
      {
        lastWifiAttemptMs = nowMs;
        Serial.printf("[NET] Connecting to Wi-Fi '%s'...\n", WIFI_SSID);
        WiFi.begin(WIFI_SSID, WIFI_PASSWORD);
      }
      vTaskDelay(pdMS_TO_TICKS(250));
      continue;
    }

    // 2. Ensure MQTT connection with LWT
    if (!g_mqttClient.connected())
    {
      if (nowMs - lastMqttAttemptMs >= 5000UL || lastMqttAttemptMs == 0)
      {
        lastMqttAttemptMs = nowMs;
        char clientId[32];
        snprintf(clientId, sizeof(clientId), "%s%04X",
                 MQTT_CLIENT_PFX, static_cast<unsigned>(esp_random() & 0xFFFF));

        Serial.printf("[NET] Connecting MQTT (%s:%u) as %s...\n",
                      MQTT_BROKER, MQTT_PORT, clientId);
        if (g_mqttClient.connect(clientId, nullptr, nullptr,
                                 TOPIC_STATUS, 1, true, "offline"))
        {
          Serial.println(F("[NET] MQTT connected."));
          g_mqttClient.publish(TOPIC_STATUS, "online", true);
          g_mqttClient.subscribe(TOPIC_COMMAND);
        }
        else
        {
          Serial.printf("[NET] MQTT failed, rc=%d\n", g_mqttClient.state());
        }
      }
    }
    else
    {
      g_mqttClient.loop();

      // 3. Periodic JSON Telemetry Publish
      if (nowMs - lastPublishMs >= MQTT_PUBLISH_MS)
      {
        lastPublishMs = nowMs;
        TelemetryData_t t{};
        if (xQueuePeek(g_qTelemetry, &t, 0) == pdTRUE)
        {
          char json[448];
          snprintf(
              json, sizeof(json),
              "{\"v_bat\":%.2f,\"i_bat\":%.1f,\"p_bat\":%.1f,\"soc\":%.1f,"
              "\"v_pan\":%.2f,\"i_pan\":%.1f,\"p_pan\":%.1f,"
              "\"ldr_e\":%d,\"ldr_w\":%d,\"servo\":%d,"
              "\"r1\":%d,\"r2\":%d,\"mode\":\"%s\",\"fault\":\"%s\","
              "\"heap\":%u,\"min_heap\":%u,\"uptime\":%lu,\"boot\":%lu}",
              t.batVoltageV, t.batCurrentMa, t.batPowerMw, t.batSocPct,
              t.panelVoltageV, t.panelCurrentMa, t.panelPowerMw,
              t.ldrEast, t.ldrWest, t.servoAngle,
              t.relayLoadOn ? 1 : 0, t.relayChargerOn ? 1 : 0,
              (t.mode == MODE_AUTO) ? "AUTO" : "MANUAL",
              faultToString(t.fault),
              esp_get_free_heap_size(),
              esp_get_minimum_free_heap_size(),
              static_cast<unsigned long>(t.uptimeSec),
              static_cast<unsigned long>(g_bootCount));
          g_mqttClient.publish(TOPIC_TELEMETRY, json);
        }
      }
    }

    // 4. Process Emergency Alerts from xQueueAlert
    AlertMsg_t alert{};
    if (xQueueReceive(g_qAlert, &alert, 0) == pdTRUE)
    {
      if (g_mqttClient.connected())
      {
        char evJson[224];
        snprintf(evJson, sizeof(evJson),
                 "{\"title\":\"%s\",\"message\":\"%s\"}",
                 alert.title, alert.message);
        g_mqttClient.publish(TOPIC_EVENT, evJson);
      }
      sendHttpAlerts(alert);
    }

    vTaskDelay(pdMS_TO_TICKS(50));
  }
}

/**
 * @brief TaskDisplay (Core 1, Priority 1 - Lowest).
 * @details
 *  - Peeks xQueueTelemetry and alternates 2 pages on LCD 16x2 I2C every 3s.
 *  - Protects I2C bus with xMutexI2C.
 *  - Logs periodic Heap & Stack High-Water-Mark audit every 15s.
 */
static void TaskDisplay(void * /*pvParameters*/)
{
  uint8_t page = 0;
  uint32_t lastAuditMs = 0;
  char line0[17];
  char line1[17];

  for (;;)
  {
    TelemetryData_t t{};
    if (xQueuePeek(g_qTelemetry, &t, pdMS_TO_TICKS(100)) == pdTRUE)
    {
      if (page == 0)
      {
        // Page 0: Battery V/SoC & Current/Status
        snprintf(line0, sizeof(line0), "B:%4.2fV %3.0f%% %-3s",
                 t.batVoltageV, t.batSocPct,
                 (t.mode == MODE_AUTO) ? "AUT" : "MAN");
        snprintf(line1, sizeof(line1), "I:%4.0fmA %-7.7s",
                 t.batCurrentMa, faultToString(t.fault));
      }
      else
      {
        // Page 1: Solar Panel Power & Servo/Relay states
        snprintf(line0, sizeof(line0), "P:%4.2fV %4.0fmW ",
                 t.panelVoltageV, t.panelPowerMw);
        snprintf(line1, sizeof(line1), "S:%3d R1:%d R2:%d ",
                 t.servoAngle,
                 t.relayLoadOn ? 1 : 0,
                 t.relayChargerOn ? 1 : 0);
      }

      if (g_lcdReady && xSemaphoreTake(g_mtxI2C, pdMS_TO_TICKS(150)) == pdTRUE)
      {
        g_lcd->setCursor(0, 0);
        g_lcd->print(line0);
        g_lcd->setCursor(0, 1);
        g_lcd->print(line1);
        xSemaphoreGive(g_mtxI2C);
      }

      page ^= 1;
    }

    if (millis() - lastAuditMs >= MEM_AUDIT_MS)
    {
      lastAuditMs = millis();
      printMemoryAudit();
    }

    vTaskDelay(pdMS_TO_TICKS(DISPLAY_PAGE_MS));
  }
}

/* ============================================================================
 * 11. ARDUINO SETUP & SERIAL COMMAND LOOP
 * ========================================================================== */

void setup()
{
  Serial.begin(115200);
  delay(300);

  ++g_bootCount;
  esp_sleep_wakeup_cause_t wakeCause = esp_sleep_get_wakeup_cause();
  Serial.println(F("\n============================================"));
  Serial.println(F("  SMART PLTS - Solar Tracker & BMS (ESP32)  "));
  Serial.println(F("============================================"));
  Serial.printf("[BOOT] Boot #%lu | Wakeup Cause: %d | Mode: %s\n",
                static_cast<unsigned long>(g_bootCount),
                static_cast<int>(wakeCause),
                USE_WOKWI_SIM ? "WOKWI_SIM" : "HARDWARE_INA219");

  // 1. Configure GPIO pins
  pinMode(PIN_RELAY_LOAD, OUTPUT);
  pinMode(PIN_RELAY_CHARGER, OUTPUT);
  applyRelayOutputs(g_sysState.relayLoadOn, g_sysState.relayChargerOn);

  pinMode(PIN_BTN_EMERGENCY, INPUT_PULLUP);
  analogReadResolution(12);

  // 2. Initialize Servo SG90
  ESP32PWM::allocateTimer(0);
  g_servo.setPeriodHertz(50);
  g_servo.attach(PIN_SERVO_PWM, 500, 2400);
  g_servo.write(SERVO_PARK_DEG);

  // 3. Initialize I2C Bus, run diagnostic scan, LCD 16x2 (0x27/0x3F), and 2x INA219
  Wire.begin(PIN_I2C_SDA, PIN_I2C_SCL);
  Wire.setClock(100000);

  Serial.print(F("[I2C] Bus scan (SDA=21, SCL=22):"));
  uint8_t i2cFound = 0;
  for (uint8_t addr = 1; addr < 127; ++addr)
  {
    if (i2cProbeAddress(addr))
    {
      Serial.printf(" 0x%02X", addr);
      ++i2cFound;
    }
  }
  if (i2cFound == 0)
  {
    Serial.println(F(" NONE (check SDA/SCL, VCC, GND!)"));
  }
  else
  {
    Serial.printf(" (%u device(s))\n", i2cFound);
  }

  uint8_t lcdAddr = 0;
  if (i2cProbeAddress(I2C_ADDR_LCD_PRI))
  {
    lcdAddr = I2C_ADDR_LCD_PRI;
  }
  else if (i2cProbeAddress(I2C_ADDR_LCD_ALT))
  {
    lcdAddr = I2C_ADDR_LCD_ALT;
  }

  if (lcdAddr != 0)
  {
    g_lcd = new LiquidCrystal_I2C(lcdAddr, 16, 2);
    g_lcd->init();
    g_lcd->backlight();
    g_lcd->setCursor(0, 0);
    g_lcd->print("SMART PLTS v2.0 ");
    g_lcd->setCursor(0, 1);
    g_lcd->print("Initializing... ");
    g_lcdReady = true;
    Serial.printf("[I2C] LCD 16x2 detected at 0x%02X\n", lcdAddr);
  }
  else
  {
    Serial.println(F("[I2C] WARNING: LCD 16x2 not found at 0x27 or 0x3F"));
  }

#if !USE_WOKWI_SIM
  if (i2cProbeAddress(I2C_ADDR_INA_BAT) && g_inaBat.begin())
  {
    g_inaBat.setCalibration_32V_2A();
    g_inaBatReady = true;
    Serial.println(F("[I2C] INA219 Battery detected at 0x40"));
  }
  else
  {
    Serial.println(F("[I2C] WARNING: INA219 Battery (0x40) not found!"));
  }

  if (i2cProbeAddress(I2C_ADDR_INA_PANEL) && g_inaPanel.begin())
  {
    g_inaPanel.setCalibration_16V_400mA();
    g_inaPanelReady = true;
    Serial.println(F("[I2C] INA219 Solar Panel detected at 0x41"));
  }
  else
  {
    Serial.println(F("[I2C] WARNING: INA219 Panel (0x41) not found!"));
  }
#endif

  // 4. Create FreeRTOS Queues, Mutexes, Binary Semaphore (Modules 3 & 4)
  g_qTelemetry = xQueueCreate(1, sizeof(TelemetryData_t));
  g_qCommand = xQueueCreate(10, sizeof(CommandMsg_t));
  g_qAlert = xQueueCreate(5, sizeof(AlertMsg_t));

  g_mtxI2C = xSemaphoreCreateMutex();
  g_mtxState = xSemaphoreCreateMutex();
  g_semEmergency = xSemaphoreCreateBinary();

  // 5. Create Software Timers (Module 5)
  g_tmrTracker = xTimerCreate(
      "TmrTracker",
      pdMS_TO_TICKS(TRACKER_INTERVAL_MS),
      pdTRUE,
      nullptr,
      cbTimerTracker);
  g_tmrOverCurrent = xTimerCreate(
      "TmrOverCurr",
      pdMS_TO_TICKS(OVERCURRENT_GRACE_MS),
      pdFALSE,
      nullptr,
      cbTimerOverCurrent);

  // 6. Attach Emergency Button ISR (GPIO 27, FALLING)
  attachInterrupt(digitalPinToInterrupt(PIN_BTN_EMERGENCY), isrEmergencyButton, FALLING);

  // 7. Create & Pin FreeRTOS Tasks (Modules 1 & 2)
  xTaskCreatePinnedToCore(TaskBMS, "TaskBMS", 4096, nullptr, 3, &g_hTaskBMS, 1);
  xTaskCreatePinnedToCore(TaskSolarTracker, "TaskTracker", 3072, nullptr, 2, &g_hTaskTracker, 1);
  xTaskCreatePinnedToCore(TaskNetwork, "TaskNetwork", 8192, nullptr, 2, &g_hTaskNetwork, 0);
  xTaskCreatePinnedToCore(TaskDisplay, "TaskDisplay", 3072, nullptr, 1, &g_hTaskDisplay, 1);

  // 8. Start Auto-Reload Solar Tracker Timer
  if (g_tmrTracker != nullptr)
  {
    xTimerStart(g_tmrTracker, 0);
  }

  printHelp();
}

/**
 * @brief Arduino loop() handles interactive Serial Monitor commands and forwards
 *        them into xQueueCommand so Serial & MQTT share the exact same pipeline.
 */
void loop()
{
  static char serialBuf[48];
  static size_t idx = 0;

  while (Serial.available() > 0)
  {
    char c = static_cast<char>(Serial.read());
    if (c == '\r')
      continue;
    if (c == '\n')
    {
      serialBuf[idx] = '\0';
      if (idx > 0)
      {
        enqueueCommand(serialBuf);
      }
      idx = 0;
    }
    else if (idx < sizeof(serialBuf) - 1)
    {
      serialBuf[idx++] = c;
    }
  }

  vTaskDelay(pdMS_TO_TICKS(50));
}
