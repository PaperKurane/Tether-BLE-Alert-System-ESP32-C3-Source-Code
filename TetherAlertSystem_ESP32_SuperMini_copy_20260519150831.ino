#include <NimBLEDevice.h>
#include <host/ble_gap.h>
#include <string>

const int BUTTON_PIN = 5;
const int LED_PIN    = 6;
const int MOTOR_PIN  = 7;
const int BUZZER_PIN = 10;

// Interval and Alert Threshold
const unsigned long RSSI_POLL_MS = 250;

const int FAR_ENTER_RSSI_THRESHOLD = -98; // enter FAR_ALERT when weaker than this
const int FAR_EXIT_RSSI_THRESHOLD  = -88; // return to normal only when stronger than this

// Button settings
const unsigned long DEBOUNCE_MS = 40; // Button debouncing
const unsigned long LONG_PRESS_MS = 2000; // Length of time for a long button press

// Output timing customization
// IDLE_ADVERTISING Timings
const unsigned long IDLE_LED_INTERVAL_MS = 600;
const unsigned long IDLE_LED_ON_MS       = 120;

// ACTIVE_PROXIMITY_MONITORING Timings
const unsigned long MONITOR_LED_INTERVAL_MS = 5000;
const unsigned long MONITOR_LED_ON_MS       = 120;

// FAR_ALERT Timings
const unsigned long FAR_LED_INTERVAL_MS    = 2000;
const unsigned long FAR_LED_ON_MS          = 120;

const unsigned long FAR_MOTOR_INTERVAL_MS  = 2000;
const unsigned long FAR_MOTOR_ON_MS        = 200;

const unsigned long FAR_BUZZER_INTERVAL_MS = 2000;
const unsigned long FAR_BUZZER_ON_MS       = 80;

// DISCONNECTED_ALERT Timings
const unsigned long DISC_LED_INTERVAL_MS    = 500;
const unsigned long DISC_LED_ON_MS          = 200;

const unsigned long DISC_MOTOR_INTERVAL_MS  = 500;
const unsigned long DISC_MOTOR_ON_MS        = 200;

const unsigned long DISC_BUZZER_INTERVAL_MS = 500;
const unsigned long DISC_BUZZER_ON_MS       = 200;

// BLE UUIDs
#define SERVICE_UUID                "7d7c1001-6f5e-4a3c-9d5a-111111111111"
#define CHARACTERISTIC_UUID         "7d7c1002-6f5e-4a3c-9d5a-222222222222"
#define COMMAND_CHARACTERISTIC_UUID "7d7c1003-6f5e-4a3c-9d5a-333333333333"

// Tether states
enum TetherState
{
  POWERED_OFF,
  IDLE_ADVERTISING,
  ACTIVE_PROXIMITY_MONITORING,
  FAR_ALERT,
  DISCONNECTED_ALERT
};

enum ButtonAction
{
  BUTTON_NONE,
  BUTTON_SHORT_PRESS,
  BUTTON_LONG_PRESS
};

NimBLEServer* pServer = nullptr;

bool phoneConnected = false;
bool restartAdvertising = false;
bool appRequestedDisconnect = false;

uint16_t activeConnHandle = 0xFFFF;

// RSSI Variables
int lastRssi = 127;              // raw latest reading
int avgRssi = 127;               // average of last 4 readings, THIS IS A ROLLING AVERAGE

int rssiSamples[4] = {0, 0, 0, 0};
int rssiSampleIndex = 0;
int rssiSampleCount = 0;

unsigned long lastRssiPoll = 0;

// System starts on these states
TetherState currentState = POWERED_OFF;
TetherState lastState = POWERED_OFF;

// Helper functions 
const char* getStateName(TetherState state)
{
  switch (state)
  {
    case POWERED_OFF: return "POWERED_OFF";
    case IDLE_ADVERTISING: return "IDLE_ADVERTISING";
    case ACTIVE_PROXIMITY_MONITORING: return "ACTIVE_PROXIMITY_MONITORING";
    case FAR_ALERT: return "FAR_ALERT";
    case DISCONNECTED_ALERT: return "DISCONNECTED_ALERT";
    default: return "UNKNOWN";
  }
}

// -------------------- BLE callbacks --------------------
class TetherBLEServerSetup : public NimBLEServerCallbacks
{
  void onConnect(NimBLEServer* pServer, NimBLEConnInfo& connInfo) override
  {
    phoneConnected = true;
    activeConnHandle = connInfo.getConnHandle();

    Serial.println("[BLE] Phone connected");
  }

  void onDisconnect(NimBLEServer* pServer, NimBLEConnInfo& connInfo, int reason) override
  {
    phoneConnected = false;
    activeConnHandle = 0xFFFF;

    lastRssi = 127;
    avgRssi = 127;
    rssiSampleIndex = 0;
    rssiSampleCount = 0;

    restartAdvertising = true;

    if (appRequestedDisconnect)
    {
      appRequestedDisconnect = false;
      currentState = IDLE_ADVERTISING;
      Serial.println("[BLE] App-requested disconnect. Returning to idle advertising.");
    }
    else
    {
      Serial.println("[BLE] Phone disconnected unexpectedly.");
    }
  }
};

class TetherCommandCallbacks : public NimBLECharacteristicCallbacks
{
  void onWrite(NimBLECharacteristic* pCharacteristic, NimBLEConnInfo& connInfo) override
  {
    String command = String(pCharacteristic->getValue().c_str());

    if (command == "APP_DISCONNECT")
    {
      appRequestedDisconnect = true;
      Serial.println("[BLE] App requested disconnect.");
    }
  }
};

// -------------------- BLE setup --------------------
void setupBLE()
{
  NimBLEDevice::init("Tether-BLE-Test");

  pServer = NimBLEDevice::createServer();
  pServer->setCallbacks(new TetherBLEServerSetup());

  NimBLEService* pService = pServer->createService(SERVICE_UUID);

  NimBLECharacteristic* pCharacteristic = pService->createCharacteristic(
    CHARACTERISTIC_UUID,
    NIMBLE_PROPERTY::READ
  );

  NimBLECharacteristic* pCommandCharacteristic = pService->createCharacteristic(
    COMMAND_CHARACTERISTIC_UUID,
    NIMBLE_PROPERTY::WRITE
  );

  pCommandCharacteristic->setCallbacks(new TetherCommandCallbacks());

  pCharacteristic->setValue("BLE test ready");

  pService->start();

  NimBLEAdvertising* pAdvertising = NimBLEDevice::getAdvertising();

  NimBLEAdvertisementData advData;
  advData.setFlags(BLE_HS_ADV_F_DISC_GEN | BLE_HS_ADV_F_BREDR_UNSUP);
  advData.addServiceUUID(SERVICE_UUID);

  NimBLEAdvertisementData scanResponseData;
  scanResponseData.setName("Tether-BLE-Test");

  pAdvertising->setAdvertisementData(advData);
  pAdvertising->setScanResponseData(scanResponseData);

  pAdvertising->start();

  Serial.println("[BLE] Advertising started");
}

// Button events 
ButtonAction readButtonAction()
{
  static int lastRaw = LOW;
  static int stable = LOW;
  static unsigned long lastChange = 0;
  static unsigned long pressStart = 0;
  static bool longPressAlreadyHandled = false;

  int reading = digitalRead(BUTTON_PIN);

  if (reading != lastRaw)
  {
    lastRaw = reading;
    lastChange = millis();
  }

  if (millis() - lastChange > DEBOUNCE_MS)
  {
    if (reading != stable)
    {
      stable = reading;

      if (stable == HIGH)
      {
        pressStart = millis();
        longPressAlreadyHandled = false;
      }
      else
      {
        if (!longPressAlreadyHandled)
        {
          Serial.println("[BUTTON] Short press detected");
          return BUTTON_SHORT_PRESS;
        }
      }
    }

    if (stable == HIGH && !longPressAlreadyHandled)
    {
      if (millis() - pressStart >= LONG_PRESS_MS)
      {
        longPressAlreadyHandled = true;
        Serial.println("[BUTTON] Long press detected");
        return BUTTON_LONG_PRESS;
      }
    }
  }

  return BUTTON_NONE;
}

void beepBuzzer(int times)
{
  for (int i = 0; i < times; i++)
  {
    digitalWrite(BUZZER_PIN, HIGH);
    delay(100);
    digitalWrite(BUZZER_PIN, LOW);
    delay(100);
  }
}

void powerOffTether()
{
  Serial.println("[POWER] Entering software powered-off state");

  beepBuzzer(2);

  digitalWrite(LED_PIN, LOW);
  digitalWrite(MOTOR_PIN, LOW);
  digitalWrite(BUZZER_PIN, LOW);

  if (pServer != nullptr && phoneConnected && activeConnHandle != 0xFFFF)
  {
    pServer->disconnect(activeConnHandle);
    delay(200);
  }

  phoneConnected = false;
  restartAdvertising = false;
  lastRssi = 127;
  avgRssi = 127;
  rssiSampleIndex = 0;
  rssiSampleCount = 0;
  activeConnHandle = 0xFFFF;

  if (pServer != nullptr)
  {
    NimBLEDevice::getAdvertising()->stop();
  }

  currentState = POWERED_OFF;
}

void powerOnTether()
{
  Serial.println("[POWER] Powering on Tether...");

  beepBuzzer(3);

  digitalWrite(LED_PIN, LOW);
  digitalWrite(MOTOR_PIN, LOW);
  digitalWrite(BUZZER_PIN, LOW);

  phoneConnected = false;
  restartAdvertising = false;
  appRequestedDisconnect = false;
  activeConnHandle = 0xFFFF;

  lastRssi = 127;
  avgRssi = 127;
  rssiSampleIndex = 0;
  rssiSampleCount = 0;

  if (pServer == nullptr)
  {
    setupBLE();
  }
  else
  {
    NimBLEDevice::getAdvertising()->start();
    Serial.println("[BLE] Advertising restarted");
  }

  currentState = IDLE_ADVERTISING;
}

void returnToIdleAdvertising()
{
  Serial.println("[ALERT] Alert acknowledged. Returning to idle advertising.");

  digitalWrite(LED_PIN, LOW);
  digitalWrite(MOTOR_PIN, LOW);
  digitalWrite(BUZZER_PIN, LOW);

  phoneConnected = false;
  restartAdvertising = false;
  lastRssi = 127;
  avgRssi = 127;
  rssiSampleIndex = 0;
  rssiSampleCount = 0;
  activeConnHandle = 0xFFFF;

  if (pServer != nullptr)
  {
    NimBLEDevice::getAdvertising()->start();
    Serial.println("[BLE] Advertising restarted");
  }

  currentState = IDLE_ADVERTISING;
}

// Advertising restart after disconnect 
void restartAdvertisingIfNeeded() 
{
  if (restartAdvertising) 
  {
    delay(500);

    if (pServer != nullptr)
    {
      NimBLEDevice::getAdvertising()->start();
      Serial.println("[BLE] Advertising restarted");
    }

    restartAdvertising = false;
  }
}

// -------------------- Proximity update --------------------
void updateProximity()
{
  if (phoneConnected && activeConnHandle != 0xFFFF && millis() - lastRssiPoll >= RSSI_POLL_MS)
  {
    lastRssiPoll = millis();

    int8_t rssi = 0;
    int result = ble_gap_conn_rssi(activeConnHandle, &rssi);

    if (result == 0)
    {
      lastRssi = (int)rssi;

      rssiSamples[rssiSampleIndex] = lastRssi;
      rssiSampleIndex = (rssiSampleIndex + 1) % 4;

      if (rssiSampleCount < 4)
      {
        rssiSampleCount++;
      }

      long sum = 0;
      for (int i = 0; i < rssiSampleCount; i++)
      {
        sum += rssiSamples[i];
      }

      avgRssi = sum / rssiSampleCount;
    }
    else
    {
      Serial.print("[RSSI] Failed to read RSSI. Error = ");
      Serial.println(result);
    }
  }
}

// State machine 
void updateStateMachine(ButtonAction buttonAction)
{
  if (buttonAction == BUTTON_LONG_PRESS)
  {
    if (currentState == POWERED_OFF)
    {
      powerOnTether();
    }
    else
    {
      powerOffTether();
    }
  }

  switch (currentState)
  {
    case POWERED_OFF:
    // Doing nothing until the system gets powered on by the button
      break;

    case IDLE_ADVERTISING:
      if (phoneConnected)
      {
        currentState = ACTIVE_PROXIMITY_MONITORING;
      }
      break;

    case ACTIVE_PROXIMITY_MONITORING:
      if (!phoneConnected)
      {
        currentState = DISCONNECTED_ALERT;
      }
      else if (avgRssi != 127 && avgRssi < FAR_ENTER_RSSI_THRESHOLD)
      {
        currentState = FAR_ALERT;
      }
      break;

    case FAR_ALERT:
      if (!phoneConnected)
      {
        currentState = DISCONNECTED_ALERT;
      }
      else if (avgRssi != 127 && avgRssi >= FAR_EXIT_RSSI_THRESHOLD)
      {
        currentState = ACTIVE_PROXIMITY_MONITORING;
      }
      break;

    case DISCONNECTED_ALERT:
      if (buttonAction == BUTTON_SHORT_PRESS)
      {
        returnToIdleAdvertising();
      }
      else if (phoneConnected)
      {
        currentState = ACTIVE_PROXIMITY_MONITORING;
      }
      break;
  }

  if (currentState != lastState)
  {
    Serial.print("[STATE] ");
    Serial.print(getStateName(lastState));
    Serial.print(" -> ");
    Serial.println(getStateName(currentState));
    lastState = currentState;
  }
}

bool pulseIsOn(unsigned long now, unsigned long &pulseStart, unsigned long intervalMs, unsigned long onMs)
{
  if (onMs == 0)
  {
    return false;
  }

  if (onMs >= intervalMs)
  {
    return true;
  }

  if (now - pulseStart >= intervalMs)
  {
    pulseStart = now;
  }

  return (now - pulseStart < onMs);
}

// Output behavior for peripherals
void applyStateOutputs() 
{
  static unsigned long idleLedTimer = 0;
  static unsigned long monitorLedTimer = 0;

  static unsigned long farLedTimer = 0;
  static unsigned long farMotorTimer = 0;
  static unsigned long farBuzzerTimer = 0;

  static unsigned long discLedTimer = 0;
  static unsigned long discMotorTimer = 0;
  static unsigned long discBuzzerTimer = 0;

  unsigned long now = millis();

  switch (currentState) 
  {
    case POWERED_OFF:
      digitalWrite(LED_PIN, LOW);
      digitalWrite(MOTOR_PIN, LOW);
      digitalWrite(BUZZER_PIN, LOW);
      break;

    case IDLE_ADVERTISING:
      digitalWrite(LED_PIN, pulseIsOn(now, idleLedTimer, IDLE_LED_INTERVAL_MS, IDLE_LED_ON_MS) ? HIGH : LOW);
      digitalWrite(MOTOR_PIN, LOW);
      digitalWrite(BUZZER_PIN, LOW);
      break;

    case ACTIVE_PROXIMITY_MONITORING:
      digitalWrite(LED_PIN, pulseIsOn(now, monitorLedTimer, MONITOR_LED_INTERVAL_MS, MONITOR_LED_ON_MS) ? HIGH : LOW);
      digitalWrite(MOTOR_PIN, LOW);
      digitalWrite(BUZZER_PIN, LOW);
      break;

    case FAR_ALERT:
      digitalWrite(LED_PIN, pulseIsOn(now, farLedTimer, FAR_LED_INTERVAL_MS, FAR_LED_ON_MS) ? HIGH : LOW);
      digitalWrite(MOTOR_PIN, pulseIsOn(now, farMotorTimer, FAR_MOTOR_INTERVAL_MS, FAR_MOTOR_ON_MS) ? HIGH : LOW);
      digitalWrite(BUZZER_PIN, pulseIsOn(now, farBuzzerTimer, FAR_BUZZER_INTERVAL_MS, FAR_BUZZER_ON_MS) ? HIGH : LOW);
      break;

    case DISCONNECTED_ALERT:
      digitalWrite(LED_PIN, pulseIsOn(now, discLedTimer, DISC_LED_INTERVAL_MS, DISC_LED_ON_MS) ? HIGH : LOW);
      digitalWrite(MOTOR_PIN, pulseIsOn(now, discMotorTimer, DISC_MOTOR_INTERVAL_MS, DISC_MOTOR_ON_MS) ? HIGH : LOW);
      digitalWrite(BUZZER_PIN, pulseIsOn(now, discBuzzerTimer, DISC_BUZZER_INTERVAL_MS, DISC_BUZZER_ON_MS) ? HIGH : LOW);
      break;
  }
}

void printUptimeStamp() 
{
  unsigned long ms = millis();

  unsigned long hours = ms / 3600000;
  unsigned long minutes = (ms % 3600000) / 60000;
  unsigned long seconds = (ms % 60000) / 1000;
  unsigned long millisPart = ms % 1000;

  char timeStamp[20];
  sprintf(timeStamp, "%02lu:%02lu:%02lu.%03lu", hours, minutes, seconds, millisPart);

  Serial.print(timeStamp);
  Serial.print(" | ");
}

void setup()
{
  Serial.begin(115200);
  delay(1000);

  pinMode(BUTTON_PIN, INPUT);
  pinMode(LED_PIN, OUTPUT);
  pinMode(MOTOR_PIN, OUTPUT);
  pinMode(BUZZER_PIN, OUTPUT);

  digitalWrite(LED_PIN, LOW);
  digitalWrite(MOTOR_PIN, LOW);
  digitalWrite(BUZZER_PIN, LOW);

  Serial.println("Booting Tether in the POWERED_OFF state...");
}

void loop()
{
  static unsigned long lastStatusPrint = 0;

  ButtonAction buttonAction = readButtonAction();

  if (currentState != POWERED_OFF)
  {
    restartAdvertisingIfNeeded();
    updateProximity();
  }

  updateStateMachine(buttonAction);
  applyStateOutputs();

  if (currentState != POWERED_OFF && millis() - lastStatusPrint >= RSSI_POLL_MS) 
  {
    lastStatusPrint = millis();

    printUptimeStamp();
    Serial.print("[STATUS] state = ");
    Serial.print(getStateName(currentState));
    Serial.print(" | phoneConnected = ");
    Serial.print(phoneConnected ? "true" : "false");

    if (currentState == ACTIVE_PROXIMITY_MONITORING || currentState == FAR_ALERT) 
    {
      Serial.print(" | avgRSSI = ");
      Serial.print(avgRssi);
      Serial.print(" | rawRSSI = ");
      Serial.print(lastRssi);
    }

    Serial.println();
  }
}