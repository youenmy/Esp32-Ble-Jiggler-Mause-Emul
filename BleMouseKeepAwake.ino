#include <Arduino.h>
#include <NimBLEDevice.h>
#include <NimBLEHIDDevice.h>
#include <atomic>
#include <cmath>

namespace {
constexpr char deviceName[] = "Wireless Mouse";
constexpr uint8_t bootPin = 0;
#if !defined(RGB_BUILTIN) && defined(LED_BUILTIN)
constexpr bool statusLedActiveLow = false;
#endif
constexpr uint8_t mouseReportId = 1;
constexpr uint32_t movementIntervalMs = 20000;
constexpr uint32_t returnDelayMs = 120;
constexpr uint32_t debounceMs = 40;
constexpr uint32_t pairingHoldMs = 2000;
constexpr uint32_t pairingWindowMs = 60000;
constexpr uint32_t advertisingRetryMs = 1000;
constexpr uint32_t movementRetryMs = 250;
constexpr int8_t movementStep = 6;
constexpr int circleRadius = 36;
constexpr uint8_t circleSteps = 24;
constexpr uint32_t circleStepMs = 20;

uint8_t mouseReportMap[] = {
    0x05, 0x01,             // Generic Desktop
    0x09, 0x02,             // Mouse
    0xA1, 0x01,             // Application collection
    0x85, mouseReportId,
    0x09, 0x01,             // Pointer
    0xA1, 0x00,             // Physical collection
    0x05, 0x09,             // Buttons
    0x19, 0x01, 0x29, 0x03,
    0x15, 0x00, 0x25, 0x01,
    0x75, 0x01, 0x95, 0x03,
    0x81, 0x02,             // Three button bits
    0x75, 0x05, 0x95, 0x01,
    0x81, 0x03,             // Padding
    0x05, 0x01,
    0x09, 0x30, 0x09, 0x31, 0x09, 0x38,  // X, Y, wheel
    0x15, 0x81, 0x25, 0x7F,
    0x75, 0x08, 0x95, 0x03,
    0x81, 0x06,             // Three signed relative values
    0xC0, 0xC0
};

NimBLEServer* bleServer = nullptr;
NimBLEAdvertising* advertising = nullptr;
NimBLECharacteristic* mouseReport = nullptr;
std::atomic<bool> connectionEnded{false};
std::atomic<bool> bondedConnection{false};
bool enabled = false;
bool returnPending = false;
bool pairing = false;
bool longPressHandled = false;
bool lastButtonReading = HIGH;
bool stableButton = HIGH;
uint32_t buttonChangedAt = 0;
uint32_t buttonPressedAt = 0;
uint32_t pairingStartedAt = 0;
uint32_t lastAdvertisingAttemptAt = 0;
uint32_t lastMovementAt = 0;
uint32_t lastCircleStepAt = 0;
uint8_t circleStep = circleSteps;
int circleX = 0;
int circleY = 0;

class ServerCallbacks : public NimBLEServerCallbacks {
    void onDisconnect(NimBLEServer*, NimBLEConnInfo&, int) override {
        bondedConnection.store(false);
        connectionEnded.store(true);
    }

    void onAuthenticationComplete(NimBLEConnInfo& peer) override {
        bondedConnection.store(peer.isEncrypted() && peer.isBonded());
    }
};

enum class LedColor : uint8_t { Off, Green, Blue, Amber };

void setStatusLed(LedColor color) {
    static LedColor previous = LedColor::Off;
    static bool initialized = false;
    if (initialized && color == previous) {
        return;
    }
    initialized = true;
    previous = color;

#if defined(RGB_BUILTIN)
    rgbLedWrite(RGB_BUILTIN,
                color == LedColor::Amber ? 18 : 0,
                color == LedColor::Green ? 16 : color == LedColor::Amber ? 7 : 0,
                color == LedColor::Blue ? 16 : 0);
#elif defined(LED_BUILTIN)
    const bool on = color != LedColor::Off;
    digitalWrite(LED_BUILTIN, on != statusLedActiveLow ? HIGH : LOW);
#endif
}

void updateStatusLed(uint32_t now, bool connected) {
    if (pairing) {
        const uint32_t phase = (now - pairingStartedAt) % 1000;
        const bool pulse = phase < 100 || (phase >= 200 && phase < 300);
        setStatusLed(pulse ? LedColor::Amber : LedColor::Off);
    } else if (!connected) {
        setStatusLed(now % 1500 < 150 ? LedColor::Blue : LedColor::Off);
    } else {
        setStatusLed(enabled ? LedColor::Green : LedColor::Off);
    }
}

bool moveMouse(int8_t dx, int8_t dy = 0) {
    // Buttons, X, Y, wheel. The GATT characteristic identifies the report ID.
    const uint8_t report[] = {0, static_cast<uint8_t>(dx), static_cast<uint8_t>(dy), 0};
    return mouseReport->notify(report, sizeof(report), BLE_HS_CONN_HANDLE_NONE);
}

void stopMovement() {
    enabled = false;
    returnPending = false;
    circleStep = circleSteps;
}

void beginPairing(uint32_t now) {
    stopMovement();
    bondedConnection.store(false);
    pairing = true;
    pairingStartedAt = now;
    lastAdvertisingAttemptAt = now - advertisingRetryMs;
    advertising->stop();
    for (const uint16_t handle : bleServer->getPeerDevices()) {
        bleServer->disconnect(handle);
    }
    Serial.println("Pairing open for 60 seconds");
}

void updateAdvertising(uint32_t now, bool connected) {
    const bool paired = connected && bondedConnection.load();
    if (pairing && (paired || now - pairingStartedAt >= pairingWindowMs)) {
        pairing = false;
        advertising->stop();
        if (connected && !paired) {
            for (const uint16_t handle : bleServer->getPeerDevices()) {
                bleServer->disconnect(handle);
            }
        }
        lastAdvertisingAttemptAt = now - advertisingRetryMs;
        Serial.println("Pairing closed");
    }

    if (connected || advertising->isAdvertising() ||
        now - lastAdvertisingAttemptAt < advertisingRetryMs) {
        return;
    }
    lastAdvertisingAttemptAt = now;

    const int bondCount = NimBLEDevice::getNumBonds();
    if (!pairing && bondCount == 0) {
        return;
    }
    if (!pairing) {
        for (int i = 0; i < bondCount; ++i) {
            const auto address = NimBLEDevice::getBondedAddress(i);
            if (!NimBLEDevice::onWhiteList(address)) {
                NimBLEDevice::whiteListAdd(address);
            }
        }
    }
    advertising->setScanFilter(!pairing, !pairing);
    if (!advertising->start()) {
        Serial.println("BLE advertising failed");
    }
}

void updateButton(uint32_t now, bool connected) {
    const bool reading = digitalRead(bootPin);
    if (reading != lastButtonReading) {
        lastButtonReading = reading;
        buttonChangedAt = now;
    }

    if (reading != stableButton && now - buttonChangedAt >= debounceMs) {
        stableButton = reading;
        if (stableButton == LOW) {
            buttonPressedAt = now;
            longPressHandled = false;
        } else if (!longPressHandled && connected && !pairing) {
            enabled = !enabled;
            if (enabled) {
                circleStep = 0;
                circleX = circleY = 0;
                lastCircleStepAt = now - circleStepMs;
                lastMovementAt = now;
            } else {
                circleStep = circleSteps;
            }
            Serial.println(enabled ? "Movement ON" : "Movement OFF");
        }
    }

    if (reading == LOW && stableButton == LOW && !longPressHandled &&
        now - buttonPressedAt >= pairingHoldMs) {
        longPressHandled = true;
        beginPairing(now);
    }
}

void updateMouse(uint32_t now, bool connected) {
    if (!connected || pairing) {
        return;
    }

    if (returnPending) {
        if (now - lastMovementAt >= returnDelayMs) {
            moveMouse(-movementStep);
            returnPending = false;
        }
        return;
    }

    if (!enabled) {
        return;
    }

    if (circleStep < circleSteps) {
        if (now - lastCircleStepAt >= circleStepMs) {
            lastCircleStepAt = now;
            constexpr float fullTurn = 6.28318530718f;
            const float angle = fullTurn * (circleStep + 1) / circleSteps;
            // Offset the circle so it starts and ends at the original cursor position.
            const int x = std::lround(circleRadius * (1.0f - std::cos(angle)));
            const int y = std::lround(circleRadius * std::sin(angle));
            if (moveMouse(x - circleX, y - circleY)) {
                ++circleStep;
                circleX = x;
                circleY = y;
            } else {
                circleStep = circleSteps;
                Serial.println("Could not send activation circle");
            }
        }
        return;
    }

    if (now - lastMovementAt >= movementIntervalMs) {
        lastMovementAt = now;
        returnPending = moveMouse(movementStep);
        if (!returnPending) {
            lastMovementAt = now - movementIntervalMs + movementRetryMs;
            Serial.println("Mouse report failed; retrying");
        }
    }
}
}  // namespace

void setup() {
    Serial.begin(115200);
    pinMode(bootPin, INPUT_PULLUP);
    lastButtonReading = stableButton = digitalRead(bootPin);
#if !defined(RGB_BUILTIN) && defined(LED_BUILTIN)
    pinMode(LED_BUILTIN, OUTPUT);
#endif
    setStatusLed(LedColor::Off);

    if (!NimBLEDevice::init(deviceName)) {
        Serial.println("BLE initialization failed");
        return;
    }

    NimBLEDevice::setSecurityIOCap(BLE_HS_IO_NO_INPUT_OUTPUT);
    NimBLEDevice::setSecurityAuth(true, false, true);

    bleServer = NimBLEDevice::createServer();
    auto* hid = new NimBLEHIDDevice(bleServer);
    hid->setHidInfo(0, 0x02);  // Normally connectable
    hid->setReportMap(mouseReportMap, sizeof(mouseReportMap));
    mouseReport = hid->getInputReport(mouseReportId);

    static ServerCallbacks callbacks;
    bleServer->setCallbacks(&callbacks, false);
    bleServer->advertiseOnDisconnect(false);
    bleServer->start();
    hid->setBatteryLevel(100);  // Fixed HID battery level, no battery sensor.

    advertising = NimBLEDevice::getAdvertising();
    advertising->setAppearance(HID_MOUSE);
    advertising->addServiceUUID(hid->getHidService()->getUUID());
    advertising->setName(deviceName);
    lastAdvertisingAttemptAt = millis() - advertisingRetryMs;
    Serial.printf("Hold BOOT to pair with %s; tap BOOT to toggle movement\n", deviceName);
}

void loop() {
    if (advertising != nullptr && mouseReport != nullptr) {
        const uint32_t now = millis();
        const bool connected = bleServer->getConnectedCount() > 0;
        if (connectionEnded.exchange(false) || !connected) {
            stopMovement();
        }
        updateAdvertising(now, connected);
        updateButton(now, connected);
        updateMouse(now, connected);
        updateStatusLed(now, connected);
    }
    delay(5);
}
