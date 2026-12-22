#pragma once
#include "Arduino.h"
#include <deque>
#include <functional>
#include <list>

constexpr int BLEUpdated = 1, BLEWrite = 8, BLERead = 2;
class BLEDevice;
class BLECharacteristic;
class BLEService;
using Handler = void (*)(BLEDevice, BLECharacteristic);

namespace mock {
struct Write { unsigned long time; std::vector<uint8_t> bytes; };
inline std::vector<Write> writes;
inline bool writeSuccess = true;
inline bool scaleVisible = false;    // an advertising Lunar is in range
inline bool linked = true;           // the BLE link of a connected scale is up
inline bool subscribeSuccess = true;
}

class BLEDescriptor {
public:
    const char* uuid() const { return ""; }
    bool read() { return true; }
    const uint8_t* value() const { return nullptr; }
    int valueLength() const { return 0; }
};

class BLECharacteristic {
    // The library reaches into ArduinoBLE's private layout to set a write property.
    struct Remote {
        void* vtable; String uuid; int refCount; uint16_t connectionHandle, startHandle; uint8_t properties;
    };
    // Counted as in ArduinoBLE: copying and destroying count, but there is no operator=, so "="
    // stores a pointer that is not counted.
    struct State {
        int references = 1;
        std::vector<uint8_t> value;
        bool updated = false;
        Handler handler = nullptr;
        bool subscribable = true;
        Remote remote{};
    };
    void* vtable = nullptr;
    void* local = nullptr;
    Remote* remote;
    State* state = new State;
public:
    BLECharacteristic(const BLECharacteristic& other) : remote(other.remote), state(other.state) {
        ++state->references;
    }
    ~BLECharacteristic() {
        if (--state->references == 0) delete state;
    }
    explicit BLECharacteristic(bool subscribable = true) {
        remote = &state->remote;
        state->subscribable = subscribable;
    }
    bool canSubscribe() const { return state->subscribable; }
    bool subscribe() {
        mock::events.push_back({"subscribe", millis(), 0, 0});
        return mock::subscribeSuccess;
    }
    bool canRead() const { return true; }
    bool read() { return true; }
    bool valueUpdated() {
        bool updated = state->updated;
        state->updated = false;
        return updated;
    }
    const uint8_t* value() const { return state->value.data(); }
    int valueLength() const { return static_cast<int>(state->value.size()); }
    int readValue(uint8_t* out, int length) {
        int count = std::min(length, valueLength());
        std::memcpy(out, value(), count);
        return count;
    }
    int writeValue(const uint8_t* data, int length, bool = true) {
        if (state->remote.connectionHandle == 0xffff || !mock::linked) return 0;
        mock::writes.push_back({millis(), {data, data + length}});
        mock::events.push_back({"write", millis(), 0, 0});
        return mock::writeSuccess;
    }
    void setEventHandler(int, Handler handler) { state->handler = handler; }
    const char* uuid() const { return ""; }
    int properties() const { return 0x18; }
    int descriptorCount() const { return 0; }
    BLEDescriptor descriptor(int) { return {}; }
    void notify(const std::vector<uint8_t>& bytes);
};

class BLEByteCharacteristic {
    uint8_t stored = 0;
public:
    BLEByteCharacteristic(const char*, int) {}
    void writeValue(uint8_t value) { stored = value; }
    uint8_t value() const { return stored; }
    bool written() { return false; }
};

class BLEService {
public:
    BLEService(const char* = "") {}
    const char* uuid() const { return ""; }
    int characteristicCount() const { return 0; }
    BLECharacteristic characteristic(int) { return BLECharacteristic{}; }
    void addCharacteristic(BLEByteCharacteristic&) {}
};

class BLEDevice {
    bool found;
    // The connected device's own references. ArduinoBLE drops them when it sees the link go down.
    static inline std::list<BLECharacteristic> discovered;
public:
    static void pollLink() {
        if (!mock::linked) discovered.clear();
    }
    explicit BLEDevice(bool visible = false) : found(visible) {}
    explicit operator bool() const { return found; }
    String address() const { return ""; }
    String localName() const { return found ? "LUNAR-000000" : ""; }
    String advertisedServiceUuid() const { return ""; }
    String deviceName() const { return ""; }
    int appearance() const { return 0; }
    bool connect() { return found; }
    bool connected() const {
        pollLink();
        return mock::linked;
    }
    bool discoverAttributes() { return found; }
    void disconnect() { mock::events.push_back({"disconnect", millis(), 0, 0}); }
    int serviceCount() const { return 0; }
    BLEService service(int) { return {}; }
    BLECharacteristic characteristic(const char* uuid) {
        discovered.emplace_back(std::strcmp(uuid, "2a80") != 0); // no pre-2021 characteristic
        return discovered.back();
    }
};

inline void BLECharacteristic::notify(const std::vector<uint8_t>& bytes) {
    state->value = bytes;
    state->updated = true;
    if (state->handler) state->handler(BLEDevice{}, *this);
}

struct BLEMock {
    unsigned long pollStep = 1;
    std::function<void()> onScan;
    struct Notification { BLECharacteristic characteristic; std::vector<uint8_t> bytes; };
    std::deque<Notification> pending;
    void poll() {
        mock::now += pollStep;
        BLEDevice::pollLink();
        while (!pending.empty()) {
            auto next = pending.front();
            pending.pop_front();
            next.characteristic.notify(next.bytes);
        }
    }
    bool begin() { return true; }
    void scan() {
        mock::events.push_back({"scan", millis(), 0, 0});
        if (onScan) onScan();
    }
    bool scanForAddress(String) { scan(); return false; }
    void stopScan() {}
    BLEDevice available() { ++mock::now; return BLEDevice(mock::scaleVisible); }
    void disconnect() { mock::events.push_back({"disconnect", millis(), 0, 0}); }
    void setLocalName(const char*) {}
    void setAdvertisedService(BLEService&) {}
    void addService(BLEService&) {}
    void advertise() {}
};
inline BLEMock BLE;
