#include "Arduino.h"
#include "ArduinoBLE.h"
#include "EEPROM.h"
#include <cassert>
#include <climits>
#include <cmath>
#include <cstdio>
#include <random>

#define private public
#include "AcaiaArduinoBLE.h"
#undef private
#include "AcaiaArduinoBLE.cpp"

struct Shot;
void setColor(int[3]);
void updatePaddle();
void expectTare(int);
void scaleConnected_task();
void setBrewingState(bool);
void calculateEndTime(Shot*);
float seconds_f();
float shotElapsed_s();
void updateGoal();
float stopWeight();
bool machineBrewing();
float readWeight();
void learnOffset();
#include SHOTSTOPPER_SKETCH

using Bytes = std::vector<uint8_t>;

Bytes unhex(const char* text) {
    Bytes bytes;
    for (size_t i = 0; i < std::strlen(text); i += 2) {
        bytes.push_back(static_cast<uint8_t>(std::stoul(std::string(text + i, 2), nullptr, 16)));
    }
    return bytes;
}

Bytes frame(uint8_t type, Bytes payload) {
    Bytes bytes = {0xef, 0xdd, 0x0c, static_cast<uint8_t>(payload.size() + 2), type};
    bytes.insert(bytes.end(), payload.begin(), payload.end());
    uint8_t a = 0, b = 0;
    for (size_t i = 3; i < bytes.size(); ++i) {
        if ((i - 3) % 2 == 0) a += bytes[i];
        else b += bytes[i];
    }
    bytes.push_back(a);
    bytes.push_back(b);
    return bytes;
}

Bytes weight(uint16_t tenths, size_t extra = 0) {
    Bytes payload = {static_cast<uint8_t>(tenths), static_cast<uint8_t>(tenths >> 8),
                     0, 0, 1, 0};
    payload.resize(payload.size() + extra, 0);
    return frame(5, payload);
}

scale_type acaiaType = NEW; // OLD and NEW Acaia scales must behave the same: run everything for both

void reset() {
    mock::now = 10000;
    mock::serialDelay = 0;
    mock::events.clear();
    mock::writes.clear();
    mock::writeSuccess = true;
    mock::scaleVisible = false;
    mock::linked = true;
    mock::subscribeSuccess = true;
    Serial.output.clear();
    BLE = BLEMock{};
    std::fill(std::begin(mock::inputs), std::end(mock::inputs), HIGH);
    std::fill(std::begin(mock::outputs), std::end(mock::outputs), LOW);
    mock::inputs[in] = LOW;
    scale._type = acaiaType;
    scale._signFlipped = false;
    scale._poweredOff = false;
    scale._connected = true;
    scale._lastHeartBeat = millis();
    scale._lastPacket = 0;
    scale._connectedAt = millis();
    scale._hasWeight = false;
    scale._lastWrite = 0;
    scale._lastHandshake = millis();
    scale._requestNext = false;
    scale._scanning = false;
    scale._ackSeen = false;
    scale._tareDone = false;
    scale._currentWeight = 0;
    scale._rxLen = 0;
    keep(scale._read, BLECharacteristic{});
    keep(scale._write, BLECharacteristic{});
    scale._instance = &scale;
    scale._read.setEventHandler(BLEUpdated, AcaiaArduinoBLE::onNotification);
    shot = Shot{};
    shot.brewing = true;
    goalWeight = 36;
    weightOffset = 1.5;
    currentWeight = 0;
    buttonPressed = true;
    buttonLatched = false;
    waitingForPaddleRelease = false;
    newButtonState = 1;
    std::fill(std::begin(buttonArr), std::end(buttonArr), 1);
    lastButtonRead_ms = millis();
    paddleOn_ms = millis();
    tareRetries = 0;
    tareSuspect = false;
    shotLearnable = false;
    stopTimerResendPending = false;
    lastWeight_ms = 0;
    hasWeight = false;
    warnedStaleWeight = false;
    hasFinalWeight = false;
    tareLoss = lastRaw = lastRate = takeoverWeight = 0;
    startZeroSeen = watchingTare = false;
}

void feed(const Bytes& bytes) { scale._read.notify(bytes); }
bool closeWeight(float expected) { return std::abs(scale.getWeight() - expected) < 0.001f; }
size_t tares() {
    return std::count_if(mock::writes.begin(), mock::writes.end(), [](const mock::Write& w) {
        return w.bytes.size() > 2 && w.bytes[2] == 4;
    });
}
void releasePaddle() {
    mock::inputs[in] = HIGH;
    std::fill(std::begin(buttonArr), std::end(buttonArr), 0);
    newButtonState = 0;
}

size_t logCount(const std::string& message) {
    size_t count = 0;
    for (size_t pos = Serial.output.find(message); pos != std::string::npos;
         pos = Serial.output.find(message, pos + message.size())) {
        ++count;
    }
    return count;
}

void parserTests() {
    // Real Lunar protocol frames, without device identity or host metadata.
    const char* captures[] = {
        "efdd0707021901000b01210e",
        "efdd0c08050000000001000905",
        "efdd080932020101000101010e34",
        "efdd0c0b0b008005000000000100108c",
        "efdd0c0c05000000000100070000021407",
        "efdd0c0e0b00410b0001050000000001001b51",
    };
    Bytes packed;
    // Weights can follow command acknowledgements (0x0B) in the same event frame.
    const bool captureHasWeight[] = {false, true, false, true, true, true};
    size_t captureIndex = 0;
    for (auto hex : captures) {
        auto bytes = unhex(hex);
        bool isWeight = captureHasWeight[captureIndex++];
        for (size_t split = 1; split < bytes.size(); ++split) {
            reset();
            feed(Bytes(bytes.begin(), bytes.begin() + split));
            assert(!scale.newWeightAvailable());
            feed(Bytes(bytes.begin() + split, bytes.end()));
            assert(scale.newWeightAvailable() == isWeight);
            assert(closeWeight(0));
            assert(scale._rxLen == 0);
        }
        packed.insert(packed.end(), bytes.begin(), bytes.end());
    }
    reset();
    feed(packed);
    assert(scale.newWeightAvailable() && closeWeight(0));
    assert(scale._rxLen == 0);

    // Bundled sub-events: the weight is decoded wherever known sub-events place it.
    const Bytes w300 = {0x2c, 0x01, 0, 0, 1, 0};
    auto bundled = [&](uint8_t type, Bytes before, bool truncate = false) {
        before.push_back(0x05);
        before.insert(before.end(), w300.begin(), w300.end() - (truncate ? 2 : 0));
        return frame(type, before);
    };
    reset();
    feed(bundled(0x0B, {0x00, 0x80}));
    assert(scale.newWeightAvailable() && closeWeight(30));
    reset();
    feed(bundled(0x0B, {0x00, 0x41, 0x0B, 0x00, 0x01}));
    assert(scale.newWeightAvailable() && closeWeight(30));
    reset();
    feed(frame(0x05, {0x2c, 0x01, 0, 0, 1, 0, 0x07, 0, 0, 2}));
    assert(scale.newWeightAvailable() && closeWeight(30));
    // Unknown sub-event sizes and truncated weights are ignored, not guessed.
    reset();
    feed(bundled(0x09, {0x00}));
    assert(!scale.newWeightAvailable() && closeWeight(0));
    reset();
    feed(bundled(0x0B, {0x00, 0x80}, true));
    assert(!scale.newWeightAvailable() && closeWeight(0));

    reset();
    std::mt19937 rng(2021);
    const size_t extraBytes[] = {0, 4, 6};
    for (int n = 0; n < 2000; ++n) {
        auto bytes = weight(n % 2000, extraBytes[n % 3]);
        bool decoded = false;
        for (size_t i = 0; i < bytes.size();) {
            size_t count = std::min<size_t>(1 + rng() % 8, bytes.size() - i);
            feed(Bytes(bytes.begin() + i, bytes.begin() + i + count));
            decoded = scale.newWeightAvailable() || decoded;
            i += count;
        }
        assert(decoded && closeWeight((n % 2000) / 10.f));
    }
    for (int index : {3, 5, 11, 12}) {
        reset();
        auto damaged = weight(100);
        damaged[index] ^= 1;
        feed(damaged);
        assert(!scale.newWeightAvailable());
        auto good = weight(123);
        feed(good);
        assert(scale.newWeightAvailable() && closeWeight(12.3f));
    }
    reset();
    feed({0xef, 0xdd, 0x0c, 0x23});
    for (int n = 1; n <= 4; ++n) {
        feed(weight(n * 100));
        assert(scale.newWeightAvailable() == (n >= 3));
        if (n >= 3) assert(closeWeight(n * 10.f));
    }
    for (const auto& prefix : {
        Bytes{0xef, 0xdd, 0x0c, 0}, Bytes{0xef, 0xdd, 0x0c, 255},
        Bytes{0xef, 0xdd, 4, 0, 0, 0}, Bytes{0xef, 0xdd, 0x0c, 1, 0xef, 0xdd}
    }) {
        reset();
        feed(prefix);
        feed(weight(123));
        assert(scale.newWeightAvailable() && closeWeight(12.3f));
    }
    reset();
    feed(frame(5, {123, 0, 0xef, 0xdd, 1, 2}));
    assert(scale.newWeightAvailable() && closeWeight(-12.3f));
    reset();
    for (auto byte : weight(123)) {
        feed({byte});
        scale.newWeightAvailable();
    }
    assert(closeWeight(12.3f) && scale._rxLen == 0);

    reset();
    Bytes overflow(200, 0);
    auto final = weight(321);
    overflow.insert(overflow.end(), final.begin(), final.end());
    feed(overflow);
    assert(scale._rxLen == RX_BUFFER_SIZE);
    assert(scale.newWeightAvailable() && closeWeight(32.1f));
    for (int i = 0; i < 30; ++i) feed(weight(i));
    assert(scale._rxLen <= RX_BUFFER_SIZE);
    assert(scale.newWeightAvailable() && closeWeight(2.9f));
    std::puts("parser framing, checksums, resync, capture fixtures and buffer bounds: PASS");
}

void watchdogTests() {
    reset();
    mock::now += MAX_PACKET_PERIOD_MS;
    BLE.pollStep = 0;
    assert(!scale.newWeightAvailable() && scale.isConnected());
    ++mock::now;
    assert(!scale.newWeightAvailable() && !scale.isConnected());
    assert(Serial.output.find("no weight since connect") != std::string::npos);

    reset();
    mock::now += MAX_PACKET_PERIOD_MS + 1;
    BLE.pending.push_back({scale._read, weight(123)});
    assert(scale.newWeightAvailable() && closeWeight(12.3f) && scale.isConnected());
    mock::now += MAX_PACKET_PERIOD_MS + 1;
    feed(weight(234));
    assert(scale.newWeightAvailable() && closeWeight(23.4f) && scale.isConnected());
    mock::now += MAX_PACKET_PERIOD_MS + 1;
    assert(!scale.newWeightAvailable() && !scale.isConnected());

    reset();
    BLE.pollStep = 0;
    scale._connectedAt = ULONG_MAX - 100;
    mock::now = 0;
    feed(weight(0));
    assert(scale.newWeightAvailable() && scale._hasWeight);
    mock::now = 1;
    assert(!scale.newWeightAvailable() && scale.isConnected());
    scale._lastPacket = ULONG_MAX - 100;
    assert(!scale.newWeightAvailable() && scale.isConnected());
    mock::now = MAX_PACKET_PERIOD_MS;
    assert(!scale.newWeightAvailable() && !scale.isConnected());

    // The paddle is still read once the clock has wrapped.
    reset();
    releasePaddle();
    lastButtonRead_ms = ULONG_MAX - BUTTON_READ_PERIOD_MS;
    mock::now = 10;
    mock::inputs[in] = LOW;
    updatePaddle();
    assert(newButtonState);

    for (scale_type type : {GENERIC, FELICITA}) {
        reset();
        scale._type = type;
        scale._read.setEventHandler(BLEUpdated, nullptr);
        mock::now += MAX_PACKET_PERIOD_MS * 2;
        assert(!scale.newWeightAvailable() && scale.isConnected());
        Bytes bytes;
        if (type == GENERIC) {
            bytes.resize(20);
            bytes[8] = 4;
            bytes[9] = 206;
        }
        if (type == FELICITA) {
            bytes.resize(18);
            const char* digits = "001230";
            std::copy(digits, digits + 6, bytes.begin() + 3);
        }
        feed(bytes);
        assert(scale.newWeightAvailable() && closeWeight(12.3f));
        mock::now += MAX_PACKET_PERIOD_MS + 1;
        assert(!scale.newWeightAvailable() && !scale.isConnected());
    }
    std::puts("initial/existing watchdogs, pending data, rollover and other scale types: PASS");
}

void readinessTests() {
    if (MOMENTARY || TIMER_ONLY) return;
    reset();
    setBrewingState(true);
    mock::now = 13100;
    scaleConnected_task();
    assert(!buttonLatched && mock::outputs[OUT] == LOW && tares() == 1);
    mock::now = 13200;
    scaleConnected_task();
    auto warning = Serial.output.find("no fresh scale data");
    assert(warning != std::string::npos);
    assert(Serial.output.find("no fresh scale data", warning + 1) == std::string::npos);
    releasePaddle();
    scaleConnected_task();
    assert(!shot.brewing && !buttonLatched);
    assert(tares() == 1);

    reset();
    setBrewingState(true);
    mock::now = 11800;
    feed(weight(0));
    scaleConnected_task();
    mock::now = 13100;
    scaleConnected_task();
    assert(!buttonLatched);
    mock::now = 14200;
    feed(weight(0));
    scaleConnected_task();
    assert(buttonLatched && mock::outputs[OUT] == HIGH && tares() == 2);

    // A short gap still satisfies the one-second freshness policy.
    reset();
    setBrewingState(true);
    mock::now = 12500;
    feed(weight(0));
    scaleConnected_task();
    mock::now = 13010;
    scaleConnected_task();
    assert(buttonLatched);

    for (unsigned long age : {static_cast<unsigned long>(WEIGHT_FRESH_MS), WEIGHT_FRESH_MS + 1UL}) {
        reset();
        setBrewingState(true);
        BLE.pollStep = 0;
        mock::now = 13100;
        scale._lastHeartBeat = scale._lastHandshake = millis(); // the clock is frozen: nothing else may be due
        hasWeight = true;
        lastWeight_ms = millis() - age;
        scaleConnected_task();
        assert(buttonLatched == (age == WEIGHT_FRESH_MS));
    }
    reset();
    setBrewingState(true);
    mock::now = 14200;
    releasePaddle();
    feed(weight(0));
    scaleConnected_task();
    assert(!shot.brewing && !buttonLatched && tares() == 1);
    reset();
    setBrewingState(true);
    mock::now = 61000;
    feed(weight(0));
    scaleConnected_task();
    assert(!shot.brewing && !buttonLatched && tares() == 1);
    std::puts("freshness boundaries, delayed takeover, warning and manual release: PASS");
}

void stopTests() {
    for (ENDTYPE reason : {WEIGHT, TIME, BUTTON, DISCONNECT}) {
        reset();
        shot.start_timestamp_s = 5;
        shot.end = reason;
        shot.brewing = false;
        buttonLatched = !MOMENTARY;
        mock::outputs[OUT] = MOMENTARY ? LOW : HIGH;
        scale._lastWrite = millis();
        scale._connected = reason != DISCONNECT;
        auto decision = millis();
        mock::serialDelay = 10;
        setBrewingState(false);
        if (!TIMER_ONLY && (!MOMENTARY || reason == WEIGHT || reason == TIME)) {
            assert(mock::events.front().kind == "gpio");
            assert(mock::events.front().time == decision);
            assert(mock::outputs[OUT] == LOW);
            assert(mock::events.front().value == (MOMENTARY ? HIGH : LOW));
        } else {
            assert(std::none_of(mock::events.begin(), mock::events.end(),
                                [](const mock::Event& e) { return e.kind == "gpio"; }));
        }
        if (reason == DISCONNECT) assert(mock::writes.empty());
    }
    if (!TIMER_ONLY) {
        reset();
        scale._type = GENERIC; // No first-weight watchdog; exercise the independent maximum.
        setBrewingState(true);
        mock::now = 61000;
        scaleConnected_task();
        assert(!shot.brewing && mock::outputs[OUT] == LOW);
    }
    if (!MOMENTARY && !TIMER_ONLY) {
        reset();
        shot.start_timestamp_s = 5;
        buttonLatched = true;
        mock::outputs[OUT] = HIGH;
        scale._connected = false;
        BLE.onScan = [] {
            assert(mock::outputs[OUT] == LOW);
            mock::now += 5000;
        };
        auto decision = millis();
        loop();
        assert(!shot.brewing && !hasWeight);
        assert(mock::events.front().kind == "gpio");
        assert(mock::events.front().time == decision);
        reset();
        shot.start_timestamp_s = 5;
        buttonLatched = true;
        mock::outputs[OUT] = HIGH;
        scale._hasWeight = true;
        scale._lastPacket = millis() - MAX_PACKET_PERIOD_MS - 1;
        BLE.onScan = [] { assert(mock::outputs[OUT] == LOW); };
        loop();
        assert(!shot.brewing && mock::outputs[OUT] == LOW);
        assert(mock::events[0].kind == "disconnect" && mock::events[1].kind == "gpio");
        assert(mock::events[0].time == mock::events[1].time);
    }
    std::puts("output ordering, disconnect handling and elapsed maximum: PASS");
}

void healthyShotTest() {
    if (MOMENTARY || TIMER_ONLY) return;
    reset();
    buttonPressed = false;
    shot.brewing = false;
    feed(weight(0));
    scaleConnected_task();
    assert(shot.brewing);
    auto start = static_cast<unsigned long>(shot.start_timestamp_s * 1000);
    for (int elapsed = 200; elapsed <= 30000 && shot.brewing; elapsed += 200) {
        mock::now = start + elapsed;
        if (buttonLatched && !REEDSWITCH) mock::inputs[in] = HIGH;
        auto packet = weight(std::max(0, elapsed - 3200) / 50, 4);
        feed(Bytes(packet.begin(), packet.begin() + 3));
        scaleConnected_task();
        feed(Bytes(packet.begin() + 3, packet.end()));
        scaleConnected_task();
    }
    assert(tares() == 2 && !shot.brewing && !buttonLatched);
    assert(mock::outputs[OUT] == LOW && shot.end_s > 19 && shot.end_s < 23);
    std::puts("healthy fragmented stream, paddle takeover and automatic weight stop: PASS");
}

void heldPaddleAfterTakeoverTest() {
    if (MOMENTARY || TIMER_ONLY) return;
    reset();
    buttonPressed = false;
    shot.brewing = false;
    feed(weight(0));
    scaleConnected_task();
    assert(shot.brewing);
    auto start = static_cast<unsigned long>(shot.start_timestamp_s * 1000);
    bool latched = false;
    for (int elapsed = 200; elapsed <= 30000 && shot.brewing; elapsed += 200) {
        mock::now = start + elapsed;
        feed(weight(std::max(0, elapsed - 3200) / 50));
        scaleConnected_task();
        latched = latched || buttonLatched;
    }
    assert(latched && logCount("ShotEnded by weight") == 1);
    assert(!shot.brewing && mock::outputs[OUT] == LOW);

    // Paddle still held after the weight stop: no restart, retare or relatch.
    auto endedAt = millis();
    for (unsigned long t = endedAt; t < endedAt + 60000; t += 100) {
        mock::now = t;
        feed(weight(700));
        scaleConnected_task();
    }
    assert(!shot.brewing && !buttonLatched && mock::outputs[OUT] == LOW);
    assert(logCount("shot started") == 1 && tares() == 2);
    assert(logCount("waiting for paddle release before next shot") == 1);

    mock::inputs[in] = HIGH;
    for (int i = 0; i < BUTTON_STATE_ARRAY_LENGTH * 3; ++i) {
        mock::now += BUTTON_READ_PERIOD_MS + 1;
        scaleConnected_task();
    }
    mock::inputs[in] = LOW;
    mock::now += BUTTON_READ_PERIOD_MS + 1;
    scaleConnected_task();
    assert(shot.brewing && logCount("shot started") == 2);
    std::puts("held paddle after takeover does not restart until released: PASS");
}

// Cup weight stays on the scale because the shot-start tare did not take.
void ineffectiveInitialTareTests() {
    if (MOMENTARY || TIMER_ONLY) return;
    for (bool recovers : {true, false}) {
        reset();
        buttonPressed = false;
        shot.brewing = false;
        feed(weight(2729));
        scaleConnected_task();
        assert(shot.brewing);
        auto start = static_cast<unsigned long>(shot.start_timestamp_s * 1000);
        unsigned long latchedAt = 0;
        bool stoppedEarly = false;
        for (int elapsed = 100; elapsed <= 30000 && shot.brewing; elapsed += 100) {
            mock::now = start + elapsed;
            if (buttonLatched && !latchedAt) latchedAt = millis();
            if (buttonLatched && !REEDSWITCH && recovers) mock::inputs[in] = HIGH;
            // The takeover tare takes effect about 300 ms after it is sent.
            bool tared = recovers && latchedAt && millis() >= latchedAt + 300;
            uint16_t tenths = tared ? std::max(0, elapsed - 10000) / 50 : 2729;
            feed(weight(tenths));
            scaleConnected_task();
            if (!shot.brewing && elapsed < 10000) stoppedEarly = recovers;
        }
        assert(!stoppedEarly);
        assert(latchedAt && logCount("initial tare looks ineffective") == 1);
        assert(logCount("shot started") == 1 && tares() == 2);
        assert(!shot.brewing && mock::outputs[OUT] == LOW && !buttonLatched);
        if (recovers) {
            assert(logCount("tare confirmed") == 1);
            assert(logCount("ShotEnded by weight") == 1);
            assert(shot.end_s > 25 && shot.end_s < 29);
        } else {
            assert(logCount("ShotEnded by tare fault") == 1);
            assert(logCount("weight achieved") == 0);
            assert(shot.end_s * 1000 < latchedAt - start + TARE_CONFIRM_TIMEOUT_MS + 200);
            // Held paddle and late data: no restart and no learning from the bad reference.
            auto endedAt = millis();
            for (unsigned long t = endedAt; t < endedAt + 60000; t += 100) {
                mock::now = t;
                feed(weight(2729));
                scaleConnected_task();
            }
            assert(!shot.brewing && logCount("shot started") == 1);
            assert(logCount("I detected a final weight") == 0);
        }
    }
    std::puts("ineffective initial tare: takeover tare recovery and bounded fault: PASS");
}

size_t stopTimerWrites() {
    Bytes stop(STOP_TIMER, STOP_TIMER + sizeof(STOP_TIMER));
    return std::count_if(mock::writes.begin(), mock::writes.end(),
                         [&](const mock::Write& w) { return w.bytes == stop; });
}

// Starts a latching shot with the paddle pressed and returns its start time.
unsigned long pressToStart() {
    buttonPressed = false;
    shot.brewing = false;
    feed(weight(0));
    scaleConnected_task();
    assert(shot.brewing);
    return static_cast<unsigned long>(shot.start_timestamp_s * 1000);
}

void runFor(unsigned long until, uint16_t tenths) {
    while (millis() + 100 <= until) {
        mock::now += 100;
        feed(weight(tenths));
        loop();
    }
}

void heldPaddleDisconnectTest() {
    if (MOMENTARY || TIMER_ONLY) return;
    reset();
    auto start = pressToStart();
    runFor(start + 4000, 0);
    assert(buttonLatched && mock::outputs[OUT] == HIGH);

    // Scale lost after takeover with the paddle still on.
    scale._connected = false;
    loop();
    assert(!shot.brewing && mock::outputs[OUT] == LOW);
    assert(logCount("ShotEnded by disconnect") == 1);

    // Reconnecting while still held must not restart, retare or relatch.
    scale._connected = true;
    scale._connectedAt = millis();
    runFor(start + 20000, 0);
    assert(!shot.brewing && !buttonLatched && mock::outputs[OUT] == LOW);
    assert(logCount("shot started") == 1 && tares() == 2);

    mock::inputs[in] = HIGH;
    for (int i = 0; i < BUTTON_STATE_ARRAY_LENGTH * 3; ++i) {
        mock::now += BUTTON_READ_PERIOD_MS + 1;
        loop();
    }
    mock::inputs[in] = LOW;
    runFor(millis() + 200, 0);
    assert(shot.brewing && logCount("shot started") == 2);
    std::puts("held paddle through disconnect does not restart until released: PASS");
}

void learningOnlyAfterWeightStopTests() {
    if (MOMENTARY || TIMER_ONLY) return;
    // A purge stopped with the paddle, then a cup at the target: nothing to learn.
    reset();
    auto start = pressToStart();
    mock::now = start + 1200;
    releasePaddle();
    feed(weight(0));
    scaleConnected_task();
    assert(!shot.brewing && logCount("ShotEnded by button") == 1);
    runFor(start + 10000, 350);
    assert(weightOffset == 1.5f && logCount("I detected a final weight") == 0);

    // Takeover near the time limit with an untared cup: the time stop preempts the
    // tare fault, and must neither learn nor leave the suspect flag behind.
    reset();
    start = pressToStart();
    mock::now = start + 49200;
    feed(weight(370));
    scaleConnected_task();
    assert(buttonLatched && tareSuspect);
    runFor(start + 56000, 370);
    assert(logCount("ShotEnded by time") == 1 && logCount("tare fault") == 0);
    assert(!tareSuspect && weightOffset == 1.5f);
    assert(logCount("I detected a final weight") == 0);

    // A purge must not leave an end time that analyses the next shot mid-brew.
    reset();
    start = pressToStart();
    mock::now = start + 1200;
    releasePaddle();
    feed(weight(0));
    scaleConnected_task();
    mock::inputs[in] = LOW;
    auto second = millis();
    runFor(second + 1500, 0);
    assert(shot.brewing && logCount("shot started") == 2);
    runFor(second + 12000, 0);
    runFor(second + 12300, 370); // sudden on-target reading while brewing
    assert(logCount("I detected a final weight") == 0 && weightOffset == 1.5f);
    std::puts("offset learning only after weight stops: PASS");
}

void flatWeightPredictionTest() {
    if (TIMER_ONLY) return;
    // Exactly representable samples give a zero slope; no infinity may be produced.
    for (float w : {40.0f, 20.0f}) {
        reset();
        shot.datapoints = N;
        for (int i = 0; i < N; ++i) {
            shot.time_s[i] = 10 + i * 0.5f;
            shot.weight[i] = w;
        }
        calculateEndTime(&shot);
        assert(std::isfinite(shot.expected_end_s));
        if (w >= goalWeight - weightOffset) {
            assert(shot.expected_end_s <= shot.time_s[N - 1]);
        } else {
            assert(shot.expected_end_s == MAX_SHOT_DURATION_S);
        }
    }
    std::puts("zero-flow prediction stays finite: PASS");
}

void stopTimerResendTests() {
    if (MOMENTARY || TIMER_ONLY) return;
    reset();
    auto start = pressToStart();
    mock::now = start + 1000;
    releasePaddle();
    feed(weight(0));
    scaleConnected_task();
    assert(!shot.brewing && stopTimerWrites() == 1);
    runFor(start + 3500, 0);
    assert(stopTimerWrites() == 2);
    runFor(start + 8000, 0);
    assert(stopTimerWrites() == 2);

    if (!REEDSWITCH) {
        // A new shot inside the resend window cancels it: its timer keeps running.
        reset();
        start = pressToStart();
        mock::now = start + 1000;
        releasePaddle();
        feed(weight(0));
        scaleConnected_task();
        mock::inputs[in] = LOW;
        runFor(start + 1300, 0);
        assert(shot.brewing && logCount("shot started") == 2);
        runFor(start + 3500, 0);
        assert(shot.brewing && stopTimerWrites() == 1);
    }
    std::puts("timer stop resent once, and never into a new shot: PASS");
}

void heldPaddleCompletionTests() {
    if (MOMENTARY || TIMER_ONLY) return;
    Bytes felicita(18, 0);
    std::fill(felicita.begin() + 3, felicita.begin() + 9, '0');
    struct Profile { scale_type type; Bytes zeroWeight; Bytes tareCommand; };
    const Profile profiles[] = {
        {GENERIC, Bytes(20, 0), unhex("030a01000008")},
        {FELICITA, felicita, {0x54}},
    };
    for (const auto& profile : profiles) {
        for (ENDTYPE reason : {TIME, WEIGHT}) {
            reset();
            scale._type = profile.type;
            scale._read.setEventHandler(BLEUpdated, nullptr);
            auto tareCount = [&] {
                return std::count_if(mock::writes.begin(), mock::writes.end(),
                                    [&](const mock::Write& w) {
                                        return w.bytes == profile.tareCommand;
                                    });
            };
            setBrewingState(true);
            auto start = static_cast<unsigned long>(shot.start_timestamp_s * 1000);
            auto nextWeight = millis();
            auto runUntil = [&](unsigned long end, bool stream) {
                while (millis() < end) {
                    mock::now += 10;
                    if (stream && millis() >= nextWeight) {
                        feed(profile.zeroWeight);
                        nextWeight = millis() + 100;
                    }
                    loop();
                }
            };

            if (reason == TIME) {
                runUntil(start + 50500, false);
                assert(logCount("ShotEnded by time") == 1);
            } else {
                // Exercise the shared completion routine's unlatched WEIGHT path.
                mock::now = start + 4000;
                shot.brewing = false;
                shot.end = WEIGHT;
                setBrewingState(false);
                assert(logCount("ShotEnded by weight") == 1);
            }
            auto endedAt = millis();
            assert(!shot.brewing && !buttonLatched);
            assert(logCount("shot started") == 1 && tareCount() == 1);

            // Pass the reed forced-off window with the real switch still held.
            runUntil(endedAt + 2000, true);
            assert(!shot.brewing && !buttonLatched && mock::outputs[OUT] == LOW);
            assert(logCount("shot started") == 1 && tareCount() == 1);

            // Late data must not restart the shot or keep filling its fixed arrays.
            runUntil(endedAt + 120000, true);
            assert(!shot.brewing && shot.datapoints == 0);
            assert(logCount("shot started") == 1 && tareCount() == 1);
            assert(logCount("beep write successful") == 0);

            // A brief off pulse is not a debounced release.
            mock::inputs[in] = HIGH;
            runUntil(millis() + 50, true);
            mock::inputs[in] = LOW;
            runUntil(millis() + 400, true);
            assert(!shot.brewing && logCount("shot started") == 1);

            mock::inputs[in] = HIGH;
            runUntil(millis() + BUTTON_READ_PERIOD_MS * BUTTON_STATE_ARRAY_LENGTH * 3, true);
            assert(!shot.brewing && logCount("shot started") == 1);
            mock::inputs[in] = LOW;
            runUntil(millis() + 100, true);
            assert(shot.brewing && logCount("shot started") == 2 && tareCount() == 2);
            runUntil(millis() + 3300, true);
            assert(buttonLatched && mock::outputs[OUT] == HIGH);
            assert(logCount("beep write successful") == (scale._type == FELICITA ? 0 : 1)); // it knows no beep
            assert(tareCount() == 2);
        }
    }
    std::puts("held-paddle completion, genuine release and re-arming across legacy scales: PASS");
}

size_t eventCount(const std::string& kind) {
    return std::count_if(mock::events.begin(), mock::events.end(),
                         [&](const mock::Event& e) { return e.kind == kind; });
}

size_t commands(uint8_t type) {
    return std::count_if(mock::writes.begin(), mock::writes.end(),
                         [&](const mock::Write& w) { return w.bytes.size() > 2 && w.bytes[2] == type; });
}

void setPaddle(bool on, unsigned long duration) {
    mock::inputs[in] = on ? LOW : HIGH;
    auto until = millis() + duration;
    while (millis() < until) {
        ++mock::now;
        loop();
    }
}

// Paddle off, nothing brewing and the given connection state.
void idle(bool connected) {
    reset();
    releasePaddle();
    buttonPressed = false;
    shot.brewing = false;
    scale._connected = connected;
}

void connectionTests() {
    // One scan stays active across passes, so a scale is picked up as soon as it appears.
    idle(false);
    setPaddle(false, SCAN_RESTART_MS - 100);
    assert(eventCount("scan") == 1);
    mock::scaleVisible = true;
    loop();
    assert(scale.isConnected() && commands(0x0b) == 1 && commands(0x0c) == 1);
    auto subscribed = std::find_if(mock::events.begin(), mock::events.end(),
                                   [](const mock::Event& e) { return e.kind == "subscribe"; });
    assert(mock::writes[0].time - subscribed->time >= CMD_SPACING_MS);
    assert(mock::writes[1].time - mock::writes[0].time >= CMD_SPACING_MS);

    // A failure after connecting must drop the link, or the scale never advertises again.
    for (bool subscribeSuccess : {false, true}) {
        idle(false);
        mock::scaleVisible = true;
        mock::subscribeSuccess = subscribeSuccess;
        mock::writeSuccess = false;
        assert(!scale.init() && !scale.isConnected());
        assert(eventCount("disconnect") == 1);
    }

    if (!MOMENTARY && !TIMER_ONLY) {
        // A dead link releases the machine at once instead of after the weight timeout.
        reset();
        runFor(pressToStart() + 4000, 0);
        assert(buttonLatched && mock::outputs[OUT] == HIGH);
        mock::linked = false;
        loop();
        assert(!shot.brewing && mock::outputs[OUT] == LOW);
    }

    // ArduinoBLE frees the scale's characteristics when the link drops. A command sent before the
    // library notices must fail cleanly (AddressSanitizer reports any use of freed memory).
    idle(false);
    mock::scaleVisible = true;
    assert(scale.init() && scale.isConnected());
    mock::linked = false;
    BLE.poll();
    assert(!scale.heartbeat() && !scale.isConnected());
    std::puts("continuous scan, command settling, failed setup and link loss: PASS");
}

void handshakeTests() {
    // Connected but silent: identify and the notification request repeat, alternating.
    idle(true);
    setPaddle(false, 4000);
    assert(scale.isConnected() && commands(0x0b) >= 3 && commands(0x0c) >= 3);

    // Streaming weights end the repeats. A stall gets one identify, then one request, however the
    // earlier repeats ended: unsent commands on a dead link would fill ArduinoBLE's buffers.
    auto identifies = commands(0x0b), requests = commands(0x0c);
    scale._requestNext = true;
    runFor(millis() + 5000, 0);
    assert(commands(0x0b) == identifies && commands(0x0c) == requests);
    setPaddle(false, STREAM_STALL_MS + HANDSHAKE_RETRY_MS / 2);
    assert(commands(0x0b) == identifies + 1 && commands(0x0c) == requests);
    setPaddle(false, MAX_PACKET_PERIOD_MS - STREAM_STALL_MS - HANDSHAKE_RETRY_MS);
    assert(scale.isConnected());
    assert(commands(0x0b) == identifies + 1 && commands(0x0c) == requests + 1);
    mock::scaleVisible = false;
    setPaddle(false, MAX_PACKET_PERIOD_MS);
    assert(!scale.isConnected());
    std::puts("handshake repeated only while no weights arrive: PASS");
}

void startWhenReadyTests() {
    if (MOMENTARY) return;
    // A silent scale ignores commands, so the shot waits for the first weight.
    idle(true);
    setPaddle(true, 1000);
    assert(!shot.brewing && tares() == 0 && logCount("shot started") == 0);
    runFor(millis() + 200, 2500);
    assert(shot.brewing && tares() == 1);

    // By now coffee may be in the cup: no late start or tare until a new press.
    idle(true);
    setPaddle(true, LATE_START_LIMIT_MS + 500);
    runFor(millis() + 5000, 100);
    assert(!shot.brewing && tares() == 0);
    mock::inputs[in] = HIGH;
    runFor(millis() + 5000, 0);
    mock::inputs[in] = LOW;
    runFor(millis() + 200, 0);
    assert(shot.brewing && tares() == 1);

    if (!TIMER_ONLY) {
        // Flipping the paddle off and on while disconnected counts as a new press.
        reset();
        runFor(pressToStart() + 1000, 0);
        scale._connected = false;
        loop();
        assert(logCount("ShotEnded by disconnect") == 1);
        setPaddle(false, 1500);
        setPaddle(true, 500);
        assert(logCount("shot started") == 1);
        scale._connected = true;
        scale._connectedAt = scale._lastHandshake = millis();
        runFor(millis() + 200, 0);
        assert(shot.brewing && logCount("shot started") == 2);
    }
    std::puts("shots start only when the scale is ready, and not late: PASS");
}

void tareRetryTests() {
    if (MOMENTARY || TIMER_ONLY) return;
    const uint8_t timerStarted = 0x01, tareDone = 0x80;
    auto ack = [](uint8_t code) { return frame(0x0B, {0x00, code, 0x05, 0, 0, 0, 0, 1, 0}); };

    // Acknowledged tares are not repeated.
    reset();
    auto start = pressToStart();
    feed(ack(tareDone));
    runFor(start + 2900, 0);
    assert(tares() == 1);
    runFor(start + 3150, 0);
    assert(buttonLatched && tares() == 2);
    feed(ack(tareDone));
    runFor(start + 12000, 0);
    assert(tares() == 2);

    // One acknowledged as slowly as a real Lunar does is not repeated either.
    reset();
    start = pressToStart();
    feed(ack(timerStarted));
    runFor(start + 850, 0);
    feed(ack(tareDone));
    runFor(start + 2900, 0);
    assert(tares() == 1);

    // Ignored ones are, but only shortly after the start and the takeover.
    const size_t started = 1 + START_TARE_RETRIES, all = started + 1 + TAKEOVER_TARE_RETRIES;
    reset();
    start = pressToStart();
    feed(ack(timerStarted));
    runFor(start + 1500, 0);
    assert(tares() == started);
    runFor(start + 2900, 0);
    assert(tares() == started);
    runFor(start + 5000, 0);
    assert(buttonLatched && tares() == all);
    runFor(start + 12000, 0);
    assert(tares() == all);

    // With the cup still untared at takeover, the last resend still has time to be confirmed.
    reset();
    start = pressToStart();
    feed(ack(timerStarted));
    runFor(start + 5000, 2729);
    assert(shot.brewing && tareSuspect && tares() == all);
    runFor(start + 7000, 0);
    assert(shot.brewing && !tareSuspect && logCount("tare fault") == 0);

    // A scale that never acknowledges anything is left alone, even if it does so mid-shot.
    reset();
    start = pressToStart();
    runFor(start + 8000, 0);
    assert(buttonLatched && tares() == 2);
    feed(ack(timerStarted));
    runFor(start + 12000, 0);
    assert(tares() == 2);
    std::puts("unacknowledged tares resent within a bounded window: PASS");
}

// Messages recorded from a Lunar AL012, firmware 1.0.20.
void al012Tests() {
    // The header and the body arrive as separate notifications.
    reset();
    feed(unhex("efdd0c"));
    assert(!scale.newWeightAvailable());
    feed(unhex("0c0551020000010307000a016f0b"));
    assert(scale.newWeightAvailable() && closeWeight(-59.3f) && scale._rxLen == 0);

    // About once a minute the weight comes with the battery level.
    reset();
    feed(unhex("efdd0c"));
    feed(unhex("0e052a00000001010662070002004868"));
    assert(scale.newWeightAvailable() && closeWeight(4.2f) && scale._rxLen == 0);

    // Key presses, alone or with a weight.
    reset();
    feed(unhex("efdd0c03080a0d08"));
    assert(!scale.newWeightAvailable() && scale._rxLen == 0);
    feed(unhex("efdd0c0e080905ef0300000103070000020e15"));
    assert(scale.newWeightAvailable() && closeWeight(-100.7f) && scale._rxLen == 0);

    // Switching off is announced before the link drops, for each reason seen.
    for (auto packets : {std::vector<const char*>{"efdd0c", "0e080805390100000101070000025711efdd200e", "0e00"},
                         std::vector<const char*>{"efdd0c", "0308080b08efdd20030300"},
                         std::vector<const char*>{"efdd20", "0c0c00"}}) {
        reset();
        for (auto packet : packets) {
            assert(scale.isConnected());
            feed(unhex(packet));
            scale.newWeightAvailable();
        }
        assert(!scale.isConnected() && scale._rxLen == 0);
        mock::scaleVisible = true;
        assert(!scale.init("", true)); // it may still advertise for a moment
        assert(logCount("Connecting") == 0);
        mock::now += POWER_OFF_HOLD_MS;
        scale.init("", true);
        assert(logCount("Connecting") == 1);
    }
    reset();
    feed(unhex("efdd200e0f00")); // damaged notice
    feed(weight(123));
    assert(scale.newWeightAvailable() && scale.isConnected() && closeWeight(12.3f));

    // A steady negative reading loses its sign every other second.
    reset();
    auto read = [](const char* body) {
        mock::now += 240;
        feed(unhex("efdd0c"));
        feed(unhex(body));
        assert(scale.newWeightAvailable());
        return scale.getWeight();
    };
    for (int n = 0; n < 20; ++n) {
        const char* body = n / 4 % 2 ? "0c0551020000010007000a016f08" : "0c0551020000010207000a016f0a";
        assert(read(body) < -59);
    }
    // ...but a positive reading that stays is real.
    float last = 0;
    for (int n = 0; n < 20; ++n) last = read("0c0551020000010007000a016f08");
    assert(last > 59);
    std::puts("Lunar AL012 messages, power-off notice and sign flicker: PASS");
}

void suddenFlowTests() {
    if (MOMENTARY || TIMER_ONLY) return;
    auto prepare = [](std::vector<uint16_t> tenths) {
        reset();
        buttonLatched = true;
        mock::outputs[OUT] = HIGH;
        shot.start_timestamp_s = 1;
        for (auto w : tenths) {
            mock::now += 240;
            feed(weight(w));
            scaleConnected_task();
        }
    };
    // The flow restarts after a pause: the trend line has not caught up, the weight has.
    prepare({247, 247, 247, 247, 247, 247, 247, 247, 247, 247, 290, 315});
    assert(shot.brewing);
    mock::now += 240;
    feed(weight(345));
    scaleConnected_task();
    assert(!shot.brewing && mock::outputs[OUT] == LOW && logCount("ShotEnded by weight") == 1);
    // One jump is not trusted at once, two readings in a row are.
    prepare({100, 100, 700});
    assert(shot.brewing);
    mock::now += 240;
    feed(weight(700));
    scaleConnected_task();
    assert(!shot.brewing && logCount("ShotEnded by weight") == 1);
    prepare({100, 100, 700, 100, 100});
    assert(shot.brewing);
    std::puts("goal weight reached before the trend line notices: PASS");
}

void finalWeightWindowTests() {
    if (MOMENTARY || TIMER_ONLY) return;
    for (bool inTime : {true, false}) {
        reset();
        shot.end = WEIGHT;
        shot.brewing = false;
        shot.start_timestamp_s = 1;
        setBrewingState(false);
        releasePaddle();
        auto end = millis();
        mock::now = end + (inTime ? 3200 : 10200);
        feed(weight(365));
        scaleConnected_task();
        assert((weightOffset > 1.9f) == inTime);
        assert(logCount("I detected a final weight") == (inTime ? 1 : 0));
    }
    reset(); // An offset below zero would be stored as a huge one.
    shot.end = WEIGHT;
    shot.brewing = false;
    shot.start_timestamp_s = 1;
    goalWeight = 36;
    weightOffset = 0.5;
    setBrewingState(false);
    releasePaddle();
    mock::now += 3200;
    feed(weight(355));
    scaleConnected_task();
    feed(weight(355));
    scaleConnected_task();
    assert(weightOffset >= 0 && weightOffset < 0.1f);
    std::puts("final weight only looked for right after the shot: PASS");
}

// A shot that ended by weight at the stop weight; then these weights, one every 200 ms.
void afterShot(float offset, float endWeight, const std::vector<uint16_t>& tenths) {
    reset();
    weightOffset = offset;
    currentWeight = endWeight;
    shot.end = WEIGHT;
    shot.brewing = false;
    shot.start_timestamp_s = 1;
    setBrewingState(false);
    releasePaddle();
    mock::now += 3200;
    for (auto w : tenths) {
        mock::now += 200;
        feed(weight(w));
        scaleConnected_task();
    }
}

void learningTests() {
    if (MOMENTARY || TIMER_ONLY) return;
    auto near = [](float expected) { return std::abs(weightOffset - expected) < 0.05f; };
    afterShot(5, 31, std::vector<uint16_t>(10, 311)); // correction too big: it ends 5 g short
    assert(near(0.1f));
    std::vector<uint16_t> drip;                       // goes on dripping long after the stop
    for (int i = 0; i < 20; ++i) drip.push_back(400 + i);
    drip.insert(drip.end(), 10, 420);
    afterShot(1.5f, 34.5f, drip);
    assert(near(7.5f));
    afterShot(1.5f, 34.5f, {365, 365, 0, 0, 0, 0, 0, 0}); // cup lifted: the weight before that counts
    assert(near(2.0f));
    afterShot(1.5f, 34.5f, std::vector<uint16_t>(40, 0)); // cup lifted at once: nothing to learn
    assert(near(1.5f));
    weightOffset = 8; // learned with a big goal: a small shot must not end at its start
    goalWeight = 10;
    assert(stopWeight() == 5);
    std::puts("offset learned after a short shot and after much dripping: PASS");
}

void coffeeBeforeTakeoverTest() {
    if (MOMENTARY || TIMER_ONLY) return;
    reset();
    auto start = pressToStart();
    float cup = 0, erased = 0;
    for (int t = 200; t < 40000 && shot.brewing; t += 200) {
        if (buttonLatched && !erased) erased = cup; // the takeover beep is a tare
        cup = std::max(0, t - 1500) * 0.0015f;
        mock::now = start + t;
        feed(weight(static_cast<uint16_t>(std::lround((cup - erased) * 10))));
        scaleConnected_task();
    }
    assert(!shot.brewing && erased > 1.5f && logCount("ShotEnded by weight") == 1);
    assert(cup > 33.5f && cup < 36);
    // A light cup put on after the start is no coffee: the takeover tare must simply remove it.
    reset();
    start = pressToStart();
    float tare = 0;
    cup = 0;
    for (int t = 200; t < 40000 && shot.brewing; t += 200) {
        if (buttonLatched) tare = 20;
        cup = std::max(0, t - 5000) * 0.0015f;
        mock::now = start + t;
        feed(weight(static_cast<uint16_t>(std::lround((cup + (t >= 1500 ? 20 : 0) - tare) * 10))));
        scaleConnected_task();
    }
    assert(!shot.brewing && logCount("ShotEnded by weight") == 1);
    assert(cup > 33.5f && cup < 36);
    std::puts("coffee in the cup before the takeover tare is counted: PASS");
}

void machineStoppedByItselfTest() {
    if (!MOMENTARY || TIMER_ONLY) return;
    reset();
    shot.end = TIME;
    shot.brewing = false;
    setBrewingState(false);
    bool pulsed = std::any_of(mock::events.begin(), mock::events.end(),
                              [](const mock::Event& e) { return e.kind == "gpio" && e.value == HIGH; });
    assert(pulsed); // without a reed switch it cannot be known, so the pulse is sent
    std::puts("stop pulse of a button machine: PASS");
}

void longShotTest() {
    if (TIMER_ONLY) return;
    reset();
    shot.start_timestamp_s = 1;
    shot.datapoints = MAX_DATAPOINTS;
    for (int i = 0; i < MAX_DATAPOINTS; ++i) { shot.time_s[i] = i * 0.01f; shot.weight[i] = 1; }
    feed(weight(10));
    scaleConnected_task();
    assert(shot.datapoints <= MAX_DATAPOINTS);
    std::puts("more weights than the arrays hold: PASS");
}

void felicitaBeepTest() {
    reset();
    scale._type = FELICITA;
    assert(scale.beep() && mock::writes.empty());
    std::puts("no Acaia command to a Felicita: PASS");
}

void runAll() {
    parserTests();
    watchdogTests();
    readinessTests();
    stopTests();
    healthyShotTest();
    heldPaddleAfterTakeoverTest();
    ineffectiveInitialTareTests();
    heldPaddleDisconnectTest();
    learningOnlyAfterWeightStopTests();
    flatWeightPredictionTest();
    stopTimerResendTests();
    heldPaddleCompletionTests();
    connectionTests();
    handshakeTests();
    startWhenReadyTests();
    tareRetryTests();
    al012Tests();
    suddenFlowTests();
    finalWeightWindowTests();
    learningTests();
    coffeeBeforeTakeoverTest();
    machineStoppedByItselfTest();
    longShotTest();
    felicitaBeepTest();
}

int main() {
    std::setbuf(stdout, nullptr);
    for (scale_type type : {NEW, OLD}) {
        acaiaType = type;
        std::printf("-- %s protocol\n", type == OLD ? "OLD" : "NEW");
        runAll();
    }
}
