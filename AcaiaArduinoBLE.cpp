/*
  AcaiaArduinoBLE.cpp - Library for connecting to 
  an Acaia Scale using the ArduinoBLE library.
  Created by Tate Mazer, December 13, 2023.
  Released into the public domain.

  Adding Generic Scale Support, Pio Baettig
  Fixing Felicita Arc Bug, A-TWJ

*/
#include "Arduino.h"
#include "AcaiaArduinoBLE.h"
#include <ArduinoBLE.h>
#include <new>

byte IDENTIFY[20]                   = { 0xef, 0xdd, 0x0b, 0x30, 0x31, 0x32, 0x33, 0x34, 0x35, 0x36, 0x37, 0x38, 0x39, 0x30, 0x31, 0x32, 0x33, 0x34, 0x9a, 0x6d };
byte HEARTBEAT[7]                   = { 0xef, 0xdd, 0x00, 0x02, 0x00, 0x02, 0x00 };
byte NOTIFICATION_REQUEST[14]       = { 0xef, 0xdd, 0x0c, 0x09, 0x00, 0x01, 0x01, 0x02, 0x02, 0x05, 0x03, 0x04, 0x15, 0x06 };
byte START_TIMER[7]                 = { 0xef, 0xdd, 0x0d, 0x00, 0x00, 0x00, 0x00 };
byte STOP_TIMER[7]                  = { 0xef, 0xdd, 0x0d, 0x00, 0x02, 0x00, 0x02 };
byte RESET_TIMER[7]                 = { 0xef, 0xdd, 0x0d, 0x00, 0x01, 0x00, 0x01 };
byte TARE_ACAIA[6]                  = { 0xef, 0xdd, 0x04, 0x00, 0x00, 0x00 };
byte TARE_GENERIC[6]                = { 0x03, 0x0a, 0x01, 0x00, 0x00, 0x08 };
byte START_TIMER_GENERIC[6]         = { 0x03, 0x0a, 0x04, 0x00, 0x00, 0x0a };
byte STOP_TIMER_GENERIC[6]          = { 0x03, 0x0a, 0x05, 0x00, 0x00, 0x0d };
byte RESET_TIMER_GENERIC[6]         = { 0x03, 0x0a, 0x06, 0x00, 0x00, 0x0c };
byte TARE_START_TIMER_BOOKOO[6]     = { 0x03, 0x0a, 0x07, 0x00, 0x00, 0x00 };
byte BEEP_LEVEL_1_BOOKOO[6]         = { 0x03, 0x0a, 0x02, 0x00, 0x01, 0x0a };
byte TARE_FELICITA[1]               = { 0x54 }; // 'Tare'
byte START_TIMER_FELICITA[1]        = { 0x52 }; // 'Start_Timer'
byte STOP_TIMER_FELICITA[1]         = { 0x53 }; // 'Stop_Timer'
byte RESET_TIMER_FELICITA[1]        = { 0x43 }; // 'Reset_Timer'
byte WEIGHT_TIMER_MODE_FELICITA[1]  = { 0x32 }; // 'Weight+timer mode (known-good wake state)

// Second byte of an acknowledgement (0x0B): result type in the low 5 bits, result in the high 3
const byte ACK_TARE_DONE            = 0x80;

// Helper struct layout to enable BLEWriteWithoutResponse (0x04) in stock ArduinoBLE
struct RemoteCharAccess {
    void* vtable;
    String uuid;
    int refCount;
    uint16_t connectionHandle;
    uint16_t startHandle;
    uint8_t properties;
};
struct CharAccess {
    void* vtable;
    void* local;
    RemoteCharAccess* remote;
};

// BLECharacteristic has no assignment operator: "=" copies its pointer without taking a reference,
// so ArduinoBLE frees the characteristic when the link drops and the next command uses freed
// memory. Its copy constructor does take a reference.
static void keep(BLECharacteristic& kept, const BLECharacteristic& found){
    kept.~BLECharacteristic();
    new (&kept) BLECharacteristic(found);
}

/* Generic commands from
   https://github.com/graphefruit/Beanconqueror/blob/master/src/classes/devices/felicita/constants.ts
*/

AcaiaArduinoBLE* AcaiaArduinoBLE::_instance = nullptr;

AcaiaArduinoBLE::AcaiaArduinoBLE(bool debug){
    _debug = debug;
    _currentWeight = 0;
    _connected = false;
    _packetPeriod = 0;
    _lastHeartBeat = 0;
    _lastPacket = 0;
    _connectedAt = 0;
    _hasWeight = false;
    _lastWrite = 0;
    _lastHandshake = 0;
    _requestNext = false;
    _scanning = false;
    _scanStarted = 0;
    _ackSeen = false;
    _tareDone = false;
    _type = OLD;
    _signFlip = 0;
    _signFlipped = false;
    _poweredOff = false;
    _powerOffAt = 0;
    _rxLen = 0;
}

// By default this scans for 100 ms and stops. With keepScanning it returns immediately and leaves
// the scan running: call it on every loop pass while disconnected, so that a scale is found at its
// next advertisement instead of only when one happens to fall inside a short scan window.
bool AcaiaArduinoBLE::init(String mac, bool keepScanning){

    unsigned long start = millis();
    _lastPacket = 0;
    _hasWeight = false;

    if(_poweredOff){
        if(start - _powerOffAt < POWER_OFF_HOLD_MS){
            return false;
        }
        _poweredOff = false;
    }

    if(!_scanning || start - _scanStarted >= SCAN_RESTART_MS){
        Serial.print("AcaiaArduinoBLE Library v");
        Serial.print(LIBRARY_VERSION);
        Serial.println(" reinitializing...");

        if (mac == ""){
            BLE.scan();
        }else if (!BLE.scanForAddress(mac)){
            Serial.print("Failed to find ");
            Serial.println(mac);
            return false;
        }
        _scanning = true;
        _scanStarted = start;
    }
    
    do{
        BLEDevice peripheral = BLE.available();

        if(_debug && peripheral){
            // discovered a peripheral, print out address, local name, and advertised service
            Serial.print("Found ");
            Serial.print(peripheral.address());
            Serial.print(" '");
            Serial.print(peripheral.localName());
            Serial.print("' ");
            Serial.print(peripheral.advertisedServiceUuid());
            Serial.println();
        }

        if (peripheral && isScaleName(peripheral.localName())) {
            BLE.stopScan();
            _scanning = false;

            // A scale left connected stops advertising and could never be found again.
            auto fail = [&](const char* reason){
                Serial.println(reason);
                peripheral.disconnect();
                return false;
            };

            Serial.println("Connecting ...");
            if (peripheral.connect()) {
                Serial.println("Connected");
            } else {
                return fail("Failed to connect!");
            }

            Serial.println("Discovering attributes ...");
            if (peripheral.discoverAttributes()) {
                Serial.println("Attributes discovered");;
            } else {
                return fail("Attribute discovery failed!");
            }

            if(_debug){
                // read and print device name of peripheral
                Serial.println();
                Serial.print("Device name: ");
                Serial.println(peripheral.deviceName());
                Serial.print("Appearance: 0x");
                Serial.println(peripheral.appearance(), HEX);
                Serial.println();

                // loop the services of the peripheral and explore each
                for (int i = 0; i < peripheral.serviceCount(); i++) {
                    BLEService service = peripheral.service(i);
                    exploreService(service);
                }
            }

            // Determine type of scale
            if(peripheral.characteristic(READ_CHAR_OLD_VERSION).canSubscribe()){
                Serial.println("Old version Acaia Detected");
                _type   = OLD;
                keep(_write, peripheral.characteristic(WRITE_CHAR_OLD_VERSION));
                keep(_read,  peripheral.characteristic(READ_CHAR_OLD_VERSION));
            }else if(peripheral.characteristic(READ_CHAR_NEW_VERSION).canSubscribe()){
                Serial.println("New version Acaia Detected");
                _type   = NEW;
                keep(_write, peripheral.characteristic(WRITE_CHAR_NEW_VERSION));
                keep(_read,  peripheral.characteristic(READ_CHAR_NEW_VERSION));
            } else if(peripheral.characteristic(READ_CHAR_GENERIC).canSubscribe()){
                Serial.println("Generic Scale Detected");
                _type   = GENERIC;
                keep(_write, peripheral.characteristic(WRITE_CHAR_GENERIC));
                keep(_read,  peripheral.characteristic(READ_CHAR_GENERIC));
            } else if(peripheral.characteristic(READ_CHAR_FELICITA).canSubscribe()){
                Serial.println("Felicita Arc Detected");
                _type   = FELICITA;
                keep(_write, peripheral.characteristic(WRITE_CHAR_FELICITA));
                keep(_read,  peripheral.characteristic(READ_CHAR_FELICITA));
            }
            else{
                return fail("unable to determine scale type");
            }
            // Enable non-blocking writeCmd in stock ArduinoBLE by setting BLEWriteWithoutResponse flag (0x04)
            CharAccess* ca = (CharAccess*)(void*)&_write;
            if (ca && ca->remote) {
                ca->remote->properties |= 0x04;
            }

            // Acaia scales stream messages that can be split across (or packed into)
            // notifications, so capture every notification instead of only the latest one.
            _rxLen = 0;
            _signFlipped = false;
            _currentWeight = 0;
            if(isAcaia()){
                _instance = this;
                _read.setEventHandler(BLEUpdated, onNotification);
            }

            if(!_read.canSubscribe()){
                return fail("unable to subscribe to READ");
            }else if(!_read.subscribe()){
                return fail("subscription failed");
            }else {
                Serial.println("subscribed!");
            }
            _lastWrite = millis(); // identify is unreliable right after subscribing, so space it too
        
            if(_type == OLD || _type == NEW){
                if(writeCommand(IDENTIFY, sizeof(IDENTIFY), true)){
                    Serial.println("identify write successful");
                }else{
                    return fail("identify write failed");
                }
                if(writeCommand(NOTIFICATION_REQUEST, sizeof(NOTIFICATION_REQUEST), true)){
                    Serial.println("notification request write successful");
                }else{
                    return fail("notification request write failed");
                }
            }else if(_type == FELICITA){
                // Wake the Felicita into a deterministic, known-good mode
                // (weight + timer) instead of whatever IDENTIFY used to leave it in.
                if(_write.writeValue(WEIGHT_TIMER_MODE_FELICITA, sizeof(WEIGHT_TIMER_MODE_FELICITA))){
                    Serial.println("felicita weight+timer mode set");
                }else{
                    return fail("felicita mode set failed");
                }
            }
            _peripheral = peripheral;
            _connected = true;
            _connectedAt = millis();
            _lastHandshake = _connectedAt;
            _requestNext = false;
            _ackSeen = false;
            _packetPeriod = 0;
            return true;
        }
    }while(!keepScanning && millis() - start < 100);

    if(!keepScanning){
        Serial.println("failed to find scale");
        BLE.stopScan(); // Clean up and stop the BLE hardware scan before exiting!
        _scanning = false;
    }
    return false;    
}

// All command writes now use sizeof() so the byte count always matches the
// array. Felicita commands are single ASCII bytes; sending the right length
// (1) is essential -- the old code wrote 20/7 bytes from these 1-byte arrays,
// leaking adjacent memory to the scale as extra commands.
bool AcaiaArduinoBLE::tare(){
    bool ok;
    _tareDone = false;
    switch(_type){
        case GENERIC:  ok = writeCommand(TARE_GENERIC,  sizeof(TARE_GENERIC)); break;
        case FELICITA: ok = writeCommand(TARE_FELICITA, sizeof(TARE_FELICITA)); break;
        default:       ok = writeCommand(TARE_ACAIA,    sizeof(TARE_ACAIA)); break;
    }
    if(ok){
          Serial.println("tare write successful");
          return true;
    }else{
        _connected = false;
        Serial.println("tare write failed");
        return false;
    }
}

bool AcaiaArduinoBLE::startTimer(){
    bool ok;
    switch(_type){
        case GENERIC:  ok = writeCommand(START_TIMER_GENERIC,  sizeof(START_TIMER_GENERIC)); break;
        case FELICITA: ok = writeCommand(START_TIMER_FELICITA, sizeof(START_TIMER_FELICITA)); break;
        default:       ok = writeCommand(START_TIMER,          sizeof(START_TIMER)); break;
    }
    if(ok){
	    Serial.println("start timer write successful");
        return true;
    }else{
        _connected = false;
        Serial.println("start timer write failed");
        return false;
    }
}

bool AcaiaArduinoBLE::stopTimer(){
    bool ok;
    switch(_type){
        case GENERIC:  ok = writeCommand(STOP_TIMER_GENERIC,  sizeof(STOP_TIMER_GENERIC)); break;
        case FELICITA: ok = writeCommand(STOP_TIMER_FELICITA, sizeof(STOP_TIMER_FELICITA)); break;
        default:       ok = writeCommand(STOP_TIMER,          sizeof(STOP_TIMER)); break;
    }
    if(ok){
        Serial.println("stop timer write successful");
        return true;
    }else{
        _connected = false;
        Serial.println("stop timer write failed");
        return false;
    }
}

bool AcaiaArduinoBLE::resetTimer(){
    bool ok;
    switch(_type){
        case GENERIC:  ok = writeCommand(RESET_TIMER_GENERIC,  sizeof(RESET_TIMER_GENERIC)); break;
        case FELICITA: ok = writeCommand(RESET_TIMER_FELICITA, sizeof(RESET_TIMER_FELICITA)); break;
        default:       ok = writeCommand(RESET_TIMER,          sizeof(RESET_TIMER)); break;
    }
    if(ok){
        Serial.println("reset timer write successful");
        return true;
    }else{
        _connected = false;
        Serial.println("reset timer write failed");
        return false;
    }
}

bool AcaiaArduinoBLE::tareStartTimer(){
    if(writeCommand(TARE_START_TIMER_BOOKOO, sizeof(TARE_START_TIMER_BOOKOO))){
          Serial.println("tare and start timer write successful");
          return true;
    }else{
        _connected = false;
        Serial.println("tare and start timer write failed");
        return false;
    }
}

bool AcaiaArduinoBLE::beep(){

    if(_type == FELICITA){
        // No beep command is known, and every byte of an Acaia tare would be taken for a command of its own.
        return true;
    }
    _tareDone = false;
    // for acaia's, use the tare command to generate the beep
    if(writeCommand((_type == GENERIC ? BEEP_LEVEL_1_BOOKOO : TARE_ACAIA), 6)){
          Serial.println("beep write successful");
          return true;
    }else{
        _connected = false;
        Serial.println("beep level write failed");
        return false;
    }
}

bool AcaiaArduinoBLE::beepTares(){
    // beep() sends the Acaia tare command, which only tares Acaia scales.
    return isAcaia();
}

// A successful write only means the scale's Bluetooth module took the bytes. Some Lunar 2021 also
// acknowledge a tare once they have performed it, which is the evidence that they actually beeped.
// The Lunar AL012 (firmware 1.0.20) has not been seen to do so.
bool AcaiaArduinoBLE::confirmsTare(){
    return isAcaia() && _ackSeen;
}

bool AcaiaArduinoBLE::tareDone(){
    return _tareDone;
}

bool AcaiaArduinoBLE::heartbeat(){
    if(writeCommand(HEARTBEAT, sizeof(HEARTBEAT))){
        _lastHeartBeat = millis();
        return true;
    }else{
        _connected = false;
        return false;
    }
}
float AcaiaArduinoBLE::getWeight(){
    return _currentWeight;
}

bool AcaiaArduinoBLE::heartbeatRequired(){
    if(_type == OLD || _type == NEW){
        return (millis() - _lastHeartBeat) > HEARTBEAT_PERIOD_MS;
    }else{
        return 0;
    }
}
bool AcaiaArduinoBLE::isConnected(){
    return _connected;
}

// Whether the scale can be expected to act on commands. An Acaia scale accepts writes but ignores
// tare and timer commands until its handshake completes, which streaming weights confirm.
bool AcaiaArduinoBLE::isReady(){
    return _connected && (!isAcaia() || (_hasWeight && millis() - _lastPacket <= STREAM_STALL_MS));
}

bool AcaiaArduinoBLE::newWeightAvailable(){
    bool newWeightPacket = false;

    if(_connected && !_peripheral.connected()){
        Serial.println("connection lost");
        _connected = false;
        return false;
    }

    if(isAcaia()){
        BLE.poll(); // deliver any pending notifications to onNotification()
        newWeightPacket = parseRxBuffer();
        if(_poweredOff){
            // Announced about 1.5 s before the link is seen to drop.
            Serial.println("scale is switching off");
            _powerOffAt = millis();
            _connected = false;
            _peripheral.disconnect();
            return false;
        }
    }else if(_read.valueUpdated()){
        byte input[] = {0,0,0,0,0,0,0,0,0,0,0,0,0};
        int l = _read.valueLength();

        // Get packet
        if(13 >= l ||
          (20 == l && GENERIC == _type) ||  //20 byte packets for generic scales
          (18 == l && FELICITA == _type)    //18 byte packets for Felicita Arc
        ){
            _read.readValue(input, (l > 13) ? 13 : l); // readValue() seems to crash whenever l > weight packet (10, 13 or 18)

            if(_debug){
                Serial.print(l);
                Serial.print(": 0x");

                printData(input, (l > 13) ? 13 : l);
                Serial.println();
            }
        }

        if( GENERIC == _type && l == 20){
            //Grab weight bytes (3-8),
            // get sign byte (2)
            _currentWeight = (( input[7] << 16) | (input[8] << 8) | input[9]);
	        
	          if (input[6] == 45) { // Check if the value is negative
            _currentWeight = -_currentWeight;
                }
            _currentWeight = _currentWeight / 100;
            newWeightPacket = true;

        }else if( FELICITA == _type && l == 18){
            // Felicita Arc 18-byte ASCII packet (matches pyfelicita lib):
            //   byte 2     = sign ('-'/0x2D = negative)
            //   bytes 3..8 = six ASCII weight digits, value / 100 = grams
            _currentWeight = (input[2] == 0x2D ? -1 : 1)
                * ( (input[3] - 0x30) * 1000
                  + (input[4] - 0x30) * 100
                  + (input[5] - 0x30) * 10
                  + (input[6] - 0x30) * 1
                  + (input[7] - 0x30) * 0.1
                  + (input[8] - 0x30) * 0.01 );
            newWeightPacket = true;
        }
    }

    if(newWeightPacket){
        if(_hasWeight){
            _packetPeriod = millis() - _lastPacket;
        }
        _lastPacket = millis();
        _hasWeight = true;
        _requestNext = false; // a later stall starts again with identify
    }else if(_connected && (_hasWeight || isAcaia())
          && millis() - (_hasWeight ? _lastPacket : _connectedAt) > MAX_PACKET_PERIOD_MS){
        Serial.println(_hasWeight ? "timeout!" : "no weight since connect");
        _connected = false;
        BLE.disconnect();
    }else if(_connected && isAcaia() && !isReady() && millis() - _lastHandshake >= HANDSHAKE_RETRY_MS
          && (!_hasWeight || millis() - _lastPacket < STREAM_STALL_MS + 2 * HANDSHAKE_RETRY_MS)){
        repeatHandshake();
    }
    return newWeightPacket;
}

// The scale can miss either handshake message even though the write succeeds. It then stays
// connected but sends no weights and may ignore every command. Other Acaia clients repeat these
// messages; do so only while no weights arrive, one at a time to keep the caller responsive.
// A stream that stops gets one identify and one request: the link may be dead, and ArduinoBLE
// blocks once its few transmit buffers are full of unsent commands.
void AcaiaArduinoBLE::repeatHandshake(){
    if(_requestNext){
        writeCommand(NOTIFICATION_REQUEST, sizeof(NOTIFICATION_REQUEST));
    }else{
        Serial.println("no weights, repeating handshake");
        writeCommand(IDENTIFY, sizeof(IDENTIFY));
    }
    _requestNext = !_requestNext;
    _lastHandshake = millis();
}

// Space Acaia commands as a precaution against back-to-back command loss.
// This timing has not been established as the cause of intermittent missing beeps.
bool AcaiaArduinoBLE::writeCommand(const byte* data, int length, bool withResponse){
    if(isAcaia()){
        while(millis() - _lastWrite < CMD_SPACING_MS){
            BLE.poll(); // keep receiving notifications while waiting
        }
    }
    bool ok = _write.writeValue(data, length, withResponse);
    _lastWrite = millis();
    return ok;
}

void AcaiaArduinoBLE::onNotification(BLEDevice device, BLECharacteristic characteristic){
    if(_instance){
        _instance->appendRx(characteristic.value(), characteristic.valueLength());
    }
}

void AcaiaArduinoBLE::appendRx(const uint8_t* data, int length){
    if(!data || length <= 0){
        return;
    }
    if(_debug){
        Serial.print("rx ");
        Serial.print(length);
        Serial.print(": 0x");
        printData(data, length);
        Serial.println();
    }
    if(length >= RX_BUFFER_SIZE){
        data += length - RX_BUFFER_SIZE;
        length = RX_BUFFER_SIZE;
        _rxLen = 0;
    }else if(_rxLen + length > RX_BUFFER_SIZE){
        // Drop the oldest bytes to make room
        int drop = _rxLen + length - RX_BUFFER_SIZE;
        memmove(_rxBuf, _rxBuf + drop, _rxLen - drop);
        _rxLen -= drop;
    }
    memcpy(_rxBuf + _rxLen, data, length);
    _rxLen += length;
}

// The Lunar AL008 / AL012 (OLD) sends the header "EF DD <cmd>" and the rest of the message as two
// notifications, and packs others together; in sequence they form the same stream as below.
// The Lunar 2021 (NEW) uses a Microchip BM70 "transparent UART" BLE module, which
// forwards the scale's serial stream in arbitrarily sized notifications: one
// message may be split over several notifications, or several messages may
// share one. Reassemble the stream and extract every complete frame:
//   EF DD <cmd> <len> <len-1 bytes: type + payload> <ck1> <ck2>   (len + 5 bytes)
// Returns true if at least one weight message was decoded.
bool AcaiaArduinoBLE::parseRxBuffer(){
    bool newWeight = false;
    int i = 0;

    while(true){
        // Find the next header
        while(i + 1 < _rxLen && !(_rxBuf[i] == 0xEF && _rxBuf[i + 1] == 0xDD)){
            i++;
        }
        if(_rxLen - i < 4){
            break; // need header, cmd and len to know the frame size
        }
        // Power-off notice: EF DD 20 <reason> <ck1> <ck2>, the only message without a length byte
        if(_rxBuf[i + 2] == 0x20){
            if(_rxLen - i < 6){
                break;
            }
            if(_rxBuf[i + 4] == _rxBuf[i + 3] && _rxBuf[i + 5] == 0){
                _poweredOff = true;
                i += 6;
            }else{
                i += 2;
            }
            continue;
        }
        int len = _rxBuf[i + 3];
        int frameLength = len + 5;
        if(len < 1 || frameLength > MAX_FRAME_LENGTH){
            i += 2; // implausible frame, resync on the next header
            continue;
        }
        if(_rxLen - i < frameLength){
            break; // wait for the rest of the frame
        }

        uint8_t ck1 = 0, ck2 = 0;
        for(int k = 0; k < len; k++){
            if(k & 1){
                ck2 += _rxBuf[i + 3 + k];
            }else{
                ck1 += _rxBuf[i + 3 + k];
            }
        }
        if(ck1 != _rxBuf[i + 3 + len] || ck2 != _rxBuf[i + 4 + len]){
            if(_debug){
                Serial.println("invalid frame checksum");
            }
            i += 2; // a bad length may span valid frames; search again, don't consume it
            continue;
        }

        // Event message (0x0C): one or more sub-events after the length byte
        if(_rxBuf[i + 2] == 0x0C && decodeEvents(&_rxBuf[i + 4], len - 1)){
            newWeight = true;
        }
        i += frameLength;
    }

    if(i > 0){
        memmove(_rxBuf, _rxBuf + i, _rxLen - i);
        _rxLen -= i;
    }
    return newWeight;
}

// An event message can bundle sub-events, e.g. a weight (0x05) after one or more
// command acknowledgements (0x0B) or a key press (0x08), or before a battery level (0x06) or
// timer event (0x07). Walk the known
// sizes (type byte included) and stop at anything unknown or truncated.
bool AcaiaArduinoBLE::decodeEvents(const uint8_t* events, int length){
    bool newWeight = false;
    int k = 0;
    while(k < length){
        uint8_t type = events[k];
        int size = type == 0x05 ? 7 : type == 0x0B ? 3 : type == 0x07 ? 4
                 : type == 0x06 || type == 0x08 ? 2 : 0;
        if(size == 0 || k + size > length){
            break;
        }
        if(type == 0x05 && decodeWeight(&events[k + 1])){
            newWeight = true;
        }
        if(type == 0x0B){
            _ackSeen = true;
            if(events[k + 2] == ACK_TARE_DONE){
                _tareDone = true;
            }
        }
        k += size;
    }
    return newWeight;
}

// payload: weight bytes 0-1 (little endian), unit/decimals byte 4, sign byte 5
bool AcaiaArduinoBLE::decodeWeight(const uint8_t* payload){
    uint8_t unit = payload[4];
    if(unit < 1 || unit > 4){
        return false; // not a valid weight, likely a corrupt frame
    }
    float weight = (((payload[1] & 0xff) << 8) + (payload[0] & 0xff))
                    / pow(10, unit)
                    * ((payload[5] & 0x02) ? -1 : 1);
    // With the tared cup lifted off, a Lunar AL012 drops the sign of a steady negative reading
    // every other second (-59.3, 59.3, -59.3 ...). Keep it negative unless the reading persists.
    if(weight > 1 && _currentWeight < -1 && fabs(weight + _currentWeight) < 0.5){
        if(!_signFlipped){
            _signFlipped = true;
            _signFlip = millis();
        }
        if(millis() - _signFlip < SIGN_FLICKER_MS){
            weight = -weight;
        }
    }else{
        _signFlipped = false;
    }
    _currentWeight = weight;
    return true;
}

bool AcaiaArduinoBLE::isScaleName(String name){
    String nameShort = name.substring(0,5);

    return nameShort == "CINCO"
        || nameShort == "ACAIA"
        || nameShort == "PYXIS"
        || nameShort == "LUNAR"
        || nameShort == "PEARL"
        || nameShort == "PROCH"
        || nameShort == "BOOKO"
        || nameShort == "FELIC";
}

void AcaiaArduinoBLE::exploreService(BLEService service) {
  // print the UUID of the service
  Serial.print("Service ");
  Serial.println(service.uuid());

  // loop the characteristics of the service and explore each
  for (int i = 0; i < service.characteristicCount(); i++) {
    BLECharacteristic characteristic = service.characteristic(i);

    exploreCharacteristic(characteristic);
  }
}

void AcaiaArduinoBLE::exploreCharacteristic(BLECharacteristic characteristic) {
  // print the UUID and properties of the characteristic
  Serial.print("\tCharacteristic ");
  Serial.print(characteristic.uuid());
  Serial.print(", properties 0x");
  Serial.print(characteristic.properties(), HEX);

  // check if the characteristic is readable
  if (characteristic.canRead()) {
    // read the characteristic value
    characteristic.read();

    if (characteristic.valueLength() > 0) {
      // print out the value of the characteristic
      Serial.print(", value 0x");
      printData(characteristic.value(), characteristic.valueLength());
    }
  }
  Serial.println();

  // loop the descriptors of the characteristic and explore each
  for (int i = 0; i < characteristic.descriptorCount(); i++) {
    BLEDescriptor descriptor = characteristic.descriptor(i);

    exploreDescriptor(descriptor);
  }
}

void AcaiaArduinoBLE::exploreDescriptor(BLEDescriptor descriptor) {
  // print the UUID of the descriptor
  Serial.print("\t\tDescriptor ");
  Serial.print(descriptor.uuid());

  // read the descriptor value
  descriptor.read();

  // print out the value of the descriptor
  Serial.print(", value 0x");
  printData(descriptor.value(), descriptor.valueLength());

  Serial.println();
}

void AcaiaArduinoBLE::printData(const unsigned char data[], int length) {
  for (int i = 0; i < length; i++) {
    unsigned char b = data[i];

    if (b < 16) {
      Serial.print("0");
    }

    Serial.print(b, HEX);
  }
}
