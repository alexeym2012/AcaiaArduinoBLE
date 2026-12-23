/*
  AcaiaArduinoBLE.h - Library for connecting to 
  an Acaia Scale using the ArduinoBLE library.
  Created by Tate Mazer, December 13, 2023.
  Released into the public domain.

  Pio Baettig: Adding Felicita Arc support 
  A-TWJ: Fixing Felicita Arc bug (issue #15)
  
  Known Bugs:
    * Only supports Grams
*/
#ifndef AcaiaArduinoBLE_h
#define AcaiaArduinoBLE_h

#define LIBRARY_VERSION        "3.3.0"
#define WRITE_CHAR_OLD_VERSION "2a80"
#define READ_CHAR_OLD_VERSION  "2a80"
#define WRITE_CHAR_NEW_VERSION "49535343-8841-43f4-a8d4-ecbe34729bb3"
#define READ_CHAR_NEW_VERSION  "49535343-1e4d-4bd9-ba61-23c647249616"
#define WRITE_CHAR_GENERIC     "ff12"
#define READ_CHAR_GENERIC      "ff11"
#define WRITE_CHAR_FELICITA    "ffe1"   // Felicita Arc: single ffe1 char (service ffe0) for both
#define READ_CHAR_FELICITA     "ffe1"   //   notify (weight) and write (commands)
#define HEARTBEAT_PERIOD_MS     2750
#define MAX_PACKET_PERIOD_MS    5000
#define CMD_SPACING_MS          100     // Protective minimum gap between Acaia commands.
#define HANDSHAKE_RETRY_MS      500     // Alternate identify / notification request this often until weights arrive
#define STREAM_STALL_MS         1000    // An Acaia scale silent for this long is no longer ready; repeat the handshake
#define SCAN_RESTART_MS         10000   // Restart a continuous scan this often to clear its duplicate filter
#define RX_BUFFER_SIZE          128     // Reassembly buffer for the Acaia notification stream
#define SIGN_FLICKER_MS         3000    // Longest an unchanged reading may flip its sign before it is believed
#define POWER_OFF_HOLD_MS       2000    // Do not reconnect to a scale that has just said it is switching off
#define MAX_FRAME_LENGTH        40      // Larger "EF DD" frames are treated as corrupt

#include "Arduino.h"
#include <ArduinoBLE.h>

enum scale_type{
    OLD,     // Lunar (pre-2021), Lunar USB-C AL008 / AL012
    NEW,     // Lunar (2021), Pyxis
    GENERIC, // BooKoo Themis, Decent, etc (ff11/ff12, binary protocol)
    FELICITA // Felicita Arc (ffe1, single-byte ASCII protocol)
};

class AcaiaArduinoBLE{
    public:
        AcaiaArduinoBLE(bool debug);
        bool init(String mac = "", bool keepScanning = false);
        bool tare();
        bool startTimer();
        bool stopTimer();
        bool resetTimer();
        bool tareStartTimer();
        bool beep();
        bool beepTares();
        bool heartbeat();
        float getWeight();
        bool heartbeatRequired();
        bool isConnected();
        bool isReady();
        bool newWeightAvailable();
        bool confirmsTare();
        bool tareDone();
    private:
        bool isScaleName(String);
        bool writeCommand(const byte* data, int length, bool withResponse = false);
        void repeatHandshake();

        // Stream reassembly for Acaia (OLD and NEW) scales
        bool isAcaia() const { return _type == OLD || _type == NEW; }
        static void onNotification(BLEDevice device, BLECharacteristic characteristic);
        void appendRx(const uint8_t* data, int length);
        bool parseRxBuffer();
        bool decodeEvents(const uint8_t* events, int length);
        bool decodeWeight(const uint8_t* payload);
        static AcaiaArduinoBLE* _instance;

        //debug functions
        void exploreService(BLEService service);
        void exploreCharacteristic(BLECharacteristic characteristic);
        void exploreDescriptor(BLEDescriptor descriptor);
        void printData(const unsigned char data[], int length);

        float               _currentWeight;
        BLEDevice           _peripheral;
        BLECharacteristic   _write;
        BLECharacteristic   _read;
        long                _lastHeartBeat;
        bool                _connected;
        scale_type          _type;
        bool                _debug; 
        long                _packetPeriod;
        unsigned long       _lastPacket;
        unsigned long       _connectedAt;
        bool                _hasWeight;
        unsigned long       _lastWrite;
        unsigned long       _lastHandshake;
        bool                _requestNext;
        bool                _scanning;
        unsigned long       _scanStarted;
        bool                _ackSeen;
        bool                _tareDone;
        unsigned long       _signFlip;
        bool                _signFlipped;
        bool                _poweredOff;
        unsigned long       _powerOffAt;
        uint8_t             _rxBuf[RX_BUFFER_SIZE];
        int                 _rxLen;
};

#endif
