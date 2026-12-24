/*
  shotStopper.ino - Example of using an acaia scale to brew by weight with an espresso machine

  Immediately Connects to a nearby acaia scale, 
  tare's the scale when the "in" gpio is triggered (active low),
  and then triggers the "out" gpio to stop the shot once ( goalWeight - weightOffset ) is achieved.

  Tested on a Acaia Pyxis, Arduino nano ESP32, and La Marzocco GS3. 

  Note that only the EEPROM library only supports ESP32-based controllers.

  To set the Weight over BLE, use a BLE app such as LightBlue to connect
  to the "shotStopper" BLE device and read/write to the weight characteristic,
  otherwise the weight is defaulted to 36g.

  Created by Tate Mazer, 2023.

  Released under the MIT license.

  https://github.com/tatemazer/AcaiaArduinoBLE

*/

#include <AcaiaArduinoBLE.h>
#include <EEPROM.h>

#define MAX_OFFSET 10               // In case an error in brewing occured
#define MIN_SHOT_DURATION_S 3       //Useful for flushing the group.
                                    // This ensure that the system will ignore
                                    // "shots" that last less than this duration
#define MAX_SHOT_DURATION_S 50      //Primarily useful for latching switches, since user
                                    // looses control of the paddle once the system
                                    // latches.
#define BUTTON_READ_PERIOD_MS 5
#define WEIGHT_FRESH_MS       1000  // Maximum weight age when taking over a latching paddle
#define LATE_START_LIMIT_MS   3000  // Longest a paddle may be on before a scale that was not ready can start the shot
#define TARE_ACK_TIMEOUT_MS   800   // Resend a tare not acknowledged after this long; a Lunar can take 0.5 s to act on one
#define START_TARE_RETRIES    1     //  ...once at the shot start, where a later beep could pass for the takeover beep
#define TAKEOVER_TARE_RETRIES 2     //  ...twice at takeover
#define TARE_CONFIRM_BAND_G   0.5   // A tare is confirmed by readings this close to 0 g
#define TARE_CONFIRM_SAMPLES  2     //  ...on this many fresh readings
#define TARE_CONFIRM_GAP_MS   100   //  ...at least this far apart
#define TARE_CONFIRM_TIMEOUT_MS 1500 // Stop the shot if the takeover tare is not confirmed in time
#define STOP_TIMER_RESEND_MS  1000  // Resend the idempotent timer stop once; scales occasionally ignore it
#define DRIP_DELAY_S          3     // Time after the shot ended to measure the final weight
#define FINAL_WEIGHT_WINDOW_S 7     //  ...and how much longer it may go on dripping
#define SETTLED_BAND_G        0.2   // The dripping is over when the weight rises less than this
#define SETTLED_MS            1000  //  ...in this time
#define MAX_UNDERSHOOT_G      3     // A shot that ended further below its stop weight says nothing about dripping
#define MAX_SETTLE_DROP_G     1.5   // A cup that got lighter by more than this was lifted, or a hand pressed on the scale
#define MAX_WEIGHT_STEP_G     5     // A bigger step between two readings may be a knock; wait for the next one
#define TARE_DROP_G           0.4   // A fall of the reading by this much after the takeover beep is its tare
#define TARE_WATCH_MS         2000  // Longest after the beep that its tare can take effect
#define MAX_FLOW_GPS          10    // Coffee does not flow faster than this; more is a hand on the scale
#define MAX_DATAPOINTS        1000

#define EEPROM_SIZE 2  // This is 1-Byte
#define WEIGHT_ADDR 0  // Use the first byte of EEPROM to store the goal weight
#define OFFSET_ADDR 1  

#define DEBUG false

#define N 10                        // Number of datapoints used to calculate trend line

//User defined***
#define MOMENTARY false       //Define brew switch style. 
                              // True for momentary switches such as GS3 AV, Silvia Pro
                              // false for latching switches such as Linea Mini/Micra
#define REEDSWITCH false      // Set to true if the brew state is being determined 
                              //  by a reed switch attached to the brew solenoid
#define AUTOTARE true         // Automatically tare when shot is started 
                              // Will tare also 3 seconds after a latching switch brew for non-bookoo scales
                              // (as defined by MOMENTARY)
#define CAN_TARE_START_TIMER false // If set, reset timer, start timer and tare are done in one command (supported by Bookoo scales only)
#define TIMER_ONLY false      // disables brew by weight functionality, and only automates the timer/tare
//***************

// Board Hardware 
#ifdef ARDUINO_ESP32S3_DEV
  #define LED_RED     46
  #define LED_BLUE    45
  #define LED_GREEN   47
  #define IN          21
  #define OUT         38
  #define REED_IN     18
#elif defined(ARDUINO_ESP32C3_DEV)
  #define LED_RED     21
  #define LED_BLUE    10
  #define LED_GREEN   20
  #define IN          8
  #define OUT         6
  #define REED_IN     7
#else //todo: find nano esp32 identifier
  //LED's are defined by framework
  #define IN          10
  #define OUT         11
  #define REED_IN     9
#endif 

#define BUTTON_STATE_ARRAY_LENGTH 31

typedef enum {BUTTON, WEIGHT, TIME, DISCONNECT, TARE_FAULT, UNDEF} ENDTYPE;

// RGB Colors {Red,Green,Blue}
int RED[3] = {255, 0, 0};
int GREEN[3] = {0, 255, 0};
int BLUE[3] = {0, 0, 255};
int MAGENTA[3] = {255, 0, 255};
int CYAN[3] = {0, 255, 255};
int YELLOW[3] = {255, 255, 0};
int WHITE[3] = {255, 255, 255};
int OFF[3] = {0,0,0};
int currentColor[3] = {0,0,0};

AcaiaArduinoBLE scale(DEBUG);
unsigned long lastWeight_ms = 0;
bool hasWeight = false;
bool warnedStaleWeight = false;
// Set at takeover when the shot-start tare looks ineffective (reading already at
// the stop threshold). Weight stopping pauses until the takeover tare is confirmed.
bool tareSuspect = false;
unsigned long tareRetry_ms = 0;
unsigned long lastTareConfirm_ms = 0;
int tareConfirmSamples = 0;
bool shotLearnable = false;
float finalWeight = 0;       // last plausible weight after the shot
float learnedWeight = 0;     //  ...and the one that the offset was learned from
bool hasFinalWeight = false;
unsigned long finalSince_ms = 0;
// The takeover beep of an Acaia is a tare. Coffee that was already in the cup is added to every later reading.
float tareLoss = 0;
bool startZeroSeen = false;  // the shot-start tare worked, so the reading at takeover is coffee and not the cup
bool watchingTare = false;
unsigned long tareWatch_ms = 0;
float takeoverWeight = 0;
float lastRaw = 0, lastRate = 0;
int tareRetries = 0;
unsigned long tareSent_ms = 0;
bool stopTimerResendPending = false;
unsigned long stopTimerSent_ms = 0;
float currentWeight = 0;
uint8_t goalWeight = 0;      // Goal Weight to be read from EEPROM
float weightOffset = 0;
float error = 0;
int buttonArr[BUTTON_STATE_ARRAY_LENGTH];            // last 4 readings of the button

// button 
int in = REEDSWITCH ? REED_IN : IN;
bool buttonPressed = false; //physical status of button
bool buttonLatched = false; //electrical status of button
bool waitingForPaddleRelease = false;
unsigned long lastButtonRead_ms = 0;
unsigned long paddleOn_ms = 0;
int newButtonState = 0;

struct Shot {
  float start_timestamp_s; // Relative to runtime
  float shotTimer;         // Reset when the final drip measurement is made
  float end_s;             // Number of seconds after the shot started
  float expected_end_s;    // Estimated duration of the shot
  float weight[MAX_DATAPOINTS]; // A scatter plot of the weight measurements, along with time_s[]
  float time_s[MAX_DATAPOINTS]; // Number of seconds after the shot starte
  int datapoints;          // Number of datapoitns in the scatter plot
  bool brewing;            // True when actively brewing, otherwise false
  ENDTYPE end;
  float stopWeight;        // The weight that this shot had to reach, when it ended
  float endWeight;         // The last weight before it ended
};

//Initialize shot
Shot shot = {0,0,0,0,{},{},0,false,ENDTYPE::UNDEF};

//BLE peripheral device
BLEService weightService("0x0FFE"); // create service
BLEByteCharacteristic weightCharacteristic("0xFF11",  BLEWrite | BLERead);

void setup() {
  setCpuFrequencyMhz(80);
  Serial.begin(9600);
  EEPROM.begin(EEPROM_SIZE);

  // Get stored setpoint and offset
  goalWeight = EEPROM.read(WEIGHT_ADDR);
  weightOffset = EEPROM.read(OFFSET_ADDR)/10.0;
  Serial.print("Goal Weight retrieved: ");
  Serial.println(goalWeight);
  Serial.print("offset retrieved: ");
  Serial.println(weightOffset);

  //If eeprom isn't initialized and has an 
  // unreasonable weight/offset, default to 36g/1.5g
  if( (goalWeight < 10) || (goalWeight > 200) ){
    goalWeight = 36;
    Serial.print("Goal Weight set to: ");
    Serial.println(goalWeight);
  }
  if(weightOffset > MAX_OFFSET){
    weightOffset = 1.5;
    Serial.print("Offset set to: ");
    Serial.println(weightOffset);
  }
  
  // initialize the GPIO hardware
  pinMode(in, INPUT_PULLUP);
  pinMode(OUT, OUTPUT);
  pinMode(LED_RED, OUTPUT);
  pinMode(LED_GREEN, OUTPUT);
  pinMode(LED_BLUE, OUTPUT);
  setColor(OFF);

  // initialize the BLE hardware
  BLE.begin();
  BLE.setLocalName("shotStopper");
  BLE.setAdvertisedService(weightService);
  weightService.addCharacteristic(weightCharacteristic);
  BLE.addService(weightService);
  weightCharacteristic.writeValue(goalWeight);
  BLE.advertise();
  Serial.println("Bluetooth® device active, waiting for connections...");
}

void loop() {

  if(scale.isConnected()){
    scaleConnected_task();
  }

  if(!scale.isConnected()){
    lastWeight_ms = 0;
    hasWeight = false;
    stopTimerResendPending = false;
    if(shot.brewing){
      shot.brewing = false;
      shot.end = ENDTYPE::DISCONNECT;
      setBrewingState(false);
    }

    // Keep following the paddle, so releasing it while disconnected re-arms the next shot.
    updatePaddle();

    // Also without a scale: the goal must survive if the machine is switched off before one connects
    updateGoal();

    // The machine is already released: connecting can block for a few seconds.
    setColor(RED);
    currentWeight = 0;
    if(scale.init("", true)){
      setColor(YELLOW);
    }
  }
}

// Check for setpoint updates from the phone
void updateGoal(){
  BLE.poll();
  if (weightCharacteristic.written()) {
    Serial.print("goal weight updated from ");
    Serial.print(goalWeight);
    Serial.print(" to ");
    goalWeight = weightCharacteristic.value();
    Serial.println(goalWeight);
    EEPROM.write(WEIGHT_ADDR, goalWeight); //1 byte, 0-255
    EEPROM.commit();
  }
}

// The weight at which the shot is stopped. An offset learned with a big goal must not end a small shot at once.
float stopWeight(){
  return goalWeight - min(weightOffset, goalWeight/2.0f);
}

// Only the reed switch knows whether water runs. The pulse that stops a brewing machine would start an idle one.
// A closed switch answers at once; an open one is watched for as long as the debouncing of the button takes.
bool machineBrewing(){
  if(!REEDSWITCH){
    return true;
  }
  for(int i=0; i<BUTTON_STATE_ARRAY_LENGTH; i++){
    if(!digitalRead(in)){
      return true;
    }
    delay(BUTTON_READ_PERIOD_MS);
  }
  return false;
}

// Reads the scale, and finds out how much coffee the tare of the takeover beep has erased.
float readWeight(){
  float raw = scale.getWeight();
  float dt = hasWeight ? (millis() - lastWeight_ms)/1000.0 : 0;

  if(shot.brewing && !buttonLatched){
    if(fabs(raw) <= TARE_CONFIRM_BAND_G){
      startZeroSeen = true;
    }else if(raw - lastRaw > 1 + MAX_FLOW_GPS*dt){
      startZeroSeen = false; // too fast for coffee: a cup was put on
    }
  }
  if(watchingTare){
    unsigned long sinceBeep = millis() - tareWatch_ms;
    bool coffeeOnly = lastRaw <= takeoverWeight + 1 + MAX_FLOW_GPS*sinceBeep/1000.0;
    if(sinceBeep > TARE_WATCH_MS || !shot.brewing){
      watchingTare = false;
    }else if(coffeeOnly && lastRaw - raw >= TARE_DROP_G && raw > -1){
      // The coffee went on flowing between the two readings
      float expected = lastRaw + constrain(lastRate, 0, MAX_FLOW_GPS)*dt;
      tareLoss += expected - raw;
      lastRate = 0;
      lastRaw = raw;
      Serial.print("(tare took ");
      Serial.print(tareLoss);
      Serial.print("g of coffee into account) ");
      return raw + tareLoss;
    }
  }
  lastRate = dt > 0 ? (raw - lastRaw)/dt : 0;
  lastRaw = raw;
  return raw + tareLoss;
}

// The Lunar only beeps when it performs a tare, so watch for its acknowledgement.
void expectTare(int retries){
  tareRetries = retries;
  tareSent_ms = millis();
}

void setBrewingState(bool brewing){
  if(brewing){
    Serial.println("shot started");
    // Count from the paddle, not from a scale that became ready later, so that the takeover tare
    // never comes later into the flow than usual.
    shot.start_timestamp_s = MOMENTARY || REEDSWITCH ? seconds_f() : paddleOn_ms/1000.0;
    shot.end_s = 0; // a previous shot's end time must not be analysed during this one
    shot.shotTimer = 0;
    shot.datapoints = 0;
    shot.expected_end_s = MAX_SHOT_DURATION_S; // don't reuse the previous shot's prediction
    warnedStaleWeight = false;
    tareSuspect = false;
    tareConfirmSamples = 0;
    shotLearnable = false;
    tareLoss = 0;
    startZeroSeen = false;
    watchingTare = false;
    stopTimerResendPending = false; // must not stop the new shot's timer
    if (CAN_TARE_START_TIMER && AUTOTARE) {
      scale.tareStartTimer();
    } else {
      scale.resetTimer();
      scale.startTimer();
      if(AUTOTARE){
        scale.tare();
        expectTare(START_TARE_RETRIES);
      }
    }
    Serial.println("Weight Timer End");
  }else{
    // Applies before and after takeover: a paddle still held after an automatic
    // stop or a scale disconnect must not be treated as a new press.
    bool waitForRelease = !TIMER_ONLY && !MOMENTARY
                      && (shot.end == ENDTYPE::TIME || shot.end == ENDTYPE::WEIGHT
                          || shot.end == ENDTYPE::TARE_FAULT
                          || shot.end == ENDTYPE::DISCONNECT);
    if(waitForRelease){
      waitingForPaddleRelease = true;
    }
    // The offset models overshoot after a weight stop; other endings say nothing about it.
    shotLearnable = (shot.end == ENDTYPE::WEIGHT);
    hasFinalWeight = false;
    shot.stopWeight = stopWeight(); // the goal may be changed before the final weight is known
    shot.endWeight = currentWeight;
    tareSuspect = false;
    shot.end_s = seconds_f() - shot.start_timestamp_s;
    if(!TIMER_ONLY
    && MOMENTARY
    && (ENDTYPE::WEIGHT == shot.end || ENDTYPE::TIME == shot.end)){
      if(machineBrewing()){
        digitalWrite(OUT,HIGH);Serial.println("wrote high");
        delay(300);
        digitalWrite(OUT,LOW);Serial.println("wrote low");
      }else{
        Serial.println("the machine has already stopped by itself");
      }
      buttonPressed = false;
    }else if(!TIMER_ONLY && !MOMENTARY){
      buttonLatched = false;
      buttonPressed = false;
      digitalWrite(OUT,LOW); Serial.println("wrote low");
      Serial.println("Button Unlatched and not pressed");
    }

    if(waitForRelease && newButtonState){
      Serial.println("waiting for paddle release before next shot");
    }
    Serial.print("ShotEnded by ");
    switch (shot.end) {
      case ENDTYPE::TIME:
        Serial.println("time");
        break;
      case ENDTYPE::WEIGHT:
        Serial.println("weight");
        break;
      case ENDTYPE::BUTTON:
        Serial.println("button");
        break;
      case ENDTYPE::DISCONNECT:
        Serial.println("disconnect");
        break;
      case ENDTYPE::TARE_FAULT:
        Serial.println("tare fault");
        break;
      case ENDTYPE::UNDEF:
        Serial.println("undef");
        break;
    }

    if(scale.isConnected()){
      scale.stopTimer();
      stopTimerResendPending = true;
      stopTimerSent_ms = millis();
    }
  } 

  // Reset
  shot.end = ENDTYPE::UNDEF;
}
void calculateEndTime(Shot* s){
  
  // Do not  predict end time if there aren't enough espresso measurements yet
  if( (s->datapoints < N) || (s->weight[s->datapoints-1] < 10) ){
    s->expected_end_s = MAX_SHOT_DURATION_S;
  }
  else{
    //Get line of best fit (y=mx+b) from the last 10 measurements 
    float sumXY = 0, sumX = 0, sumY = 0, sumSquaredX = 0, m = 0, b = 0, meanX = 0, meanY = 0;

    for(int i = s->datapoints - N; i < s->datapoints; i++){
      sumXY+=s->time_s[i]*s->weight[i];
      sumX+=s->time_s[i];
      sumY+=s->weight[i];
      sumSquaredX += ( s->time_s[i] * s->time_s[i] );
    }

    m = (N*sumXY-sumX*sumY) / (N*sumSquaredX-(sumX*sumX));
    meanX = sumX/N;
    meanY = sumY/N;
    b = meanY-m*meanX;

    //Calculate time at which goal weight will be reached (x = (y-b)/m)
    // if M is negative (which can happen during a blooming shot when the flow stops) assume max duration (issue #29)
    // With no flow, avoid dividing by zero: the goal is either already reached or not reachable.
    float threshold = stopWeight();
    if(m < 0){
      s->expected_end_s = MAX_SHOT_DURATION_S;
    }else if(m == 0){
      s->expected_end_s = (b >= threshold) ? s->time_s[s->datapoints-1] : MAX_SHOT_DURATION_S;
    }else{
      s->expected_end_s = (threshold - b)/m;
    }
  }
}

float seconds_f(){
  return millis()/1000.0;
}

// The trend line lags when the flow changes suddenly, so also stop on the weight itself.
bool goalReached(){
  if(shot.datapoints < 2){
    return false;
  }
  float threshold = stopWeight();
  float last = shot.weight[shot.datapoints-1];
  float previous = shot.weight[shot.datapoints-2];
  return last >= threshold && last - previous <= MAX_WEIGHT_STEP_G;
}

float shotElapsed_s(){
  return seconds_f() - shot.start_timestamp_s;
}

void setColor(int rgb[3]){
  analogWrite(LED_RED,   255-rgb[0] );
  analogWrite(LED_GREEN, 255-rgb[1] );
  analogWrite(LED_BLUE,  255-rgb[2] );
  currentColor[0] = rgb[0];
  currentColor[1] = rgb[1];
  currentColor[2] = rgb[2];
}

void updatePaddle(){
  // Read button every period
  if(millis() - lastButtonRead_ms > BUTTON_READ_PERIOD_MS){
    unsigned long previousRead_ms = lastButtonRead_ms;
    lastButtonRead_ms = millis();

    //push back for new entry
    for(int i = BUTTON_STATE_ARRAY_LENGTH - 2;i>=0;i--){
      buttonArr[i+1] = buttonArr[i];
    }
    buttonArr[0] = !digitalRead(in); //Active Low

    //only return 1 if contains 1
    // Also assume the button is off for a few milliseconds
    // after the shot is done, there can be residual noise
    // from the reed switch
    bool wasOn = newButtonState;
    newButtonState = 0;
    for(int i=0; i<BUTTON_STATE_ARRAY_LENGTH; i++){
      if(buttonArr[i]){
        newButtonState = 1;          
      }
      //Serial.print(buttonArr[i]);
    }
    //Serial.println();

    // Only real debounced input can re-arm; the reed ignore window is synthetic.
    if(!newButtonState){
      waitingForPaddleRelease = false;
    }

    //The reed switch measurements require a small amount of delay for accuracy.
    //  if the shot just stopped, assume that the reed switch should read "open" for the first 0.5s
    if(REEDSWITCH && !shot.brewing && seconds_f() < (shot.start_timestamp_s + shot.end_s + 1)){
      //Serial.println("force reedSwitch Off");
      newButtonState = 0;
    }
    if(newButtonState && !wasOn){
      paddleOn_ms = previousRead_ms; // connecting blocks: the paddle may have moved any time since
    }
  }
}

void scaleConnected_task(){
  updateGoal();

  // Send a heartbeat message to the scale periodically to maintain connection
  if(scale.heartbeatRequired()){
    scale.heartbeat();
  }

  // always call newWeightAvailable to actually receive the datapoint from the scale,
  // otherwise getWeight() will return stale data
  if(scale.newWeightAvailable()){
    currentWeight = readWeight();
    lastWeight_ms = millis();
    hasWeight = true;

    Serial.print(currentWeight);

    if(!shot.brewing){
      setColor(GREEN);
    }

    // update shot trajectory
    if(shot.brewing && !TIMER_ONLY && tareSuspect){
      // Untrusted reference: only look for the takeover tare taking effect.
      if(fabs(currentWeight) <= TARE_CONFIRM_BAND_G){
        if(tareConfirmSamples == 0 || millis() - lastTareConfirm_ms >= TARE_CONFIRM_GAP_MS){
          tareConfirmSamples++;
          lastTareConfirm_ms = millis();
        }
      }else{
        tareConfirmSamples = 0;
      }
      if(tareConfirmSamples >= TARE_CONFIRM_SAMPLES){
        tareSuspect = false;
        shot.datapoints = 0;
        shot.expected_end_s = MAX_SHOT_DURATION_S;
        Serial.print(" tare confirmed at ");
        Serial.print(shotElapsed_s());
        Serial.print("s, weight stop re-enabled");
      }
    }
    else if(shot.brewing && !TIMER_ONLY){
      if(shot.datapoints >= MAX_DATAPOINTS){
        // Only the newest ones are used. Keep these when a long shot fills the arrays.
        memmove(shot.time_s, shot.time_s + MAX_DATAPOINTS - N, N*sizeof(float));
        memmove(shot.weight, shot.weight + MAX_DATAPOINTS - N, N*sizeof(float));
        shot.datapoints = N;
      }
      shot.time_s[shot.datapoints] = seconds_f()-shot.start_timestamp_s;
      shot.weight[shot.datapoints] = currentWeight;
      shot.shotTimer = shot.time_s[shot.datapoints];
      shot.datapoints++;

      Serial.print(" ");
      Serial.print(shot.shotTimer);

      //get the likely end time of the shot
      calculateEndTime(&shot);
      Serial.print(" ");
      Serial.print(shot.expected_end_s);
    }
    Serial.println();
  }

  if(!scale.isConnected()){
    return; // loop() releases the machine before reconnecting
  }

  if(!shot.brewing && !scale.isReady()){
    setColor(YELLOW); // connected, but a shot cannot start yet
  }

  // Resend a tare the scale did not act on: it neither beeped nor zeroed the cup.
  if(tareRetries > 0){
    if(!shot.brewing || scale.tareDone()){
      tareRetries = 0;
    }else if(millis() - tareSent_ms >= TARE_ACK_TIMEOUT_MS){
      // Count down even if nothing is sent: a tare any later could erase coffee.
      tareRetries--;
      tareSent_ms = millis();
      if(scale.confirmsTare()){
        Serial.println("tare not acknowledged, resending");
        scale.tare();
        tareWatch_ms = millis();
        tareRetry_ms = millis(); // a suspect tare gets its full confirmation time again
        shot.datapoints = 0;
        shot.expected_end_s = MAX_SHOT_DURATION_S;
      }
    }
  }

  if(stopTimerResendPending && !shot.brewing
  && millis() - stopTimerSent_ms >= STOP_TIMER_RESEND_MS){
    stopTimerResendPending = false;
    scale.stopTimer();
  }

  updatePaddle();

  bool weightFresh = hasWeight && millis() - lastWeight_ms <= WEIGHT_FRESH_MS;
  if(!TIMER_ONLY && !MOMENTARY && shot.brewing && !buttonLatched
  && newButtonState && shotElapsed_s() > MIN_SHOT_DURATION_S
  && !weightFresh && !warnedStaleWeight){
    Serial.println("no fresh scale data, not taking over, paddle stays in control");
    warnedStaleWeight = true;
  }

  // SHOT INITIATION EVENTS --------------------------------

  // The scale was not ready when the paddle went on. A late start is fine while the cup is still
  // empty; after that its tares would erase coffee, so leave this shot to the paddle.
  if(!MOMENTARY && newButtonState && buttonPressed == false && !waitingForPaddleRelease
  && millis() - paddleOn_ms > LATE_START_LIMIT_MS){
    Serial.println("scale was not ready in time, paddle stays in control until released");
    waitingForPaddleRelease = true;
  }
  
  //button just pressed (and released)
  if(newButtonState && buttonPressed == false && !waitingForPaddleRelease
  && (MOMENTARY || scale.isReady())){
    Serial.println("ButtonPressed");
    buttonPressed = true;
    if(!MOMENTARY || REEDSWITCH){
      shot.brewing = true;
      setBrewingState(shot.brewing);
    }
  }
    
  // button held. Take over for the rest of the shot.
  // Keep elapsed timing independent of packets, but only take over with fresh data.
  else if(!TIMER_ONLY
  && !MOMENTARY 
  && shot.brewing 
  && !buttonLatched 
  && newButtonState
  && weightFresh
  && (shotElapsed_s() > MIN_SHOT_DURATION_S)
  && (shotElapsed_s() <= MAX_SHOT_DURATION_S)
  ){
    buttonLatched = true;
    Serial.println("Button Latched");
    digitalWrite(OUT,HIGH); Serial.println("wrote high");
    // Get the scale to beep to inform user.
    if(AUTOTARE){
      // A reading already at the stop threshold means the shot-start tare did not take.
      bool suspect = scale.beepTares() && currentWeight >= stopWeight();
      scale.beep();
      if(scale.beepTares()){
        expectTare(TAKEOVER_TARE_RETRIES);
        // The beep is an Acaia tare: earlier points and predictions use the old reference.
        shot.datapoints = 0;
        shot.expected_end_s = MAX_SHOT_DURATION_S;
        watchingTare = startZeroSeen && !suspect;
        tareWatch_ms = millis();
        takeoverWeight = currentWeight;
      }
      if(suspect){
        tareSuspect = true;
        tareRetry_ms = millis();
        tareConfirmSamples = 0;
        Serial.print("initial tare looks ineffective (");
        Serial.print(currentWeight);
        Serial.println("g at takeover), weight stop paused until the takeover tare is confirmed");
      }
    }
  }

  // SHOT COMPLETION EVENTS --------------------------------

  //button released
  else if(!buttonLatched 
  && !newButtonState 
  && buttonPressed == true 
  ){
    Serial.println("Button Released");
    buttonPressed = false;
    // Only a push button without a reed switch starts a shot here. A paddle or a reed switch that opens
    // can only end one, and after a lost connection there is none to end.
    if(shot.brewing || (MOMENTARY && !REEDSWITCH)){
      shot.brewing = !shot.brewing;
      if(!shot.brewing){
        shot.end = ENDTYPE::BUTTON;
      }
      setBrewingState(shot.brewing);
    }
  }
    
  //Max duration reached
  else if(!TIMER_ONLY 
  && shot.brewing 
  && shotElapsed_s() > MAX_SHOT_DURATION_S ){
    shot.brewing = false;
    Serial.println("Max brew duration reached");
    shot.end = ENDTYPE::TIME;
    setBrewingState(shot.brewing);
  }

  // Takeover tare never confirmed: the weight reference cannot be trusted.
  else if(shot.brewing
  && tareSuspect
  && millis() - tareRetry_ms > TARE_CONFIRM_TIMEOUT_MS){
    shot.brewing = false;
    Serial.print("tare not confirmed, stopping shot at ");
    Serial.print(currentWeight);
    Serial.println("g");
    shot.end = ENDTYPE::TARE_FAULT;
    setBrewingState(shot.brewing);
  }

  //Blink LED while brewing
  if(shot.brewing){
    setColor( (millis()/1000)%2 ? GREEN : BLUE );
  }

  //End shot
  if(!TIMER_ONLY 
  && shot.brewing 
  && (shot.shotTimer >= shot.expected_end_s || goalReached())
  && shot.shotTimer >  MIN_SHOT_DURATION_S
  ){
    Serial.println("weight achieved");
    shot.brewing = false;
    shot.end = ENDTYPE::WEIGHT;
    setBrewingState(shot.brewing); 
  }

  // SHOT ANALYSIS  --------------------------------

  // The final weight is the one that has stopped rising. If the cup is lifted after DRIP_DELAY_S, the last weight before that counts.
  if(!TIMER_ONLY && !shot.brewing && shotLearnable && hasWeight
  && seconds_f() > shot.start_timestamp_s + shot.end_s + DRIP_DELAY_S){
    // Neither lifted nor pressed: about as heavy as at the end of the shot, or heavier by what can drip
    bool plausible = currentWeight >= shot.endWeight - MAX_SETTLE_DROP_G
                  && currentWeight >= shot.stopWeight - MAX_UNDERSHOOT_G
                  && currentWeight <= shot.stopWeight + MAX_OFFSET;
    bool late = seconds_f() > shot.start_timestamp_s + shot.end_s + DRIP_DELAY_S + FINAL_WEIGHT_WINDOW_S;
    if(plausible && !late && (!hasFinalWeight || fabs(currentWeight - finalWeight) >= SETTLED_BAND_G)
    && (!hasFinalWeight || currentWeight - finalWeight <= MAX_WEIGHT_STEP_G)){
      finalWeight = currentWeight;
      finalSince_ms = millis();
      if(!hasFinalWeight){
        hasFinalWeight = true;
        learnOffset(); // at once, in case the machine is switched off; corrected below if the coffee goes on dripping
        learnedWeight = finalWeight;
      }
    }
    bool settled = hasFinalWeight && millis() - finalSince_ms >= SETTLED_MS;
    if(settled || late || (hasFinalWeight && !plausible)){
      shotLearnable = false;
      if(settled && plausible && fabs(currentWeight - finalWeight) < SETTLED_BAND_G){
        finalWeight = currentWeight;
      }
      if(!hasFinalWeight){
        Serial.println("No final weight. Offset unchanged.");
      }else if(fabs(finalWeight - learnedWeight) >= 0.05){
        learnOffset();
      }
    }
  }
}

// What dripped after the shot was stopped is what the next one is stopped earlier by.
void learnOffset(){
  Serial.print("I detected a final weight of ");
  Serial.print(finalWeight);
  Serial.print("g. The goal was ");
  Serial.print(goalWeight);
  Serial.print("g with a negative offset of ");
  Serial.print(weightOffset);
  Serial.print("g. Next time I'll create an offset of ");
  weightOffset = constrain(finalWeight - shot.stopWeight, 0, MAX_OFFSET); // stored as an unsigned byte
  Serial.println(weightOffset);

  EEPROM.write(OFFSET_ADDR, lround(weightOffset*10)); //1 byte, 0-255
  EEPROM.commit();
}
