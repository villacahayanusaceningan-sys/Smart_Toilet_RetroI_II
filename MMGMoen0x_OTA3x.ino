//===============================DIKODE INI update 4/22/26=========================================
// operasi flush, clean, lid, wateroutput port select, homing ejector, selector sudah berjalan baik 
// Semua pemanas sensor air, sensor suhu udara , sensor suhu air belum diimplementasikan
// tombol foot button hanya untuk Lid
// Ring seat belum diaktifkan

#include <Arduino.h>
#include <OneButton.h>
#include <Adafruit_PCF8574.h>
#include <WiFi.h>
#include <AsyncTCP.h>
#include <ESPAsyncWebServer.h>
#include <ESPmDNS.h> // 1. Tambahkan library mDNS

#define ELEGANTOTA_USE_ASYNC_WEBSERVER 1
#include <ElegantOTA.h>

// ================= PIN =================
#define PIN_FLUSH_BTN   32
#define PIN_FRONT_BTN   25 
#define PIN_BACK_BTN    23 
#define PIN_LID_BTN     34 // diganti dulu dari asalnya gpio19
#define PIN_SEAT_SENSOR 33 // 5V -> wajib divider ke 3.3V!
#define PIN_LID_SENSOR  35 // analog
#define PIN_SeatRing    19  // analog // enggak dipakai dulu
#define PILOT_LED       15 //foot button LED
#define PIN_BUZZER      13 // buzzer driver
#define VALVE_BIDET     18
#define PIN_AIR_PUMP    2 // Airation pump
#define VALVE_BOTTOM    3 // di PCF8574
#define VALVE_TOP       2 // di PCF8574
#define PIN_A_in1       6 // SERVO LID di PCF8574
#define PIN_A_in2       7 // SERVO LID di PCF8574
#define PIN_B_in1       4 // SERVO RING di PCF8584 //enggak diaktifkan dulu
#define PIN_B_in2       5 // SERVO RING di PCF8574
#define PIN_LED2        0 // BOWL LED di PCF8574
#define PIN_BLOWER      1 // HEATER AIR di PCF8574

// ===========OTA=====
AsyncWebServer server(80); 

const char* ssid = "Toilet_HUB";
const char* password = "150378";
unsigned long ota_progress_millis = 0;

// Stepper nozzle ejector
const int E_motorPins[] = {26, 27, 14, 12};

// Stepper nozzle Selector
const int S_motorPins[] = {4, 16, 17, 5};

// ================= STATE =================
typedef enum {
  ST_IDLE,
  ST_SEATED,
  ST_CLEAN_FRONT,
  ST_CLEAN_BACK,
  ST_FLUSHING,
  ST_LID_OPENING,
  ST_LID_OPEN,
  ST_LID_CLOSING,
  ST_LID_CLOSED
} SystemState;

SystemState state = ST_IDLE;

// Flush substate
int flushStep = 0;
uint32_t flushTimer = 0;

// ============Next step delay timer =========

uint32_t delayToFlush= 0;
uint32_t delayToClean=0;
uint32_t delayToCloseLid=0;

// ===========Function delay =======

uint32_t BeeperDelay =0;

// ========= Water output select state =======
typedef enum {
  NOZ_DRAIN = 0,
  NOZ_FRONT,
  NOZ_BACK
} NozzlePos;

NozzlePos nozzleTarget = NOZ_DRAIN;

// posisi step
const int POS_DRAIN = 0;
const int POS_FRONT = -1850;
const int POS_BACK  = 1850;
// ==========makeABeep===================
bool makeABeep =  false;
// ===========PCF Init ======================
Adafruit_PCF8574 pcf;
// ================= BUTTON =================
OneButton btnFlush(PIN_FLUSH_BTN, true);
OneButton btnFront(PIN_FRONT_BTN, true);
OneButton btnBack(PIN_BACK_BTN, true);
OneButton btnLid(PIN_LID_BTN, true, false);
// ================= SENSOR =================
bool seatNow = false;
bool seatPrev = false;
bool lidOpen = false;
bool lidWasOpen = false;

// ================= EJECTOR STEPPER =================
const int stepLookup[] = {B1000,B1100,B0100,B0110,B0010,B0011,B0001,B1001};
int EjectorStepIndex = 0;
long EjectorPos = 0;
unsigned long EjectorLastStep = 0;
int EjectorStepInterval = 500;

bool movingForward = true;
bool home=false;

// ================= SELECTOR STEPPER =================
//const int stepLookup[] = {B1000,B1100,B0100,B0110,B0010,B0011,B0001,B1001};
int select_stepIndex = 0;
long select_pos = 0;
unsigned long select_lastStep = 0;
int select_stepInterval = 500;

//=======================seat and lid===============================================
uint32_t seatTimer = 0;
uint32_t lidTimer = 0;

//----------
bool systemReady = false;
// ===========OTA Rutines
void onOTAStart() {
  // Log when OTA has started
  Serial.println("OTA update started!");
  // <Add your own code here>
}

void onOTAProgress(size_t current, size_t final) {
  // Log every 1 second
  if (millis() - ota_progress_millis > 1000) {
    ota_progress_millis = millis();
    Serial.printf("OTA Progress Current: %u bytes, Final: %u bytes\n", current, final);
  }
}

void onOTAEnd(bool success) {
  // Log when OTA has finished
  if (success) {
    Serial.println("OTA update finished successfully!");
  } else {
    Serial.println("There was an error during OTA update!");
  }
  // <Add your own code here>
}

// ================= HELPER for Ejector motor stepper =================
void stepMotor(int dir) {
  if (micros() - EjectorLastStep >= EjectorStepInterval) {
    EjectorLastStep = micros();
    EjectorStepIndex = (EjectorStepIndex + dir + 8) % 8;
    for (int i=0;i<4;i++)
      digitalWrite(E_motorPins[i], bitRead(stepLookup[EjectorStepIndex], 3-i));
    EjectorPos += dir;
  }
}

void stopMotor() {
  for (int i=0;i<4;i++) digitalWrite(E_motorPins[i], LOW);
}

// ================= HELPER for Selector motor stepper =================
void select_stepMotor(int dir) {
  if (micros() - select_lastStep >= select_stepInterval) {
    select_lastStep = micros();
    select_stepIndex = (select_stepIndex + dir + 8) % 8;
    for (int i=0;i<4;i++)
      digitalWrite(S_motorPins[i], bitRead(stepLookup[select_stepIndex], 3-i));
    select_pos += dir;
  }
}

void select_stopMotor() {
  for (int i=0;i<4;i++) digitalWrite(S_motorPins[i], LOW);
}

// ===================Fungsi posisi stepper motor selector air =====
int getTargetStep(NozzlePos pos) {
  switch (pos) {
    case NOZ_DRAIN: return POS_DRAIN;
    case NOZ_FRONT: return POS_FRONT;
    case NOZ_BACK:  return POS_BACK;
  }
  return 0;
}

void runNozzleSelector() {
  int target = getTargetStep(nozzleTarget);

  if (abs(select_pos - target) < 5) {
    select_stopMotor();
    return;
  }

  if (select_pos < target) select_stepMotor(1);
  else select_stepMotor(-1);
}

//---------Homing Logic----
void homeEjector() {
  // 1. keluar dulu
  uint32_t t = millis();
  while (millis() - t < 2000) {
    stepMotor(1); // keluar
  }
  delay(500);
  // 2. masuk sampai mentok
  t = millis();
  while (millis() - t < 3000) {
    stepMotor(-1); // masuk
  }

  stopMotor();
  delay(250);
  // 3. set home
  EjectorPos = 0;
}

// Home Selector
void homeSelector() {
  // 1. paksa ke mentok BACK
  uint32_t t = millis();
  while (millis() - t < 3000) {
    select_stepMotor(1); // arah ke front
  }

  select_stopMotor();
  delay(500);
  // sekarang posisi = BACK

    // 2. maju ke DRAIN (tengah)
  for (int i = 0; i < POS_BACK; i++) {
    select_stepMotor(-1);
    delayMicroseconds(select_stepInterval);
  }

  select_stopMotor();

  // 3. set posisi sebagai 0 (DRAIN)
  select_pos = 0;
  delay(500);
}

// ================= SENSOR =================
void readSensors() {
  // Seat sensor: 0 = duduk, 1 = kosong
  int s = digitalRead(PIN_SEAT_SENSOR);
  seatNow = (s == LOW);

  // Lid sensor (analog)
  int raw = analogRead(PIN_LID_SENSOR);
  float v = raw * 3.3 / 4095.0;

  if (v > 2.0)
  {
   lidOpen = true;
//       Serial.print("opened");
  }
  if (v < 0.5){
  lidOpen = false;
//    Serial.print("closed");
  }
}
// ==============Read Lid voltage ==================
float readLidVoltage() {
  int raw = analogRead(PIN_LID_SENSOR);
  return raw * 3.3 / 4095.0;
}

//==================Update Lid status================

void updateLidStatus() {
    bool newState;

    float v = readLidVoltage();

    if (v > 2.0) newState = true;
    else if (v < 0.5) newState = false;
    else return; // ignore area abu-abu (anti noise)

    lidWasOpen = lidOpen;
    lidOpen = newState;
if (lidOpen) digitalWrite(2,HIGH);// dipakai untuk lampu //Pakai port ini sementara karena port akan dipindah ke pcf nantinya
    else  digitalWrite(2,LOW);// dipakai untuk lampu //Pakai port ini sementara karena port akan dipindah ke pcf nantinya
}
//==================Lid motor driver control================
void lidOpenMotor() {
  pcf.digitalWrite(PIN_A_in1, HIGH);
  pcf.digitalWrite(PIN_A_in2, LOW);
}

void lidCloseMotor() {
  pcf.digitalWrite(PIN_A_in1, LOW);
  pcf.digitalWrite(PIN_A_in2, HIGH);
}

void lidStopMotor() {
  pcf.digitalWrite(PIN_A_in1, LOW);
  pcf.digitalWrite(PIN_A_in2, LOW);
}
// ==============Non Blocking lid motor actuation ===

void runLid() {
if (millis() - lidTimer > 5000) {
  lidStopMotor();
 state = ST_IDLE;
  }

  float v = readLidVoltage();

  switch (state) {

    case ST_LID_OPENING:
      lidOpenMotor();

      if (v > 1.8) { // threshold open
        lidStopMotor();
        state = ST_LID_OPEN;
      }
      break;

    case ST_LID_CLOSING:
      lidCloseMotor();

      if (v < 1.0) { // threshold close
        lidStopMotor();
        state = ST_LID_CLOSED;
      }
      break;

    default:
      break;
  }
}
// ================= Trigger autoFlush =============
void handleLidAutoFlush() {
    static uint32_t lidCloseTimer = 0;
    static bool triggered = false;

    if (lidWasOpen && !lidOpen) {
        lidCloseTimer = millis();
        triggered = false;
    }

    if (!lidOpen && !triggered && millis() - lidCloseTimer > 800) {
        if (state != ST_FLUSHING) {
            startFlush();
            triggered = true;
        }
    }

    if (!lidWasOpen && lidOpen) {
        triggered = false;
    }
}
//===============Flush init=================
void startFlush() {
  Serial.print("Flushing started");
  pcf.digitalWrite(PIN_BLOWER, LOW);
  pcf.digitalWrite(PIN_LED2, LOW);  //  dipakai drive valve Bidet

//  stopMotor();
  nozzleTarget = NOZ_DRAIN; // balik ke default
  state = ST_SEATED;
  home = true;

//  stopClean(); // WAJIB
  state = ST_FLUSHING;
  flushStep = 0;
  flushTimer = millis();
}
// ================= BUTTON HANDLER =================
void onFlush() {
    Serial.print("onflush");
    Serial.print("flushing Started");
  if (state != ST_FLUSHING) {
    startFlush();
    flushStep = 0;
    flushTimer = millis();
    delayToFlush =0;
  }
    Beep();
}

void onFront() {
    Serial.print("onfront");

  if (state == ST_CLEAN_FRONT) {
    stopClean();
  } 
  else if (state == ST_SEATED && lidOpen) {
    state = ST_CLEAN_FRONT;
  }
    Serial.print(state);
    Beep();
}

void onBack() {
    Serial.print("onback");

    if (state == ST_CLEAN_BACK) {
    stopClean();
  } 
  else if (state == ST_SEATED && lidOpen) {
    state = ST_CLEAN_BACK;
  }
    Serial.print(state);
    Beep();
}
void onLid() {
    Serial.print("onlid");

  if (state == ST_LID_CLOSED || state == ST_IDLE) {
    state = ST_LID_OPENING;
    lidTimer = millis();
  } 
  else if (state == ST_LID_OPEN || state == ST_IDLE) {
    state = ST_LID_CLOSING;
    lidTimer = millis();
  }
    Serial.print(state);
    Beep();
}

// ================= FLUSH =================
void runFlush() {
  if (delayToFlush > 0) return; // delay for 5 sec to wait user to close lid or flush
  if (EjectorPos > 0) return; //wait for ejector to home  
  switch (flushStep) {
    case 0:
      pcf.digitalWrite(VALVE_BOTTOM, HIGH);
      if (millis() - flushTimer > 6000) {
        pcf.digitalWrite(VALVE_BOTTOM, LOW);
        flushStep = 1;
        flushTimer = millis();
      }
      break;

    case 1:
      pcf.digitalWrite(VALVE_TOP, HIGH);
      if (millis() - flushTimer > 6000) {
        pcf.digitalWrite(VALVE_TOP, LOW);
        flushStep = 2;
        flushTimer = millis();
      }
      break;

    case 2:
      pcf.digitalWrite(VALVE_BOTTOM, HIGH);
      if (millis() - flushTimer > 6000) {
        pcf.digitalWrite(VALVE_BOTTOM, LOW);
        if (seatNow) state = ST_SEATED;
        else state = ST_IDLE;
        Serial.print("flushing Stopped");
      }
      break;
  }
}

// ================= CLEAN =================
void runClean() {
//  digitalWrite(VALVE_BIDET, HIGH);
//digitalWrite(PIN_AIR_PUMP, HIGH);  // ini masih nganggur gpio2
  if (EjectorPos > 2425){
  pcf.digitalWrite(PIN_BLOWER, HIGH);  //dipakai drive air pump
  pcf.digitalWrite(PIN_LED2, HIGH);  //  dipakai drive valve Bidet
  }
  moveEjector();
}

void moveEjector()
{
  // gerak nozzle maju mundur
  if (movingForward) {
    if (EjectorPos < 2800) stepMotor(1);
    else movingForward = false;
  } else {
    if (EjectorPos > 2425) stepMotor(-1);
    else movingForward = true;
  }
}
void stopClean() {
//  digitalWrite(VALVE_BIDET, LOW);
//  digitalWrite(PIN_AIR_PUMP, LOW);
  pcf.digitalWrite(PIN_BLOWER, LOW);
  pcf.digitalWrite(PIN_LED2, LOW);  //  dipakai drive valve Bidet

//  stopMotor();
  nozzleTarget = NOZ_DRAIN; // balik ke default
  state = ST_SEATED;
  home = true;
  delayToFlush=3;
  startFlush();
}
// ================= AUTO LOGIC =================
void handleSeatLogic() {
  // duduk
  if (!seatPrev && seatNow) {
    state = ST_SEATED;
    pcf.digitalWrite(PIN_LED2, HIGH); // bidet valve
  //  digitalWrite(PIN_AIR_PUMP, HIGH); dipake lampu
    pcf.digitalWrite(PIN_BLOWER, HIGH);
    pcf.digitalWrite(VALVE_BOTTOM,HIGH);
    seatTimer = millis();
    nozzleTarget = NOZ_DRAIN;
  }

  // air 10 detik
  if (seatNow && millis() - seatTimer > 10000)   // 5 detik
  {
        if (state == ST_CLEAN_FRONT || state == ST_CLEAN_BACK)
          // do nothing
          {}
            else {
                    pcf.digitalWrite(PIN_LED2, LOW); //valve bidet
              //    digitalWrite(PIN_AIR_PUMP, LOW);
                    pcf.digitalWrite(PIN_BLOWER, LOW);  //air pump
                 }
//          }
  }


  if (seatNow && millis() - seatTimer > 3000) 
  {  // tutup valve top stlh 3 detik
    if (state == ST_FLUSHING)
    {}
    // do nothing
        else {
                pcf.digitalWrite(VALVE_BOTTOM,LOW);
             }
    //}
  }
  // berdiri → flush
  if (seatPrev && !seatNow) {
    if (state != ST_FLUSHING) {
      delayToFlush=10;
      startFlush();
      //state = ST_FLUSHING;
      //flushStep = 0;
      //flushTimer = millis();
    }
  }

  seatPrev = seatNow;
}
// ========== Heartbeat ===================
uint32_t lastHb = 0;
bool blink = false;
void heartbeat() {
  if (millis() - lastHb < 1000) return;
   
  if (blink){
   digitalWrite(PILOT_LED,HIGH);
  blink= false;
  }else {
    digitalWrite(PILOT_LED,LOW);
    blink= true;
  }
  lastHb = millis();
  
  // =====Waiting next steps decrement=======================
  if (delayToFlush > 0) delayToFlush --;
    
  
    }
// =================Buzzer =================
uint32_t Tone;
void Beep()
{
tone(PIN_BUZZER, 2000, 100); // 1 kHz tone
  makeABeep=true;
  Tone = millis();
  BeeperDelay=millis();
  Serial.print(makeABeep);
}
//============================
bool isSystemBusy() {
  return (state == ST_FLUSHING ||
          state == ST_CLEAN_FRONT ||
          state == ST_CLEAN_BACK ||
          state == ST_LID_OPENING ||
          state == ST_LID_CLOSING);
}
// =======OTA SETUP====================
void OTASETUP()
{
    Serial.begin(115200);
  WiFi.mode(WIFI_STA);
  WiFi.begin(ssid, password);
  Serial.println("");

  // Wait for connection
  while (WiFi.status() != WL_CONNECTED) {
    delay(500);
    Serial.print(".");
  }
  Serial.println("");
  Serial.print("Connected to ");
  Serial.println(ssid);
  Serial.print("IP address: ");
  Serial.println(WiFi.localIP());
/////////////////mDns/////////////
  if (!MDNS.begin("Sky-SmartToilet")) { 
    Serial.println("Error setting up MDNS responder!");
  } else {
    Serial.println("mDNS responder started");
  }

//////
  server.on("/", HTTP_GET, [](AsyncWebServerRequest *request) {
  String html = "<html><body>";
  html += "<h1>Smart Toilet Control</h1>";
  html += "<button onclick=\"fetch('/flush')\">FLUSH NOW</button>";
  html += "<br><br><a href='/update'>Go to OTA Update</a>";
  html += "</body></html>";
  request->send(200, "text/html", html);
});

// Endpoint untuk perintah Flush
server.on("/flush", HTTP_GET, [](AsyncWebServerRequest *request) {
  state = ST_FLUSHING; // Mengubah state ke flushing
  request->send(200, "text/plain", "Flushing Started");
});
  
/////  
//  server.on("/", HTTP_GET, [](AsyncWebServerRequest *request) {
//    request->send(200, "text/plain", "Hi! This is ElegantOTA AsyncDemo.");
//  });
//  ElegantOTA.setID("Smart-Toilet-0XMMG");
  ElegantOTA.begin(&server);    // Start ElegantOTA
  // ElegantOTA callbacks

// 3. (Opsional) Tambahkan service agar terdeteksi otomatis oleh aplikasi scanner
  MDNS.addService("http", "tcp", 80);
///////////////////

  ElegantOTA.onStart(onOTAStart);
  ElegantOTA.onProgress(onOTAProgress);
  ElegantOTA.onEnd(onOTAEnd);

  server.begin();
  Serial.println("HTTP server started");
}
// ================= SETUP =================
void setup() {
  OTASETUP();
  if (!pcf.begin(0x20, &Wire)) {
    Serial.println("PCF8574 tidak ditemukan!");
    while (1);
  }
  Serial.println("PCF8574 OK");

  pcf.pinMode(VALVE_BOTTOM, OUTPUT);
  pcf.pinMode(VALVE_TOP, OUTPUT);
  pinMode(VALVE_BIDET, OUTPUT);
  pinMode(PIN_AIR_PUMP, OUTPUT);
  pinMode(PILOT_LED, OUTPUT);
  pinMode(PIN_BUZZER, OUTPUT);
  digitalWrite(PIN_AIR_PUMP, LOW); // dipake lampu bowl
  pcf.pinMode(PIN_A_in1,OUTPUT); 
  pcf.pinMode(PIN_A_in2,OUTPUT);
  pcf.pinMode(PIN_B_in1,OUTPUT);
  pcf.pinMode(PIN_B_in2,OUTPUT);
  pcf.pinMode(PIN_LED2,OUTPUT); //
  pcf.pinMode(PIN_BLOWER, OUTPUT);
  pcf.digitalWrite(PIN_LED2,LOW); // for bidet
  pcf.digitalWrite(PIN_A_in1,LOW);
  pcf.digitalWrite(PIN_A_in2,LOW);
//  pcf.digitalWrite(PIN_B_in1,LOW);
//  pcf.digitalWrite(PIN_B_in2,LOW);
  pinMode(PIN_SEAT_SENSOR, INPUT);
  pinMode(PIN_LID_SENSOR, INPUT);
//  pinMode(PIN_SeatRing, INPUT);

  for (int i=0;i<4;i++) pinMode(E_motorPins[i], OUTPUT);
  for (int i=0;i<4;i++) pinMode(S_motorPins[i], OUTPUT);

  btnFlush.attachClick(onFlush);
  btnFront.attachClick(onFront);
  btnBack.attachClick(onBack);
  btnLid.attachClick(onLid);
// Start-up
digitalWrite(2,HIGH); // dipake lampu bowl
delay(500); // biar supply stabil

  homeSelector();
  homeEjector();

  state = ST_IDLE;

  systemReady = true;
digitalWrite(2,LOW);

}

// ================= LOOP =================
uint32_t otaLastHandle = 0;
void loop() 
{
    ElegantOTA.loop();
  otaLastHandle = millis();
  if (!systemReady) return;
//  if (state != ST_IDLE) return; // sementara disable semua
  
  // 1. Input
  btnFlush.tick();
  btnFront.tick();
  btnBack.tick();
  btnLid.tick();

  readSensors();
  updateLidStatus();

  // 2. Event logic
  handleSeatLogic();
  handleLidAutoFlush();

  // 3. Actuator logic
  runNozzleSelector();
  runLid();

  if (!lidOpen && (state == ST_CLEAN_FRONT || state == ST_CLEAN_BACK)) {
  stopClean();
  }

  switch (state) {

    case ST_FLUSHING:
      runFlush();
      break;

    case ST_CLEAN_FRONT:
      nozzleTarget = NOZ_FRONT;
      home= false;
      runClean();
      break;

    case ST_CLEAN_BACK:
      nozzleTarget = NOZ_BACK;
      home= false;
      runClean();
      break;

    default:
      break;
  }

  if (home)
  {
  if (EjectorPos > 0) stepMotor(-1);
  else stopMotor();  
  }
  heartbeat();
  delay(1);
}
