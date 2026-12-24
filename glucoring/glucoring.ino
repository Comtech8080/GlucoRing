#include <Arduino.h>
#include <Arduino_GFX_Library.h>
#include <BLEDevice.h>
#include <BLEAdvertising.h>
#include <BLEUtils.h>
#include <BLEScan.h>
#include <BLEAdvertisedDevice.h>
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>
#include <freertos/queue.h>
#include <Preferences.h>
#include <esp_arduino_version.h>
#include "RingProtocol.h"
#include "FreeSansBold24pt7b.h"

// ==================================================
// GLUCORING - GLUCOSE DISPLAY (BLE + GC9A01 240x240)
// ==================================================

// DISPLAY PINS
Arduino_DataBus *bus = new Arduino_ESP32SPI(2, 5, 18, 23, -1);
Arduino_GFX *gfx = new Arduino_GC9A01(bus, 4, 0, true);

// GlucoTrail broadcast service UUID
const char *GLUCOTRAIL_SERVICE_UUID = "4fafc201-1fb5-459e-8fcc-c5c9c331914b";
BLEUUID glucoUuid(GLUCOTRAIL_SERVICE_UUID);

// Restart the scan periodically to release memory the BLE stack leaks per
// advertisement (otherwise the free heap steadily shrinks until a reset).
#define SCAN_PERIOD_SECONDS 60

// Latest reading (glucose kept in mg/dL internally)
volatile int latestGlucose = 0;
volatile int latestTrend = 0;
volatile int latestQuality = 0;
volatile int latestSensorMinute = 0;
volatile bool latestValid = false;
volatile bool latestMmol = false;
volatile int lowLimitMgDl = 70;
volatile int highLimitMgDl = 180;
volatile unsigned long latestReadingMs = 0;

volatile unsigned long adsSeen = 0;
volatile unsigned long glucoAdsSeen = 0;
Preferences prefs;
RingConfig config;
uint32_t ringId;
unsigned long configMs=0, clockMs=0, insulinMs=0;
int localMinute=-1, insulinTenths=0, insulinMinutes=0;
bool insulinValid=false, sourceStale=false;
bool pwmReady=false;
uint8_t brightness=100;
// Set only after verifying your screen exposes a suitable BL/LED control.
// Do not drive a bare LED backlight directly from a GPIO.
#ifndef GLUCORING_BL_PIN
#define GLUCORING_BL_PIN -1
#endif
#ifndef GLUCORING_BL_ACTIVE_LOW
#define GLUCORING_BL_ACTIVE_LOW 0
#endif
struct Packet { uint8_t bytes[12]; uint8_t len; };
QueueHandle_t packets;
int sampleValues[12], sampleCount=0, lastSampleMinute=-1;
void addSample(int minute,int value) {
  if(minute==lastSampleMinute) return;
  if(lastSampleMinute>=0 && (minute<=lastSampleMinute || minute-lastSampleMinute>5)) sampleCount=0;
  lastSampleMinute=minute;
  if(sampleCount==12) { for(int i=1;i<12;i++) sampleValues[i-1]=sampleValues[i]; sampleCount--; }
  sampleValues[sampleCount++]=value;
}



// COLORS (RGB565)
#define BLACK       0x0000
#define WHITE       0xFFFF
#define GREEN       0x4FEA
#define DARKGREEN   0x11C3
#define RED         0xF9C7
#define DARKRED     0x6002
#define AMBER       0xFD20
#define GREY        0xAD55
#define BLUE        0x347E
#define DARKBLUE    0x114A

// ==================================================
// BLE SCAN CALLBACK
// ==================================================

class GlucoScanCallbacks : public BLEAdvertisedDeviceCallbacks {
  void onResult(BLEAdvertisedDevice dev) {
    adsSeen++;
    if (!dev.haveServiceData()) return;
    if (!dev.getServiceDataUUID().equals(glucoUuid)) return;

    auto data = dev.getServiceData();
    if (data.length() < 8 || data.length() > 12) return;
    Packet p{};
    p.len=data.length();
    for(unsigned i=0;i<p.len;i++) p.bytes[i]=(uint8_t)data[i];
    xQueueSend(packets, &p, 0);
  }
};

// BLEScan::start() blocks in this library, so run it in its own task. Scan in
// bounded periods and clear results each cycle so the per-advertisement heap
// leak in the BLE stack is released instead of accumulating until a reset.
void startScanTask(void *param) {
  BLEScan *scan = BLEDevice::getScan();
  scan->setAdvertisedDeviceCallbacks(new GlucoScanCallbacks(), true);
  scan->setActiveScan(true);
  scan->setInterval(1349);
  scan->setWindow(200);
  while (true) {
    scan->start(SCAN_PERIOD_SECONDS, false);
    scan->clearResults();
  }
  vTaskDelete(NULL);
}

void consumePackets() {
  Packet p;
  while(xQueueReceive(packets, &p, 0)==pdTRUE) {
    const uint8_t *d=p.bytes;
    if(d[0]==1 && (p.len==8 || p.len==12)) {
      latestValid=(d[1]&1)!=0; latestMmol=(d[1]&2)!=0;
      latestGlucose=u16(d+2); latestTrend=(int8_t)d[4];
      latestQuality=d[5]; latestSensorMinute=u16(d+6);
      sourceStale=!latestValid && latestSensorMinute==65535;
      if(p.len==12 && u16(d+8)<u16(d+10)) { lowLimitMgDl=u16(d+8); highLimitMgDl=u16(d+10); }
      latestReadingMs=millis(); glucoAdsSeen++;
      if(latestValid && latestSensorMinute>=60) addSample(latestSensorMinute,latestGlucose);
      else { sampleCount=0; lastSampleMinute=-1; }
    } else if(d[0]==2 && p.len==12 && u16(d+6)<1440) {
      localMinute=u16(d+6); clockMs=millis();
      insulinValid=(d[1]==1 && u16(d+4)<=360);
      insulinTenths=u16(d+2); insulinMinutes=u16(d+4); insulinMs=millis();
    } else if(d[0]==3) {
      RingConfig incoming;
      if(decodeConfig(d,p.len,ringId,incoming) && memcmp(&config,&incoming,sizeof config)!=0) {
        config=incoming; configMs=millis();
        prefs.putBytes("config", &config, sizeof config);
      }
    }
  }
}

uint16_t dimColor(uint16_t c) {
  if(pwmReady) return c;
  unsigned r=((c>>11)&31)*brightness/100;
  unsigned g=((c>>5)&63)*brightness/100;
  unsigned b=(c&31)*brightness/100;
  return (r<<11)|(g<<5)|b;
}
void setBrightness(uint8_t value) {
  brightness=value;
  if (!pwmReady) return;
  uint32_t duty=value*255UL/100;
  if(GLUCORING_BL_ACTIVE_LOW) duty=255-duty;
#if ESP_ARDUINO_VERSION_MAJOR >= 3
  ledcWrite(GLUCORING_BL_PIN,duty);
#else
  ledcWrite(7,duty);
#endif
}
void initBrightness() {
  if(GLUCORING_BL_PIN<0) return;
#if ESP_ARDUINO_VERSION_MAJOR >= 3
  pwmReady=ledcAttach(GLUCORING_BL_PIN,5000,8);
#else
  pwmReady=ledcSetup(7,5000,8)>0;
  if(pwmReady) ledcAttachPin(GLUCORING_BL_PIN,7);
#endif
}

// ==================================================
// CENTER TEXT
// ==================================================

void drawCenteredText(const String &text, int baselineY, int textSize, uint16_t color, const GFXfont *font = NULL) {
  gfx->setFont(font);
  gfx->setTextSize(textSize);
  gfx->setTextColor(color);
  gfx->setTextWrap(false);

  int16_t x1, y1;
  uint16_t w, h;
  gfx->getTextBounds(text.c_str(), 0, 0, &x1, &y1, &w, &h);

  int x = (240 - w) / 2 - x1;
  gfx->setCursor(x, baselineY);
  gfx->print(text);

  gfx->setFont(NULL);
  gfx->setTextSize(1);
}

// ==================================================
// STATE HELPERS
// ==================================================

bool staleNow() {
  return sourceStale || latestReadingMs == 0 || (millis() - latestReadingMs > 90000);
}

bool belowLowNow() {
  return latestValid && !staleNow() && latestGlucose < lowLimitMgDl;
}

bool ultraHighNow() {
  return latestValid && !staleNow() && latestGlucose > highLimitMgDl + 90;
}

bool highOnlyNow() {
  return latestValid && !staleNow() && latestGlucose > highLimitMgDl && !ultraHighNow();
}

bool criticalNow() {
  return belowLowNow() || ultraHighNow();
}

bool warmupNow() {
  return !staleNow() && latestSensorMinute >= 0 && latestSensorMinute < 60;
}

// Static status color (no flash) — used by the status badge.
uint16_t getStatusColor() {
  if (staleNow()) return GREY;
  if (warmupNow()) return BLUE;
  if (!latestValid) return GREY;
  if (criticalNow()) return RED;
  if (highOnlyNow()) return AMBER;
  return GREEN;
}

// Ring color — flashes when critical.
uint16_t getRingColor() {
  if (staleNow()) return GREY;
  if (warmupNow()) return BLUE;
  if (!latestValid) return GREY;
  if (criticalNow()) {
    return ((millis() / 600) % 2 == 0) ? RED : DARKRED;
  }
  if (highOnlyNow()) return AMBER;
  return GREEN;
}

// ==================================================
// OUTER RING
// ==================================================

void drawRingColor(uint16_t color) {
  for (int radius = 117; radius >= 111; radius--) {
    gfx->drawCircle(120, 120, radius, color);
  }
}

void drawRing(uint16_t color) {
  gfx->drawCircle(120, 120, 118, DARKGREEN);
  drawRingColor(color);
  gfx->drawCircle(120, 120, 109, DARKGREEN);
}

// ==================================================
// TREND ARROW
// ==================================================

void drawUpArrow(int x, int y, uint16_t color) {
  // Thick shaft
  gfx->fillRect(x - 3, y - 6, 7, 26, color);
  // Filled arrowhead (tip up)
  gfx->fillTriangle(x - 12, y - 6, x + 12, y - 6, x, y - 20, color);
}

void drawDownArrow(int x, int y, uint16_t color) {
  // Thick shaft
  gfx->fillRect(x - 3, y - 20, 7, 26, color);
  // Filled arrowhead (tip down)
  gfx->fillTriangle(x - 12, y + 6, x + 12, y + 6, x, y + 20, color);
}

void drawDiagonalUpArrow(int x, int y, uint16_t color) {
  // Thick 45° shaft (up-right)
  for (int i = -2; i <= 2; i++) {
    gfx->drawLine(x - 14, y + 14 + i, x + 6, y - 6 + i, color);
  }
  // Filled head (pointing up-right)
  gfx->fillTriangle(x + 3, y - 3, x + 16, y - 3, x + 16, y - 16, color);
}

void drawDiagonalDownArrow(int x, int y, uint16_t color) {
  // Thick 45° shaft (down-right)
  for (int i = -2; i <= 2; i++) {
    gfx->drawLine(x - 14, y - 14 + i, x + 6, y + 6 + i, color);
  }
  // Filled head (pointing down-right)
  gfx->fillTriangle(x + 3, y + 3, x + 16, y + 3, x + 16, y + 16, color);
}

void drawTrendArrow(int trendRaw, int centerX, int centerY, uint16_t color) {
  // Matches the app's trend mapping: rate = trendRaw / 10 mg/dL per minute.
  float rate = trendRaw / 10.0f;

  if (rate >= 3.0f) {
    // Double up
    drawUpArrow(centerX - 20, centerY, color);
    drawUpArrow(centerX + 20, centerY, color);
  } else if (rate >= 2.0f) {
    // Up
    drawUpArrow(centerX, centerY, color);
  } else if (rate >= 1.0f) {
    // 45° up
    drawDiagonalUpArrow(centerX, centerY, color);
  } else if (rate <= -3.0f) {
    // Double down
    drawDownArrow(centerX - 20, centerY, color);
    drawDownArrow(centerX + 20, centerY, color);
  } else if (rate <= -2.0f) {
    // Down
    drawDownArrow(centerX, centerY, color);
  } else if (rate <= -1.0f) {
    // 45° down
    drawDiagonalDownArrow(centerX, centerY, color);
  } else {
    // Flat
    gfx->fillRect(centerX - 26, centerY - 3, 52, 7, color);
    gfx->fillTriangle(centerX + 18, centerY - 10, centerX + 18, centerY + 10, centerX + 28, centerY, color);
  }
}

// ==================================================
// LARGE GLUCOSE NUMBER
// ==================================================

void drawGlucose() {
  bool stale = staleNow();

  if (warmupNow()) {
    int remaining = 60 - latestSensorMinute;
    if (remaining < 0) remaining = 0;
    drawCenteredText("Warm-up", 138, 1, WHITE, &FreeSansBold24pt7b);
    drawCenteredText(String(remaining) + " min remaining", 170, 2, GREY);
    return;
  }

  String value;
  if (!latestValid || stale) {
    value = "--";
  } else if (latestMmol) {
    value = String(latestGlucose / 18.0, 1);
  } else {
    value = String(latestGlucose);
  }

  gfx->setFont(&FreeSansBold24pt7b);
  gfx->setTextSize(2);

  int16_t bx, by;
  uint16_t bw, bh;
  gfx->getTextBounds(value.c_str(), 0, 0, &bx, &by, &bw, &bh);

  int fontScale = 2;
  if (bw > 200 || bh > 93) {
    fontScale = 1;
  }

  drawCenteredText(value, fontScale == 2 ? 143 : 129, fontScale, WHITE, &FreeSansBold24pt7b);
}

// ==================================================
// STATUS BADGE
// ==================================================

void drawStatus() {
  String label;
  uint16_t background;
  uint16_t border = getStatusColor();

  if (warmupNow()) {
    label = "WARM-UP";
    background = DARKBLUE;
  } else if (!latestValid) {
    label = "WAITING";
    background = BLACK;
  } else if (staleNow()) {
    label = "STALE";
    background = BLACK;
  } else if (belowLowNow()) {
    label = "LOW";
    background = DARKRED;
  } else if (highOnlyNow() || ultraHighNow()) {
    label = "HIGH";
    background = BLACK;
  } else {
    label = "IN RANGE";
    background = DARKGREEN;
  }

  gfx->fillRoundRect(54, 160, 132, 37, 18, background);
  gfx->drawRoundRect(54, 160, 132, 37, 18, border);

  if (label == "IN RANGE") {
    gfx->fillCircle(77, 178, 11, GREEN);
    gfx->drawLine(71, 178, 76, 183, BLACK);
    gfx->drawLine(76, 183, 84, 173, BLACK);
    gfx->setFont(NULL);
    gfx->setTextSize(1);
    gfx->setTextColor(WHITE);
    gfx->setCursor(94, 175);
    gfx->print("IN RANGE");
  } else {
    // Pill spans y=160..197; 171 puts the size-2 label centered vertically.
    drawCenteredText(label, 171, 2, WHITE);
  }
}

// ==================================================
// DRAW DISPLAY (full)
// ==================================================

String statusLabel() {
  if(staleNow()) return "STALE";
  if(warmupNow()) return "WARM-UP";
  if(!latestValid) return "WAITING";
  if(belowLowNow()) return "LOW";
  if(ultraHighNow()) return "VERY HIGH";
  if(highOnlyNow()) return "HIGH";
  return "IN RANGE";
}
bool haveInsulin() { return insulinValid && insulinMs && millis()-insulinMs<=60000 && !staleNow(); }
String insulinValue() { return haveInsulin() ? String(insulinTenths/10.0,1)+" U" : "-- U"; }
String insulinTime() {
  if(!haveInsulin()) return "Unavailable";
  int m=insulinMinutes;
  return String(m/60)+"h "+String(m%60)+"m left";
}
void drawInsulin(int y, int scale=2) {
  drawCenteredText("LINEAR EST. IOB", y, 1, dimColor(GREY));
  drawCenteredText(insulinValue(), y+13, scale, dimColor(BLUE));
  drawCenteredText(insulinTime(), y+13+scale*8+5, 1, dimColor(WHITE));
}
String glucoseValue() { return latestMmol ? String(latestGlucose/18.0,1) : String(latestGlucose); }
void drawNumber(int y, int scale, uint16_t color) {
  String v=glucoseValue();
  gfx->setFont(&FreeSansBold24pt7b); gfx->setTextSize(scale);
  int16_t x1,y1; uint16_t w,h;
  gfx->getTextBounds(v.c_str(),0,0,&x1,&y1,&w,&h);
  if(w>190) scale=1;
  drawCenteredText(v,y,scale,color,&FreeSansBold24pt7b);
}
void drawDisplay(uint8_t layout) {
  gfx->fillScreen(BLACK);
  uint16_t ringColor=dimColor(getRingColor());
  drawRing(ringColor);
  if(staleNow() || warmupNow() || !latestValid) {
    drawCenteredText(statusLabel(),100,3,dimColor(WHITE));
    if(warmupNow()) drawCenteredText(String(60-latestSensorMinute)+" min left",140,2,dimColor(WHITE));
    else drawCenteredText("Check GlucoTrail",140,2,dimColor(WHITE));
    return;
  }
  uint16_t fg=dimColor(WHITE), status=dimColor(getStatusColor());
  String units=latestMmol?"mmol/L":"mg/dL";
  if(layout==0) {
    drawTrendArrow(latestTrend,120,50,status);
    drawNumber(141,2,fg);
    drawCenteredText(units,146,1,fg);
    drawCenteredText(statusLabel(),174,2,status);
  } else if(layout==3) {
    drawTrendArrow(latestTrend,120,45,status);
    drawNumber(135,2,fg);
    drawCenteredText(units,138,1,fg);
    drawCenteredText(statusLabel(),153,1,status);
    drawInsulin(170,2);
  } else if(layout==5) {
    drawNumber(96,1,fg);
    drawTrendArrow(latestTrend,120,120,status);
    drawCenteredText(units+" / "+statusLabel(),145,1,status);
    drawInsulin(164,1);
  } else {
    if(layout==2) {
      for(int r=101;r>=98;r--) gfx->drawCircle(120,120,r,dimColor(haveInsulin()?BLUE:DARKBLUE));
    }
    drawTrendArrow(latestTrend,120,39,status);
    drawNumber(99,1,fg);
    drawCenteredText(units,102,1,fg);
    drawCenteredText(statusLabel(),116,1,status);
    if(layout==4) {
      if(sampleCount>=2) {
        int lo=sampleValues[0], hi=lo;
        for(int i=1;i<sampleCount;i++) { lo=min(lo,sampleValues[i]); hi=max(hi,sampleValues[i]); }
        for(int i=1;i<sampleCount;i++) {
          int x0=48+(i-1)*144/(sampleCount-1), x1=48+i*144/(sampleCount-1);
          int y0=hi==lo?139:151-(sampleValues[i-1]-lo)*24/(hi-lo);
          int y1=hi==lo?139:151-(sampleValues[i]-lo)*24/(hi-lo);
          gfx->drawLine(x0,y0,x1,y1,status);
        }
      } else drawCenteredText("Collecting trend",137,1,dimColor(GREY));
      drawCenteredText("LINEAR EST. IOB / TIME",156,1,dimColor(GREY));
      drawCenteredText(insulinValue()+" / "+(haveInsulin()?String(insulinMinutes)+"m":"--"),174,2,dimColor(BLUE));
    } else {
      gfx->drawFastHLine(47,135,146,dimColor(GREY));
      drawInsulin(145,3);
    }
  }
}

// ==================================================
// SETUP
// ==================================================

void setup() {
  Serial.begin(115200);
  delay(500);
  Serial.println("=== GlucoRing: boot ===");

  if (!gfx->begin()) {
    Serial.println("Display initialization failed");
    return;
  }

  ringId=(uint32_t)ESP.getEfuseMac();
  Serial.printf("Ring ID: %08lX\n", (unsigned long)ringId);
  prefs.begin("glucoring", false);
  if(prefs.getBytesLength("config")==sizeof config) {
    RingConfig saved;
    prefs.getBytes("config",&saved,sizeof saved);
    if(configValid(saved)) config=saved;
  }
  initBrightness(); setBrightness(config.brightness);
  drawDisplay(config.day);
  packets=xQueueCreate(32,sizeof(Packet));
  if(!packets) { Serial.println("BLE queue allocation failed"); return; }

  BLEDevice::init("GlucoRing");
  // Advertise only the device ID, not health data. Phone discovery uses a separate UUID.
  uint8_t discovery[5] = {1, uint8_t(ringId), uint8_t(ringId>>8), uint8_t(ringId>>16), uint8_t(ringId>>24)};
  BLEAdvertisementData discoveryData;
  discoveryData.setServiceData(BLEUUID("4fafc202-1fb5-459e-8fcc-c5c9c331914b"), String(discovery, sizeof discovery));
  BLEAdvertising *advertising = BLEDevice::getAdvertising();
  advertising->setAdvertisementType(ADV_TYPE_NONCONN_IND);
  advertising->setScanResponse(false);
  if (!advertising->setAdvertisementData(discoveryData) || !advertising->start()) {
    Serial.println("Ring discovery advertising unavailable; use serial Ring ID");
  }
  xTaskCreatePinnedToCore(startScanTask, "bleScan", 8192, NULL, 1, NULL, 0);

  Serial.println("Scanning for GlucoTrail broadcasts...");
}

// ==================================================
// LOOP
// ==================================================

void loop() {
  if(!packets) { delay(1000); return; }
  consumePackets();
  // Phone time is refreshed by supplemental packets. After a reboot or
  // extended disconnect, default to daytime rather than silently dimming.
  int minute = localMinute>=0 && millis()-clockMs<3600000UL ?
    (localMinute+(millis()-clockMs)/60000UL)%1440 : -1;
  bool night=isNight(config,minute);
  uint8_t layout=layoutNow(config,night,(millis()-configMs)/1000UL);
  uint8_t target=night?config.dim:config.brightness;
  // Warnings override dimming, never switch off a stale screen.
  if(staleNow() || criticalNow()) target=100;
  static String lastKey;
  static uint16_t lastRing=0;
  uint16_t ring=getRingColor();
  String key=String(layout)+"/"+String(target)+"/"+String(latestGlucose)+"/"+
    String(latestTrend)+"/"+String(lastSampleMinute)+"/"+String(latestMmol)+"/"+statusLabel()+"/"+
    String(warmupNow()?latestSensorMinute:0)+"/"+insulinValue()+"/"+insulinTime();
  if(key!=lastKey) {
    setBrightness(target);
    drawDisplay(layout);
    lastKey=key; lastRing=ring;
  } else if(ring!=lastRing) {
    drawRingColor(dimColor(ring)); lastRing=ring;
  }
  delay(100);
}
