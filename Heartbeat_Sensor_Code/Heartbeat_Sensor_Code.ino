// Radar na ekranie ST7789 (320x240, SPI) + czujnik DFRobot C4001 (mmWave, UART)
// Płytka: zakładam ESP32 – dostosuj piny poniżej do swojego połączenia.
//
// Biblioteki (Menedżer bibliotek): Adafruit GFX Library, Adafruit ST7735 and ST7789 Library.
// Biblioteka C4001 jest w tym folderze (DFRobot_C4001.h/.cpp).
//
// UWAGA: C4001 mierzy odległość i prędkość celu, ale NIE kierunek (kąt).
// Dlatego cel jest pokazany jako czerwony pierścień w odległości, w jakiej został wykryty.

#include <Adafruit_GFX.h>
#include <Adafruit_ST7789.h>
#include <SPI.h>
#include "DFRobot_C4001.h"

// --- Piny ekranu (SCK/MOSI = domyślne piny SPI płytki; ESP32: 18/23) ---
#define TFT_CS   5
#define TFT_DC   2
#define TFT_RST  4

// --- Piny czujnika C4001 (UART2 w ESP32) ---
#define SENSOR_RX 16   // pin płytki podłączony do TX czujnika
#define SENSOR_TX 17   // pin płytki podłączony do RX czujnika

// --- Kolory (RGB565) ---
#define COLOR_BLACK   0x0000
#define COLOR_GREEN   0x07E0
#define COLOR_DKGREEN 0x0260
#define COLOR_RED     0xF800
#define COLOR_WHITE   0xFFFF

// --- Geometria radaru ---
#define SCREEN_W      320
#define SCREEN_H      240
#define MAX_RANGE_M   10.0f
#define RADAR_R       110                 // promień w pikselach
#define CX            (SCREEN_W / 2)
#define CY            (SCREEN_H / 2)

Adafruit_ST7789 tft(TFT_CS, TFT_DC, TFT_RST);
DFRobot_C4001_UART radar(&Serial2, 9600, SENSOR_RX, SENSOR_TX);

float sweepAngle = 0;      // radiany
int   lastX = CX, lastY = CY;
int   blipR = -1;          // promień narysowanego pierścienia celu (-1 = brak)
unsigned long lastRead = 0;

void drawGrid() {
  for (int i = 1; i <= 4; i++) tft.drawCircle(CX, CY, RADAR_R * i / 4, COLOR_DKGREEN);
  tft.drawFastHLine(CX - RADAR_R, CY, 2 * RADAR_R, COLOR_DKGREEN);
  tft.drawFastVLine(CX, CY - RADAR_R, 2 * RADAR_R, COLOR_DKGREEN);
}

void drawInfo(bool found, float range, float speed) {
  tft.fillRect(0, 0, 110, 36, COLOR_BLACK);
  tft.setTextSize(2);
  tft.setCursor(2, 2);
  if (found) {
    tft.setTextColor(COLOR_RED);
    tft.print(range, 1); tft.print(" m");
    tft.setCursor(2, 20);
    tft.print(speed, 1); tft.print(" m/s");
  } else {
    tft.setTextColor(COLOR_GREEN);
    tft.print("brak celu");
  }
}

void updateTarget() {
  bool found = radar.getTargetNumber() > 0;
  float range = 0, speed = 0;
  if (found) {
    range = radar.getTargetRange();
    speed = radar.getTargetSpeed();
  }

  // zmaż poprzedni pierścień
  if (blipR >= 0) {
    tft.drawCircle(CX, CY, blipR, COLOR_BLACK);
    tft.drawCircle(CX, CY, blipR + 1, COLOR_BLACK);
    blipR = -1;
    drawGrid();
  }
  if (found && range <= MAX_RANGE_M) {
    blipR = (int)(range / MAX_RANGE_M * RADAR_R);
    tft.drawCircle(CX, CY, blipR, COLOR_RED);
    tft.drawCircle(CX, CY, blipR + 1, COLOR_RED);
  }
  drawInfo(found, range, speed);
}

void setup() {
  tft.init(240, 320);        // ST7789 320x240
  tft.setRotation(1);        // poziomo; zmień na 3, jeśli obraz jest odwrócony
  tft.fillScreen(COLOR_BLACK);
  drawGrid();

  tft.setTextSize(2);
  tft.setTextColor(COLOR_WHITE);
  tft.setCursor(2, 2);
  tft.print("Start czujnika...");

  while (!radar.begin()) {
    delay(1000);             // czekamy aż czujnik odpowie
  }
  radar.setSensorMode(eSpeedMode);   // tryb pomiaru odległości i prędkości
  tft.fillRect(0, 0, 200, 20, COLOR_BLACK);
}

void loop() {
  // 1. Linia skanująca (stara linia jest zamazywana na czarno)
  tft.drawLine(CX, CY, lastX, lastY, COLOR_BLACK);
  drawGrid();
  sweepAngle += 0.08f;
  if (sweepAngle > TWO_PI) sweepAngle -= TWO_PI;
  lastX = CX + (int)(cosf(sweepAngle) * RADAR_R);
  lastY = CY + (int)(sinf(sweepAngle) * RADAR_R);
  tft.drawLine(CX, CY, lastX, lastY, COLOR_GREEN);

  // 2. Odczyt czujnika co 200 ms
  if (millis() - lastRead >= 200) {
    lastRead = millis();
    updateTarget();
  }

  delay(20);
}
