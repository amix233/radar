#include <Adafruit_GFX.h>
#include <Adafruit_ST7735.h>

// --- Definicje kolorów ---
#define COLOR_BLACK  0x0000
#define COLOR_WHITE  0xFFFF
#define COLOR_RED    0xF800
#define COLOR_DARKRED 0x8000
#define COLOR_GREEN  0x07E0
#define COLOR_CONE   0x07E0

// --- Ustawienia ekranu ---
#define SCREEN_WIDTH  320
#define SCREEN_HEIGHT 240
#define MAX_RANGE_M   10.0f  // Maksymalna odległość w metrach
#define MAX_RANGE_PIX 100    // Maksymalna odległość w pikselach

// --- Instancja ekranu ---
Adafruit_ST7735 tft = Adafruit_ST77xx(SCREEN_WIDTH, SCREEN_HEIGHT);

// --- Zmienne globalne ---
int playerX = 160;  // Środek ekranu (poziomo)
int playerY = 120;  // Środek ekranu (pionowo)
int radarMaxR = MAX_RANGE_PIX;  // Maksymalny promień radaru
int currentRadius = 0;           // Bieżąca odległość fali radaru

// --- Struktura do przechowywania celów ---
struct Target {
  int x;
  int y;
  unsigned long lastSeen;  // Czas ostatniego widzenia (w ms)
};

Target detectedTarget;

// --- Funkcja rysująca cel ---
void drawHumanBlip(int x, int y, bool active) {
  if (active) {
    tft.fillCircle(x, y, 5, COLOR_RED);  // Czerwony kolor dla aktywnego celu
  } else {
    tft.fillCircle(x, y, 5, COLOR_DARKRED);  // Ciemnoczerwony kolor dla nieaktywnego celu
  }
}

// --- Funkcja rysująca falę skanera ---
void drawSweepWave(int radius, uint16_t col) {
  tft.fillCircle(playerX, playerY, radius, col);
}

// --- Funkcja inicjalizacji ---
void setup() {
  tft.begin();
  tft.setRotation(1);  // Obrót ekranu (dostosuj do konfiguracji)
  tft.fillScreen(COLOR_BLACK);

  // Inicjalizacja celu
  detectedTarget.lastSeen = 0;
}

// --- Funkcja głównej pętli ---
void loop() {
  // --- 1. Rysowanie fali skanera ---
  currentRadius = (millis() % (radarMaxR * 2)) / 2;  // Wzór na falę skanera
  drawSweepWave(currentRadius, COLOR_GREEN);

  // --- 2. Logika wykrywania celu ---
  // Przykład: cel pojawia się co 5 sekund w losowym miejscu
  if (millis() % 5000 == 0) {
    // Losowe położenie celu (w promieniu radaru)
    detectedTarget.x = playerX + random(-radarMaxR, radarMaxR);
    detectedTarget.y = playerY + random(-radarMaxR, radarMaxR);
    detectedTarget.lastSeen = millis();  // Zapisujemy czas widzenia
  }

  // --- 3. Sprawdzanie, czy cel nadal jest widoczny ---
  if (detectedTarget.lastSeen != 0 && (millis() - detectedTarget.lastSeen) < 2000) {
    drawHumanBlip(detectedTarget.x, detectedTarget.y, true);  // Rysujemy cel w czerwonym kolorze
  } else {
    // Jeśli cel przestał być widoczny, usuwamy go
    drawHumanBlip(detectedTarget.x, detectedTarget.y, false);
    detectedTarget.lastSeen = 0;  // Resetujemy czas
  }

  delay(50);  // Opóźnienie dla płynnego ruchu
}
