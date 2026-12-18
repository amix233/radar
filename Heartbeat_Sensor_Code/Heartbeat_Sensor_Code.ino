// Radar na ekranie ST7789 (320x240, SPI) + czujnik DFRobot C4001 (mmWave, UART)
// Płytka: Arduino Nano ESP32 (arduino:esp32:nano_nora, numeracja pinów "By Arduino pin").
//
// Zmiany względem poprzedniej wersji tego szkicu w repo (commit 6ac14e4):
//   1. piny dopasowane do okablowania Nano ESP32 (ekran: tabela połączeń, czujnik: wykryty skanem pinów),
//   2. Serial (115200): raport po podłączeniu monitora, test obecności czujnika i telemetria co 1 s.
//      Serial jest NIEBLOKUJĄCY (patrz niżej) - nawet gdy nikt nie czyta portu, ekran dalej działa,
//   3. dotyk (T_CS) trzymany w stanie HIGH, podświetlenie (LED) włączone na pinie D6,
//   4. zamiast obracającej się kreski: STAŁY STOŻEK 120° (czujnik ma wiązkę skierowaną w jedną stronę),
//      łuki zasięgu co 2 m do 10 m (MAX_RANGE_M) i fala biegnąca od czujnika w głąb stożka
//      (wierzchołek stożka na dole ekranu, 18 px na metr; jak w README, ale skala do 10 m zamiast 6 m).
//   5. czujnik: własny parser ramek $DFDMD (biblioteka czytała co 200 ms kawałek 100 B), przy starcie odczyt
//      konfiguracji czujnika (zakres, próg, mikroruchy). Wykrywanie mikroruchów ("fretting") jest w instrukcji
//      C4001 w trybie prędkości domyślnie wyłączone (setMicroMotion), więc szkic je włącza, jeśli czujnik ma je
//      wyłączone (WANT_FRETTING; zapis do pamięci czujnika tylko wtedy, gdy ustawienie się różni),
//   6. cel = łuk w poprzek stożka + romb na osi, "BRAK DANYCH" gdy czujnik milczy,
//   7. polecenia z Serial Monitora (zakończone Enterem): ?  f0|f1  t<n>  r<min> <max>  raw  (patrz handleCommand).
//
// Biblioteki (Menedżer bibliotek): Adafruit GFX Library, Adafruit ST7735 and ST7789 Library.
// Biblioteka C4001 jest w tym folderze (DFRobot_C4001.h/.cpp).
//
// UWAGA: C4001 mierzy odległość i prędkość celu, ale NIE kierunek (kąt).
// Dlatego cel jest pokazany jako czerwony łuk ("ściana") w poprzek stożka, w odległości, w jakiej został wykryty.

#include <Adafruit_GFX.h>
#include <Adafruit_ST7789.h>
#include <SPI.h>
#include <stdarg.h>
#include "DFRobot_C4001.h"

// --- Piny ekranu (SPI: SCK=D13, MOSI=D11, MISO=D12 to domyślne piny SPI Nano ESP32) ---
#define TFT_CS    D10
#define TFT_DC    D9
#define TFT_RST   D8
#define TFT_BL    D6   // LED (podświetlenie); gdy LED jest na 3V3, ten pin po prostu nic nie robi
#define TOUCH_CS  D7   // T_CS dotyku na tej samej magistrali SPI – trzymamy HIGH (dotyk wyłączony)

// --- Piny czujnika C4001 (UART2) ---
// Skan pinów wykazał, że przewody są podłączone ODWROTNIE niż w README projektu:
// TX czujnika idzie na D3, a RX czujnika na D2 (czujnik odpowiada na 9600 baud).
#define SENSOR_RX D3   // pin płytki (RX) podłączony do TX czujnika
#define SENSOR_TX D2   // pin płytki (TX) podłączony do RX czujnika

// --- Kolory (RGB565) ---
#define COLOR_BLACK    0x0000
#define COLOR_GREEN    0x07E0
#define COLOR_DKGREEN  0x0260
#define COLOR_MIDGREEN 0x03E0
#define COLOR_LIME     0x8FE8   // czoło fali
#define COLOR_TRAIL    0x04A0   // ślad za falą
#define COLOR_RED      0xF800
#define COLOR_WHITE    0xFFFF
#define COLOR_YELLOW   0xFFE0

// --- Geometria stożka (promień RADAR_MAX_R px = MAX_RANGE_M metrów; dla 10 m to 18 px na metr) ---
#define SCREEN_W       320
#define SCREEN_H       240
#define PLAYER_X       160            // wierzchołek stożka = czujnik (środek dołu ekranu)
#define PLAYER_Y       224
#define RADAR_MAX_R    180            // promień zewnętrznego łuku w pikselach = MAX_RANGE_M
#define MAX_RANGE_M    10.0f           // zasięg skali na ekranie (łuki co 2 m); dalsze cele rysujemy na obwodzie
#define CONE_HALF_DEG  60             // pół kąta stożka (stożek 120°)
#define WAVE_PERIOD_MS 2400           // czas, w którym fala dobiega od czujnika do końca skali
#define WAVE_TRAIL_PX  8              // odstęp słabego śladu za czołem fali

Adafruit_ST7789 tft(TFT_CS, TFT_DC, TFT_RST);
DFRobot_C4001_UART radar(&Serial2, 9600, SENSOR_RX, SENSOR_TX);

int   waveLead = -1, waveTrail = -1;   // promienie fali narysowane w poprzedniej klatce (-1 = brak)
int   blipR = -1;                      // promień narysowanego łuku celu w pikselach (-1 = brak)

// --- Zachowanie czujnika (te same ustawienia można zmieniać na żywo z Serial Monitora, patrz handleCommand) ---
#define TARGET_HOLD_MS  1500   // tyle ms po ostatniej ramce Z CELEM cel jest jeszcze pokazywany (ramki bywają rzadkie)
#define STREAM_LOST_MS  3000   // tyle ms bez jakiejkolwiek ramki = napis "BRAK DANYCH"
#define WANT_FRETTING   1      // 1 = przy starcie włącz wykrywanie mikroruchów (oddech); 0 = nie zmieniaj
#define WANT_THR        -1     // współczynnik progu wykrywania (domyślnie w czujniku 5; mniej = czulszy); -1 = nie zmieniaj
#define WANT_RANGE_MIN  -1.0f  // zakres wykrywania w metrach (domyślnie 0.6 - 6); -1 = nie zmieniaj
#define WANT_RANGE_MAX  -1.0f

// --- Własny odczyt ramek czujnika ($DFDMD,<liczba celów>,<nr>,<odległość m>,<prędkość m/s>,<energia>, , *) ---
static char   rxLine[100];
static size_t rxLen = 0;
unsigned long lastFrameMs = 0;      // millis() ostatniej ramki $DFDMD (z celem albo bez); 0 = jeszcze żadnej
unsigned long lastTargetMs = 0;     // millis() ostatniej ramki $DFDMD Z CELEM; 0 = jeszcze żadnej
unsigned long nFrames = 0;          // ramki $DFDMD razem
unsigned long nTargetFrames = 0;    // z nich z celem
unsigned long nEmptyFrames = 0;     // z nich bez celu ($DFDMD,0,...)
unsigned long nPresenceFrames = 0;  // ramki $DFHPD (tryb obecności - nie powinno ich być)
unsigned long nOtherLines = 0;      // inne linie
float    tgtRange = 0, tgtSpeed = 0;   // ostatni zmierzony cel (m, m/s)
uint32_t tgtEnergy = 0;
float    dispRange = 0;                // odległość wygładzona (do rysowania)
bool     rawLog = false;               // polecenie "raw": każda ramka na Serial

// --- Konfiguracja czujnika odczytana poleceniami get... (-1 = nie udało się odczytać) ---
float cfgMin = -1, cfgMax = -1, cfgThr = -1, cfgFret = -1;
char  cfgRaw[3][80] = {"", "", ""};    // surowe odpowiedzi: getRange, getThrFactor, getMicroMotion
char  cfgNote[160] = "";               // co szkic zmienił przy starcie

// --- Diagnostyka (tylko Serial) ---
unsigned long frames = 0;          // ile klatek animacji narysowano (rośnie = pętla chodzi)
bool  dbgFound = false;            // poprzednio: czy był cel
float dbgRange = 0;
bool   pingOk = false;             // czy czujnik odpowiedział na sensorStop
size_t pendingBytes = 0;           // bajty w buforze RX po uruchomieniu UART (strumień z czujnika)
size_t pingBytes = 0;              // bajty odebrane w odpowiedzi na sensorStop
char   pingText[100] = {0};        // początek odpowiedzi (do podglądu)
bool   hostWasUp = false;

// --- Nieblokujący Serial ---
// W rdzeniu ESP32 2.0.x Serial.print() czeka w pętli BEZ limitu czasu, jeśli komputer ma otwarty port
// (DTR), ale nie odbiera danych (np. terminal zamknięty bez opuszczenia DTR albo wiszący monitor portu).
// Wtedy loop() staje, a obraz na ekranie zamarza.
// Dlatego komunikaty trafiają do własnego bufora, a do USB wysyłamy tylko tyle bajtów, ile mieści się
// w FIFO (availableForWrite) - write() nigdy nie czeka. Gdy bufor się zapełni, nowe linie są pomijane.
static char          outBuf[3072];
static size_t        outTail = 0, outCount = 0;   // bufor kołowy: dane od outTail, długość outCount
static unsigned long outDropped = 0;              // ile linii pominięto, bo bufor był pełny

void serialLog(const char* fmt, ...) {
  if (!Serial) return;                            // nikt nie słucha - niczego nie buforujemy
  char line[220];
  va_list ap;
  va_start(ap, fmt);
  int n = vsnprintf(line, sizeof(line), fmt, ap);
  va_end(ap);
  if (n <= 0) return;
  if (n >= (int)sizeof(line)) n = sizeof(line) - 1;
  if (outCount + n > sizeof(outBuf)) { outDropped++; return; }
  for (int i = 0; i < n; i++) outBuf[(outTail + outCount + i) % sizeof(outBuf)] = line[i];
  outCount += n;
}

void serialPump() {
  if (!Serial) { outCount = 0; return; }          // monitor odłączony: wyrzucamy zaległe dane
  if (!outCount) return;
  int space = Serial.availableForWrite();         // wolne miejsce w FIFO USB (0 = host nie czyta)
  if (space <= 0) return;
  size_t n = outCount < (size_t)space ? outCount : (size_t)space;
  size_t firstChunk = sizeof(outBuf) - outTail;   // ciągły kawałek do końca bufora kołowego
  if (n > firstChunk) n = firstChunk;
  Serial.write((const uint8_t*)outBuf + outTail, n);   // n <= space, więc nie czeka
  outTail = (outTail + n) % sizeof(outBuf);
  outCount -= n;
}

// Łuk o promieniu r (w pikselach) w obrębie stożka, od -60° do +60° względem osi pionowej.
// Krok kąta dzieli 120, więc łuk kończy się dokładnie na krawędziach stożka.
void drawConeArc(int r, uint16_t color) {
  if (r <= 1) return;
  int step = r > 100 ? 4 : (r > 40 ? 5 : (r > 15 ? 6 : 10));
  int px = 0, py = 0;
  for (int deg = -CONE_HALF_DEG; deg <= CONE_HALF_DEG; deg += step) {
    float a = deg * (PI / 180.0f);
    int x = PLAYER_X + (int)lroundf(r * sinf(a));
    int y = PLAYER_Y - (int)lroundf(r * cosf(a));
    if (deg > -CONE_HALF_DEG) tft.drawLine(px, py, x, y, color);
    px = x; py = y;
  }
}

// Promień łuku (w pikselach) dla odległości w metrach
int ringRadius(int meters) { return (int)lroundf(meters * (float)RADAR_MAX_R / MAX_RANGE_M); }

// Stała część ekranu: łuki co 2 m (zewnętrzny jaśniejszy), oś, krawędzie stożka 120°, opisy i symbol czujnika
void drawGrid() {
  const int maxM = (int)MAX_RANGE_M;
  for (int m = 2; m <= maxM; m += 2)
    drawConeArc(ringRadius(m), m >= maxM ? COLOR_MIDGREEN : COLOR_DKGREEN);
  tft.drawFastVLine(PLAYER_X, PLAYER_Y - RADAR_MAX_R, RADAR_MAX_R - 8, COLOR_DKGREEN);   // oś wiązki

  float a = CONE_HALF_DEG * (PI / 180.0f);
  int dx = (int)lroundf(RADAR_MAX_R * sinf(a));
  int dy = (int)lroundf(RADAR_MAX_R * cosf(a));
  tft.drawLine(PLAYER_X, PLAYER_Y, PLAYER_X - dx, PLAYER_Y - dy, COLOR_MIDGREEN);
  tft.drawLine(PLAYER_X, PLAYER_Y, PLAYER_X + dx, PLAYER_Y - dy, COLOR_MIDGREEN);

  tft.setTextSize(1);
  tft.setTextColor(COLOR_MIDGREEN);
  for (int m = 2; m <= maxM; m += 2) {
    tft.setCursor(PLAYER_X + 4, PLAYER_Y - ringRadius(m) - 10);
    tft.print(m);
    tft.print("m");
  }

  tft.fillTriangle(PLAYER_X, PLAYER_Y - 7, PLAYER_X - 6, PLAYER_Y + 4, PLAYER_X + 6, PLAYER_Y + 4, COLOR_GREEN);
}

// Cel: łuk w poprzek stożka w zmierzonej odległości (2 px) + romb ze znacznikiem na osi stożka,
// żeby było go widać także z daleka (C4001 nie podaje kąta, więc romb jest zawsze na osi).
void drawBlip(uint16_t col) {
  if (blipR < 0) return;
  drawConeArc(blipR, col);
  drawConeArc(blipR + 1, col);
  int cy = PLAYER_Y - blipR;
  tft.fillTriangle(PLAYER_X, cy - 8, PLAYER_X - 8, cy, PLAYER_X + 8, cy, col);
  tft.fillTriangle(PLAYER_X, cy + 8, PLAYER_X - 8, cy, PLAYER_X + 8, cy, col);
  if (col != COLOR_BLACK) tft.fillCircle(PLAYER_X, cy, 2, COLOR_WHITE);
}

// Fala biegnąca od czujnika w głąb stożka. Jej położenie zależy od czasu (stała prędkość bez względu
// na liczbę klatek na sekundę). Najpierw odtwarzamy siatkę i łuk celu (naprawiają "dziury" po poprzedniej
// fali), a dopiero potem zmazujemy starą falę i od razu rysujemy nową - dzięki temu fala znika tylko na
// ułamek klatki i ekran nie migocze.
void stepWave() {
  drawGrid();
  drawBlip(COLOR_RED);
  if (waveLead > 1)  drawConeArc(waveLead,  COLOR_BLACK);
  if (waveTrail > 1) drawConeArc(waveTrail, COLOR_BLACK);
  int r = (int)((millis() % WAVE_PERIOD_MS) * (float)RADAR_MAX_R / WAVE_PERIOD_MS);
  waveLead = r;
  waveTrail = r - WAVE_TRAIL_PX;
  if (waveTrail > 1) drawConeArc(waveTrail, COLOR_TRAIL);
  if (waveLead > 1)  drawConeArc(waveLead,  COLOR_LIME);
}

// Tekst w rogach ekranu, poza stożkiem, żeby fala go nie zamazywała.
// Górny lewy róg: odległość, dolny lewy róg: prędkość (każdy maks. 9 znaków przy rozmiarze 2).
// Rysujemy tylko, gdy tekst się zmienił (bez migotania).
void drawInfo(bool found, float range, float speed) {
  static char lastDist[16] = "", lastSpeed[16] = "";
  char dist[16], spd[16];
  if (found) {
    snprintf(dist, sizeof(dist), "%.1fm", range);
    snprintf(spd, sizeof(spd), "%.1fm/s", speed);
  } else {
    snprintf(dist, sizeof(dist), "brak celu");
    spd[0] = 0;
  }
  if (strcmp(dist, lastDist) == 0 && strcmp(spd, lastSpeed) == 0) return;
  strcpy(lastDist, dist);
  strcpy(lastSpeed, spd);

  tft.setTextSize(2);
  tft.fillRect(0, 0, 110, 18, COLOR_BLACK);
  tft.fillRect(0, SCREEN_H - 18, 110, 18, COLOR_BLACK);
  tft.setCursor(2, 2);
  if (found) {
    tft.setTextColor(COLOR_RED);
    tft.print(dist);
    tft.setCursor(2, SCREEN_H - 16);
    tft.print(spd);
  } else {
    tft.setTextColor(COLOR_GREEN);
    tft.print(dist);
  }
}

// Tekst do logu: CR pomijamy, LF zamieniamy na '|', znaki niedrukowalne na '.'
void flatten(const char* in, char* out, size_t outSize) {
  size_t k = 0;
  for (size_t i = 0; in[i] && k < outSize - 1; i++) {
    char c = in[i];
    if (c == '\r') continue;
    out[k++] = (c == '\n') ? '|' : ((c >= 32 && c < 127) ? c : '.');
  }
  out[k] = 0;
}

// Czy ostatnio była ramka z celem (z podtrzymaniem TARGET_HOLD_MS) i czy czujnik w ogóle coś wysyła
bool targetPresent() { return lastTargetMs != 0 && millis() - lastTargetMs < TARGET_HOLD_MS; }
bool streamAlive()   { return lastFrameMs != 0 && millis() - lastFrameMs < STREAM_LOST_MS; }

// Jedna linia z czujnika. Interesują nas ramki $DFDMD (tryb odległości i prędkości):
//   $DFDMD,<liczba celów 0/1>,<nr celu>,<odległość m>,<prędkość m/s>,<energia>, , *
void parseSensorLine(char* line) {
  unsigned long now = millis();
  if (rawLog) {
    char flat[100];
    flatten(line, flat, sizeof(flat));
    serialLog("  RX: %s\n", flat);
  }
  if (strncmp(line, "$DFDMD,", 7) != 0) {
    if (strncmp(line, "$DFHPD,", 7) == 0) nPresenceFrames++; else nOtherLines++;
    return;
  }
  char* f[8];
  int n = 0;
  f[n++] = line;
  for (char* p = line; *p && n < 8; p++) {
    if (*p == ',') { *p = 0; f[n++] = p + 1; }
  }
  if (n < 2) return;
  int count = atoi(f[1]);
  nFrames++;
  lastFrameMs = now;
  if (count > 0) {
    if (n < 6) return;                          // ramka ucięta - pomijamy
    float r = atof(f[3]);
    if (r <= 0.0f) return;
    bool fresh = !targetPresent();
    tgtRange  = r;
    tgtSpeed  = atof(f[4]);
    tgtEnergy = strtoul(f[5], NULL, 10);
    dispRange = fresh ? r : dispRange + 0.5f * (r - dispRange);   // lekkie wygładzenie skoków
    lastTargetMs = now;
    nTargetFrames++;
  } else {
    nEmptyFrames++;
  }
}

// Czyta wszystko, co czujnik wysłał, i składa w linie (koniec ramki: '*', CR albo LF; początek: '$').
// Wołane w każdym obiegu pętli, więc bufor UART się nie przepełnia.
void pollSensor() {
  while (Serial2.available() > 0) {
    char c = (char)Serial2.read();
    if (c == '$') rxLen = 0;
    if (c == '\n' || c == '\r' || c == '*') {
      if (rxLen > 0) { rxLine[rxLen] = 0; parseSensorLine(rxLine); rxLen = 0; }
    } else if (rxLen < sizeof(rxLine) - 1) {
      rxLine[rxLen++] = c;
    } else {
      rxLen = 0;                                // zbyt długa linia - śmieci
    }
  }
}

// Mały napis w prawym górnym rogu, gdy czujnik nic nie wysyła (odróżnia "pusto" od "czujnik nie działa")
void drawLinkStatus(bool alive) {
  static int last = -1;
  int s = alive ? 1 : 0;
  if (s == last) return;
  last = s;
  tft.fillRect(SCREEN_W - 90, 0, 90, 12, COLOR_BLACK);
  if (!alive) {
    tft.setTextSize(1);
    tft.setTextColor(COLOR_YELLOW);
    tft.setCursor(SCREEN_W - 78, 2);
    tft.print("BRAK DANYCH");
  }
}

void updateTarget() {
  bool found = targetPresent();
  float range = dispRange, speed = tgtSpeed;

  // Serial: komunikat tylko przy zmianie (cel pojawił się / zniknął / odległość zmieniła się o >= 0.3 m)
  if (found != dbgFound || (found && fabsf(range - dbgRange) >= 0.3f)) {
    if (found) serialLog("[C4001] CEL: odległość %.2f m, prędkość %.2f m/s, energia %lu\n",
                         range, speed, (unsigned long)tgtEnergy);
    else       serialLog("[C4001] brak celu\n");
    dbgRange = range;
  }
  dbgFound = found;

  int newR = -1;
  if (found && range > 0) {
    float r = range > MAX_RANGE_M ? MAX_RANGE_M : range;       // dalej niż skala: rysujemy na obwodzie
    newR = (int)lroundf(r / MAX_RANGE_M * RADAR_MAX_R);
  }
  if (newR != blipR) {        // przerysuj tylko gdy cel się przesunął
    drawBlip(COLOR_BLACK);
    blipR = newR;
    drawGrid();
    drawBlip(COLOR_RED);
  }
  drawInfo(found, range, speed);
  drawLinkStatus(streamAlive());
}

// ---------------------------------------------------------------------------
// Konfiguracja czujnika bez udziału biblioteki: polecenia tekstowe po UART (komendy z dokumentacji C4001)
// ---------------------------------------------------------------------------

// Wysyła polecenie i zbiera odpowiedź (do ciszy idleMs albo maxMs). Czujnik powinien być zatrzymany
// (sensorStop), inaczej odpowiedź miesza się z ramkami pomiarowymi. Zwraca liczbę odebranych bajtów.
size_t sensorCmd(const char* cmd, char* out, size_t outSize, unsigned long maxMs = 400, unsigned long idleMs = 90) {
  while (Serial2.available()) Serial2.read();
  Serial2.write((const uint8_t*)cmd, strlen(cmd));
  size_t n = 0;
  unsigned long t0 = millis(), last = t0;
  while (millis() - t0 < maxMs) {
    while (Serial2.available() && n < outSize - 1) { out[n++] = (char)Serial2.read(); last = millis(); }
    if (n > 0 && millis() - last >= idleMs) break;
    delay(2);
  }
  out[n] = 0;
  return n;
}

bool sensorHalt() {
  char buf[200];
  for (int i = 0; i < 4; i++) {
    sensorCmd("sensorStop", buf, sizeof(buf), 400, 120);
    if (strstr(buf, "sensorStop") || strstr(buf, "stopped") || strstr(buf, "Done")) return true;
  }
  return false;
}

void sensorResume() {
  char buf[200];
  sensorCmd("sensorStart", buf, sizeof(buf), 300, 120);
  while (Serial2.available()) Serial2.read();
  rxLen = 0;
}

// "Response 0.6 6" -> {0.6, 6}; zwraca liczbę odczytanych liczb
int parseResponse(const char* txt, float* v, int maxV) {
  const char* p = strstr(txt, "Response");
  if (!p) return 0;
  p += 8;
  int n = 0;
  while (n < maxV) {
    while (*p == ' ' || *p == ',') p++;
    if (!*p || *p == '\r' || *p == '\n') break;
    char* e;
    float x = strtof(p, &e);
    if (e == p) break;
    v[n++] = x;
    p = e;
  }
  return n;
}

void readSensorConfig() {
  char buf[200];
  float v[2];
  cfgMin = cfgMax = cfgThr = cfgFret = -1;
  sensorHalt();
  sensorCmd("getRange", buf, sizeof(buf));
  flatten(buf, cfgRaw[0], sizeof(cfgRaw[0]));
  if (parseResponse(buf, v, 2) >= 2) { cfgMin = v[0]; cfgMax = v[1]; }
  sensorCmd("getThrFactor", buf, sizeof(buf));
  flatten(buf, cfgRaw[1], sizeof(cfgRaw[1]));
  if (parseResponse(buf, v, 1) >= 1) cfgThr = v[0];
  sensorCmd("getMicroMotion", buf, sizeof(buf));
  flatten(buf, cfgRaw[2], sizeof(cfgRaw[2]));
  if (parseResponse(buf, v, 1) >= 1) cfgFret = v[0];
  sensorResume();
}

// Zmiana ustawień: stop -> polecenia -> saveConfig -> start. Odpowiedzi czujnika trafiają na Serial.
void sensorApply(const char* const* cmds, int n) {
  char buf[200], flat[100];
  if (!sensorHalt()) serialLog("[C4001] UWAGA: czujnik nie potwierdził sensorStop\n");
  for (int i = 0; i < n; i++) {
    sensorCmd(cmds[i], buf, sizeof(buf));
    flatten(buf, flat, sizeof(flat));
    serialLog("[C4001] %s -> %s\n", cmds[i], flat);
  }
  sensorCmd("saveConfig", buf, sizeof(buf), 1500, 150);
  flatten(buf, flat, sizeof(flat));
  serialLog("[C4001] saveConfig -> %s\n", flat);
  sensorResume();
}

// Porównuje zapisaną konfigurację z żądaną (WANT_*) i poprawia tylko to, co się różni (mniej zapisów we flash czujnika)
void applyDesiredConfig() {
  char cThr[32], cRange[48];
  const char* cmds[3];
  int n = 0;
  cfgNote[0] = 0;
  if (WANT_FRETTING == 1 && cfgFret < 0.5f) {
    cmds[n++] = "setMicroMotion 1";
    strlcat(cfgNote, "włączono mikroruchy; ", sizeof(cfgNote));
  }
  if (WANT_THR >= 0 && fabsf(cfgThr - WANT_THR) > 0.5f) {
    snprintf(cThr, sizeof(cThr), "setThrFactor %d", (int)WANT_THR);
    cmds[n++] = cThr;
    strlcat(cfgNote, "zmieniono próg; ", sizeof(cfgNote));
  }
  if (WANT_RANGE_MIN >= 0 && WANT_RANGE_MAX > WANT_RANGE_MIN &&
      (fabsf(cfgMin - WANT_RANGE_MIN) > 0.05f || fabsf(cfgMax - WANT_RANGE_MAX) > 0.05f)) {
    snprintf(cRange, sizeof(cRange), "setRange %.1f %.1f", (double)WANT_RANGE_MIN, (double)WANT_RANGE_MAX);
    cmds[n++] = cRange;
    strlcat(cfgNote, "zmieniono zakres; ", sizeof(cfgNote));
  }
  if (n == 0) return;
  sensorApply(cmds, n);
  readSensorConfig();                      // odczyt kontrolny
}

void printConfig() {
  serialLog("[C4001] konfiguracja: zakres %.2f - %.2f m (domyślnie 0.6 - 6) | próg %.0f (domyślnie 5; mniej = czulszy) | mikroruchy %s\n",
            cfgMin, cfgMax, cfgThr,
            cfgFret < 0 ? "?" : (cfgFret > 0.5f ? "WŁĄCZONE" : "wyłączone (stojący człowiek niewidoczny)"));
  serialLog("        surowe odpowiedzi: getRange=\"%s\"\n", cfgRaw[0]);
  serialLog("                           getThrFactor=\"%s\"\n", cfgRaw[1]);
  serialLog("                           getMicroMotion=\"%s\"\n", cfgRaw[2]);
}

// Polecenia z Serial Monitora (zakończone Enterem):
//   ?            odczytaj i pokaż konfigurację czujnika
//   f0 / f1      mikroruchy wył. / wł.
//   t<n>         próg wykrywania, np. t3 (domyślnie 5; mniej = czulszy)
//   r<min> <max> zakres wykrywania w metrach, np. r0.3 6
//   raw          włącz/wyłącz podgląd każdej ramki z czujnika
// Zmiana ustawień zatrzymuje czujnik na ok. sekundę (obraz na chwilę staje).
void handleCommand(const char* c) {
  while (*c == ' ') c++;
  if (!*c) return;
  serialLog("> %s\n", c);
  char cmd[48];
  if (c[0] == '?') {
    readSensorConfig();
    printConfig();
    return;
  }
  if (!strcmp(c, "raw")) {
    rawLog = !rawLog;
    serialLog("podgląd ramek: %s\n", rawLog ? "WŁĄCZONY" : "wyłączony");
    return;
  }
  if (c[0] == 'f' && (c[1] == '0' || c[1] == '1')) {
    snprintf(cmd, sizeof(cmd), "setMicroMotion %c", c[1]);
  } else if (c[0] == 't' && c[1] >= '0' && c[1] <= '9') {
    snprintf(cmd, sizeof(cmd), "setThrFactor %d", atoi(c + 1));
  } else if (c[0] == 'r') {
    float a, b;
    if (sscanf(c + 1, "%f %f", &a, &b) != 2 || a < 0 || b <= a) {
      serialLog("użycie: r<min m> <max m>, np. r0.3 6\n");
      return;
    }
    snprintf(cmd, sizeof(cmd), "setRange %.1f %.1f", (double)a, (double)b);
  } else {
    serialLog("polecenia: ?  f0|f1  t<n>  r<min> <max>  raw\n");
    return;
  }
  const char* list[1] = { cmd };
  sensorApply(list, 1);
  readSensorConfig();
  printConfig();
}

void handleSerialInput() {
  static char buf[48];
  static size_t len = 0;
  while (Serial.available() > 0) {
    char c = (char)Serial.read();
    if (c == '\n' || c == '\r') {
      if (len) { buf[len] = 0; len = 0; handleCommand(buf); }
    } else if (len < sizeof(buf) - 1) {
      buf[len++] = c;
    }
  }
}

// Test obecności czujnika: ta sama komenda i ten sam warunek sukcesu, co w bibliotece
// (sensorStop() jest tam metodą protected, więc odtwarzamy ją tutaj na Serial2).
void sensorPing() {
  pendingBytes = Serial2.available();
  while (Serial2.available()) Serial2.read();           // czyścimy strumień danych z czujnika
  Serial2.write((const uint8_t*)"sensorStop", 10);
  char buf[160];
  size_t n = 0;
  unsigned long t = millis();
  while (millis() - t < 400) {
    while (Serial2.available() && n < sizeof(buf) - 1) buf[n++] = (char)Serial2.read();
    delay(2);
  }
  buf[n] = 0;
  pingBytes = n;
  pingOk = strstr(buf, "sensorStop") != NULL;
  size_t k = 0;
  for (size_t i = 0; i < n && k < sizeof(pingText) - 1; i++) {
    pingText[k++] = (buf[i] >= 32 && buf[i] < 127) ? buf[i] : '.';
  }
  pingText[k] = 0;
}

// Raport startowy – drukowany za każdym razem, gdy Serial Monitor się podłączy
void printSetupReport() {
  serialLog("\n=== Radar ST7789 + C4001 (Arduino Nano ESP32) ===\n");
  serialLog("Ekran   : CS=D10 DC=D9 RST=D8 BL=D6 | SPI: SCK=D13 MOSI=D11 MISO=D12 | dotyk T_CS=D7 (HIGH)\n");
  serialLog("Czujnik : TX czujnika -> D3, RX czujnika <- D2, UART2 9600 baud (odwrotnie niż w README - wykryte skanem)\n");
  serialLog("[TFT]   stożek %d°, łuki co 2 m do %d m, fala co %d ms - obraz oceń na ekranie\n", 2 * CONE_HALF_DEG, (int)MAX_RANGE_M, WAVE_PERIOD_MS);
  serialLog("[C4001] test sensorStop: %s (odebrano %u B)%s%s\n",
            pingOk ? "CZUJNIK ODPOWIADA" : "BRAK ODPOWIEDZI - sprawdź TX/RX, zasilanie 3.3 V i masę",
            (unsigned)pingBytes, pingBytes ? ", odpowiedź: " : "", pingBytes ? pingText : "");
  printConfig();
  if (cfgNote[0]) serialLog("[C4001] przy starcie zmieniono: %s\n", cfgNote);
  serialLog("Polecenia (Enter): ?  f0|f1 (mikroruchy)  t<n> (próg)  r<min> <max> (zakres m)  raw (podgląd ramek)\n");
  serialLog("Telemetria co 1 s (klatki = licznik animacji; rośnie, dopóki pętla chodzi):\n");
}

void bootMessage(const char* msg) {
  tft.fillRect(0, 0, 220, 20, COLOR_BLACK);
  tft.setTextSize(2);
  tft.setTextColor(COLOR_WHITE);
  tft.setCursor(2, 2);
  tft.print(msg);
}

void setup() {
  Serial.begin(115200);

  // Dotyk dzieli magistralę SPI z ekranem – wyłączamy go; podświetlenie włączamy
  pinMode(TOUCH_CS, OUTPUT);
  digitalWrite(TOUCH_CS, HIGH);
  pinMode(TFT_BL, OUTPUT);
  digitalWrite(TFT_BL, HIGH);

  tft.init(240, 320);        // ST7789 320x240
  tft.setRotation(1);        // poziomo; zmień na 3, jeśli obraz jest odwrócony
  tft.fillScreen(COLOR_BLACK);
  drawGrid();
  bootMessage("Start czujnika...");

  Serial2.setRxBufferSize(1024);     // większy bufor UART (musi być przed begin)
  while (!radar.begin()) {
    delay(1000);             // (biblioteka zawsze zwraca true, więc tu się nie zatrzymamy)
  }
  delay(400);
  sensorPing();                      // diagnostyka: czy czujnik w ogóle odpowiada
  radar.setSensorMode(eSpeedMode);   // tryb pomiaru odległości i prędkości

  bootMessage("Konfiguracja...");
  readSensorConfig();                // co czujnik ma zapisane (zakres, próg, mikroruchy)
  applyDesiredConfig();              // popraw tylko to, co się różni od WANT_*

  while (Serial2.available()) Serial2.read();
  rxLen = 0;
  tft.fillRect(0, 0, 220, 20, COLOR_BLACK);
  drawGrid();
}

void loop() {
  // 0. Raport na Serial po podłączeniu Serial Monitora
  bool hostUp = Serial;
  if (hostUp && !hostWasUp) printSetupReport();
  hostWasUp = hostUp;

  // 1. Ramki z czujnika (czytane w każdym obiegu pętli), stożek z falą, stan celu
  pollSensor();
  stepWave();
  frames++;
  pollSensor();
  updateTarget();
  handleSerialInput();

  // 2. Telemetria na Serial co 1 s (jedna linia = jedno wywołanie, żeby nie powstawały połówki linii)
  static unsigned long lastBeat = 0, prevFrames = 0, prevTarget = 0, prevEmpty = 0;
  if (millis() - lastBeat >= 1000) {
    lastBeat = millis();
    unsigned long dF = nFrames - prevFrames, dT = nTargetFrames - prevTarget, dE = nEmptyFrames - prevEmpty;
    prevFrames = nFrames; prevTarget = nTargetFrames; prevEmpty = nEmptyFrames;
    if (targetPresent())
      serialLog("[%5lus] klatki: %lu | ramki czujnika/s: %lu (z celem %lu, bez %lu) | pominięte linie: %lu | CEL: %.2f m, %.2f m/s, energia %lu (ramka z celem %lu ms temu)\n",
                millis() / 1000, frames, dF, dT, dE, outDropped,
                tgtRange, tgtSpeed, (unsigned long)tgtEnergy, millis() - lastTargetMs);
    else
      serialLog("[%5lus] klatki: %lu | ramki czujnika/s: %lu (z celem %lu, bez %lu) | pominięte linie: %lu | cel: brak%s\n",
                millis() / 1000, frames, dF, dT, dE, outDropped,
                streamAlive() ? "" : " (czujnik nic nie wysyła!)");
  }

  serialPump();              // wysyła do USB tylko tyle, ile się mieści - nigdy nie czeka
  delay(5);
}
