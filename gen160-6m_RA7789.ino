/*
 * ============================================================================
 * ESP32 + Si5351 + TFT ST7789 240x240 SPI + ENKÓDER + POTENCIOMETER
 * Hrubý RF generátor pre predladenie automatického anténneho tunera (ATU)
 * ============================================================================
 *
 * Účel:
 *   Generátor nosnej vlny pre koncový stupeň (PA) a automatický anténny tuner
 *   (ATU) na predladenie antény pred pripojením rádiostanice.
 *
 * Ovládanie:
 *   - Rotačný enkóder (GPIO25/26): voľba amatérskeho pásma ITU Region 1
 *     (160m až 6m, 11 pásiem, kruhové prepínanie; počas TX uzamknuté).
 *   - Tlačidlo enkódera (GPIO27):  PTT – RF výstup CLK0 je zapnutý iba počas
 *     držania tlačidla (aktívne LOW, interný pull-up, 30 ms debounce).
 *   - Potenciometer (GPIO34):      jemné ladenie v rámci zvoleného pásma
 *     s krokom presne 1 kHz (priemerovanie 16 vzoriek + EMA + hysterézia).
 *
 * Opravy oproti pôvodnej verzii (v1.0):
 *   1. Odstránený duplicitný #include (<Si5351.h>) – ostáva iba <si5351.h>.
 *   2. PTT presunuté z GPIO35 (vstup bez pull-upu) na GPIO27 (reálny pull-up).
 *   3. Nulové RF impulzy v RX – set_freq() sa volá až pri zopnutí/držaní PTT.
 *   4. Skutočný časový debounce PTT (30 ms stabilný stav) namiesto vzorkovania.
 *   5. Overenie návratovej hodnoty si5351.init() + neblokujúci fallback OLED.
 *   6. Pridaná konštanta kalibrácie kryštálu SI5351_CORRECTION_PPB.
 *   7. Čisté celočíselné formátovanie frekvencie bez floatu a zalomenia textu.
 *
 * Zmeny vo verzii 3.0 (prechod na farebný TFT):
 *   1. OLED SSD1306 128x64 (I2C) nahradený farebným TFT ST7789 240x240 (SPI).
 *      I2C 21/22 ostáva iba pre Si5351.
 *   2. Knižnica Adafruit ST7735 and ST7789 Library – bez úprav User_Setup.h.
 *   3. Podpora modulov bez CS (7 pinov, SPI_MODE3) aj s CS (8 pinov, SPI_MODE0)
 *      – prepínač TFT_MODULE_HAS_CS nižšie.
 *   4. Kreslenie do pamäťového plátna GFXcanvas16 (bez blikania), prenos na
 *      displej po pásoch – medzi pásmi sa znova kontroluje PTT, aby
 *      prekreslenie nezdržalo zapnutie/vypnutie RF. (Nahradené vo v3.1.)
 *   5. Farebné rozlíšenie RX (zelená) / TX (červená), ukazovateľ polohy
 *      frekvencie v pásme, samostatná chybová obrazovka Si5351.
 *
 * Zmeny vo verzii 3.1 (odstránenie blikania):
 *   1. Celé plátno 240x240 (115 200 B) odstránené – na klasickom ESP32 sa
 *      taký veľký súvislý blok pamäte nepodarí alokovať, preto sa kreslilo
 *      priamo na displej a fillScreen() pri každej zmene zmazal celú obrazovku.
 *   2. Hlavná obrazovka sa nakreslí celá iba raz po štarte. Potom sa
 *      prekresľujú iba časti, ktoré sa zmenili:
 *      - zmena frekvencie: iba zmenené číslice frekvencie (pevná pozícia,
 *        nepriehľadné pozadie, bez mazania plochy) a ukazovateľ polohy,
 *      - zmena pásma: hlavička, frekvencia a ukazovateľ,
 *      - zmena RX/TX: farba frekvencie, ukazovateľ, informačný riadok a stavový pruh.
 *   3. Ukazovateľ polohy sa kreslí do malého plátna (220x18 px, ~8 kB)
 *      a prenesie sa naraz – starý jazdec sa zmaže bez blikania.
 *
 * Zapojenie TFT ST7789 240x240:
 *   VCC -> 3V3, GND -> GND
 *   SCL (SCK)  -> GPIO18      SDA (MOSI) -> GPIO23
 *   RES (RST)  -> GPIO17      DC         -> GPIO16
 *   BLK (LED)  -> GPIO4       CS         -> GPIO5 (iba modul s CS pinom)
 *   Pozor: SCL/SDA na module TFT sú SPI signály, NIE I2C!
 *
 * Knižnice (Arduino Library Manager):
 *   - Adafruit ST7735 and ST7789 Library
 *   - Adafruit GFX Library
 *   - Adafruit BusIO (závislosť Adafruit knižníc)
 *   - Etherkit Si5351 (NT7S)
 *
 * Doska: ESP32 Dev Module (esp32:esp32:esp32), Arduino IDE
 *
 * Verzia: 3.1 (ATU pre-tune generátor, TFT ST7789 240x240, bez blikania)
 * ============================================================================
 */

#include <Arduino.h>
#include <Wire.h>
#include <SPI.h>
#include <Adafruit_GFX.h>
#include <Adafruit_ST7789.h>
#include <si5351.h>

// ============================================================================
// DEFINÍCIE PINOV A HARDVÉROVÝCH KONŠTÁNT
// ============================================================================
#define I2C_SDA_PIN          21
#define I2C_SCL_PIN          22
#define I2C_CLOCK_HZ         400000UL

// --- TFT ST7789 240x240 (SPI, hardvérová zbernica VSPI) ---
#define TFT_SCK_PIN          18       // SCL / SCK / CLK na module
#define TFT_MOSI_PIN         23       // SDA / MOSI / DIN na module
#define TFT_DC_PIN           16       // DC / A0 (dáta/príkaz)
#define TFT_RST_PIN          17       // RES / RST
#define TFT_BLK_PIN          4        // BLK / LED (podsvietenie, HIGH = svieti); -1 = BLK priamo na 3V3
#define TFT_CS_PIN_HW        5        // CS – použije sa iba pri module s CS pinom

// --- Výber typu modulu TFT (zmeň iba tento jeden riadok) ---
//   0 = bežný 7-pinový modul 1,3" 240x240 BEZ pinu CS (CS je na module trvalo v LOW)
//       -> CS sa nepoužíva (-1), SPI_MODE3
//   1 = modul S pinom CS (8 pinov) -> CS = GPIO5, SPI_MODE0
#define TFT_MODULE_HAS_CS    0

#if TFT_MODULE_HAS_CS
  #define TFT_CS_PIN         TFT_CS_PIN_HW
  #define TFT_SPI_MODE       SPI_MODE0
#else
  #define TFT_CS_PIN         (-1)
  #define TFT_SPI_MODE       SPI_MODE3
#endif

#define TFT_WIDTH            240
#define TFT_HEIGHT           240
#define TFT_ROTATION         2        // 0..3; 2 = konektor hore, posun 240x240 rieši knižnica
#define TFT_SPI_HZ           40000000UL  // 40 MHz; pri dlhých vodičoch zníž na 27000000UL


#define ENC_CLK_PIN          25       // Enkóder A (interný pull-up)
#define ENC_DT_PIN           26       // Enkóder B (interný pull-up)
#define ENC_SW_PIN           27       // Tlačidlo enkódera = PTT (aktívne LOW)
#define POT_PIN              34       // Potenciometer – ADC1_CH6 (vstup)

// Parametre Si5351
#define SI5351_XTAL_LOAD     SI5351_CRYSTAL_LOAD_8PF
#define SI5351_REF_HZ        0UL      // 0 = predvolený 25 MHz referenčný kryštál
// Kalibračná korekcia v ppb (1 ppm = 1000 ppb); zmeraj čítačom a uprav
#define SI5351_CORRECTION_PPB 0L

// Časovanie a filtrácia
#define PTT_DEBOUNCE_MS      30UL     // Stabilný čas pre debounce PTT
#define POT_POLL_MS          30UL     // Perióda čítania potenciometra
#define ADC_SAMPLES          16       // Počet vzoriek ADC (min+max sa zahodia)
#define ENC_STEPS_PER_DETENT 4        // 4 kvadratúrne prechody = 1 klik enkódera
#define LOOP_DELAY_MS        5UL

// ============================================================================
// FARBY DISPLEJA (RGB565)
// ============================================================================
#define COL_BG          0x0000   // čierne pozadie
#define COL_HEADER_BG   0x10A6   // tmavomodrá hlavička
#define COL_BAND        0xFFE0   // žltá – názov pásma
#define COL_RANGE       0xBDF7   // svetlosivá – rozsah pásma
#define COL_FREQ        0xFFFF   // biela – frekvencia
#define COL_UNIT        0x07FF   // tyrkysová – jednotka MHz
#define COL_BAR_BG      0x39E7   // tmavosivá – dráha ukazovateľa
#define COL_BAR_FG      0x04FF   // modrá – výplň ukazovateľa
#define COL_BAR_MARK    0xFFFF   // biely jazdec ukazovateľa
#define COL_INFO        0xBDF7   // svetlosivá – krok ladenia
#define COL_LOCK        0xFD20   // oranžová – zámok pásma počas TX
#define COL_RX_BG       0x03A0   // zelená – stav RX
#define COL_TX_BG       0xF800   // červená – stav TX
#define COL_STATUS_FG   0xFFFF   // biely text v stavovom pruhu
#define COL_ERR         0xF800   // červená – chyba Si5351
#define COL_ERR_BG      0x3000   // tmavočervená – pozadie chybového hlásenia
#define COL_TITLE       0x07FF   // tyrkysová – úvodná obrazovka

// ============================================================================
// AMATÉRSKE PÁSMA ITU REGION 1 (SLOVENSKO), 160m – 6m
// ============================================================================
struct Band {
  const char* name;
  uint32_t minKhz;
  uint32_t maxKhz;
};

static const Band BANDS[] = {
  { "160m",  1810,  2000 },
  { "80m",   3500,  3800 },
  { "60m",   5352,  5366 },  // 5351,5 – 5366,5 kHz zaokrúhlené na 1 kHz kroky
  { "40m",   7000,  7200 },
  { "30m",  10100, 10150 },
  { "20m",  14000, 14350 },  // Predvolené pásmo po štarte (index 5)
  { "17m",  18068, 18168 },
  { "15m",  21000, 21450 },
  { "12m",  24890, 24990 },
  { "10m",  28000, 29700 },
  { "6m",   50000, 52000 }
};

static const int BAND_COUNT         = sizeof(BANDS) / sizeof(BANDS[0]);
static const int DEFAULT_BAND_INDEX = 5;  // 20m

// ============================================================================
// OBJEKTY A STAVOVÉ PREMENNÉ
// ============================================================================
// Hardvérové SPI (VSPI) s vlastnými pinmi; CS = -1 pri module bez CS
Adafruit_ST7789 tft(&SPI, TFT_CS_PIN, TFT_DC_PIN, TFT_RST_PIN);
// Malé plátno iba pre ukazovateľ polohy v pásme (220x18 px = 7 920 B),
// aby sa ukazovateľ preniesol naraz a starý jazdec nezanechal stopu
#define BAR_CV_X   10
#define BAR_CV_Y   141      // jazdec presahuje rámček o 3 px hore aj dole
#define BAR_CV_W   220
#define BAR_CV_H   18
GFXcanvas16 barCanvas(BAR_CV_W, BAR_CV_H);
static bool barCanvasOk = false;

// Veľká frekvencia: veľkosť 6, vždy 6 znakov "%2u.%03u" na pevnej pozícii
#define FREQ_SIZE    6
#define FREQ_CHARS   6
#define FREQ_CELL_W  (6 * FREQ_SIZE)   // šírka jedného znaku vrátane medzery
#define FREQ_X       13                // ľavý okraj (vycentrované: 120 - (6*36-1)/2)
#define FREQ_Y       62

Si5351 si5351;

static bool tftOk    = false;
static bool si5351Ok = false;

// Kvadratúrna stavová tabuľka (Grayov kód: (starý << 2) | nový)
static const int8_t QEM_TABLE[16] = {
   0, -1,  1,  0,
   1,  0,  0, -1,
  -1,  0,  0,  1,
   0,  1, -1,  0
};

static portMUX_TYPE encMux = portMUX_INITIALIZER_UNLOCKED;
static volatile uint8_t encPrevState = 0;
static volatile int32_t encStepAccum = 0;

// Stav generátora
static int      bandIndex      = DEFAULT_BAND_INDEX;
static uint32_t targetFreqKhz  = BANDS[DEFAULT_BAND_INDEX].minKhz;
static uint32_t lastTxFreqKhz  = 0;
static bool     txActive       = false;

// Debounce PTT
static bool          lastRawPtt      = false;
static bool          debouncedPtt    = false;
static unsigned long pttLastChangeMs = 0;

// Filtrácia ADC potenciometra
static bool          emaInitialized  = false;
static int32_t       emaAdc          = 0;
static int32_t       lastAcceptedAdc = -1000;
static unsigned long lastPotPollMs   = 0;

// Stav displeja (prekresľujeme iba pri zmene)
static int      dispBandIndex = -1;
static uint32_t dispFreqKhz   = 0;
static bool     dispTxActive  = false;
static bool     dispSi5351Ok  = false;

// Naposledy zobrazený text frekvencie a jeho farba (prepisujú sa len zmenené znaky)
static char     dispFreqText[FREQ_CHARS + 1] = "";
static uint16_t dispFreqColor = 0;

// ============================================================================
// ISR – KVADRATÚRNE DEKÓDOVANIE ROTAČNÉHO ENKÓDERA
// ============================================================================
void IRAM_ATTR onEncoderISR() {
  uint8_t a = (uint8_t)digitalRead(ENC_CLK_PIN);
  uint8_t b = (uint8_t)digitalRead(ENC_DT_PIN);
  uint8_t curr = (uint8_t)((a << 1) | b);

  portENTER_CRITICAL_ISR(&encMux);
  uint8_t idx = (uint8_t)((encPrevState << 2) | curr);
  encStepAccum += QEM_TABLE[idx];
  encPrevState = curr;
  portEXIT_CRITICAL_ISR(&encMux);
}

// ============================================================================
// POMOCNÉ FUNKCIE – ADC, MAPOVANIE FREKVENCIE, RF VÝSTUP
// ============================================================================
static int32_t readFilteredAdc() {
  int32_t sum = 0;
  int32_t minVal = 4096;
  int32_t maxVal = -1;

  for (int i = 0; i < ADC_SAMPLES; i++) {
    int32_t v = analogRead(POT_PIN);
    sum += v;
    if (v < minVal) minVal = v;
    if (v > maxVal) maxVal = v;
  }
  int32_t trimmedAvg = (sum - minVal - maxVal) / (ADC_SAMPLES - 2);

  if (!emaInitialized) {
    emaAdc = trimmedAvg;
    emaInitialized = true;
  } else {
    emaAdc = (emaAdc * 3 + trimmedAvg + 2) / 4;
  }
  return emaAdc;
}

static uint32_t mapAdcToBandKhz(int32_t adcVal, const Band& b) {
  if (adcVal < 0) adcVal = 0;
  if (adcVal > 4095) adcVal = 4095;
  uint32_t span = b.maxKhz - b.minKhz;
  uint32_t offset = (uint32_t)(((uint64_t)adcVal * span + 2047ULL) / 4095ULL);
  return b.minKhz + offset;
}

static int32_t bandAdcHysteresis(const Band& b) {
  uint32_t span = b.maxKhz - b.minKhz;
  if (span >= 1000U) return 2;
  if (span >= 300U)  return 4;
  return 10;
}

static void applySi5351TxFreq(uint32_t freqKhz) {
  if (!si5351Ok) return;
  uint64_t freqCentiHz = (uint64_t)freqKhz * 100000ULL;  // kHz -> 0.01 Hz
  si5351.set_freq(freqCentiHz, SI5351_CLK0);
  lastTxFreqKhz = freqKhz;
}

// ============================================================================
// PTT – ČASOVÝ DEBOUNCE (volá sa v loop() aj medzi pásmi prenosu na TFT)
// ============================================================================
static void servicePtt() {
  unsigned long now = millis();
  bool rawPtt = (digitalRead(ENC_SW_PIN) == LOW);
  if (rawPtt != lastRawPtt) {
    lastRawPtt = rawPtt;
    pttLastChangeMs = now;
  }
  if ((now - pttLastChangeMs) >= PTT_DEBOUNCE_MS) {
    debouncedPtt = lastRawPtt;
  }
}

// Okamžité vypnutie RF, ak bolo PTT uvoľnené počas kreslenia na TFT.
// Zapnutie TX a ladenie ostáva v loop() (rovnaká logika ako vo v2.0).
static void servicePttDuringDraw() {
  if (!txActive) return;
  servicePtt();
  if (!debouncedPtt) {
    if (si5351Ok) {
      si5351.output_enable(SI5351_CLK0, 0);
    }
    txActive = false;
    Serial.println(F("TX VYPNUTY"));
  }
}

// ============================================================================
// DISPLEJ TFT ST7789 – PRIAME KRESLENIE, PREKRESĽUJÚ SA LEN ZMENENÉ ČASTI
// ============================================================================

// Vypíše text so zadanou veľkosťou; align: 0 = x je ľavý okraj,
// 1 = x je stred, 2 = x je pravý okraj. y je horný okraj textu.
static void drawText(const char* s, int16_t x, int16_t y, uint8_t size,
                     uint16_t color, uint8_t align) {
  int16_t bx, by;
  uint16_t bw, bh;
  tft.setTextSize(size);
  tft.setTextColor(color);
  tft.getTextBounds(s, 0, y, &bx, &by, &bw, &bh);
  int16_t cx = x;
  if (align == 1)      cx = x - (int16_t)(bw / 2) - bx;
  else if (align == 2) cx = x - (int16_t)bw - bx;
  tft.setCursor(cx, y);
  tft.print(s);
}

// Úvodná obrazovka (rovnaké informácie ako na pôvodnom OLED)
static void drawSplash() {
  tft.fillScreen(COL_BG);
  tft.fillRect(0, 0, TFT_WIDTH, 6, COL_TITLE);
  tft.fillRect(0, TFT_HEIGHT - 6, TFT_WIDTH, 6, COL_TITLE);
  drawText("Si5351 ATU", 120, 40, 4, COL_TITLE, 1);
  drawText("Generator", 120, 82, 4, COL_TITLE, 1);
  drawText("TFT ST7789 240x240", 120, 124, 2, COL_RANGE, 1);
  tft.drawFastHLine(30, 150, 180, COL_BAR_BG);
  drawText("Pasma: 160m - 6m", 120, 160, 2, COL_FREQ, 1);
  drawText("Enkoder: pasmo + PTT", 120, 184, 2, COL_FREQ, 1);
  drawText("Pot: ladenie 1 kHz", 120, 208, 2, COL_FREQ, 1);
}

// --- Hlavička (y=0..53): pásmo v strede, pod ním rozsah pásma ---
static void drawHeader() {
  const Band& b = BANDS[bandIndex];
  char buf[32];
  tft.fillRect(0, 0, TFT_WIDTH, 54, COL_HEADER_BG);
  drawText(b.name, 120, 3, 4, COL_BAND, 1);
  snprintf(buf, sizeof(buf), "%u.%03u-%u.%03u MHz",
           (unsigned)(b.minKhz / 1000U), (unsigned)(b.minKhz % 1000U),
           (unsigned)(b.maxKhz / 1000U), (unsigned)(b.maxKhz % 1000U));
  drawText(buf, 120, 37, 2, COL_RANGE, 1);
}

// --- Veľká frekvencia (veľkosť 6 = 36x48 px) ---
// Každý znak má pevnú pozíciu. Ak force == false, prepíšu sa iba znaky,
// ktoré sa zmenili; znak sa kreslí s nepriehľadným pozadím, takže plocha
// sa nemaže a nič nebliká.
static void drawFrequency(bool force) {
  char buf[16];   // väčší buffer kvôli kontrole pretečenia snprintf
  snprintf(buf, sizeof(buf), "%2u.%03u",
           (unsigned)(targetFreqKhz / 1000U),
           (unsigned)(targetFreqKhz % 1000U));
  uint16_t color = txActive ? COL_BAND : COL_FREQ;
  if (force || color != dispFreqColor) {
    force = true;   // zmena farby (RX/TX) -> prepísať všetky znaky
  }
  tft.setTextSize(FREQ_SIZE);
  tft.setTextColor(color, COL_BG);
  for (int i = 0; i < FREQ_CHARS; i++) {
    if (force || buf[i] != dispFreqText[i]) {
      tft.drawChar(FREQ_X + i * FREQ_CELL_W, FREQ_Y, (unsigned char)buf[i],
                   color, COL_BG, FREQ_SIZE);
    }
  }
  memcpy(dispFreqText, buf, FREQ_CHARS);   // text má vždy presne 6 znakov
  dispFreqColor = color;
}

// --- Ukazovateľ polohy frekvencie v rozsahu pásma (y=144..155) ---
// Kreslí sa do malého plátna a prenesie naraz (bez blikania, starý jazdec
// sa prepíše). Ak by sa plátno nepodarilo alokovať, kreslí sa priamo.
static void drawBar() {
  const Band& b = BANDS[bandIndex];
  Adafruit_GFX* g = barCanvasOk ? (Adafruit_GFX*)&barCanvas : (Adafruit_GFX*)&tft;
  // posun súradníc: na plátne je ľavý horný roh ukazovateľa v (0,0)
  const int16_t ox = barCanvasOk ? -BAR_CV_X : 0;
  const int16_t oy = barCanvasOk ? -BAR_CV_Y : 0;

  const int16_t barX = 10, barY = 144, barW = 220, barH = 12;
  if (barCanvasOk) {
    barCanvas.fillScreen(COL_BG);   // zmaže aj starý jazdec (iba v pamäti)
  } else {
    tft.fillRect(BAR_CV_X, BAR_CV_Y, BAR_CV_W, BAR_CV_H, COL_BG);
  }
  g->drawRect(barX + ox, barY + oy, barW, barH, COL_RANGE);
  g->fillRect(barX + 1 + ox, barY + 1 + oy, barW - 2, barH - 2, COL_BAR_BG);
  uint32_t span = b.maxKhz - b.minKhz;
  int16_t innerW = barW - 2;
  int16_t pos = 0;
  if (span > 0 && targetFreqKhz > b.minKhz) {
    pos = (int16_t)(((uint64_t)(targetFreqKhz - b.minKhz) * (uint32_t)(innerW - 1)) / span);
  }
  if (pos > 0) {
    g->fillRect(barX + 1 + ox, barY + 1 + oy, pos + 1, barH - 2, txActive ? COL_TX_BG : COL_BAR_FG);
  }
  int16_t markX = barX + 1 + pos - 1;
  if (markX < barX + 1) markX = barX + 1;
  if (markX > barX + barW - 4) markX = barX + barW - 4;
  g->fillRect(markX + ox, barY - 3 + oy, 3, barH + 6, COL_BAR_MARK);

  if (barCanvasOk) {
    tft.drawRGBBitmap(BAR_CV_X, BAR_CV_Y, barCanvas.getBuffer(), BAR_CV_W, BAR_CV_H);
  }
}

// --- Informačný riadok (y=160..195): chyba / zámok / krok ---
static void drawInfo() {
  tft.fillRect(0, 160, TFT_WIDTH, 36, COL_BG);
  if (!si5351Ok) {
    // Text "CHYBA: Si5351 nenajd." sa pri veľkosti 2 nezmestí do 240 px,
    // preto je rozdelený na dva riadky
    tft.fillRoundRect(6, 160, 228, 36, 6, COL_ERR_BG);
    tft.drawRoundRect(6, 160, 228, 36, 6, COL_ERR);
    drawText("CHYBA: Si5351", 120, 162, 2, COL_FREQ, 1);
    drawText("nenajdeny!", 120, 179, 2, COL_FREQ, 1);
  } else if (txActive) {
    // Oba texty vedľa seba vo veľkosti 2 sa nezmestia -> jeden riadok v strede
    drawText("1 kHz  LOCK: PASMO", 120, 170, 2, COL_LOCK, 1);
  } else {
    drawText("Krok: 1 kHz", 10, 170, 2, COL_INFO, 0);
    drawText("8 mA", 230, 170, 2, COL_INFO, 2);
  }
}

// --- Stavový pruh (y=198..239): RX zelený / TX červený ---
static void drawStatus() {
  if (txActive) {
    tft.fillRect(0, 198, TFT_WIDTH, 42, COL_TX_BG);
    drawText("TX", 12, 203, 4, COL_STATUS_FG, 0);
    // Dlhý text vpravo by prekryl "TX" -> dva riadky
    drawText("RF", 230, 202, 2, COL_STATUS_FG, 2);
    drawText("ZAPNUTY!", 230, 220, 2, COL_STATUS_FG, 2);
  } else {
    tft.fillRect(0, 198, TFT_WIDTH, 42, COL_RX_BG);
    drawText("RX", 12, 203, 4, COL_STATUS_FG, 0);
    // Dlhý text vpravo by prekryl "RX" -> dva riadky
    drawText("RF VYPNUTY", 230, 202, 2, COL_STATUS_FG, 2);
    drawText("(PTT)", 230, 220, 2, COL_STATUS_FG, 2);
  }
}

// Celá hlavná obrazovka – iba raz po štarte (alebo pri force)
static void drawMainScreen() {
  tft.fillScreen(COL_BG);
  tft.setTextWrap(false);
  drawHeader();
  drawFrequency(true);
  drawText("MHz", 120, 114, 3, COL_UNIT, 1);
  drawBar();
  drawInfo();
  drawStatus();
}

// Aktualizácia displeja iba pri zmene – prekreslí sa len to, čo sa zmenilo
static void updateDisplay(bool force) {
  if (!tftOk) return;
  if (force) {
    dispBandIndex = bandIndex;
    dispFreqKhz   = targetFreqKhz;
    dispTxActive  = txActive;
    dispSi5351Ok  = si5351Ok;
    drawMainScreen();
    return;
  }
  if (dispBandIndex == bandIndex &&
      dispFreqKhz   == targetFreqKhz &&
      dispTxActive  == txActive &&
      dispSi5351Ok  == si5351Ok) {
    return;
  }

  bool bandChanged  = (dispBandIndex != bandIndex);
  bool freqChanged  = (dispFreqKhz   != targetFreqKhz);
  bool txChanged    = (dispTxActive  != txActive);
  bool errorChanged = (dispSi5351Ok  != si5351Ok);

  dispBandIndex = bandIndex;
  dispFreqKhz   = targetFreqKhz;
  dispTxActive  = txActive;
  dispSi5351Ok  = si5351Ok;

  if (bandChanged) {
    drawHeader();
    servicePttDuringDraw();
  }
  if (bandChanged || freqChanged || txChanged) {
    // pri zmene pásma alebo frekvencie sa prepíšu len zmenené číslice;
    // pri zmene RX/TX sa pre zmenu farby prepíšu všetky
    drawFrequency(false);
    drawBar();
    servicePttDuringDraw();
  }
  if (txChanged || errorChanged) {
    drawInfo();
    if (txChanged) {
      drawStatus();
    }
  }
}

// ============================================================================
// SETUP – INICIALIZÁCIA
// ============================================================================
void setup() {
  Serial.begin(115200);
  Serial.println(F("=== ESP32 + Si5351 ATU Pre-Tune Generator v3.1 (TFT ST7789) ==="));

  // I2C zbernica 400 kHz (iba Si5351)
  Wire.begin(I2C_SDA_PIN, I2C_SCL_PIN);
  Wire.setClock(I2C_CLOCK_HZ);

  // Piny enkódera, PTT a potenciometra
  pinMode(ENC_CLK_PIN, INPUT_PULLUP);
  pinMode(ENC_DT_PIN,  INPUT_PULLUP);
  pinMode(ENC_SW_PIN,  INPUT_PULLUP);
  pinMode(POT_PIN,     INPUT);

  analogReadResolution(12);
  analogSetPinAttenuation(POT_PIN, ADC_11db);

  // Počiatočný stav enkódera a pripojenie prerušení
  encPrevState = (uint8_t)(((uint8_t)digitalRead(ENC_CLK_PIN) << 1) |
                            (uint8_t)digitalRead(ENC_DT_PIN));
  attachInterrupt(digitalPinToInterrupt(ENC_CLK_PIN), onEncoderISR, CHANGE);
  attachInterrupt(digitalPinToInterrupt(ENC_DT_PIN),  onEncoderISR, CHANGE);

  // Inicializácia TFT ST7789 (SPI displej nevracia potvrdenie, preto tftOk = true)
  SPI.begin(TFT_SCK_PIN, -1, TFT_MOSI_PIN, TFT_CS_PIN);
  tft.init(TFT_WIDTH, TFT_HEIGHT, TFT_SPI_MODE);
  tft.setSPISpeed(TFT_SPI_HZ);
  tft.setRotation(TFT_ROTATION);
  tft.fillScreen(COL_BG);
  tftOk = true;
#if TFT_BLK_PIN >= 0
  pinMode(TFT_BLK_PIN, OUTPUT);
  digitalWrite(TFT_BLK_PIN, HIGH);   // zapnutie podsvietenia až po vyčistení displeja
#endif

  barCanvasOk = (barCanvas.getBuffer() != NULL);
  tft.setTextWrap(false);
  if (!barCanvasOk) {
    Serial.println(F("UPOZORNENIE: plátno ukazovateľa sa nepodarilo alokovat, kreslim ho priamo."));
  }
  Serial.printf("TFT ST7789 240x240: CS=%d, SPI mode %d\n",
                (int)TFT_CS_PIN, (TFT_SPI_MODE == SPI_MODE3) ? 3 : 0);

  // Úvodná obrazovka 1,2 s
  drawSplash();
  delay(1200);

  // Inicializácia Si5351 s overením prítomnosti
  si5351Ok = si5351.init(SI5351_XTAL_LOAD, SI5351_REF_HZ, SI5351_CORRECTION_PPB);
  if (si5351Ok) {
    si5351.drive_strength(SI5351_CLK0, SI5351_DRIVE_8MA);
    si5351.output_enable(SI5351_CLK0, 0);
    si5351.output_enable(SI5351_CLK1, 0);
    si5351.output_enable(SI5351_CLK2, 0);
    Serial.println(F("Si5351 inicializovany (CLK0 8 mA, vystupy vypnute)."));
  } else {
    Serial.println(F("CHYBA: Si5351 na I2C 0x60 neodpoveda! TX blokovany."));
  }

  // Počiatočné načítanie potenciometra a vykreslenie obrazovky
  int32_t initAdc = readFilteredAdc();
  lastAcceptedAdc = initAdc;
  targetFreqKhz   = mapAdcToBandKhz(initAdc, BANDS[bandIndex]);
  updateDisplay(true);
}

// ============================================================================
// LOOP – HLAVNÁ SLUČKA
// ============================================================================
void loop() {
  unsigned long now = millis();
  bool forcePotMap = false;

  // 1. Časový debounce PTT tlačidla (aktívne LOW)
  servicePtt();

  // 2. Spracovanie krokov enkódera (počas TX uzamknuté!)
  int32_t detents = 0;
  portENTER_CRITICAL(&encMux);
  if (txActive) {
    encStepAccum = 0;  // Zámok pásma počas vysielania
  } else if (encStepAccum >= ENC_STEPS_PER_DETENT ||
             encStepAccum <= -ENC_STEPS_PER_DETENT) {
    detents = encStepAccum / ENC_STEPS_PER_DETENT;
    encStepAccum -= detents * ENC_STEPS_PER_DETENT;
  }
  portEXIT_CRITICAL(&encMux);

  if (detents != 0) {
    int nextBand = (bandIndex + (int)detents) % BAND_COUNT;
    if (nextBand < 0) nextBand += BAND_COUNT;
    bandIndex = nextBand;
    forcePotMap = true;
    Serial.printf("Pasmo: %s (%u - %u kHz)\n",
                  BANDS[bandIndex].name,
                  (unsigned)BANDS[bandIndex].minKhz,
                  (unsigned)BANDS[bandIndex].maxKhz);
  }

  // 3. Čítanie potenciometra a mapovanie po 1 kHz
  if (forcePotMap || (now - lastPotPollMs) >= POT_POLL_MS) {
    lastPotPollMs = now;
    int32_t adcVal = readFilteredAdc();
    int32_t hyst   = bandAdcHysteresis(BANDS[bandIndex]);
    bool atEdge    = (adcVal <= 2 || adcVal >= 4093);

    if (forcePotMap || atEdge || abs(adcVal - lastAcceptedAdc) >= hyst) {
      uint32_t newFreqKhz = mapAdcToBandKhz(adcVal, BANDS[bandIndex]);
      if (forcePotMap || newFreqKhz != targetFreqKhz) {
        lastAcceptedAdc = adcVal;
        targetFreqKhz   = newFreqKhz;
        Serial.printf("Frekvencia: %u kHz (%u.%03u MHz)\n",
                      (unsigned)targetFreqKhz,
                      (unsigned)(targetFreqKhz / 1000U),
                      (unsigned)(targetFreqKhz % 1000U));
      }
    }
  }

  // 4. Riadenie RF výstupu Si5351 bez nežiaducich impulzov
  bool wantTx = debouncedPtt && si5351Ok;
  if (wantTx && !txActive) {
    // Prechod RX -> TX: najprv nastav frekvenciu, potom zapni CLK0
    applySi5351TxFreq(targetFreqKhz);
    si5351.output_enable(SI5351_CLK0, 1);
    txActive = true;
    Serial.printf("TX ZAPNUTY: %u kHz\n", (unsigned)targetFreqKhz);
  } else if (!wantTx && txActive) {
    // Prechod TX -> RX: okamžite vypni CLK0
    if (si5351Ok) {
      si5351.output_enable(SI5351_CLK0, 0);
    }
    txActive = false;
    Serial.println(F("TX VYPNUTY"));
  } else if (txActive && targetFreqKhz != lastTxFreqKhz) {
    // Doladenie počas držania PTT
    applySi5351TxFreq(targetFreqKhz);
  }

  // 5. Aktualizácia TFT (obraz sa pripraví iba pri zmene stavu alebo frekvencie)
  updateDisplay(false);

  delay(LOOP_DELAY_MS);
}
