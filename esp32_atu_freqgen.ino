/*
 * ============================================================================
 * ESP32 + Si5351 + OLED 128x64 + ENKÓDER + POTENCIOMETER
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
 * Knižnice (Arduino Library Manager):
 *   - Adafruit SSD1306
 *   - Adafruit GFX Library
 *   - Etherkit Si5351 (NT7S)
 *
 * Verzia: 2.0 (ATU pre-tune generátor)
 * ============================================================================
 */

#include <Arduino.h>
#include <Wire.h>
#include <Adafruit_GFX.h>
#include <Adafruit_SSD1306.h>
#include <si5351.h>

// ============================================================================
// DEFINÍCIE PINOV A HARDVÉROVÝCH KONŠTÁNT
// ============================================================================
#define I2C_SDA_PIN          21
#define I2C_SCL_PIN          22
#define I2C_CLOCK_HZ         400000UL

#define SCREEN_WIDTH         128
#define SCREEN_HEIGHT        64
#define OLED_RESET           -1
#define OLED_I2C_ADDR        0x3C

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
Adafruit_SSD1306 display(SCREEN_WIDTH, SCREEN_HEIGHT, &Wire, OLED_RESET);
Si5351 si5351;

static bool oledOk   = false;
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
// POMOCNÉ FUNKCIE – ADC, MAPOVANIE FREKVENCIE, RF VÝSTUP, OLED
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

static void updateDisplay(bool force) {
  if (!oledOk) return;
  if (!force &&
      dispBandIndex == bandIndex &&
      dispFreqKhz   == targetFreqKhz &&
      dispTxActive  == txActive &&
      dispSi5351Ok  == si5351Ok) {
    return;
  }

  dispBandIndex = bandIndex;
  dispFreqKhz   = targetFreqKhz;
  dispTxActive  = txActive;
  dispSi5351Ok  = si5351Ok;

  const Band& b = BANDS[bandIndex];
  char buf[24];

  display.clearDisplay();
  display.setTextWrap(false);

  // Riadok 1 (veľkosť 1, y=0): Pásmo a rozsah (max 21 znakov = 126 px)
  display.setTextSize(1);
  display.setTextColor(SSD1306_WHITE);
  display.setCursor(0, 0);
  snprintf(buf, sizeof(buf), "%-3s %u.%03u-%u.%03u MHz",
           b.name,
           (unsigned)(b.minKhz / 1000U), (unsigned)(b.minKhz % 1000U),
           (unsigned)(b.maxKhz / 1000U), (unsigned)(b.maxKhz % 1000U));
  display.print(buf);

  // Riadok 2 (veľkosť 2, y=16): Veľká frekvencia v MHz (10 znakov = 120 px)
  display.setTextSize(2);
  display.setCursor(4, 16);
  snprintf(buf, sizeof(buf), "%2u.%03u MHz",
           (unsigned)(targetFreqKhz / 1000U),
           (unsigned)(targetFreqKhz % 1000U));
  display.print(buf);

  // Riadok 3 (veľkosť 1, y=38): Krok a stav hardvéru / zámku
  display.setTextSize(1);
  display.setCursor(0, 38);
  if (!si5351Ok) {
    display.print(F("CHYBA: Si5351 nenajd."));
  } else if (txActive) {
    display.print(F("Krok:1kHz  LOCK:PASMO"));
  } else {
    display.print(F("Krok: 1 kHz     8 mA"));
  }

  // Spodný stavový riadok (y=50..63): RX normálne / TX inverzný biely pruh
  if (txActive) {
    display.fillRect(0, 50, SCREEN_WIDTH, 14, SSD1306_WHITE);
    display.setTextColor(SSD1306_BLACK);
    display.setCursor(19, 53);
    display.print(F("TX  RF ZAPNUTY!"));
  } else {
    display.drawFastHLine(0, 49, SCREEN_WIDTH, SSD1306_WHITE);
    display.setTextColor(SSD1306_WHITE);
    display.setCursor(4, 53);
    display.print(F("RX  RF VYPNUTY (PTT)"));
  }

  display.display();
}

// ============================================================================
// SETUP – INICIALIZÁCIA
// ============================================================================
void setup() {
  Serial.begin(115200);
  Serial.println(F("=== ESP32 + Si5351 ATU Pre-Tune Generator v2.0 ==="));

  // I2C zbernica 400 kHz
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

  // Inicializácia OLED (neblokujúca – pri chýbajúcom displeji pokračuje)
  oledOk = display.begin(SSD1306_SWITCHCAPVCC, OLED_I2C_ADDR);
  if (oledOk) {
    display.clearDisplay();
    display.setTextWrap(false);
    display.setTextColor(SSD1306_WHITE);
    display.setTextSize(1);
    display.setCursor(0, 0);
    display.println(F("Si5351 ATU Generator"));
    display.println(F("Pasma: 160m - 6m"));
    display.println(F("Enkoder: pasmo + PTT"));
    display.println(F("Pot: ladenie 1 kHz"));
    display.display();
    delay(1200);
  } else {
    Serial.println(F("UPOZORNENIE: OLED 0x3C nenajdeny, pokracujem bez displeja."));
  }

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
  bool rawPtt = (digitalRead(ENC_SW_PIN) == LOW);
  if (rawPtt != lastRawPtt) {
    lastRawPtt = rawPtt;
    pttLastChangeMs = now;
  }
  if ((now - pttLastChangeMs) >= PTT_DEBOUNCE_MS) {
    debouncedPtt = lastRawPtt;
  }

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

  // 5. Aktualizácia OLED (iba pri zmene stavu alebo frekvencie)
  updateDisplay(false);

  delay(LOOP_DELAY_MS);
}
