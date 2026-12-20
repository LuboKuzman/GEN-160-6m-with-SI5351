#include <si5351.h>

/*
 * ========================================================
 * PROGRAM PRE ESP32 + OLED 128x64 I2C + Si5351 + POT + TLAČIDLO
 * ========================================================
 *
 * Popis projektu:
 * - ESP32 ovláda Si5351 cez I2C (rovnaká zbernica ako OLED)
 * - Potenciometer (na ADC pine) nastavuje frekvenciu od 1,800 MHz do 54,000 MHz
 * - OLED displej 128x64 zobrazuje aktuálnu frekvenciu a stav výstupu
 * - Tlačidlo (PTT štýl) – výstup Si5351 je ZAPNUTÝ iba keď je tlačidlo stlačené
 *   (inak je výstup úplne vypnutý – na CLK0 nie je žiadny signál)
 * - Frekvencia sa aktualizuje plynulo podľa potenciometra
 * - Extenzívne komentáre a ochrana proti zbytočnému zápisu do Si5351 (I2C traffic)
 *
 * Použité knižnice (nainštaluj v Arduino IDE → Library Manager):
 *   1. Adafruit SSD1306
 *   2. Adafruit GFX
 *   3. Si5351 (autor: NT7S / etherkit) – https://github.com/etherkit/Si5351Arduino
 *
 * Zapojenie (štandardné piny ESP32):
 *   OLED (128x64 I2C):
 *     VCC → 3.3V
 *     GND → GND
 *     SDA → GPIO21
 *     SCL → GPIO22
 *     Adresa: 0x3C (väčšina modulov)
 *
 *   Si5351 (I2C – rovnaká zbernica):
 *     VCC → 3.3V
 *     GND → GND
 *     SDA → GPIO21
 *     SCL → GPIO22
 *     Výstup: CLK0 (používame tento ako hlavný výstup)
 *     (CLK1 a CLK2 sú vypnuté)
 *
 *   Potenciometer (10kΩ alebo 100kΩ):
 *     ľavý vývod → GND
 *     stredný vývod → GPIO34 (ADC1_CH6)
 *     pravý vývod → 3.3V
 *
 *   Tlačidlo (momentálne, PTT):
 *     jeden vývod → GPIO35
 *     druhý vývod → GND
 *     (interný pull-up v ESP32)
 *
 * Autor: Grok (na základe požiadavky ĽK)
 * Dátum: marec 2026
 * Verzia: 1.0 (s extenzívnymi komentármi)
 * ========================================================
 */

#include <Wire.h>                    // I2C komunikácia
#include <Adafruit_GFX.h>            // Grafická knižnica pre OLED
#include <Adafruit_SSD1306.h>        // Ovládanie SSD1306 OLED
#include <Si5351.h>                  // Ovládanie Si5351 (NT7S / etherkit knižnica)

// ========================================================
// KONŠTANTY A DEFINÍCIE PINOV (môžeš zmeniť podľa potreby)
// ========================================================
#define SCREEN_WIDTH  128            // Šírka OLED v pixeloch
#define SCREEN_HEIGHT 64             // Výška OLED v pixeloch
#define OLED_RESET    -1             // Žiadny reset pin (väčšina modulov ho nemá)
#define OLED_I2C_ADDR 0x3C           // Adresa OLED displeja (0x3C alebo 0x3D)

#define POT_PIN       34             // Potenciometer – ADC pin (GPIO34)
#define BUTTON_PIN    35             // Tlačidlo – GPIO35 (aktívne LOW)

#define FREQ_MIN_HZ   1800000ULL     // Minimálna frekvencia 1.800 MHz
#define FREQ_MAX_HZ   54000000ULL    // Maximálna frekvencia 54.000 MHz

// ========================================================
// OBJEKTY
// ========================================================
Adafruit_SSD1306 display(SCREEN_WIDTH, SCREEN_HEIGHT, &Wire, OLED_RESET);
Si5351 si5351;                       // Inštancia Si5351

// ========================================================
// GLOBÁLNE PREMENÉ (pre plynulú aktualizáciu a debounce)
// ========================================================
uint64_t last_freq_centiHz = 0;      // Posledná nastavená frekvencia (v 0.01 Hz)
bool     last_output_state = false;  // Posledný stav výstupu (true = zapnutý)
unsigned long last_pot_read = 0;     // Čas posledného čítania potenciometra
unsigned long last_debounce_time = 0;// Čas posledného debounce tlačidla
const unsigned long DEBOUNCE_DELAY = 50; // 50 ms debounce pre tlačidlo

// ========================================================
// SETUP – spustí sa raz pri zapnutí
// ========================================================
void setup() {
  // Inicializácia sériového portu (pre debug, môžeš zakomentovať)
  Serial.begin(115200);
  Serial.println(F("=== ESP32 + Si5351 + OLED VFO štart ==="));

  // Inicializácia I2C zbernice (ESP32 default: SDA=21, SCL=22)
  Wire.begin();

  // === OLED inicializácia ===
  if (!display.begin(SSD1306_SWITCHCAPVCC, OLED_I2C_ADDR)) {
    Serial.println(F("OLED inicializácia zlyhala!"));
    while (1);                       // Zastav program ak OLED nefunguje
  }
  display.clearDisplay();
  display.setTextColor(SSD1306_WHITE);
  display.setTextWrap(false);

  // Úvodná obrazovka
  display.setTextSize(1);
  display.setCursor(0, 0);
  display.println(F("Si5351 VFO"));
  display.println(F("1.8 - 54 MHz"));
  display.println(F("Pot: frekvencia"));
  display.println(F("Tlacidlo: PTT"));
  display.display();
  delay(2000);                       // Zobraz úvod 2 sekundy

  // === Si5351 inicializácia ===
  // SI5351_CRYSTAL_LOAD_8PF = typická kapacita kryštálu na module
  // 0, 0 = použije sa interný 25 MHz referenčný oscilátor bez korekcie
  si5351.init(SI5351_CRYSTAL_LOAD_8PF, 0, 0);

  // Nastavenie výkonu výstupu CLK0 na 8 mA (dostatočný pre väčšinu aplikácií)
  si5351.drive_strength(SI5351_CLK0, SI5351_DRIVE_8MA);

  // Vypneme nepotrebné výstupy CLK1 a CLK2 (úplne ich deaktivujeme)
  si5351.output_enable(SI5351_CLK1, 0);
  si5351.output_enable(SI5351_CLK2, 0);

  // Na začiatku vypneme aj hlavný výstup CLK0
  si5351.output_enable(SI5351_CLK0, 0);

  // Inicializácia pinov
  pinMode(POT_PIN, INPUT);           // Potenciometer – analógový vstup
  pinMode(BUTTON_PIN, INPUT_PULLUP); // Tlačidlo s interným pull-up

  Serial.println(F("Inicializácia dokončená – všetko pripravené!"));
}

// ========================================================
// LOOP – hlavný cyklus
// ========================================================
void loop() {
  unsigned long currentMillis = millis();

  // === 1. ČÍTANIE POTENCIOMETRA (každých 50 ms) ===
  if (currentMillis - last_pot_read >= 50) {
    last_pot_read = currentMillis;

    // Prečítame hodnotu z ADC (0 – 4095)
    int potValue = analogRead(POT_PIN);

    // Mapovanie na frekvenciu v Hz (celočíselne, bez floatu pre presnosť)
    // Vzorec: freq = MIN + (MAX - MIN) * pot / 4095
    uint64_t freq_hz = FREQ_MIN_HZ +
                       ((FREQ_MAX_HZ - FREQ_MIN_HZ) * (uint64_t)potValue) / 4095ULL;

    // Si5351 očakáva frekvenciu v jednotkách 0.01 Hz (centiHz)
    uint64_t freq_centiHz = freq_hz * 100ULL;

    // Ak sa frekvencia zmenila o viac ako 500 Hz → aktualizujeme (eliminuje jitter)
    if (llabs((int64_t)freq_centiHz - (int64_t)last_freq_centiHz) > 50000ULL) {
      last_freq_centiHz = freq_centiHz;

      // Nastavíme novú frekvenciu na CLK0
      si5351.set_freq(freq_centiHz, SI5351_CLK0);

      // Dôležité: po každom set_freq() sa výstup môže automaticky zapnúť
      // → preto hneď znovu nastavíme aktuálny stav výstupu
      si5351.output_enable(SI5351_CLK0, last_output_state);

      Serial.printf("Nová frekvencia: %llu Hz (%.3f MHz)\n", freq_hz, freq_hz / 1000000.0);
    }
  }

  // === 2. ČÍTANIE TLAČIDLA s debounce ===
  bool button_pressed = (digitalRead(BUTTON_PIN) == LOW); // LOW = stlačené

  static bool stable_button_state = false;
  if (currentMillis - last_debounce_time > DEBOUNCE_DELAY) {
    last_debounce_time = currentMillis;
    stable_button_state = button_pressed;
  }

  bool current_output_state = stable_button_state; // výstup zapnutý len keď je tlačidlo stlačené

  // Ak sa stav výstupu zmenil → aktualizujeme Si5351
  if (current_output_state != last_output_state) {
    last_output_state = current_output_state;
    si5351.output_enable(SI5351_CLK0, last_output_state);

    Serial.println(last_output_state ? "VÝSTUP ZAPNUTÝ (PTT)" : "VÝSTUP VYPNUTÝ");
  }

  // === 3. AKTUALIZÁCIA OLED (len pri zmene) ===
  // Zobrazíme vždy, keď sa zmenila frekvencia alebo stav výstupu
  static uint64_t last_displayed_freq = 0;
  static bool last_displayed_output = false;

  if (last_freq_centiHz != last_displayed_freq * 100ULL ||
      last_output_state != last_displayed_output) {

    last_displayed_freq = last_freq_centiHz / 100ULL; // späť na Hz
    last_displayed_output = last_output_state;

    display.clearDisplay();

    // Horný riadok – nadpis
    display.setTextSize(1);
    display.setCursor(4, 2);
    display.setTextColor(SSD1306_WHITE);
    display.print(F("Si5351 VFO"));

    // Veľká frekvencia uprostred (veľkosť 2)
    display.setTextSize(2);
    display.setCursor(0, 20);

    // Formátovanie: X.XXX MHz (napr. 14.175)
    char freq_str[12];
    float freq_mhz = (float)last_displayed_freq / 1000000.0;
    dtostrf(freq_mhz, 6, 3, freq_str); // 6 znakov celkom, 3 desatinné miesta
    display.print(freq_str);
    display.print(F("MHz"));

    // Stav výstupu dole (veľkosť 1)
    display.setTextSize(1);
    display.setCursor(4, 52);
    display.print(F("Vystup: "));
    if (last_output_state) {
      display.setTextColor(SSD1306_WHITE);
      display.print(F("ZAPNUTY"));       // zelené by bolo ideálne, ale OLED je mono
    } else {
      display.setTextColor(SSD1306_WHITE);
      display.print(F("VYPNUTY"));
    }

    display.display(); // vykresliť na displej
  }

  // Malé oneskorenie pre plynulý chod (nezaťažuje CPU)
  delay(10);
}