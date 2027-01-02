# ESP32 + Si5351 ATU predlaďovací generátor (TFT ST7789)

Aktuálny firmvér: [`gen160-6m_RA7789.ino`](gen160-6m_RA7789.ino) — **verzia 3.1** (klasický ESP32, Si5351 na I2C 21/22, farebný TFT ST7789 240×240, bez blikania displeja).

Generátor nosnej vlny na predladenie koncového stupňa (PA) a automatického anténneho tunera (ATU) pred pripojením rádiostanice. Obsluha zvolí pásmo, doladí frekvenciu po 1 kHz a podrží PTT; RF výstup CLK0 je zapnutý iba počas držania tlačidla.

Staršia verzia s OLED SSD1306 128×64 (I2C) ostáva dostupná pod tagom [`v-oled-ssd1306`](https://github.com/LuboKuzman/GEN-160-6m-with-SI5351/tree/v-oled-ssd1306). Vetva [`ESP32-SI5351-RA7789`](https://github.com/LuboKuzman/GEN-160-6m-with-SI5351/tree/ESP32-SI5351-RA7789) obsahuje pôvodný upload verzie 3.1.

## Hardvér

| Diel | Úloha |
| --- | --- |
| ESP32 Dev Module (klasický ESP32) | riadenie, ADC, SPI, I2C |
| Modul Si5351A (25 MHz kryštál, 8 pF) | RF nosná na CLK0, I2C adresa 0x60 |
| TFT ST7789 240×240, 1,3", SPI | farebný displej |
| Rotačný enkóder s tlačidlom | voľba pásma + PTT |
| Potenciometer 10 kΩ | jemné ladenie v pásme |

Napájanie TFT, Si5351 a potenciometra: **3,3 V** zo spoločnej GND s ESP32. PA a ATU majú vlastné napájanie a spoločnú RF zem.

CLK0 dáva obdĺžnik ~3,3 V š-š, 8 mA, s nepárnymi harmonickými. Pred vstupom do PA treba dolnopriepustný filter (LPF) a útlmový / prispôsobovací článok na 50 Ω. Odporúčané: 100 nF z bežca potenciometra (GPIO34) na GND; pri dlhých vodičoch enkódera prípadne 10 nF na CLK/DT.

## Zapojenie (pinout)

I2C (GPIO21/22) používa **iba Si5351**. Piny **SCL/SDA na module TFT sú SPI**, nie I2C — nepripájaj ich na GPIO21/22.

### TFT ST7789 240×240

| Pin modulu | Iné označenie | ESP32 | Poznámka |
| --- | --- | --- | --- |
| VCC | VDD | 3V3 | logika 3,3 V |
| GND | — | GND | spoločná zem |
| SCL | SCK, CLK | GPIO18 | SPI hodiny (VSPI) |
| SDA | MOSI, DIN | GPIO23 | SPI dáta; MISO sa nepoužíva |
| RES | RST | GPIO17 | hardvérový reset |
| DC | A0, RS | GPIO16 | dáta / príkaz |
| BLK | LED, BL | GPIO4 | podsvietenie, HIGH = svieti; alebo priamo na 3V3 a `TFT_BLK_PIN` = `-1` |
| CS | — | GPIO5 | **iba** modul s pinom CS (8 pinov) |

Typ modulu sa nastaví jedným riadkom v sketchi:

- `#define TFT_MODULE_HAS_CS 0` — predvolené, 7-pinový modul **bez CS**, CS = `-1`, `SPI_MODE3`
- `#define TFT_MODULE_HAS_CS 1` — modul **s CS** na GPIO5, `SPI_MODE0`

SPI beží na 40 MHz (`TFT_SPI_HZ`); pri dlhých vodičoch zníž na 27 MHz. Orientácia: `TFT_ROTATION` 0–3, predvolene `2` (konektor hore).

### Si5351, enkóder, potenciometer

| GPIO | Funkcia | Režim v kóde |
| --- | --- | --- |
| 21 | I2C SDA (Si5351) | `Wire.begin(21, 22)`, 400 kHz |
| 22 | I2C SCL (Si5351) | Fast Mode |
| 25 | Enkóder CLK (A) | `INPUT_PULLUP`, prerušenie CHANGE |
| 26 | Enkóder DT (B) | `INPUT_PULLUP`, prerušenie CHANGE |
| 27 | Tlačidlo enkódera = PTT | `INPUT_PULLUP`, aktívne LOW, debounce 30 ms |
| 34 | Potenciometer | vstup ADC1_CH6, 12 bit, `ADC_11db` |

Spoločný vývod enkódera a krajné vývody potenciometra: GND / 3V3 podľa schémy. GPIO34 je vstupný pin bez interného pull-upu.

Schéma: [`schema_st7789.pdf`](schema_st7789.pdf). PDF ešte uvádza názov firmvéru `esp32_freqgen_st7789.ino` a kreslenie v3.0 do celého plátna; aktuálny súbor je `gen160-6m_RA7789.ino` a kreslenie zodpovedá v3.1 nižšie.

## Ovládanie

- **Enkóder (GPIO25/26):** kruhové prepínanie 11 pásiem ITU Region 1 (160 m – 6 m). Štyri kvadratúrne prechody = jeden mechanický klik. Počas TX je zmena pásma uzamknutá.
- **Tlačidlo enkódera (GPIO27):** PTT. CLK0 sa zapne až po 30 ms stabilného stlačenia a vypne sa hneď po uvoľnení.
- **Potenciometer (GPIO34):** ladenie v zvolenom pásme s krokom 1 kHz. Čítanie každých 30 ms: 16 vzoriek, zahodenie min/max, EMA a hysterézia (2 / 4 / 10 LSB podľa šírky pásma). Okraje ADC (≤ 2 a ≥ 4093) hysteréziu obchádzajú, aby šli dosiahnuť hranice pásma.

Po štarte je predvolené pásmo **20 m**. Frekvencia sa mapuje z polohy potenciometra v rozsahu aktuálneho pásma.

V RX sa `set_freq()` nevolá (žiadne RF impulzy). Pri RX→TX sa najprv nastaví frekvencia a potom zapne CLK0. Počas TX sa dá potenciometrom doladiť. CLK1 a CLK2 ostávajú vypnuté. Výkon CLK0: 8 mA.

Ak `si5351.init()` zlyhá, vysielanie ostane zablokované a na displeji je chybové hlásenie; enkóder, potenciometer a displej ďalej bežia.

Kalibrácia kryštálu: zmeraj CLK0 čítačom a uprav `SI5351_CORRECTION_PPB` (1 ppm = 1000 ppb). Predvolene `0`.

Sériový monitor: **115200 Bd** (štart, pásmo, frekvencia, TX/RX).

## Pásma ITU Region 1

| Pásmo | Rozsah | Poznámka |
| --- | --- | --- |
| 160 m | 1,810 – 2,000 MHz | |
| 80 m | 3,500 – 3,800 MHz | |
| 60 m | 5,352 – 5,366 MHz | 5351,5–5366,5 kHz zaokrúhlené na 1 kHz |
| 40 m | 7,000 – 7,200 MHz | |
| 30 m | 10,100 – 10,150 MHz | |
| 20 m | 14,000 – 14,350 MHz | predvolené po štarte |
| 17 m | 18,068 – 18,168 MHz | |
| 15 m | 21,000 – 21,450 MHz | |
| 12 m | 24,890 – 24,990 MHz | |
| 10 m | 28,000 – 29,700 MHz | |
| 6 m | 50,000 – 52,000 MHz | |

## Displej (v3.1, bez blikania)

![Náhľad TFT: RX, TX a chyba Si5351](display%20render.png)

Po štarte sa 1,2 s zobrazí úvodná obrazovka (`Si5351 ATU Generator`, pásma 160 m – 6 m, enkóder, ladenie 1 kHz). Hlavná obrazovka sa potom nakreslí celá raz. Ďalej sa prekresľujú iba zmenené časti:

- hlavička: názov pásma (žltá) a rozsah (svetlosivá) na tmavomodrom páse
- veľká frekvencia `14.175` (v RX biela, v TX žltá) a jednotka `MHz`
- ukazovateľ polohy v pásme (v RX modrá výplň, v TX červená, biely jazdec); kreslí sa do malého plátna 220×18 px a prenesie naraz
- informačný riadok: v RX `Krok: 1 kHz` a `8 mA`; v TX `1 kHz  LOCK: PASMO`; pri chybe `CHYBA: Si5351` / `nenajdeny!`
- stavový pruh: zelený `RX` / `RF VYPNUTY (PTT)`, červený `TX` / `RF ZAPNUTY!`

Celé plátno 240×240 (115 200 B) sa vo v3.1 nepoužíva — na klasickom ESP32 sa taký súvislý blok nepodarí spoľahlivo alokovať. Pri zmene frekvencie sa prepisujú iba zmenené číslice s nepriehľadným pozadím. Medzi časťami kreslenia sa znova kontroluje PTT, aby uvoľnenie tlačidla okamžite vyplo CLK0.

Algoritmus: [`algoritmus_st7789.pdf`](algoritmus_st7789.pdf).

## Knižnice

Arduino Library Manager:

- **Adafruit ST7735 and ST7789 Library**
- **Adafruit GFX Library**
- **Adafruit BusIO** (závislosť Adafruit knižníc)
- **Etherkit Si5351** (NT7S)

Jadro: `Wire`, `SPI` (súčasť balíka ESP32). Úpravy `User_Setup.h` nie sú potrebné.

Doska: **ESP32 Dev Module** (`esp32:esp32:esp32`).

## Zostavenie

Arduino IDE vyžaduje, aby priečinok sketchu mal rovnaký názov ako `.ino`. Skopíruj `gen160-6m_RA7789.ino` do priečinka `gen160-6m_RA7789/` (v koreni repozitára je súbor priamo, lebo vetva 3.1 ho tak nahrala).

1. Nainštaluj balík dosiek **esp32** od Espressif (Boards Manager).
2. Nainštaluj knižnice vyššie.
3. Otvor `gen160-6m_RA7789/gen160-6m_RA7789.ino`.
4. Over `TFT_MODULE_HAS_CS` podľa svojho displeja.
5. Board: ESP32 Dev Module, nahraj cez USB.

Príkazový riadok (`arduino-cli`):

```bash
arduino-cli core update-index --additional-urls https://espressif.github.io/arduino-esp32/package_esp32_index.json
arduino-cli core install esp32:esp32 --additional-urls https://espressif.github.io/arduino-esp32/package_esp32_index.json
arduino-cli lib install "Adafruit ST7735 and ST7789 Library" "Adafruit GFX Library" "Adafruit BusIO" "Etherkit Si5351"

mkdir -p /tmp/gen160-6m_RA7789
cp gen160-6m_RA7789.ino /tmp/gen160-6m_RA7789/
arduino-cli compile --fqbn esp32:esp32:esp32 /tmp/gen160-6m_RA7789
```

Kontrolná kompilácia (jadro ESP32 4.0.0): flash 351213 B (26 % z 1310720 B), RAM 25736 B (7 % z 327680 B).

## Staršia OLED verzia

Verzia 2.0 s OLED SSD1306 128×64 na I2C (spolu so Si5351 na GPIO21/22), sketch `esp32_atu_freqgen.ino`, je v tagu [`v-oled-ssd1306`](https://github.com/LuboKuzman/GEN-160-6m-with-SI5351/tree/v-oled-ssd1306) (ukazuje na commit `main` pred zlúčením TFT). Knižnice tej verzie: Adafruit SSD1306, Adafruit GFX, Etherkit Si5351.
