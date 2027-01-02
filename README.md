ESP32 + Si5351 + TFT ST7789 240x240 SPI + ENKÓDER + POTENCIOMETER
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
