/*
 * oled_screens.c
 *
 *  Created on: Feb 12, 2026
 *      Author: Lenovo
 */

// DISPLAY DEFINES
#define GRAPH_HEIGHT 48 // parte alta del display per il grafico
#define TEXT_Y 50 // parte bassa per scrivere testo
#define DISPLAY_UPDATE_MS 50

// DISPLAY FUNCTIONS
/*
uint8_t map_ppg_to_y(float32_t sample) {
    const float32_t min = -0.002f;
    const float32_t max = +0.002f;

    // clamp
    if (sample < min) sample = min;
    if (sample > max) sample = max;

    float32_t norm = (sample - min) / (max - min);   // 0 → 1

    // mappa in 0–47
    uint8_t y = (uint8_t)(norm * (GRAPH_HEIGHT - 1));

    // inverti asse Y
    y = GRAPH_HEIGHT - 1 - y;

    return y;
}


void ppg_plot(float32_t *samples, uint16_t length) {

    static uint32_t last_update = 0;
    static uint8_t skipped = 0;

    // aggiorna il display solo ogni 50 ms
    if (HAL_GetTick() - last_update < DISPLAY_UPDATE_MS) {
        return;
    }
    last_update = HAL_GetTick();

    // disegna solo un campione ogni 3
    for (uint16_t i = 0; i < length; i++) {

        skipped++;
        if (skipped < 3) continue;
        skipped = 0;

        uint8_t y = map_ppg_to_y(samples[i]);

        if (x_pos == 0) {
            // pulisci SOLO l'area del grafico una volta per frame
            ssd1306_FillRectangle(0, 0, SSD1306_WIDTH - 1, GRAPH_HEIGHT - 1, Black);
            first_point = true;
        }

        if (!first_point) {
            ssd1306_Line(last_x, last_y, x_pos, y, White);
        }

        last_x = x_pos;
        last_y = y;
        first_point = false;

        x_pos++;
        if (x_pos >= SSD1306_WIDTH) {
            x_pos = 0;
        }
    }

    ssd1306_UpdateScreen();
}*/
