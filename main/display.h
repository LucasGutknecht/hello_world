// ============================================================================
//  display.h  -  Interface PUBLICA do modulo de display (LilyGO T-Display-S3)
// ----------------------------------------------------------------------------
//  Este modulo cuida de TODO o bring-up do painel: alimentacao, backlight,
//  barramento i80 de 8 bits, driver do ST7789 e orientacao. Quem usa (main.c)
//  so precisa chamar display_init() e receber os "handles" prontos para
//  conectar ao LVGL. Os detalhes (pinos, sequencia de comandos) ficam no .c.
//  Mesma divisao .h (contrato) / .c (implementacao) que ja usamos no SGP30.
// ============================================================================

#pragma once   // inclui este header uma unica vez por arquivo (evita duplicidade)

#include "esp_err.h"            // esp_err_t (codigo de retorno padrao do ESP-IDF)
#include "esp_lcd_panel_io.h"  // tipos esp_lcd_panel_handle_t / esp_lcd_panel_io_handle_t

#ifdef __cplusplus
extern "C" {
#endif

// ---------- Resolução (publica: o LVGL, la no main.c, precisa dela) ----------
// Painel fisicamente RETRATO (170 x 320). Com o swap_xy aplicado no display_init,
// desenhamos em PAISAGEM. DISP_W/DISP_H ja refletem a orientacao final usada pela UI.
#define LCD_H_RES   170
#define LCD_V_RES   320
#define DISP_W      LCD_V_RES   // 320  -> largura em paisagem
#define DISP_H      LCD_H_RES   // 170  -> altura em paisagem

// Resultado do bring-up: os dois "handles" que o LVGL precisa.
//  - panel: o "controle remoto" do painel, usado para desenhar (no flush_cb).
//  - io   : a camada de I/O, usada para registrar o callback de fim de DMA.
typedef struct {
    esp_lcd_panel_handle_t    panel;
    esp_lcd_panel_io_handle_t io;
} display_t;

// Faz todo o bring-up do display (alimentacao, backlight, i80, ST7789, orientacao)
// e preenche 'out' com os handles prontos. Retorna ESP_OK em caso de sucesso.
esp_err_t display_init(display_t *out);

#ifdef __cplusplus
}
#endif
