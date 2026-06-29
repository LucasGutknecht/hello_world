// ============================================================================
//  main.c  -  Interface de menu em LVGL na LilyGO T-Display-S3 (ESP32-S3)
// ----------------------------------------------------------------------------
//  Visao geral do que este arquivo faz, de cima para baixo:
//    1. app_main()  -> liga a placa, configura o display (ST7789 via barramento
//                      i80 de 8 bits), inicializa o LVGL e sobe as tasks.
//    2. lvgl_task() -> task que roda o "motor" grafico do LVGL e le os botoes.
//    3. sgp30_task()-> task que le o sensor de qualidade do ar a cada 1 s.
//  O fluxo de dados do sensor: sgp30_task escreve em variaveis globais; um timer
//  do LVGL le essas variaveis e atualiza o texto na tela.
// ============================================================================

// ---------- Includes (cada header traz um conjunto de funcoes) ----------
#include <stdio.h>                  // printf e tipos basicos de C
#include <assert.h>                 // assert(): aborta se uma condicao for falsa
#include "freertos/FreeRTOS.h"      // nucleo do FreeRTOS (sistema operacional de tasks)
#include "freertos/task.h"          // xTaskCreate(), vTaskDelay()...
#include "driver/gpio.h"            // controle dos pinos digitais (GPIO)
#include "esp_timer.h"              // timer de alta resolucao (usado pelo "tick" do LVGL)
#include "esp_heap_caps.h"          // heap_caps_malloc(): alocar memoria com requisitos (ex.: DMA)
#include "esp_lcd_panel_io.h"       // camada de I/O do display (barramento i80, callbacks)
#include "esp_lcd_panel_vendor.h"   // drivers de paineis especificos (ST7789, etc.)
#include "esp_lcd_panel_ops.h"      // operacoes do painel: reset, init, desenhar bitmap...
#include "esp_log.h"                // sistema de log (ESP_LOGI/W/E) que aparece no monitor
#include "driver/i2c_master.h"      // driver I2C "master" do ESP-IDF 6 (fala com o SGP30)
#include "lvgl.h"                   // biblioteca grafica LVGL (widgets, labels, timers)

#include "sgp30.h"                  // nosso driver do sensor SGP30 (sgp30.c)

// "TAG" e o rotulo que aparece nas mensagens de log deste arquivo.
// 'static' aqui significa: visivel apenas dentro deste arquivo (main.c).
static const char *TAG = "main";

// ---------- Pinos da LilyGO T-Display-S3 ----------
// Estes #define dao nomes aos numeros dos GPIOs. Usar nomes deixa o codigo
// legivel e facil de mudar: muda-se aqui em um lugar so.

#define LCD_BITWIDTH    8     // o display usa um barramento paralelo de 8 bits (i80)
#define PIN_NUM_LCD_DC  7     // DC = Data/Command: diz ao display se o byte e comando ou dado
#define PIN_NUM_LCD_WR  8     // WR = Write strobe: pulso que "trava" cada byte no display
#define PIN_NUM_LCD_RD  9     // RD = Read strobe: nao usamos leitura, mas precisa ficar em HIGH
#define PIN_NUM_LCD_RST 5     // RST = Reset do controlador do painel
#define PIN_NUM_BK_LIGHT 38   // backlight (luz de fundo da tela)
#define PIN_NUM_POWER_ON 15   // pino que liga a alimentacao da tela nesta placa

// Os 8 fios de dados do barramento paralelo (D0..D7):
#define PIN_NUM_LCD_D0  39
#define PIN_NUM_LCD_D1  40
#define PIN_NUM_LCD_D2  41
#define PIN_NUM_LCD_D3  42
#define PIN_NUM_LCD_D4  45
#define PIN_NUM_LCD_D5  46
#define PIN_NUM_LCD_D6  47
#define PIN_NUM_LCD_D7  48

// Botões físicos da placa
#define BTN_PREV_GPIO   0    // botão "para trás" (BOOT)
#define BTN_NEXT_GPIO   14   // botão "para frente"

// ---------- I2C (SGP30) ----------
// Pinos livres e expostos na T-Display-S3. Ajuste conforme sua ligacao fisica.
// I2C usa 2 fios: SDA (dados) e SCL (clock). O ESP e o "master" e gera o clock.
#define I2C_SDA_GPIO    18
#define I2C_SCL_GPIO    17

// ---------- Resolução ----------
// Painel físico (retrato) 170x320. Com swap_xy fica paisagem 320x170.
#define LCD_H_RES       170
#define LCD_V_RES       320
#define DISP_W          LCD_V_RES   // 320  -> largura quando em paisagem
#define DISP_H          LCD_H_RES   // 170  -> altura quando em paisagem

// "Handle" = um ponteiro opaco que representa um objeto criado pelo driver.
// Guardamos o handle do painel aqui para usa-lo no callback de desenho.
static esp_lcd_panel_handle_t panel_handle = NULL;

// ---------- Conteúdo do menu ----------
#define MENU_COUNT 4   // quantas paginas o menu tem

// menu_titles[i] = texto que aparece na barra de titulo da pagina i.
// 'const' porque os textos nao mudam; e um array de ponteiros para string.
static const char *menu_titles[MENU_COUNT] = {
    "Inicio",
    "Sensores",
    "Rede",
    "Sobre",
};
// menu_bodies[i] = texto do corpo de cada pagina. '\n' quebra a linha.
static const char *menu_bodies[MENU_COUNT] = {
    "Bem-vindo!\nUse os botoes\npara navegar.",
    "",   // pagina "Sensores": conteudo gerado dinamicamente (ver render_page)
    "WiFi: ALBES-IoT\nIP: 192.168.0.42\nRSSI: -58 dBm",
    "T-Display S3\nESP-IDF + LVGL\nv1.0",
};

#define PAGE_SENSORES 1   // indice da pagina "Sensores" (a 2a, contando de 0)

// Pagina atualmente exibida. Comeca na 0 ("Inicio").
static int current_page = 0;

// ---------- Estado do SGP30 (compartilhado entre a task do sensor e o LVGL) ----------
// Estas variaveis sao escritas pela sgp30_task e lidas pelo LVGL (outra task).
// 'volatile' avisa o compilador que o valor pode mudar "por fora", entao ele
// nao deve guardar em cache nem otimizar a leitura. Leituras/escritas de 16 bits
// sao atomicas no ESP32 (acontecem de uma vez), entao nao precisamos de mutex aqui.
static sgp30_t s_sgp30;                       // estado/handle do sensor
static volatile uint16_t s_eco2 = 0;          // ultima leitura de eCO2 (ppm)
static volatile uint16_t s_tvoc = 0;          // ultima leitura de TVOC (ppb)
static volatile bool s_sgp30_ok = false;      // true apos a primeira leitura valida

// Ponteiros para os widgets de texto que precisamos atualizar em tempo de execucao.
// Sao preenchidos em build_ui() e usados em render_page().
static lv_obj_t *title_label;   // titulo no topo
static lv_obj_t *body_label;    // texto central (conteudo da pagina)
static lv_obj_t *page_label;    // indicador "1/4" no canto

// ---------- render_page(): redesenha o texto da pagina atual ----------
// Chamada sempre que trocamos de pagina ou quando os dados do sensor mudam.
static void render_page(void) {
    // Atualiza o titulo com o texto da pagina atual.
    lv_label_set_text(title_label, menu_titles[current_page]);

    // A pagina "Sensores" e especial: o texto vem dos dados do SGP30, nao do array fixo.
    if (current_page == PAGE_SENSORES) {
        if (s_sgp30_ok) {
            // set_text_fmt funciona como printf: monta a string com os valores atuais.
            // (unsigned) e um "cast" para casar com o %u do formato.
            lv_label_set_text_fmt(body_label, "eCO2: %u ppm\nTVOC: %u ppb",
                                  (unsigned)s_eco2, (unsigned)s_tvoc);
        } else {
            // Enquanto o sensor ainda nao deu a 1a leitura, mostramos um aviso.
            lv_label_set_text(body_label, "SGP30\naquecendo...");
        }
    } else {
        // Demais paginas: texto fixo do array.
        lv_label_set_text(body_label, menu_bodies[current_page]);
    }

    // Indicador de pagina, ex.: "2/4". current_page+1 porque humanos contam de 1.
    lv_label_set_text_fmt(page_label, "%d/%d", current_page + 1, MENU_COUNT);

    // Log para acompanhar no monitor serial qual pagina esta ativa.
    ESP_LOGI(TAG, "Pagina -> %d (%s)", current_page, menu_titles[current_page]);
}

// ---------- Timer que mantem a pagina de sensores atualizada ----------
// Roda DENTRO da task do LVGL (importante: so a task do LVGL pode mexer na tela).
// Se a pagina visivel for a de sensores, redesenha para mostrar a leitura mais nova.
static void sensors_timer_cb(lv_timer_t *t) {
    if (current_page == PAGE_SENSORES) {
        render_page();
    }
}

// ---------- Navegacao entre paginas (com "wrap-around") ----------
// O operador % (modulo) faz o indice "dar a volta": depois da ultima pagina
// volta para a primeira, e vice-versa.
static void page_next(void) {
    current_page = (current_page + 1) % MENU_COUNT;    // ...3 -> 0
    render_page();
}
static void page_prev(void) {
    // +MENU_COUNT evita indice negativo antes do modulo (0 - 1 daria -1).
    current_page = (current_page - 1 + MENU_COUNT) % MENU_COUNT;   // 0 -> 3
    render_page();
}

// ---------- Leitura dos botoes (com debounce simples) ----------
// Chamada periodicamente por um lv_timer. Detecta a BORDA de descida
// (solto -> pressionado) para nao repetir enquanto o botao fica segurado.
static void buttons_timer_cb(lv_timer_t *t) {
    // 'static' dentro de funcao: estas variaveis guardam o valor entre chamadas
    // (lembram o estado dos botoes na ultima vez que o timer rodou).
    static bool prev_down = false;   // botao "voltar" estava pressionado?
    static bool next_down = false;   // botao "avancar" estava pressionado?
    static bool both_down = false;   // os dois estavam pressionados juntos?

    // pull-up: nivel 0 = pressionado (o botao liga o pino ao GND quando apertado).
    bool prev_now = (gpio_get_level(BTN_PREV_GPIO) == 0);
    bool next_now = (gpio_get_level(BTN_NEXT_GPIO) == 0);
    bool both_now = prev_now && next_now;

    if (both_now) {
        // Combo: os dois botoes juntos. Detecta a borda para disparar uma vez
        // so e nao deixa o frame contar como prev/next individual.
        if (!both_down) {   // so dispara na transicao "nao era combo" -> "agora e combo"
            ESP_LOGI(TAG, "Combo: os dois botoes pressionados juntos");
        }
    } else {
        // Borda de descida = esta pressionado AGORA mas NAO estava antes.
        if (prev_now && !prev_down) {
            page_prev();
        }
        if (next_now && !next_down) {
            page_next();
        }
    }

    // Guarda o estado atual para comparar na proxima chamada (base do debounce).
    prev_down = prev_now;
    next_down = next_now;
    both_down = both_now;
}

// ---------- LVGL <-> esp_lcd (ponte entre a lib grafica e o hardware) ----------

// Callback chamado pelo driver do display QUANDO uma transferencia DMA termina.
// Avisamos o LVGL que o buffer ja foi enviado e pode ser reutilizado.
// Roda em contexto de interrupcao; por isso so faz o minimo necessario.
static bool notify_lvgl_flush_ready(esp_lcd_panel_io_handle_t panel_io, esp_lcd_panel_io_event_data_t *edata, void *user_ctx) {
    lv_display_t *disp = (lv_display_t *)user_ctx;   // recupera o display que passamos como contexto
    lv_display_flush_ready(disp);                    // "buffer liberado" -> LVGL pode desenhar o proximo
    return false;                                    // false = nao precisamos trocar de task aqui
}

// Callback que o LVGL chama quando quer "mandar pixels para a tela".
// 'area' = retangulo que mudou; 'px_map' = os pixels desse retangulo.
static void lvgl_flush_cb(lv_display_t *disp, const lv_area_t *area, uint8_t *px_map) {
    // Recupera o handle do painel que guardamos via lv_display_set_user_data().
    esp_lcd_panel_handle_t panel = (esp_lcd_panel_handle_t)lv_display_get_user_data(disp);
    int x1 = area->x1, x2 = area->x2, y1 = area->y1, y2 = area->y2;

    // O LVGL produz cores RGB565 em little-endian; o ST7789 espera o byte alto
    // primeiro. Esta funcao troca a ordem dos bytes de cada pixel.
    uint32_t px_count = (x2 - x1 + 1) * (y2 - y1 + 1);   // quantos pixels ha no retangulo
    lv_draw_sw_rgb565_swap(px_map, px_count);

    // Envia o bloco de pixels para o display. As coordenadas finais sao +1 porque
    // a API espera o limite "exclusivo" (1 alem do ultimo pixel).
    esp_lcd_panel_draw_bitmap(panel, x1, y1, x2 + 1, y2 + 1, px_map);
}

// Callback do timer de hardware: avisa ao LVGL que passaram 2 ms.
// O LVGL precisa saber "que horas sao" para gerenciar animacoes e seus timers.
static void increase_lvgl_tick(void *arg) {
    lv_tick_inc(2);   // 2 ms, pois o timer e configurado para disparar a cada 2000 us
}

// ---------- Construcao da UI (cria os widgets uma unica vez) ----------
static void build_ui(void) {
    // lv_screen_active() = a "tela" raiz onde colocamos tudo.
    lv_obj_t *scr = lv_screen_active();
    // Cor de fundo da tela (0xRRGGBB) e opacidade total (cobre tudo).
    lv_obj_set_style_bg_color(scr, lv_color_hex(0x101418), LV_PART_MAIN);
    lv_obj_set_style_bg_opa(scr, LV_OPA_COVER, LV_PART_MAIN);

    // --- Barra de titulo no topo ---
    lv_obj_t *header = lv_obj_create(scr);             // cria um "painel" filho da tela
    lv_obj_set_size(header, DISP_W, 40);               // largura total x 40 px de altura
    lv_obj_align(header, LV_ALIGN_TOP_MID, 0, 0);      // alinhado ao topo, centralizado
    lv_obj_set_style_bg_color(header, lv_color_hex(0x0078D4), LV_PART_MAIN);  // azul
    lv_obj_set_style_border_width(header, 0, LV_PART_MAIN);   // sem borda
    lv_obj_set_style_radius(header, 0, LV_PART_MAIN);         // cantos retos
    lv_obj_clear_flag(header, LV_OBJ_FLAG_SCROLLABLE);        // nao deixa rolar o conteudo

    // Label do titulo, filho do header, alinhado a esquerda.
    title_label = lv_label_create(header);
    lv_obj_set_style_text_color(title_label, lv_color_hex(0xFFFFFF), LV_PART_MAIN);  // branco
    lv_obj_align(title_label, LV_ALIGN_LEFT_MID, 4, 0);

    // Label "1/4", filho do header, alinhado a direita.
    page_label = lv_label_create(header);
    lv_obj_set_style_text_color(page_label, lv_color_hex(0xFFFFFF), LV_PART_MAIN);
    lv_obj_align(page_label, LV_ALIGN_RIGHT_MID, -4, 0);

    // --- Corpo (conteudo da pagina) ---
    body_label = lv_label_create(scr);                                          // filho da tela
    lv_obj_set_style_text_color(body_label, lv_color_hex(0xE6E6E6), LV_PART_MAIN);   // cinza claro
    lv_obj_set_style_text_align(body_label, LV_TEXT_ALIGN_CENTER, LV_PART_MAIN);     // texto centralizado
    lv_obj_align(body_label, LV_ALIGN_CENTER, 0, 8);                                 // no centro da tela

    // --- Rodape com dicas dos botoes ---
    lv_obj_t *footer = lv_label_create(scr);
    lv_obj_set_style_text_color(footer, lv_color_hex(0x8A8A8A), LV_PART_MAIN);   // cinza escuro
    lv_label_set_text(footer, "[GPIO0] < voltar     avancar > [GPIO14]");
    lv_obj_align(footer, LV_ALIGN_BOTTOM_MID, 0, -4);                            // rodape, centralizado

    render_page();   // preenche os labels com a pagina 0 ("Inicio")
}

// ---------- Task do LVGL ----------
// Esta task e "dona" da interface: e a unica que pode chamar funcoes do LVGL.
static void lvgl_task(void *arg) {
    // Configura os GPIOs dos botoes como ENTRADA com pull-up interno.
    // O pull-up mantem o pino em HIGH quando solto; apertar leva a LOW (0).
    gpio_config_t btn_cfg = {
        // pin_bit_mask: um bit ligado para cada pino. (1ULL << N) liga o bit N.
        .pin_bit_mask = (1ULL << BTN_PREV_GPIO) | (1ULL << BTN_NEXT_GPIO),
        .mode = GPIO_MODE_INPUT,                // pinos de entrada (vamos ler)
        .pull_up_en = GPIO_PULLUP_ENABLE,       // liga o resistor de pull-up interno
    };
    gpio_config(&btn_cfg);                      // aplica a configuracao

    build_ui();                                 // cria toda a interface uma vez

    // Timer do LVGL que le os botoes a cada 30 ms (faz parte do debounce)
    lv_timer_create(buttons_timer_cb, 30, NULL);

    // Timer que atualiza a pagina de sensores com as leituras do SGP30 (1 s)
    lv_timer_create(sensors_timer_cb, 1000, NULL);

    ESP_LOGI(TAG, "Loop do LVGL rodando...");
    // Laco principal infinito da interface.
    while (1) {
        // lv_timer_handler() processa timers, redesenha o que mudou e retorna
        // quantos ms faltam ate ele precisar rodar de novo.
        uint32_t delay_ms = lv_timer_handler();
        // Limita o tempo de espera: nunca dorme mais que 50 ms (mantem a UI responsiva).
        if (delay_ms == LV_NO_TIMER_READY || delay_ms > 50) {
            delay_ms = 50;
        }
        // vTaskDelay cede a CPU para outras tasks durante a espera (nao trava o sistema).
        vTaskDelay(pdMS_TO_TICKS(delay_ms));    // pdMS_TO_TICKS converte ms -> "ticks" do FreeRTOS
    }
}

// ---------- Task do SGP30 ----------
// Mede a qualidade do ar a cada 1 s (cadencia exigida pelo baseline do sensor)
// e publica os valores nas variaveis globais lidas pelo LVGL.
static void sgp30_task(void *arg) {
    while (1) {
        uint16_t eco2, tvoc;
        // Pede uma medicao ao sensor. Retorna ESP_OK se deu certo (e CRC valido).
        esp_err_t err = sgp30_measure_iaq(&s_sgp30, &eco2, &tvoc);
        if (err == ESP_OK) {
            // Publica os valores nas globais. O LVGL le essas variaveis depois.
            s_eco2 = eco2;
            s_tvoc = tvoc;
            s_sgp30_ok = true;   // marca que ja temos dado valido para exibir
        } else {
            // ESP_LOGW = aviso. esp_err_to_name converte o codigo de erro em texto.
            ESP_LOGW(TAG, "Leitura do SGP30 falhou: %s", esp_err_to_name(err));
        }
        // Espera ~1 s ate a proxima medicao. O algoritmo interno do SGP30 foi
        // calibrado assumindo 1 leitura por segundo.
        vTaskDelay(pdMS_TO_TICKS(1000));
    }
}

// Inicializa o barramento I2C e o SGP30; cria a task de leitura em caso de sucesso.
static void sgp30_start(void) {
    // Configuracao do barramento I2C "master".
    i2c_master_bus_config_t bus_cfg = {
        .i2c_port = I2C_NUM_0,                  // controlador I2C #0 do chip
        .sda_io_num = I2C_SDA_GPIO,             // pino de dados
        .scl_io_num = I2C_SCL_GPIO,             // pino de clock
        .clk_source = I2C_CLK_SRC_DEFAULT,      // fonte de clock padrao
        .glitch_ignore_cnt = 7,                 // filtra ruidos curtos na linha (valor tipico)
        .flags.enable_internal_pullup = true,   // liga pull-ups internos (idealmente use 4k7 externos)
    };
    i2c_master_bus_handle_t bus = NULL;
    // Cria o barramento. Em caso de erro, registra e desiste (a UI continua funcionando).
    esp_err_t err = i2c_new_master_bus(&bus_cfg, &bus);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "Falha ao criar barramento I2C: %s", esp_err_to_name(err));
        return;
    }

    // Inicializa o sensor (adiciona ao barramento + comando Init_air_quality).
    if (sgp30_init(&s_sgp30, bus) != ESP_OK) {
        ESP_LOGE(TAG, "SGP30 nao encontrado em SDA=%d/SCL=%d", I2C_SDA_GPIO, I2C_SCL_GPIO);
        return;
    }

    // Le o numero de serie so para confirmar a comunicacao (aparece no log).
    uint64_t serial = 0;
    if (sgp30_read_serial(&s_sgp30, &serial) == ESP_OK) {
        ESP_LOGI(TAG, "SGP30 serial: 0x%012llX", (unsigned long long)serial);
    }

    // Cria a task de leitura: funcao, nome, tamanho da pilha (4 KB), sem argumento,
    // prioridade 4, sem guardar o handle (ultimo parametro NULL).
    xTaskCreate(sgp30_task, "sgp30", 4096, NULL, 4, NULL);
}

// ============================================================================
//  app_main(): ponto de entrada da aplicacao (o ESP-IDF chama esta funcao).
//  Faz toda a inicializacao do hardware e sobe as tasks; depois retorna.
// ============================================================================
void app_main(void) {
    // 1. Alimentacao da placa
    // Configura PIN_NUM_POWER_ON como saida e coloca em HIGH para ligar a tela.
    // O que o tipo gpio_config_t faz: cada campo do struct corresponde a uma configuracao do GPIO.
    //  - mode = GPIO_MODE_OUTPUT: o pino sera usado como saida digital.
    //  - pin_bit_mask = 1ULL << PIN_NUM_POWER_ON: indica qual pino sera configurado (bit 15 ligado, os outros desligados).
    //  -  1ULL = 1 como inteiro de 64 bits (unsigned long long), necessario para o operador << funcionar corretamente.
    //  -  << = operador de deslocamento de bits: 1ULL << 15 = 0x0000000000008000, que liga apenas o bit correspondente ao pino 15.
    //  -  PIN_NUM_POWER_ON = 15, definido no inicio do arquivo, indica o pino que liga a alimentacao da tela.
    gpio_config_t pwr = { .mode = GPIO_MODE_OUTPUT, .pin_bit_mask = 1ULL << PIN_NUM_POWER_ON };

    // gpio_config() aplica a configuracao do struct pwr ao hardware, configurando o pino 15 como saida.
    // &pwr = endereco do struct pwr, necessario porque a funcao espera um ponteiro para o struct.
    gpio_config(&pwr);
    // gpio_set_level() coloca o pino 15 em nivel logico alto (1 = HIGH), ligando a alimentacao da tela. Se for 0, a tela ficaria desligada.
    gpio_set_level(PIN_NUM_POWER_ON, 1);   // 1 = HIGH

    // 2. Backlight
    // Liga a luz de fundo (sem ela a tela funciona mas fica "apagada").
    // Configura PIN_NUM_BK_LIGHT como saida e coloca em HIGH para ligar o backlight.
    gpio_config_t bk = { .mode = GPIO_MODE_OUTPUT, .pin_bit_mask = 1ULL << PIN_NUM_BK_LIGHT };
    gpio_config(&bk);
    gpio_set_level(PIN_NUM_BK_LIGHT, 1);

    // 2b. RD em HIGH (o driver i80 so controla WR)
    //     RD = Read strobe: nao usamos leitura do display, mas o pino precisa ficar em HIGH para que o display nao interprete leituras indevidas. RD é usado para ler dados do display, mas como não estamos lendo, mantemos em HIGH para evitar problemas.
    //.    WR = Write strobe: usado para enviar dados para o display. O driver i80 controla apenas WR, então RD precisa ser configurado manualmente. O motivo é que o display pode interpretar leituras indevidas se RD estiver em LOW, mesmo que não estejamos lendo dados. Portanto, configuramos RD como saída e colocamos em HIGH para garantir que o display funcione corretamente.
    // O barramento i80 desta placa so usa o strobe WR; o RD precisa ficar fixo em
    // HIGH (inativo), senao o display pode interpretar leituras indevidas.
    gpio_config_t rd = { .mode = GPIO_MODE_OUTPUT, .pin_bit_mask = 1ULL << PIN_NUM_LCD_RD };
    gpio_config(&rd);
    gpio_set_level(PIN_NUM_LCD_RD, 1);

    // --- 3. Cria o barramento paralelo i80 (8 fios de dados + WR + DC) ---
    // Esse barramento paralelo deve ser criado pois o driver do ST7789 precisa dele para enviar comandos e dados para o display. O barramento i80 é um protocolo de comunicação paralelo que permite transferir dados rapidamente entre o microcontrolador e o display. Ele utiliza 8 fios de dados (D0 a D7) para enviar os bits de cada pixel, além dos sinais de controle WR (Write) e DC (Data/Command) para indicar se os dados enviados são comandos ou informações de pixel. A criação do barramento i80 é essencial para que o driver do ST7789 funcione corretamente e possa controlar o display de forma eficiente.
    // O driver do ST7789 vai usar este barramento para enviar comandos e dados para o display. O barramento i80 e um protocolo de comunicacao paralelo que permite transferir dados rapidamente entre o microcontrolador e o display. Ele utiliza 8 fios de dados (D0 a D7) para enviar os bits de cada pixel, alem dos sinais de controle WR (Write) e DC (Data/Command) para indicar se os dados enviados sao comandos ou informacoes de pixel. A criacao do barramento i80 e essencial para que o driver do ST7789 funcione corretamente e possa controlar o display de forma eficiente.
    ESP_LOGI(TAG, "Inicializando barramento i80...");
    esp_lcd_i80_bus_handle_t i80_bus = NULL;
    esp_lcd_i80_bus_config_t bus_config = {
        .dc_gpio_num = PIN_NUM_LCD_DC,         // pino Data/Command
        .wr_gpio_num = PIN_NUM_LCD_WR,         // pino Write strobe
        .data_gpio_nums = {                    // os 8 fios de dados, em ordem
            PIN_NUM_LCD_D0, PIN_NUM_LCD_D1, PIN_NUM_LCD_D2, PIN_NUM_LCD_D3,
            PIN_NUM_LCD_D4, PIN_NUM_LCD_D5, PIN_NUM_LCD_D6, PIN_NUM_LCD_D7
        },
        .bus_width = LCD_BITWIDTH,             // 8 bits por transferencia
        // Tamanho maximo de uma transferencia: a tela inteira em RGB565 (2 bytes/pixel).
        .max_transfer_bytes = DISP_W * DISP_H * sizeof(uint16_t),
    };
    // ESP_ERROR_CHECK: se a funcao falhar, aborta o programa e mostra o erro.
    // Usado em inicializacao critica onde nao da pra continuar sem o recurso.
    ESP_ERROR_CHECK(esp_lcd_new_i80_bus(&bus_config, &i80_bus));

    // --- 4. Camada de I/O do painel sobre o barramento i80 ---
    esp_lcd_panel_io_handle_t io_handle = NULL;
    esp_lcd_panel_io_i80_config_t io_config = {
        .cs_gpio_num = -1,                     // -1 = sem pino CS (chip sempre selecionado)
        .pclk_hz = 10 * 1000 * 1000,           // clock do pixel: 10 MHz
        .trans_queue_depth = 10,               // ate 10 transferencias enfileiradas
        .lcd_cmd_bits = 8,                     // comandos de 8 bits
        .lcd_param_bits = 8,                   // parametros de 8 bits
        // Niveis do pino DC: 0 quando enviando comando, 1 quando enviando dado.
        .dc_levels = { .dc_cmd_level = 0, .dc_data_level = 1 },
    };
    ESP_ERROR_CHECK(esp_lcd_new_panel_io_i80(i80_bus, &io_config, &io_handle));

    // --- 5. Cria o driver do painel ST7789 ---
    ESP_LOGI(TAG, "Inicializando ST7789...");
    esp_lcd_panel_dev_config_t panel_config = {
        .reset_gpio_num = PIN_NUM_LCD_RST,            // pino de reset do painel
        .data_endian = LCD_RGB_DATA_ENDIAN_BIG,       // ordem dos bytes da cor (big-endian)
        .bits_per_pixel = 16,                         // RGB565 = 16 bits por pixel
    };
    ESP_ERROR_CHECK(esp_lcd_new_panel_st7789(io_handle, &panel_config, &panel_handle));

    // --- 6. Sequencia de inicializacao e orientacao do painel ---
    ESP_ERROR_CHECK(esp_lcd_panel_reset(panel_handle));             // reseta o controlador
    ESP_ERROR_CHECK(esp_lcd_panel_init(panel_handle));              // envia a sequencia de init
    ESP_ERROR_CHECK(esp_lcd_panel_invert_color(panel_handle, true));// este painel precisa de cores invertidas
    ESP_ERROR_CHECK(esp_lcd_panel_swap_xy(panel_handle, true));     // troca X<->Y: retrato vira paisagem
    ESP_ERROR_CHECK(esp_lcd_panel_mirror(panel_handle, false, true));// espelha em Y (corrige a orientacao)
    ESP_ERROR_CHECK(esp_lcd_panel_set_gap(panel_handle, 0, 35));    // desloca a imagem (offset do painel 170x320)
    ESP_ERROR_CHECK(esp_lcd_panel_disp_on_off(panel_handle, true)); // liga a saida do display

    // --- 7. Inicializa o LVGL ---
    ESP_LOGI(TAG, "Inicializando LVGL...");
    lv_init();

    // Buffers de desenho: o LVGL desenha aqui antes de mandar para a tela.
    // Usamos 40 linhas de altura (desenho parcial), 2 bytes por pixel (RGB565).
    size_t draw_buffer_sz = DISP_W * 40 * sizeof(uint16_t);
    // Dois buffers (double buffering): enquanto um e enviado por DMA, o outro e desenhado.
    // MALLOC_CAP_DMA: memoria acessivel por DMA. MALLOC_CAP_INTERNAL: RAM interna (rapida).
    void *buf1 = heap_caps_malloc(draw_buffer_sz, MALLOC_CAP_DMA | MALLOC_CAP_INTERNAL);
    void *buf2 = heap_caps_malloc(draw_buffer_sz, MALLOC_CAP_DMA | MALLOC_CAP_INTERNAL);
    assert(buf1 != NULL);   // se a alocacao falhar, para aqui (nao da pra continuar)
    assert(buf2 != NULL);

    // Cria o objeto "display" do LVGL com a resolucao em paisagem.
    lv_display_t *disp = lv_display_create(DISP_W, DISP_H);
    // Registra os 2 buffers e o modo PARCIAL (so redesenha o que mudou -> mais rapido).
    lv_display_set_buffers(disp, buf1, buf2, draw_buffer_sz, LV_DISPLAY_RENDER_MODE_PARTIAL);
    // Diz ao LVGL qual funcao chamar para "jogar pixels na tela".
    lv_display_set_flush_cb(disp, lvgl_flush_cb);
    // Guarda o handle do painel "dentro" do display, para recupera-lo no flush_cb.
    lv_display_set_user_data(disp, panel_handle);

    // Registra o callback chamado quando o DMA termina de enviar um buffer.
    // Passamos 'disp' como contexto para o callback saber qual display liberar.
    esp_lcd_panel_io_register_event_callbacks(io_handle, &(esp_lcd_panel_io_callbacks_t){
        .on_color_trans_done = notify_lvgl_flush_ready,
    }, disp);

    // --- 8. Timer que alimenta o "relogio" do LVGL ---
    const esp_timer_create_args_t tick_args = {
        .callback = &increase_lvgl_tick, .name = "lvgl_tick"
    };
    esp_timer_handle_t tick_timer = NULL;
    ESP_ERROR_CHECK(esp_timer_create(&tick_args, &tick_timer));
    // Dispara a cada 2000 microssegundos (2 ms); o callback faz lv_tick_inc(2).
    ESP_ERROR_CHECK(esp_timer_start_periodic(tick_timer, 2000));

    // --- 9. Sobe as tasks ---
    // LVGL em task dedicada com 8 KB de stack (a UI roda em paralelo ao resto).
    xTaskCreate(lvgl_task, "lvgl", 8192, NULL, 5, NULL);

    // SGP30: barramento I2C + task de leitura periodica
    sgp30_start();

    // app_main retorna aqui, mas as tasks criadas continuam rodando indefinidamente.
}
