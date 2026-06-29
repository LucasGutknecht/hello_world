// ============================================================================
//  main.c  -  Interface de menu em LVGL na LilyGO T-Display-S3 (ESP32-S3)
// ----------------------------------------------------------------------------
//  Visao geral do que este arquivo faz, de cima para baixo:
//    1. app_main()  -> chama display_init() (modulo display.c), inicializa o LVGL
//                      e sobe as tasks. O bring-up do painel ST7789 NAO esta mais
//                      aqui: foi extraido para display.c / display.h.
//    2. lvgl_task() -> task que roda o "motor" grafico do LVGL e le os botoes.
//    3. sgp30_task()-> task que le o sensor de qualidade do ar a cada 1 s.
//  O fluxo de dados do sensor: sgp30_task escreve em variaveis globais; um timer
//  do LVGL le essas variaveis e atualiza o texto na tela.
//
//  Modulos do projeto:
//    - display.h / display.c -> bring-up do painel (i80 + ST7789), expoe display_init()
//    - sgp30.h   / sgp30.c   -> driver do sensor de qualidade do ar (I2C)
//    - main.c                -> UI (LVGL) e orquestracao (junta display + sensor)
// ============================================================================

// ---------- Includes (cada header traz um conjunto de funcoes) ----------
#include <stdio.h>                  // printf e tipos basicos de C
#include <assert.h>                 // assert(): aborta se uma condicao for falsa
#include "freertos/FreeRTOS.h"      // nucleo do FreeRTOS (sistema operacional de tasks)
#include "freertos/task.h"          // xTaskCreate(), vTaskDelay()...
#include "driver/gpio.h"            // controle dos pinos digitais (GPIO)
#include "esp_timer.h"              // timer de alta resolucao (usado pelo "tick" do LVGL)
#include "esp_heap_caps.h"          // heap_caps_malloc(): alocar memoria com requisitos (ex.: DMA)
#include "esp_lcd_panel_io.h"       // camada de I/O do display (registrar callback de DMA)
#include "esp_lcd_panel_ops.h"      // operacoes do painel: desenhar bitmap (no flush_cb)
#include "esp_log.h"                // sistema de log (ESP_LOGI/W/E) que aparece no monitor
#include "driver/i2c_master.h"      // driver I2C "master" do ESP-IDF 6 (fala com o SGP30)
#include "lvgl.h"                   // biblioteca grafica LVGL (widgets, labels, timers)

#include "display.h"                // nosso modulo de display: display_init() + DISP_W/DISP_H (display.c)
#include "sgp30.h"                  // nosso driver do sensor SGP30 (sgp30.c)

// "TAG" e o rotulo que aparece nas mensagens de log deste arquivo.
// 'static' aqui significa: visivel apenas dentro deste arquivo (main.c).
static const char *TAG = "main";

// Os pinos do LCD e a resolucao (DISP_W/DISP_H) agora vivem no modulo de display
// (display.h / display.c). Aqui ficam apenas os pinos dos perifericos que o main.c
// controla diretamente: os botoes e o barramento I2C do sensor.

// Botões físicos da placa
#define BTN_PREV_GPIO   0    // botão "para trás" (BOOT)
#define BTN_NEXT_GPIO   14   // botão "para frente"

// ---------- I2C (SGP30) ----------
// Pinos livres e expostos na T-Display-S3. Ajuste conforme sua ligacao fisica.
// I2C usa 2 fios: SDA (dados) e SCL (clock). O ESP e o "master" e gera o clock.
#define I2C_SDA_GPIO    18
#define I2C_SCL_GPIO    17

// ---------- Conteúdo do menu ----------
#define MENU_COUNT 4   // numero de paginas do menu. Centralizar isto num #define evita
                       // "numeros magicos" espalhados e mantem os arrays e a navegacao em sincronia.

// ARRAY = uma sequencia de valores do mesmo tipo, acessados por um indice (a posicao,
// comecando em 0). menu_titles[i] = o titulo da pagina de indice i.
// 'const char *' = ponteiro para uma string que NAO sera modificada ('const'). Cada item
// abaixo e o endereco de um texto fixo. Como sao textos constantes, marcamos 'const' (deixa
// claro que nao mudam e permite ao compilador coloca-los em memoria so-leitura).
static const char *menu_titles[MENU_COUNT] = {
    "Inicio",
    "Sensores",
    "Rede",
    "Sobre",
};
// menu_bodies[i] = texto do corpo da pagina i. '\n' e um caractere especial de "nova linha"
// (quebra o texto em varias linhas dentro do mesmo label).
static const char *menu_bodies[MENU_COUNT] = {
    "Bem-vindo!\nUse os botoes\npara navegar.",
    "",   // pagina "Sensores": fica vazia aqui porque o texto e gerado em tempo real (ver render_page)
    "WiFi: ALBES-IoT\nIP: 192.168.0.42\nRSSI: -58 dBm",
    "T-Display S3\nESP-IDF + LVGL\nv1.0",
};

#define PAGE_SENSORES 1   // indice da pagina "Sensores". Dar um NOME ao numero 1 deixa claro o
                          // que ele significa quando aparece em comparacoes (current_page == PAGE_SENSORES).

// current_page = qual pagina esta visivel agora. E o "estado" da navegacao: page_next/prev a
// alteram, e render_page a consulta para decidir o que desenhar. Comeca em 0 ("Inicio").
static int current_page = 0;

// ---------- Estado do SGP30 (compartilhado entre a task do sensor e o LVGL) ----------
// Aqui aparece um tema central de sistemas com varias tasks: MEMORIA COMPARTILHADA. A
// sgp30_task ESCREVE nestas variaveis; a task do LVGL as LE. Como duas linhas de execucao
// tocam os mesmos dados, ha alguns cuidados a entender:
//
//  - 'volatile': palavra-chave que avisa o compilador "o valor desta variavel pode mudar
//    por fora, fora do controle deste trecho de codigo". Sem ela, o compilador poderia
//    "otimizar" guardando o valor em um registrador e nunca mais relendo da memoria - e a
//    UI nunca veria as atualizacoes do sensor. 'volatile' forca a reler a memoria sempre.
//
//  - ATOMICO: uma operacao e "atomica" quando acontece de uma vez so, sem poder ser
//    interrompida no meio. No ESP32, ler/escrever um valor de ate 32 bits (como nossos
//    uint16_t e o bool) e atomico. Por isso a UI nunca pega um numero "pela metade".
//
//  - MUTEX (mutual exclusion): um "cadeado" usado para proteger dados maiores ou conjuntos
//    de variaveis que precisam mudar JUNTOS, evitando uma "race condition" (quando o
//    resultado depende de quem chega primeiro). Aqui NAO precisamos de mutex, justamente
//    porque cada variavel e pequena/atomica e elas nao precisam ser lidas em conjunto.
//    (Se um dia guardassemos, por ex., uma string ou um struct, ai sim usariamos mutex.)
static sgp30_t s_sgp30;                       // estado/handle do sensor (usado so pela sgp30_task)
static volatile uint16_t s_eco2 = 0;          // ultima leitura de eCO2 (ppm)
static volatile uint16_t s_tvoc = 0;          // ultima leitura de TVOC (ppb)
static volatile bool s_sgp30_ok = false;      // true apos a primeira leitura valida

// Ponteiros para os widgets de texto que precisamos atualizar em tempo de execucao.
// Sao preenchidos em build_ui() e usados em render_page().
static lv_obj_t *title_label;   // titulo no topo
static lv_obj_t *body_label;    // texto central (conteudo da pagina)
static lv_obj_t *page_label;    // indicador "1/4" no canto

// ---------- render_page(): redesenha o texto da pagina atual ----------
// "Renderizar" = produzir/atualizar o que aparece na tela. Esta funcao NAO cria widgets
// (isso e feito uma vez em build_ui); ela apenas TROCA O TEXTO dos labels ja existentes
// para refletir a current_page. E chamada em dois momentos: quando o usuario navega
// (page_next/page_prev) e quando os dados do sensor mudam (sensors_timer_cb).
// IMPORTANTE: so pode ser chamada pela task do LVGL, pois o LVGL nao e "thread-safe"
// (duas tasks mexendo nos widgets ao mesmo tempo corromperiam o estado interno dele).
static void render_page(void) {
    // lv_label_set_text(label, texto): copia 'texto' para dentro do label e o redesenha.
    // menu_titles[current_page] = o titulo da pagina atual (indexacao de array: pega o
    // elemento na posicao current_page).
    lv_label_set_text(title_label, menu_titles[current_page]);

    // A pagina "Sensores" e especial: o texto vem dos dados do SGP30 (que mudam a cada
    // segundo), nao de um texto fixo. Por isso ela tem tratamento proprio aqui.
    if (current_page == PAGE_SENSORES) {
        if (s_sgp30_ok) {   // ja temos pelo menos uma leitura valida?
            // lv_label_set_text_fmt = versao "formatada" do set_text; funciona como o
            // printf: o 1o argumento e um "molde" com marcadores, e os seguintes preenchem
            // esses marcadores. %u = inteiro sem sinal (unsigned). \n = quebra de linha.
            // (unsigned) antes de s_eco2/s_tvoc e um "cast" (conversao explicita de tipo):
            //   garante que o valor passado bate com o tipo que o %u espera, evitando
            //   avisos do compilador. s_eco2/s_tvoc sao uint16_t e viram unsigned int aqui.
            lv_label_set_text_fmt(body_label, "eCO2: %u ppm\nTVOC: %u ppb",
                                  (unsigned)s_eco2, (unsigned)s_tvoc);
        } else {
            // Enquanto o sensor ainda nao deu a 1a leitura valida (s_sgp30_ok == false),
            // mostramos um aviso de "aquecendo" no lugar de numeros vazios/zerados.
            lv_label_set_text(body_label, "SGP30\naquecendo...");
        }
    } else {
        // Demais paginas: o corpo e o texto fixo guardado no array menu_bodies.
        lv_label_set_text(body_label, menu_bodies[current_page]);
    }

    // Indicador "pagina atual / total", ex.: "2/4". Somamos +1 porque, internamente, o
    // indice comeca em 0 (linguagem C), mas para o usuario faz mais sentido comecar em 1.
    lv_label_set_text_fmt(page_label, "%d/%d", current_page + 1, MENU_COUNT);

    // ESP_LOGI = log de nivel "Info". Imprime no monitor serial qual pagina ficou ativa,
    // o que ajuda a depurar a navegacao sem precisar olhar a tela. %d = inteiro, %s = string.
    ESP_LOGI(TAG, "Pagina -> %d (%s)", current_page, menu_titles[current_page]);
}

// ---------- Timer que mantem a pagina de sensores atualizada ----------
// Este e um "lv_timer": um temporizador GERENCIADO PELO LVGL (diferente do esp_timer de
// hardware). Ele e chamado de dentro do laco do LVGL (lv_timer_handler), portanto sempre
// roda na task do LVGL -> pode mexer na tela com seguranca.
// Funcao do callback: a cada disparo (1x por segundo, ver lvgl_task), se a pagina visivel
// for a de sensores, redesenha para mostrar a leitura mais recente do SGP30. Se o usuario
// estiver em outra pagina, nao faz nada (economiza trabalho de redesenho a toa).
// O parametro 't' (o proprio timer) e exigido pela assinatura de callback do LVGL, mas
// nao precisamos dele aqui.
static void sensors_timer_cb(lv_timer_t *t) {
    if (current_page == PAGE_SENSORES) {
        render_page();
    }
}

// ---------- Navegacao entre paginas (com "wrap-around") ----------
// "Wrap-around" = dar a volta: ao passar da ultima pagina, volta para a primeira (e
// vice-versa), como um carrossel. Conseguimos isso com o operador % (modulo), que devolve
// o RESTO da divisao inteira. Ex.: com MENU_COUNT=4, (3+1) % 4 = 0 -> da a volta.
static void page_next(void) {
    // current_page anda +1 e o % MENU_COUNT mantem o resultado no intervalo 0..3.
    current_page = (current_page + 1) % MENU_COUNT;    // ...3 -> 0
    render_page();                                     // redesenha ja na pagina nova
}
static void page_prev(void) {
    // Ao voltar, current_page-1 poderia ficar negativo (0 - 1 = -1), e o % de um negativo
    // nao "da a volta" como queremos. Somar MENU_COUNT antes resolve: (0 - 1 + 4) % 4 = 3.
    current_page = (current_page - 1 + MENU_COUNT) % MENU_COUNT;   // 0 -> 3
    render_page();
}

// ---------- Leitura dos botoes (com debounce simples) ----------
// Este callback (tambem um lv_timer) e chamado de tempos em tempos (a cada 30 ms, ver
// lvgl_task) para verificar o estado dos botoes e navegar quando algum for pressionado.
//
// Dois conceitos-chave aqui:
//  - DEBOUNCE: um botao mecanico nao fecha o contato "limpo"; ele "quica" (bounce) por
//    alguns milissegundos, gerando varias transicoes rapidas. Alem disso, sem cuidado, o
//    botao contaria varias vezes enquanto ficasse pressionado. A solucao deste codigo e
//    agir apenas na "borda de descida".
//  - BORDA DE DESCIDA (falling edge): o instante exato em que o botao MUDA de "solto" para
//    "pressionado". Detectamos isso comparando o estado de AGORA com o da ultima vez: so
//    contamos quando "esta pressionado agora E nao estava antes". Assim, segurar o botao
//    nao repete a acao; cada aperto vale uma navegacao.
static void buttons_timer_cb(lv_timer_t *t) {
    // 'static' DENTRO de uma funcao = a variavel e criada uma vez e MANTEM seu valor entre
    // as chamadas (nao e recriada a cada vez, como uma variavel local normal). E assim que
    // "lembramos" o estado dos botoes da ultima passagem para detectar a borda.
    static bool prev_down = false;   // o botao "voltar" estava pressionado na ultima vez?
    static bool next_down = false;   // e o botao "avancar"?
    static bool both_down = false;   // e o combo (os dois juntos)?

    // gpio_get_level(pino) le o nivel logico do pino: 1 (HIGH) ou 0 (LOW). Como configuramos
    // os botoes com pull-up (o pino fica em HIGH solto, e o botao o liga ao GND ao ser
    // apertado), nivel 0 significa PRESSIONADO. A comparacao "== 0" converte isso em um
    // bool legivel: prev_now = true quando o botao esta apertado AGORA.
    bool prev_now = (gpio_get_level(BTN_PREV_GPIO) == 0);
    bool next_now = (gpio_get_level(BTN_NEXT_GPIO) == 0);
    bool both_now = prev_now && next_now;   // '&&' = E logico: true so se os dois estao apertados

    if (both_now) {
        // Os dois botoes ao mesmo tempo = um "combo" (atalho reservado para o futuro).
        // Tratamos separado para que apertar os dois NAO seja interpretado como prev + next
        // individuais. Tambem aplicamos borda aqui: '!both_down' garante que so logamos uma
        // vez, na transicao "nao era combo" -> "agora e combo", e nao a cada 30 ms.
        if (!both_down) {
            ESP_LOGI(TAG, "Combo: os dois botoes pressionados juntos");
        }
    } else {
        // Aqui esta a deteccao de borda de descida para cada botao individual:
        // "(esta pressionado AGORA) E (NAO estava pressionado antes)".
        // O '!' e o NAO logico (inverte true/false).
        if (prev_now && !prev_down) {
            page_prev();   // dispara a acao uma unica vez, no momento do aperto
        }
        if (next_now && !next_down) {
            page_next();
        }
    }

    // Por fim, salvamos o estado de AGORA nas variaveis static, para que na PROXIMA chamada
    // (daqui a 30 ms) elas representem o "antes". E isso que torna a deteccao de borda possivel.
    prev_down = prev_now;
    next_down = next_now;
    both_down = both_now;
}

// ---------- LVGL <-> esp_lcd (ponte entre a lib grafica e o hardware) ----------
// As tres funcoes abaixo sao "callbacks": nos as escrevemos, mas quem as CHAMA sao as
// bibliotecas (o driver do display e o LVGL), nos momentos certos. Elas formam a ponte
// entre o "mundo do desenho" (LVGL) e o "mundo do hardware" (esp_lcd/painel).

// notify_lvgl_flush_ready: chamado pelo DRIVER do display quando a transferencia DMA de um
// buffer para a tela TERMINA. Nosso papel aqui e so avisar o LVGL que aquele buffer ja foi
// enviado e pode voltar a ser usado para desenhar o proximo trecho.
// Detalhe importante: este callback roda em CONTEXTO DE INTERRUPCAO (ISR) - um modo especial,
// disparado por hardware, que "interrompe" o que a CPU fazia. Em uma ISR vale a regra: faca
// o MINIMO e o mais rapido possivel, sem operacoes demoradas ou bloqueantes.
// Parametros: panel_io (de qual I/O veio o evento) e edata (detalhes do evento) nao sao
// usados aqui; user_ctx e o "contexto" que registramos antes (passamos o 'disp').
static bool notify_lvgl_flush_ready(esp_lcd_panel_io_handle_t panel_io, esp_lcd_panel_io_event_data_t *edata, void *user_ctx) {
    // user_ctx chega como void* (ponteiro generico). O '(lv_display_t *)' e um cast que o
    // reinterpreta de volta como ponteiro de display - recuperando o que guardamos no registro.
    lv_display_t *disp = (lv_display_t *)user_ctx;
    // lv_display_flush_ready(disp): diz ao LVGL "o flush terminou, o buffer esta livre".
    // E isso que destrava o LVGL para preparar/enviar o proximo pedaco (ciclo do double buffer).
    lv_display_flush_ready(disp);
    // O retorno bool indica se este callback acordou uma task de maior prioridade que exija
    // troca imediata de contexto. Nao e o caso aqui, entao 'false'.
    return false;
}

// lvgl_flush_cb: chamado pelo LVGL quando ele terminou de desenhar uma regiao em um buffer
// e quer "despejar" (flush) esses pixels na tela. E o caminho de saida da imagem.
// Parametros:
//   disp   = o display de origem (usamos para recuperar o handle do painel).
//   area   = retangulo (x1,y1)-(x2,y2) da tela que foi desenhado e precisa ser atualizado.
//   px_map = ponteiro para os bytes dos pixels desse retangulo (a imagem em si).
static void lvgl_flush_cb(lv_display_t *disp, const lv_area_t *area, uint8_t *px_map) {
    // Recupera o handle do painel que havíamos guardado com lv_display_set_user_data().
    // De novo um cast de void* para o tipo concreto (esp_lcd_panel_handle_t).
    esp_lcd_panel_handle_t panel = (esp_lcd_panel_handle_t)lv_display_get_user_data(disp);
    // Le os limites do retangulo. O operador '->' acessa um campo de um struct VIA PONTEIRO
    // (area e um ponteiro; area->x1 equivale a (*area).x1).
    int x1 = area->x1, x2 = area->x2, y1 = area->y1, y2 = area->y2;

    // Correcao de endianness (lembre do .data_endian = BIG na secao 5): o LVGL gera cada
    // pixel RGB565 em little-endian (byte baixo primeiro), mas o ST7789 quer o byte alto
    // primeiro. lv_draw_sw_rgb565_swap troca os 2 bytes de cada pixel, no lugar (in-place).
    // px_count = numero de pixels no retangulo = largura * altura. Os "+1" estao ai porque os
    // limites sao INCLUSIVOS: de x1 ate x2 ha (x2 - x1 + 1) colunas (idem para as linhas).
    uint32_t px_count = (x2 - x1 + 1) * (y2 - y1 + 1);
    lv_draw_sw_rgb565_swap(px_map, px_count);

    // esp_lcd_panel_draw_bitmap(panel, x_inicio, y_inicio, x_fim, y_fim, pixels): envia o
    // bloco de pixels para a regiao da tela. ATENCAO: esta API usa limites EXCLUSIVOS no fim
    // (1 alem do ultimo pixel), por isso passamos x2+1 e y2+1. O envio em si e feito por DMA;
    // quando terminar, o driver chamara notify_lvgl_flush_ready (acima) para fechar o ciclo.
    esp_lcd_panel_draw_bitmap(panel, x1, y1, x2 + 1, y2 + 1, px_map);
}

// increase_lvgl_tick: callback do TIMER de hardware (configurado na secao 8 do app_main).
// O 'arg' e um ponteiro de contexto opcional (nao usamos). Sua unica tarefa e avisar ao
// LVGL que o tempo avancou: lv_tick_inc(2) soma 2 ms ao "relogio" interno do LVGL. O valor
// "2" tem que casar com o periodo do timer (2000 us = 2 ms); se um mudar, o outro tambem deve.
static void increase_lvgl_tick(void *arg) {
    lv_tick_inc(2);   // informa ao LVGL: "passaram-se 2 ms"
}

// ---------- Construcao da UI (cria os widgets uma unica vez) ----------
// Chamada uma so vez (no inicio da lvgl_task). Monta a estrutura visual fixa: fundo, barra
// de titulo, corpo e rodape. Depois disso, durante a execucao, so o TEXTO de alguns labels
// muda (em render_page); os widgets em si nao sao recriados.
//
// Conceitos do LVGL usados aqui:
//  - Objeto (lv_obj_t): tudo na tela e um "objeto" (um painel, um label, etc.). Cada funcao
//    de criar retorna um PONTEIRO para o objeto criado.
//  - Hierarquia pai/filho: ao criar um objeto, informamos seu "pai". O filho fica DENTRO do
//    pai e e posicionado em relacao a ele. A tela (screen) e a raiz dessa arvore.
//  - Estilo: cor, tamanho, borda, alinhamento sao "estilos" aplicados a cada objeto.
//    LV_PART_MAIN = a "parte principal" do objeto (objetos complexos tem outras partes).
static void build_ui(void) {
    // lv_screen_active() devolve a TELA ativa - o objeto raiz que ocupa o display inteiro e
    // dentro do qual penduramos todo o resto.
    lv_obj_t *scr = lv_screen_active();
    // lv_color_hex(0xRRGGBB) cria uma cor a partir de um codigo hexadecimal (mesmo formato
    // usado em web/CSS): aqui 0x101418 = um cinza-azulado bem escuro, usado como fundo.
    lv_obj_set_style_bg_color(scr, lv_color_hex(0x101418), LV_PART_MAIN);
    // Opacidade do fundo. LV_OPA_COVER = 100% opaco (cobre totalmente, sem transparencia).
    lv_obj_set_style_bg_opa(scr, LV_OPA_COVER, LV_PART_MAIN);

    // --- Barra de titulo no topo ---
    // lv_obj_create(pai): cria um objeto "container" (um painel/retangulo) filho da tela.
    lv_obj_t *header = lv_obj_create(scr);
    // lv_obj_set_size(obj, largura, altura): em pixels. DISP_W (320) de largura x 40 de altura.
    lv_obj_set_size(header, DISP_W, 40);
    // lv_obj_align(obj, alinhamento, dx, dy): posiciona o objeto em relacao ao PAI.
    // LV_ALIGN_TOP_MID = encostado no topo, centralizado na horizontal. dx/dy = ajuste fino (0,0).
    lv_obj_align(header, LV_ALIGN_TOP_MID, 0, 0);
    lv_obj_set_style_bg_color(header, lv_color_hex(0x0078D4), LV_PART_MAIN);  // fundo azul da barra
    lv_obj_set_style_border_width(header, 0, LV_PART_MAIN);   // 0 = sem borda em volta
    lv_obj_set_style_radius(header, 0, LV_PART_MAIN);         // raio 0 = cantos retos (nao arredondados)
    // Por padrao, um container do LVGL permite rolagem se o conteudo nao couber. Como e so
    // uma barra fixa, removemos essa "flag" (capacidade) para nao haver rolagem acidental.
    lv_obj_clear_flag(header, LV_OBJ_FLAG_SCROLLABLE);

    // Label do titulo. lv_label_create(pai) cria um texto; aqui o pai e o header (fica DENTRO
    // da barra). Guardamos o ponteiro em title_label (variavel global) para mudar o texto depois.
    title_label = lv_label_create(header);
    lv_obj_set_style_text_color(title_label, lv_color_hex(0xFFFFFF), LV_PART_MAIN);  // texto branco
    lv_obj_align(title_label, LV_ALIGN_LEFT_MID, 4, 0);   // a esquerda da barra, 4 px de margem

    // Label "1/4" (indicador de pagina), tambem dentro do header, mas alinhado a direita.
    page_label = lv_label_create(header);
    lv_obj_set_style_text_color(page_label, lv_color_hex(0xFFFFFF), LV_PART_MAIN);
    lv_obj_align(page_label, LV_ALIGN_RIGHT_MID, -4, 0);  // dx negativo = afasta 4 px da borda direita

    // --- Corpo (conteudo da pagina) ---
    // Este label e filho DIRETO da tela (scr), nao do header: fica no meio da tela.
    body_label = lv_label_create(scr);
    lv_obj_set_style_text_color(body_label, lv_color_hex(0xE6E6E6), LV_PART_MAIN);   // cinza claro
    // Quando o texto tem varias linhas, alinha-as ao centro horizontalmente.
    lv_obj_set_style_text_align(body_label, LV_TEXT_ALIGN_CENTER, LV_PART_MAIN);
    lv_obj_align(body_label, LV_ALIGN_CENTER, 0, 8);   // centralizado, 8 px abaixo do centro exato

    // --- Rodape com dicas dos botoes ---
    // Label "solto" (variavel local, pois nunca mais mudaremos seu texto), filho da tela.
    lv_obj_t *footer = lv_label_create(scr);
    lv_obj_set_style_text_color(footer, lv_color_hex(0x8A8A8A), LV_PART_MAIN);   // cinza escuro/discreto
    lv_label_set_text(footer, "[GPIO0] < voltar     avancar > [GPIO14]");       // texto fixo de ajuda
    lv_obj_align(footer, LV_ALIGN_BOTTOM_MID, 0, -4);   // no rodape, 4 px acima da borda inferior

    // Com a estrutura pronta, render_page preenche os labels (titulo/corpo/indicador) com o
    // conteudo da pagina 0 ("Inicio"), deixando a tela inicial completa.
    render_page();
}

// ---------- Task do LVGL ----------
// Esta e a funcao da task criada na secao 9 do app_main. Ela e a "dona" da interface: e a
// UNICA que pode chamar funcoes do LVGL (lembre que o LVGL nao e thread-safe). Estrutura
// tipica de uma task: uma fase de PREPARACAO (roda uma vez) seguida de um LACO INFINITO
// (while(1)) que nunca retorna - uma task que "termina" deve ser apagada, nunca cair fora.
// O parametro 'arg' e o ponteiro opcional passado no xTaskCreate (passamos NULL).
static void lvgl_task(void *arg) {
    // -- Preparacao: configurar os pinos dos botoes como ENTRADA com pull-up interno. --
    // gpio_config_t = struct que descreve como configurar um ou mais GPIOs de uma vez.
    gpio_config_t btn_cfg = {
        // pin_bit_mask = mascara de bits: cada bit ligado representa um pino a configurar.
        // (1ULL << N) cria um numero com so o bit N ligado; o '|' junta os dois botoes numa
        // unica mascara. 1ULL = constante 1 do tipo 64 bits (a mascara tem 64 bits).
        .pin_bit_mask = (1ULL << BTN_PREV_GPIO) | (1ULL << BTN_NEXT_GPIO),
        .mode = GPIO_MODE_INPUT,                // ENTRADA: vamos LER o estado, nao escrever.
        // pull-up = um resistor interno que "puxa" o pino para HIGH quando nada o aterra.
        // Assim, solto = HIGH (1); apertar o botao liga o pino ao GND = LOW (0). E o que a
        // leitura "== 0 -> pressionado" em buttons_timer_cb assume.
        .pull_up_en = GPIO_PULLUP_ENABLE,
    };
    gpio_config(&btn_cfg);                      // aplica a configuracao ao hardware

    build_ui();                                 // cria toda a interface visual (uma unica vez)

    // lv_timer_create(callback, periodo_ms, user_data): cria um timer GERENCIADO pelo LVGL,
    // que sera chamado de dentro do lv_timer_handler (abaixo) no periodo indicado.
    // Este le os botoes a cada 30 ms - intervalo curto o bastante para parecer instantaneo,
    // e que tambem da o espacamento do debounce.
    lv_timer_create(buttons_timer_cb, 30, NULL);

    // Este atualiza a pagina de sensores 1x por segundo (casando com a cadencia do SGP30).
    lv_timer_create(sensors_timer_cb, 1000, NULL);

    ESP_LOGI(TAG, "Loop do LVGL rodando...");
    // -- Laco principal infinito da interface. --
    while (1) {
        // lv_timer_handler() e o "motor" do LVGL: ele verifica/dispara os lv_timers, processa
        // eventos e redesenha o que mudou (chamando o flush_cb quando preciso). Retorna quantos
        // MILISSEGUNDOS o LVGL pode dormir ate precisar ser chamado de novo.
        uint32_t delay_ms = lv_timer_handler();
        // Limitamos esse tempo: se nao ha nada agendado (LV_NO_TIMER_READY) ou se o LVGL pediu
        // um tempo longo, dormimos no maximo 50 ms. Isso garante que o laco volte a rodar com
        // frequencia suficiente para a UI continuar responsiva.
        if (delay_ms == LV_NO_TIMER_READY || delay_ms > 50) {
            delay_ms = 50;
        }
        // vTaskDelay(ticks) coloca esta task para DORMIR pelo tempo indicado, CEDENDO a CPU
        // para outras tasks (ex.: a do sensor) e para o sistema. Sem esse "dormir", o laco
        // giraria sem parar (busy-wait), consumindo 100% da CPU e travando o resto.
        // pdMS_TO_TICKS(ms) converte milissegundos para a unidade interna do FreeRTOS ("ticks").
        vTaskDelay(pdMS_TO_TICKS(delay_ms));
    }
}

// ---------- Task do SGP30 ----------
// Funcao da task criada por sgp30_start(). Roda em paralelo a UI, com prioridade menor.
// Responsabilidade unica: medir a qualidade do ar a cada 1 s (cadencia exigida pelo
// algoritmo de baseline do sensor) e PUBLICAR o resultado nas variaveis globais que o
// LVGL le. Note o padrao "produtor/consumidor": esta task produz os dados; a UI consome.
static void sgp30_task(void *arg) {
    while (1) {   // tasks vivem em um laco infinito (ver comentario na lvgl_task)
        uint16_t eco2, tvoc;   // variaveis locais que receberao a leitura desta volta
        // sgp30_measure_iaq escreve os valores via ponteiro (&eco2, &tvoc) e retorna um codigo:
        // ESP_OK se a leitura veio e passou na checagem de CRC; senao, um codigo de erro.
        esp_err_t err = sgp30_measure_iaq(&s_sgp30, &eco2, &tvoc);
        if (err == ESP_OK) {
            // Copia os valores lidos para as globais volatile. Como sao escritas de 16 bits
            // (atomicas no ESP32), o LVGL nunca le um valor "pela metade".
            s_eco2 = eco2;
            s_tvoc = tvoc;
            s_sgp30_ok = true;   // a partir daqui, render_page mostra numeros em vez de "aquecendo"
        } else {
            // ESP_LOGW = log de nivel "Warning" (aviso). esp_err_to_name converte o codigo de
            // erro (um numero) em um texto legivel. Nao derrubamos a task por uma falha isolada;
            // apenas avisamos e tentamos de novo na proxima volta.
            ESP_LOGW(TAG, "Leitura do SGP30 falhou: %s", esp_err_to_name(err));
        }
        // Dorme ~1 s ate a proxima medicao, cedendo a CPU. O algoritmo interno do SGP30 foi
        // calibrado assumindo exatamente 1 leitura por segundo - por isso o intervalo fixo.
        vTaskDelay(pdMS_TO_TICKS(1000));
    }
}

// ---------- sgp30_start(): liga o barramento I2C, inicializa o sensor e sobe a task ----------
// Chamada uma vez pelo app_main. Diferente da inicializacao do display (que usa
// ESP_ERROR_CHECK e ABORTA se falhar), aqui tratamos os erros "com jeitinho": se algo der
// errado, logamos e simplesmente RETORNAMOS sem subir a task. Assim, mesmo sem o sensor, a
// interface continua funcionando (a pagina Sensores fica em "aquecendo..." para sempre).
static void sgp30_start(void) {
    // Configuracao do barramento I2C no papel de "master" (quem comanda e gera o clock).
    i2c_master_bus_config_t bus_cfg = {
        .i2c_port = I2C_NUM_0,                  // o ESP32-S3 tem mais de um controlador I2C; usamos o #0.
        .sda_io_num = I2C_SDA_GPIO,             // pino SDA (dados) - definido no topo (GPIO 18)
        .scl_io_num = I2C_SCL_GPIO,             // pino SCL (clock) - definido no topo (GPIO 17)
        .clk_source = I2C_CLK_SRC_DEFAULT,      // qual relogio interno alimenta o I2C (o padrao serve)
        .glitch_ignore_cnt = 7,                 // ignora "glitches" (pulsos espurios) menores que 7 ciclos;
                                                //   filtra ruido eletrico na linha. 7 e o valor tipico.
        .flags.enable_internal_pullup = true,   // liga pull-ups internos nas linhas I2C. Funcionam para
                                                //   fios curtos; o ideal sao resistores externos de 4,7k.
    };
    i2c_master_bus_handle_t bus = NULL;         // handle do barramento (preenchido abaixo)
    // i2c_new_master_bus(&cfg, &out): cria/instala o barramento. Mesmo padrao "config -> handle".
    esp_err_t err = i2c_new_master_bus(&bus_cfg, &bus);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "Falha ao criar barramento I2C: %s", esp_err_to_name(err));  // ESP_LOGE = erro
        return;   // desiste do sensor, mas o programa segue
    }

    // sgp30_init (do nosso driver, em sgp30.c): adiciona o sensor ao barramento e envia o
    // comando Init_air_quality. Se nao retornar ESP_OK, provavelmente o sensor nao respondeu
    // (mal contato, fios trocados, endereco errado) - avisamos e desistimos.
    if (sgp30_init(&s_sgp30, bus) != ESP_OK) {
        ESP_LOGE(TAG, "SGP30 nao encontrado em SDA=%d/SCL=%d", I2C_SDA_GPIO, I2C_SCL_GPIO);
        return;
    }

    // Le o numero de serie de 48 bits apenas como DIAGNOSTICO: se aparecer no log, confirma
    // que a comunicacao I2C esta saudavel. %012llX = imprime em hexadecimal, com 12 digitos,
    // preenchendo com zeros a esquerda; "ll" indica um valor "long long" (64 bits).
    uint64_t serial = 0;
    if (sgp30_read_serial(&s_sgp30, &serial) == ESP_OK) {
        ESP_LOGI(TAG, "SGP30 serial: 0x%012llX", (unsigned long long)serial);
    }

    // Tudo certo: cria a task de leitura. Parametros (ver detalhes na secao 9 do app_main):
    // funcao=sgp30_task, nome="sgp30", pilha=4096 bytes (4 KB; ela usa bem menos que a UI),
    // parametro=NULL, prioridade=4 (abaixo da UI, que e 5), handle=NULL (nao vamos controla-la).
    xTaskCreate(sgp30_task, "sgp30", 4096, NULL, 4, NULL);
}

// ============================================================================
//  app_main(): ponto de entrada da aplicacao (o ESP-IDF chama esta funcao).
//  Faz toda a inicializacao do hardware e sobe as tasks; depois retorna.
// ============================================================================
void app_main(void) {
    // ------------------------------------------------------------------------
    // Bring-up do display: alimentacao, backlight, barramento i80, driver ST7789
    // e orientacao. Tudo isso foi movido para o modulo display.c. Aqui apenas
    // chamamos display_init(), que preenche 'disp_hw' com os handles prontos:
    //   disp_hw.panel -> usado pelo LVGL para desenhar (no lvgl_flush_cb)
    //   disp_hw.io    -> usado para registrar o callback de fim de DMA (secao 7)
    // ESP_ERROR_CHECK aborta se a inicializacao do display falhar (recurso critico).
    // ------------------------------------------------------------------------
    display_t disp_hw;
    ESP_ERROR_CHECK(display_init(&disp_hw));

    // --- 7. Inicializa o LVGL ---
    // O hardware esta pronto e ligado. Agora entra o LVGL (Light and Versatile Graphics
    // Library): a biblioteca que cria os widgets (labels, paineis, botoes) e desenha tudo.
    // Nesta secao nos (a) ligamos o LVGL, (b) damos a ele memoria para desenhar, (c) criamos
    // o objeto display e (d) ensinamos a ele COMO entregar os pixels ao nosso painel ST7789.
    ESP_LOGI(TAG, "Inicializando LVGL...");

    // lv_init(): prepara o estado interno do LVGL (gerenciador de memoria, lista de objetos,
    // sistema de timers...). Como toda biblioteca, precisa ser inicializada UMA unica vez,
    // antes de qualquer outra chamada do LVGL (criar display, widgets, etc.).
    lv_init();

    // -- (b) Buffers de desenho --
    // O LVGL nao escreve pixel por pixel direto no painel (seria lento). Em vez disso ele
    // desenha primeiro numa area de RAM (o "buffer") e depois essa area inteira e copiada
    // para a tela de uma vez. Aqui calculamos o tamanho de UM buffer:
    //  DISP_W            = 320  -> largura total da tela em pixels
    //  40                = 40   -> altura, em linhas, da "faixa" desenhada por vez. Nao
    //                              precisamos do buffer da tela inteira porque usamos render
    //                              PARCIAL (ver abaixo); 40 linhas e um meio-termo entre uso
    //                              de RAM e numero de transferencias.
    //  sizeof(uint16_t)  = 2    -> bytes por pixel. uint16_t = inteiro de 16 bits = 2 bytes,
    //                              que e exatamente o tamanho de um pixel RGB565.
    //  => draw_buffer_sz = 320 * 40 * 2 = 25600 bytes (25 KB) por buffer.
    // size_t = tipo de inteiro sem sinal usado pela linguagem C para representar TAMANHOS e
    //          contagens de bytes (o tipo que malloc e sizeof usam/retornam).
    size_t draw_buffer_sz = DISP_W * 40 * sizeof(uint16_t);

    // Criamos DOIS buffers -> tecnica de "double buffering" (buffer duplo):
    //   enquanto o buffer A esta sendo ENVIADO para a tela (transferencia em andamento), o
    //   LVGL ja pode DESENHAR o proximo quadro no buffer B. Quando A termina, troca-se: B
    //   vai para a tela e A volta a ser desenhado. Isso evita ter que "esperar" o envio
    //   terminar e deixa a interface mais fluida, sem travadas.
    //
    // DMA (Direct Memory Access) = um periferico que copia blocos de memoria SOZINHO, sem
    //   ocupar a CPU. Aqui o envio do buffer para o painel e feito por DMA, liberando a CPU
    //   para ja ir desenhando o proximo quadro. Mas o DMA so consegue acessar certas regioes
    //   de memoria -> por isso os buffers precisam ser alocados com MALLOC_CAP_DMA.
    //
    // heap_caps_malloc(tamanho, capacidades) = como o malloc comum (aloca 'tamanho' bytes no
    //   heap = area de memoria dinamica), mas permite EXIGIR caracteristicas da memoria:
    //     MALLOC_CAP_DMA      -> precisa ser acessivel pelo DMA (obrigatorio aqui).
    //     MALLOC_CAP_INTERNAL -> RAM interna do chip (mais rapida que a PSRAM externa).
    //   O operador '|' (OU bit a bit) COMBINA as duas flags numa so exigencia: "memoria
    //   interna E acessivel por DMA". Retorna o endereco do bloco, ou NULL se faltar memoria.
    // void* = ponteiro "generico" (endereco de memoria sem um tipo associado); serve para
    //   qualquer tipo de dado, e o LVGL o interpretara como pixels.
    void *buf1 = heap_caps_malloc(draw_buffer_sz, MALLOC_CAP_DMA | MALLOC_CAP_INTERNAL);
    void *buf2 = heap_caps_malloc(draw_buffer_sz, MALLOC_CAP_DMA | MALLOC_CAP_INTERNAL);
    // assert(condicao) = checagem de sanidade: se a condicao for FALSA, o programa para na
    //   hora e informa o arquivo/linha. Aqui garante que a alocacao deu certo (ponteiro nao
    //   e NULL); sem os buffers a UI nao tem como funcionar, entao parar e melhor que seguir
    //   com um ponteiro invalido (que causaria um crash confuso mais adiante).
    assert(buf1 != NULL);   // se a alocacao falhar, para aqui (nao da pra continuar)
    assert(buf2 != NULL);

    // -- (c) Objeto display do LVGL --
    // lv_display_t = estrutura interna do LVGL que representa UMA tela. lv_display_create(
    // largura, altura) cria essa estrutura na resolucao em paisagem (320x170) e devolve um
    // PONTEIRO para ela (disp). Guardamos esse ponteiro para configurar a tela nas linhas
    // seguintes. (Toda a UI - header, labels, footer - sera desenhada nesta tela.)
    lv_display_t *disp = lv_display_create(DISP_W, DISP_H);

    // lv_display_set_buffers(disp, buf1, buf2, tamanho, modo): entrega os dois buffers ao
    // LVGL e escolhe o modo de renderizacao.
    //   LV_DISPLAY_RENDER_MODE_PARTIAL = renderizacao PARCIAL: o LVGL redesenha somente a
    //   regiao que mudou na tela (ex.: so o texto que trocou), nao a tela inteira. E mais
    //   rapido e usa muito menos RAM -> e por isso que o buffer pode ter apenas 40 linhas
    //   em vez das 170 da tela toda. (Existe tambem o modo FULL, que exige buffer do tamanho
    //   da tela inteira; nao precisamos dele aqui.)
    lv_display_set_buffers(disp, buf1, buf2, draw_buffer_sz, LV_DISPLAY_RENDER_MODE_PARTIAL);

    // -- (d) Conectar o LVGL ao hardware --
    // callback = uma funcao NOSSA cujo endereco entregamos a uma biblioteca, para que ELA a
    //   chame quando um evento acontecer (em vez de nos a chamarmos). E uma "funcao de retorno".
    // lv_display_set_flush_cb(disp, fn): registra o "flush callback". O LVGL vai chamar fn
    //   toda vez que terminar de desenhar uma regiao e precisar "despeja-la" (flush) na tela.
    //   A nossa funcao (lvgl_flush_cb) pega esses pixels e manda para o painel ST7789.
    lv_display_set_flush_cb(disp, lvgl_flush_cb);

    // lv_display_set_user_data(disp, ptr): cada display do LVGL tem um espaco livre para
    //   guardarmos um ponteiro qualquer ("user data" = dado do usuario). Guardamos ali o
    //   o handle do painel (disp_hw.panel, vindo do display_init). Motivo: o flush_cb recebe
    //   apenas o 'disp' como parametro; e atraves desse user_data que ele recupera o handle
    //   do painel para conseguir desenhar.
    lv_display_set_user_data(disp, disp_hw.panel);

    // esp_lcd_panel_io_register_event_callbacks(io, callbacks, contexto): registra funcoes
    //   para serem chamadas em EVENTOS da camada de I/O. O evento que nos interessa:
    //     .on_color_trans_done = "a transferencia de cor (pixels) terminou".
    //   Quando o DMA acaba de enviar um buffer para o painel, o driver dispara esse evento
    //   chamando notify_lvgl_flush_ready, que avisa o LVGL: "o buffer ja foi, pode reusar".
    //   E o elo que fecha o ciclo do double buffering.
    //   O 3o argumento (disp) e o "contexto" = um ponteiro repassado de volta ao callback,
    //   para ele saber QUAL display liberar. (Mesma ideia do user_data, mas para o evento.)
    //
    // &(esp_lcd_panel_io_callbacks_t){ ... } = "compound literal": um recurso do C que cria
    //   um struct anonimo e temporario bem ali na expressao, e o '&' pega o endereco dele.
    //   Evita declarar uma variavel separada so para passar o struct para a funcao.
    esp_lcd_panel_io_register_event_callbacks(disp_hw.io, &(esp_lcd_panel_io_callbacks_t){
        .on_color_trans_done = notify_lvgl_flush_ready,
    }, disp);

    // --- 8. Timer que alimenta o "relogio" do LVGL ---
    // O LVGL e movido a tempo: animacoes, debounce dos botoes, atualizacao dos sensores -
    // tudo depende de saber "quantos milissegundos ja se passaram". O LVGL nao le o relogio
    // sozinho; ELE precisa ser AVISADO periodicamente, atraves da funcao lv_tick_inc(ms).
    // Para fazer esse aviso de forma automatica e regular, criamos um TIMER de HARDWARE.
    //
    // Timer (esp_timer) = um contador do chip que, ao atingir um intervalo programado,
    //   dispara (chama) uma funcao nossa. "De hardware" = a contagem e feita pelo proprio
    //   silicio, com boa precisao, sem depender de a CPU ficar contando em um laco.
    // O fluxo: esp_timer dispara a cada 2 ms -> chama increase_lvgl_tick -> que faz
    //   lv_tick_inc(2) -> o LVGL atualiza seu "relogio" interno em 2 ms.

    // struct esp_timer_create_args_t = a configuracao do timer (o mesmo padrao "preenche um
    // struct e passa para a funcao construtora" que ja vimos no display).
    //  .callback = &increase_lvgl_tick
    //     Funcao a ser chamada a cada disparo. O '&' pega o ENDERECO da funcao (um "ponteiro
    //     de funcao"): nao estamos CHAMANDO a funcao aqui (nao tem os parenteses '()'),
    //     estamos dizendo ONDE ela esta para o timer poder chama-la depois.
    //  .name = "lvgl_tick"
    //     Apenas um rotulo textual, util em ferramentas de diagnostico/depuracao.
    const esp_timer_create_args_t tick_args = {
        .callback = &increase_lvgl_tick, .name = "lvgl_tick"
    };
    // Handle (controle) do timer, preenchido por esp_timer_create(). Inicia NULL e a funcao
    // escreve nele o timer criado - mesmo padrao "config -> handle" do barramento/painel.
    esp_timer_handle_t tick_timer = NULL;
    // esp_timer_create(&args, &handle): CRIA o timer a partir da config, mas ele ainda fica
    // PARADO (nao comeca a contar/disparar). Separa-se "criar" de "iniciar".
    ESP_ERROR_CHECK(esp_timer_create(&tick_args, &tick_timer));
    // esp_timer_start_periodic(timer, periodo): INICIA o timer em modo PERIODICO, ou seja,
    // ele dispara repetidamente a cada 'periodo' (e nao so uma vez). ATENCAO a unidade: o
    // periodo e em MICROSSEGUNDOS (us). 1 ms = 1000 us, entao 2000 us = 2 ms. Combina com o
    // lv_tick_inc(2) la dentro do callback (os "2" tem que bater com o periodo do timer).
    ESP_ERROR_CHECK(esp_timer_start_periodic(tick_timer, 2000));

    // --- 9. Sobe as tasks ---
    // Task = no FreeRTOS (o sistema operacional de tempo real que roda por baixo), uma task
    //   e uma LINHA DE EXECUCAO independente, parecida com uma "thread". Cada task tem sua
    //   propria funcao e seu proprio espaco de execucao.
    // Escalonador (scheduler) = a parte do FreeRTOS que decide qual task roda em cada
    //   instante. Como o chip tem poucos nucleos, o escalonador ALTERNA rapidamente entre as
    //   tasks, dando a ILUSAO de que todas rodam ao mesmo tempo (concorrencia). Por isso a UI
    //   e a leitura do sensor podem "rodar em paralelo" mesmo compartilhando o processador.
    // Pilha (stack) = a area de memoria que uma task usa para suas variaveis locais e para
    //   as chamadas de funcao. Cada task tem a sua; se ela estourar (overflow), a task quebra.
    // Prioridade = um numero que diz ao escalonador quem tem preferencia. MAIOR numero =
    //   MAIS prioridade. Tasks de maior prioridade "passam na frente" das de menor.
    //
    // xTaskCreate(funcao, nome, tamanho_da_pilha, parametro, prioridade, &handle):
    //  funcao          = lvgl_task -> a funcao que a task executa (o laco infinito da UI).
    //  nome            = "lvgl"    -> rotulo textual para depuracao.
    //  tamanho_da_pilha= 8192      -> 8 KB de pilha so para esta task. O LVGL consome bastante
    //                                 pilha ao desenhar, por isso reservamos um valor folgado.
    //  parametro       = NULL      -> argumento opcional repassado a funcao (void *arg). Nao
    //                                 precisamos passar nada, entao NULL.
    //  prioridade      = 5         -> prioridade da UI. Fica ACIMA da task do sensor (que usa 4).
    //  &handle         = NULL      -> onde guardar uma referencia para controlar a task depois
    //                                 (suspender, apagar...). Nao precisamos, entao NULL.
    xTaskCreate(lvgl_task, "lvgl", 8192, NULL, 5, NULL);

    // SGP30: chama a funcao (definida acima) que cria o barramento I2C, inicializa o sensor
    // e, se tudo der certo, sobe a sgp30_task com PRIORIDADE 4. Como 4 < 5 (a da UI), se as
    // duas quiserem rodar ao mesmo tempo a UI tem preferencia -> a tela nunca "engasga" por
    // causa da leitura do sensor. Se o sensor falhar, a UI continua funcionando normalmente.
    sgp30_start();

    // FIM do app_main. Aqui vem uma diferenca importante em relacao a um programa de PC:
    // em um PC, quando a funcao main() retorna, o programa ENCERRA. Aqui NAO: o app_main e
    // apenas o "instalador" que e chamado uma vez no boot para montar tudo. Quando ele
    // retorna, o FreeRTOS continua rodando e as TASKS que criamos (lvgl e sgp30) seguem
    // executando para sempre, junto com o timer de tick. Por isso a interface continua viva
    // mesmo depois que esta funcao termina.
}
