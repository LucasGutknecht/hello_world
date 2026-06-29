// ============================================================================
//  display.c  -  Bring-up do painel ST7789 da LilyGO T-Display-S3 (barramento i80)
// ----------------------------------------------------------------------------
//  Implementa display_init(), declarado em display.h. Concentra aqui tudo que e
//  detalhe de HARDWARE do display: os pinos da placa e a sequencia de comandos
//  que liga, configura e orienta o painel. O main.c nao precisa saber nada disso;
//  ele so chama display_init() e usa os handles devolvidos.
// ============================================================================

#include "display.h"

#include "driver/gpio.h"            // gpio_config(), gpio_set_level()
#include "esp_lcd_panel_io.h"       // camada de I/O do display (barramento i80)
#include "esp_lcd_panel_vendor.h"   // driver do ST7789 (esp_lcd_new_panel_st7789)
#include "esp_lcd_panel_ops.h"      // operacoes do painel: reset, init, orientacao...
#include "esp_log.h"                // ESP_LOGI/E

static const char *TAG = "display";   // rotulo deste modulo no monitor serial

// ---------- Pinos do LCD na LilyGO T-Display-S3 ----------
// Detalhe interno do modulo: o main.c nao precisa conhecer estes numeros. Se a placa
// (ou a fiacao) mudar, altera-se so aqui. Os nomes deixam o codigo legivel.
#define LCD_BITWIDTH     8    // barramento paralelo de 8 bits (i80)
#define PIN_NUM_LCD_DC   7    // DC = Data/Command: diz se o byte e comando ou dado
#define PIN_NUM_LCD_WR   8    // WR = Write strobe: pulso que "trava" cada byte no display
#define PIN_NUM_LCD_RD   9    // RD = Read strobe: nao lemos, mas precisa ficar em HIGH
#define PIN_NUM_LCD_RST  5    // RST = Reset do controlador do painel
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

// ============================================================================
//  display_init(): executa as "secoes 1 a 6" do bring-up e devolve os handles.
// ============================================================================
esp_err_t display_init(display_t *out) {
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
    //     RD = Read strobe: nao usamos leitura do display, mas o pino precisa ficar em HIGH para que o display nao interprete leituras indevidas. RD e usado para ler dados do display, mas como nao estamos lendo, mantemos em HIGH para evitar problemas.
    //     WR = Write strobe: usado para enviar dados para o display. O driver i80 controla apenas WR, entao RD precisa ser configurado manualmente. O motivo e que o display pode interpretar leituras indevidas se RD estiver em LOW, mesmo que nao estejamos lendo dados. Portanto, configuramos RD como saida e colocamos em HIGH para garantir que o display funcione corretamente.
    // O barramento i80 desta placa so usa o strobe WR; o RD precisa ficar fixo em
    // HIGH (inativo), senao o display pode interpretar leituras indevidas.
    gpio_config_t rd = { .mode = GPIO_MODE_OUTPUT, .pin_bit_mask = 1ULL << PIN_NUM_LCD_RD };
    gpio_config(&rd);
    gpio_set_level(PIN_NUM_LCD_RD, 1);

    // --- 3. Cria o barramento paralelo i80 (8 fios de dados + WR + DC) ---
    // Esse barramento paralelo deve ser criado pois o driver do ST7789 precisa dele para enviar comandos e dados para o display. O barramento i80 e um protocolo de comunicacao paralelo que permite transferir dados rapidamente entre o microcontrolador e o display. Ele utiliza 8 fios de dados (D0 a D7) para enviar os bits de cada pixel, alem dos sinais de controle WR (Write) e DC (Data/Command) para indicar se os dados enviados sao comandos ou informacoes de pixel. A criacao do barramento i80 e essencial para que o driver do ST7789 funcione corretamente e possa controlar o display de forma eficiente.

    // ESP_LOGI = log de informacao. TAG = rotulo do modulo (display). A mensagem aparece no monitor serial. Essa funcao pode ser usada em lugares onde queremos informar o usuario sobre o progresso da inicializacao, como por exemplo quando estamos configurando o barramento i80. O log ajuda a depurar problemas e entender o fluxo do programa.
    ESP_LOGI(TAG, "Inicializando barramento i80...");

    // Cria uma variavel do tipo esp_lcd_i80_bus_handle_t (um ponteiro opaco que representa o barramento i80) e inicializa como NULL. O handle sera preenchido pela funcao esp_lcd_new_i80_bus() se a criacao do barramento for bem-sucedida. O handle e usado posteriormente para configurar a camada de I/O do painel e criar o driver do ST7789.
    // Bus = barramento i80. O handle e um ponteiro opaco que representa o barramento i80 criado pelo driver. Ele sera usado posteriormente para configurar a camada de I/O do painel e criar o driver do ST7789.
    // Handle = ponteiro opaco que representa um objeto criado pelo driver. Ele e usado para interagir com o objeto sem expor sua implementacao interna. No caso do barramento i80, o handle e usado para configurar a camada de I/O do painel e criar o driver do ST7789.
    // I/O = Input/Output. A camada de I/O do painel e responsavel por enviar comandos e dados para o display atraves do barramento i80. Ela abstrai os detalhes do protocolo de comunicacao e fornece uma interface padronizada para o driver do ST7789.
    // Driver = conjunto de funcoes que controlam o hardware do display. O driver do ST7789 utiliza a camada de I/O do painel para enviar comandos e dados para o display, permitindo que o software desenhe imagens e textos na tela.
    // ST7789 = controlador do display LCD utilizado na placa T-Display-S3. Ele recebe comandos e dados do microcontrolador atraves do barramento i80 e controla a exibicao de pixels na tela.
    // Controlador = componente do display que interpreta os comandos e dados enviados pelo microcontrolador e controla a exibicao de pixels na tela. O ST7789 e um controlador popular para displays LCD coloridos, suportando resolucoes e formatos de cor variados.
    esp_lcd_i80_bus_handle_t i80_bus = NULL;

    // Cria-se um struct esp_lcd_i80_bus_config_t que contem a configuracao do barramento i80. Os campos do struct sao preenchidos com os pinos utilizados para o barramento, a largura do barramento (8 bits), e o tamanho maximo de transferencia (tela inteira em RGB565). O struct e passado para a funcao esp_lcd_new_i80_bus() que cria o barramento i80 e retorna um handle para ele.
    // .dc_gpio_num = PIN_NUM_LCD_DC: pino que indica se o byte enviado e comando (0) ou dado (1). O driver do ST7789 usa este pino para diferenciar entre comandos de configuracao e dados de pixel.
    // .wr_gpio_num = PIN_NUM_LCD_WR: pino que envia um pulso de escrita para o display. Cada vez que um byte e enviado, o driver do ST7789 gera um pulso neste pino para "travar" o byte no display.
    // .data_gpio_nums = { PIN_NUM_LCD_D0, ..., PIN_NUM_LCD_D7 }: array com os 8 pinos de dados do barramento i80, em ordem. Cada pino corresponde a um bit do byte enviado ao display, permitindo transferir 8 bits de cada vez.
    // .bus_width = LCD_BITWIDTH: largura do barramento em bits (8 bits). O driver do ST7789 e o display estao configurados para receber 8 bits por transferencia, o que permite uma comunicacao rapida e eficiente.
    // .max_transfer_bytes = DISP_W * DISP_H * sizeof(uint16_t): tamanho maximo de uma transferencia em bytes.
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
    // ESP_ERROR_CHECK = macro que verifica o retorno de uma funcao do ESP-IDF. Se a funcao retornar um erro (diferente de ESP_OK), o programa e abortado e o erro e exibido no monitor serial. Isso e util para detectar problemas de inicializacao, como falha ao criar o barramento i80.
    //   esp_lcd_new_i80_bus() = funcao que cria o barramento i80 com a configuracao fornecida. Ela aloca recursos de hardware, configura os pinos e inicializa o driver do barramento. Se a criacao for bem-sucedida, ela retorna ESP_OK e preenche o handle i80_bus com um ponteiro para o barramento criado. Caso contrario, retorna um codigo de erro indicando o problema. Ela recebe dois argumentos: o endereco do struct bus_config, que contem a configuracao do barramento i80, e o endereco do ponteiro i80_bus, que sera preenchido com o handle do barramento criado. O handle e usado posteriormente para configurar a camada de I/O do painel e criar o driver do ST7789.
    // &bus_config = endereco do struct bus_config, necessario porque a funcao espera um ponteiro para o struct. O struct contem a configuracao do barramento i80, incluindo os pinos utilizados, a largura do barramento e o tamanho maximo de transferencia.
    // &i80_bus = endereco do ponteiro i80_bus, que sera preenchido pela funcao com o handle do barramento criado. O handle e usado posteriormente para configurar a camada de I/O do painel e criar o driver do ST7789.
    ESP_ERROR_CHECK(esp_lcd_new_i80_bus(&bus_config, &i80_bus));

    // --- 4. Camada de I/O do painel sobre o barramento i80 ---
    // Aqui faremos o seguinte: o barramento i80 e um "canal" de comunicacao; a camada de I/O do painel e um "adaptador" que entende os comandos do ST7789 e envia para o barramento. O driver do ST7789 vai usar esta camada de I/O para enviar comandos e dados para o display.
    // Tipo esp_lcd_panel_io_handle_t = ponteiro opaco que representa a camada de I/O do painel. Ele sera preenchido pela funcao esp_lcd_new_panel_io_i80() se a criacao da camada de I/O for bem-sucedida. O handle e usado posteriormente para criar o driver do ST7789.
    // tipo struct esp_lcd_panel_io_i80_config_t = struct que contem a configuracao da camada de I/O do painel. Os campos do struct sao preenchidos com o pino CS (chip select), a frequencia do clock do pixel, a profundidade da fila de transferencias, o numero de bits dos comandos e parametros, e os niveis logicos do pino DC (data/command). O struct e passado para a funcao esp_lcd_new_panel_io_i80() que cria a camada de I/O do painel e retorna um handle para ela.
    //  .cs_gpio_num = -1: indica que nao ha pino CS (chip select) usado. O display esta sempre selecionado, entao o barramento i80 nao precisa controlar o CS. O valor -1 e usado para indicar que o CS nao sera usado.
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
    // Ate aqui montamos a "tubulacao" em duas camadas: o barramento i80 (o canal fisico de
    // 8 fios + WR + DC) e a camada de I/O (o adaptador que fala "comandos e dados"). Agora
    // criamos a 3a camada, o DRIVER do painel.
    // Driver (relembrando) = conjunto de funcoes que sabem os comandos especificos de UM
    //   modelo de controlador. O ST7789 tem um "dicionario" proprio de comandos (codigos
    //   como 0x11 = sair do sleep, 0x29 = ligar display, 0x2A/0x2B = definir janela de
    //   desenho...). O driver esconde esses codigos atras de funcoes com nome (reset, init,
    //   draw_bitmap...) e os envia para o painel atraves da camada de I/O (io_handle).
    // Resultado desta secao = panel_handle, o "controle remoto" do painel que usaremos na
    //   secao 6 (para inicializar/orientar) e no flush_cb (para desenhar pixels).
    ESP_LOGI(TAG, "Inicializando ST7789...");   // log informativo no monitor serial

    esp_lcd_panel_handle_t panel_handle = NULL;

    // struct esp_lcd_panel_dev_config_t = a configuracao do DRIVER do painel. Note que ela
    // descreve o PAINEL em si (reset, cor), e nao o barramento (que ja foi configurado antes).
    // Campo a campo:
    //
    //  .reset_gpio_num = PIN_NUM_LCD_RST (pino 5)
    //     Pino fisico ligado a entrada RST (reset) do controlador. "Reset por hardware" =
    //     reiniciar o chip dando um pulso eletrico nesse pino (em vez de mandar um comando
    //     por software). O driver faz esse pulso quando chamarmos esp_lcd_panel_reset().
    //
    //  .data_endian = LCD_RGB_DATA_ENDIAN_BIG
    //     "Endianness" = a ORDEM em que os bytes de um valor de varios bytes sao colocados
    //     na memoria/no fio. Uma cor RGB565 ocupa 2 bytes; eles podem ir em duas ordens:
    //       - BIG-endian  : o byte mais significativo (o "mais pesado") vai PRIMEIRO.
    //       - LITTLE-endian: o byte menos significativo vai primeiro.
    //     O ST7789 espera BIG-endian. Porem o LVGL gera os pixels em LITTLE-endian (padrao
    //     do ESP32). Por isso, no lvgl_flush_cb (no main.c), chamamos lv_draw_sw_rgb565_swap()
    //     para inverter os 2 bytes de cada pixel antes de enviar. (Esse campo e o "contrato"
    //     que justifica aquela troca la no flush.)
    //
    //  .bits_per_pixel = 16
    //     "Profundidade de cor" = quantos bits descrevem a cor de 1 pixel. 16 bits = formato
    //     RGB565, dividido assim: 5 bits para vermelho, 6 para verde, 5 para azul (total 16).
    //     O verde ganha 1 bit a mais porque o olho humano e mais sensivel a essa cor.
    //     16 bits/pixel = 2 bytes/pixel, o que explica o sizeof(uint16_t) que aparece nos
    //     calculos de buffer e de max_transfer_bytes.
    esp_lcd_panel_dev_config_t panel_config = {
        .reset_gpio_num = PIN_NUM_LCD_RST,            // pino de reset do painel
        .data_endian = LCD_RGB_DATA_ENDIAN_BIG,       // ordem dos bytes da cor (big-endian)
        .bits_per_pixel = 16,                         // RGB565 = 16 bits por pixel
    };
    // esp_lcd_new_panel_st7789(io, config, &out): funcao "construtora" do driver do ST7789.
    // Argumentos:
    //   io_handle      -> a camada de I/O por onde o driver vai enviar os comandos.
    //   &panel_config  -> endereco da config acima (a funcao le os campos dela).
    //   &panel_handle  -> endereco da variavel de SAIDA: a funcao escreve nela o handle do
    //                     painel recem-criado. Passamos o ENDERECO (&) porque a funcao
    //                     precisa alterar o valor da nossa variavel (passagem por referencia).
    // ESP_ERROR_CHECK(...) = macro que checa o retorno: se nao for ESP_OK, imprime o erro e
    // ABORTA o programa. Usamos em inicializacao critica, onde nao adianta continuar.
    ESP_ERROR_CHECK(esp_lcd_new_panel_st7789(io_handle, &panel_config, &panel_handle));

    // --- 6. Sequencia de inicializacao e orientacao do painel ---
    // O driver existe, mas o painel ainda esta "cru": acabou de ser energizado e precisa
    // receber uma sequencia de comandos para acordar e ficar no estado certo. Cada funcao
    // abaixo, por baixo dos panos, manda um ou mais comandos do ST7789 pela camada de I/O.
    // A ORDEM importa: nao adianta orientar/ligar antes de resetar e inicializar.
    // Todas recebem o panel_handle (o "controle remoto" criado na secao 5) e sao envolvidas
    // em ESP_ERROR_CHECK (abortam se falharem).

    // esp_lcd_panel_reset(): da o pulso no pino RST e leva o controlador a um ESTADO
    // CONHECIDO (valores de fabrica internos), apagando qualquer configuracao residual de
    // uma execucao anterior. E sempre o primeiro passo, para comecar "do zero".
    ESP_ERROR_CHECK(esp_lcd_panel_reset(panel_handle));             // reseta o controlador

    // esp_lcd_panel_init(): envia a sequencia PADRAO de inicializacao do ST7789. Entre
    // outras coisas, tira o chip do modo "sleep" (baixo consumo, sem imagem) e define o
    // formato de pixel. Sem este passo, o painel fica recebendo dados mas nao mostra nada.
    ESP_ERROR_CHECK(esp_lcd_panel_init(panel_handle));              // envia a sequencia de init

    // esp_lcd_panel_invert_color(panel, invert=true): liga a inversao de cores no hardware.
    // "Inverter" = cada cor vira seu complemento (preto<->branco, etc.). Este painel em
    // especifico tem a polaridade do pixel invertida de fabrica; com 'true' as cores saem
    // corretas. Se ficasse 'false' aqui, a tela apareceria como um "negativo" fotografico.
    ESP_ERROR_CHECK(esp_lcd_panel_invert_color(panel_handle, true));// este painel precisa de cores invertidas

    // esp_lcd_panel_swap_xy(panel, swap=true): troca os eixos X e Y na hora de enderecar os
    // pixels (transpoe a imagem). O vidro do painel e fisicamente RETRATO (170 de largura x
    // 320 de altura). Trocando os eixos, passamos a tratar a tela como PAISAGEM (320x170),
    // que e a orientacao que queremos para o menu. Combina com DISP_W/DISP_H do display.h.
    ESP_ERROR_CHECK(esp_lcd_panel_swap_xy(panel_handle, true));     // troca X<->Y: retrato vira paisagem

    // esp_lcd_panel_mirror(panel, mirror_x=false, mirror_y=true): espelha a imagem. Sao dois
    // parametros independentes: espelhar no eixo X (esquerda<->direita) e no eixo Y
    // (cima<->baixo). Aqui so espelhamos em Y. Sozinho, o swap_xy deixaria a imagem invertida;
    // o mirror em Y corrige isso e deixa o texto na posicao de leitura correta. (Esses tres
    // ajustes - invert/swap/mirror - dependem de como o painel especifico foi montado; sao
    // descobertos na pratica ou tirados de exemplos da placa.)
    ESP_ERROR_CHECK(esp_lcd_panel_mirror(panel_handle, false, true));// espelha em Y (corrige a orientacao)

    // esp_lcd_panel_set_gap(panel, x_gap=0, y_gap=35): define um deslocamento (offset) da
    // origem do desenho. O ST7789 tem memoria de video para um painel maior (240x320) do que
    // os 170x320 visiveis deste modelo. Por isso a area util nao comeca no pixel 0: ha uma
    // "margem" de 35 pixels que precisa ser pulada, senao a imagem aparece deslocada/cortada.
    // O gap diz ao driver para somar esse offset automaticamente em cada desenho.
    ESP_ERROR_CHECK(esp_lcd_panel_set_gap(panel_handle, 0, 35));    // desloca a imagem (offset do painel 170x320)

    // esp_lcd_panel_disp_on_off(panel, on=true): liga a saida de video. Ate aqui o painel
    // estava configurado mas com a saida desligada; com 'true' o que for desenhado a partir
    // de agora aparece de fato na tela. (Passar 'false' apagaria a imagem sem desconfigurar.)
    ESP_ERROR_CHECK(esp_lcd_panel_disp_on_off(panel_handle, true)); // liga a saida do display

    // Entrega os handles prontos para quem chamou (main.c), via o ponteiro de saida 'out'.
    out->panel = panel_handle;
    out->io = io_handle;
    return ESP_OK;
}
