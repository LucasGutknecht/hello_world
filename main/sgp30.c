// ============================================================================
//  sgp30.c  -  Driver do sensor de qualidade do ar Sensirion SGP30 (via I2C)
// ----------------------------------------------------------------------------
//  O SGP30 mede a qualidade do ar e devolve dois valores:
//    - eCO2 (CO2 equivalente) em ppm
//    - TVOC (compostos organicos volateis totais) em ppb
//
//  Como conversamos com ele (protocolo, resumido):
//    1. ESCREVER um comando de 16 bits (ex.: "medir agora").
//    2. ESPERAR o tempo que o sensor leva para processar (alguns ms).
//    3. LER a resposta: cada valor de 16 bits vem seguido de 1 byte de CRC.
//    4. Conferir o CRC para garantir que os dados nao chegaram corrompidos.
//
//  I2C: barramento de 2 fios (SDA=dados, SCL=clock). Cada dispositivo tem um
//  endereco; o do SGP30 e 0x58 (definido em sgp30.h).
// ============================================================================

#include "sgp30.h"                  // declaracoes publicas deste driver (struct e funcoes)

#include <string.h>                 // (utilitarios de memoria/string padrao do C)
#include "freertos/FreeRTOS.h"      // base do FreeRTOS
#include "freertos/task.h"          // vTaskDelay(), pdMS_TO_TICKS()
#include "esp_log.h"                // ESP_LOGI/W/E para mensagens no monitor

// Rotulo deste arquivo nos logs (aparece como "sgp30: ..." no monitor serial).
static const char *TAG = "sgp30";

// ---------- Comandos do SGP30 (enviados big-endian no fio) ----------
// Cada comando e um numero de 16 bits, definido no datasheet do sensor.
// "big-endian no fio" = o byte mais significativo (MSB) vai primeiro na transmissao.
#define CMD_INIT_AIR_QUALITY    0x2003   // inicia o algoritmo de qualidade do ar
#define CMD_MEASURE_AIR_QUALITY 0x2008   // pede uma medicao de eCO2/TVOC
#define CMD_GET_SERIAL_ID       0x3682   // le o numero de serie de 48 bits

// Tempo maximo (ms) que esperamos uma transacao I2C responder antes de desistir.
#define I2C_TIMEOUT_MS  100

// ---------- CRC-8 do Sensirion ----------
// CRC e um "digito verificador": calculamos um byte a partir dos dados; o sensor
// envia o CRC dele junto, e nos recalculamos para conferir se bate. Se nao bater,
// os dados chegaram corrompidos (ruido no fio, contato ruim, etc.).
// Parametros desta variante: polinomio 0x31, valor inicial 0xFF.
static uint8_t sgp30_crc(const uint8_t *data, size_t len) {
    uint8_t crc = 0xFF;                       // valor inicial definido pelo fabricante
    for (size_t i = 0; i < len; i++) {        // para cada byte de dado...
        crc ^= data[i];                       // mistura o byte no acumulador (XOR)
        for (int b = 0; b < 8; b++) {         // processa os 8 bits desse byte
            // Se o bit mais alto (0x80) estiver setado, desloca e aplica o polinomio;
            // senao, apenas desloca. Os casts (uint8_t) mantem o resultado em 8 bits.
            crc = (crc & 0x80) ? (uint8_t)((crc << 1) ^ 0x31) : (uint8_t)(crc << 1);
        }
    }
    return crc;                               // byte verificador resultante
}

// ---------- Enviar um comando de 16 bits ----------
// Quebra o comando em 2 bytes (MSB primeiro = big-endian) e transmite via I2C.
static esp_err_t sgp30_send_cmd(sgp30_t *s, uint16_t cmd) {
    uint8_t buf[2] = {
        (uint8_t)(cmd >> 8),      // byte alto: desloca 8 bits para a direita
        (uint8_t)(cmd & 0xFF),    // byte baixo: mascara os 8 bits inferiores
    };
    // i2c_master_transmit: escreve 'buf' para o dispositivo s->dev.
    // sizeof(buf) = 2 bytes. Retorna ESP_OK ou um codigo de erro.
    return i2c_master_transmit(s->dev, buf, sizeof(buf), I2C_TIMEOUT_MS);
}

// ---------- Ler 'nwords' palavras de 16 bits, validando o CRC de cada uma ----------
// O sensor envia os dados no formato: [MSB][LSB][CRC] [MSB][LSB][CRC] ...
// ou seja, 3 bytes por palavra de 16 bits. Lemos tudo e conferimos cada CRC.
static esp_err_t sgp30_read_words(sgp30_t *s, uint16_t *out, size_t nwords) {
    uint8_t buf[3 * 3];   // suficiente para ate 3 palavras (maior leitura usada aqui)
    size_t n = nwords * 3;   // total de bytes a ler (3 por palavra)
    if (n > sizeof(buf)) {   // protecao: nao ler mais do que o buffer comporta
        return ESP_ERR_INVALID_SIZE;
    }
    // Le 'n' bytes do dispositivo de uma vez.
    esp_err_t err = i2c_master_receive(s->dev, buf, n, I2C_TIMEOUT_MS);
    if (err != ESP_OK) {
        return err;          // falha na transacao I2C: repassa o erro
    }
    // Percorre palavra por palavra dentro do buffer recebido.
    for (size_t i = 0; i < nwords; i++) {
        const uint8_t *p = &buf[i * 3];      // aponta para o inicio da palavra i ([MSB][LSB][CRC])
        // Recalcula o CRC sobre os 2 bytes de dado (p[0], p[1]) e compara com o
        // CRC recebido (p[2]). Se diferente, os dados estao corrompidos.
        if (sgp30_crc(p, 2) != p[2]) {
            ESP_LOGW(TAG, "CRC invalido na palavra %u", (unsigned)i);
            return ESP_ERR_INVALID_CRC;
        }
        // Junta os 2 bytes em um uint16_t: MSB deslocado 8 bits + LSB.
        out[i] = (uint16_t)((p[0] << 8) | p[1]);
    }
    return ESP_OK;
}

// ---------- Inicializar o sensor ----------
// 1) registra o dispositivo no barramento I2C; 2) envia o comando que liga o
//    algoritmo de qualidade do ar. Depois disso, deve-se medir 1x por segundo.
esp_err_t sgp30_init(sgp30_t *s, i2c_master_bus_handle_t bus) {
    // Descreve o "dispositivo" SGP30 dentro do barramento: endereco e velocidade.
    i2c_device_config_t dev_cfg = {
        .dev_addr_length = I2C_ADDR_BIT_LEN_7,   // enderecos I2C de 7 bits (o padrao)
        .device_address = SGP30_I2C_ADDR,        // 0x58 (definido em sgp30.h)
        .scl_speed_hz = 100000,                  // clock de 100 kHz (modo "standard")
    };
    // Adiciona o dispositivo ao barramento e guarda o handle em s->dev.
    esp_err_t err = i2c_master_bus_add_device(bus, &dev_cfg, &s->dev);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "Falha ao adicionar dispositivo I2C: %s", esp_err_to_name(err));
        return err;
    }

    // Envia o comando que inicia o algoritmo interno de medicao.
    err = sgp30_send_cmd(s, CMD_INIT_AIR_QUALITY);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "Init_air_quality falhou: %s", esp_err_to_name(err));
        return err;
    }
    vTaskDelay(pdMS_TO_TICKS(10));   // duracao maxima do comando (datasheet) antes de prosseguir
    ESP_LOGI(TAG, "SGP30 inicializado");
    return ESP_OK;
}

// ---------- Fazer uma medicao (eCO2 e TVOC) ----------
// Os parametros eco2/tvoc sao ponteiros de SAIDA: a funcao escreve neles o
// resultado. Sao opcionais (podem ser NULL se voce nao quiser aquele valor).
esp_err_t sgp30_measure_iaq(sgp30_t *s, uint16_t *eco2, uint16_t *tvoc) {
    // Passo 1: pede a medicao.
    esp_err_t err = sgp30_send_cmd(s, CMD_MEASURE_AIR_QUALITY);
    if (err != ESP_OK) {
        return err;
    }
    // Passo 2: espera o sensor terminar de medir antes de tentar ler o resultado.
    vTaskDelay(pdMS_TO_TICKS(12));   // duracao maxima da medicao (datasheet)

    // Passo 3: le 2 palavras (eCO2 e TVOC), ja com checagem de CRC.
    uint16_t words[2];
    err = sgp30_read_words(s, words, 2);
    if (err != ESP_OK) {
        return err;
    }
    // Passo 4: entrega os valores. O "if (ponteiro)" evita escrever se for NULL.
    if (eco2) *eco2 = words[0];   // CO2eq em ppm
    if (tvoc) *tvoc = words[1];   // TVOC em ppb
    return ESP_OK;
}

// ---------- Ler o numero de serie de 48 bits ----------
// Util para diagnostico: se isto funciona, a comunicacao I2C esta OK.
esp_err_t sgp30_read_serial(sgp30_t *s, uint64_t *serial) {
    esp_err_t err = sgp30_send_cmd(s, CMD_GET_SERIAL_ID);
    if (err != ESP_OK) {
        return err;
    }
    vTaskDelay(pdMS_TO_TICKS(10));   // pequena espera antes de ler

    // O serial sao 3 palavras de 16 bits = 48 bits no total.
    uint16_t words[3];
    err = sgp30_read_words(s, words, 3);
    if (err != ESP_OK) {
        return err;
    }
    if (serial) {
        // Monta o valor de 48 bits empilhando as 3 palavras nas posicoes certas:
        // words[0] nos bits 32..47, words[1] em 16..31, words[2] em 0..15.
        // O cast (uint64_t) e necessario para o deslocamento nao "estourar" 16 bits.
        *serial = ((uint64_t)words[0] << 32) | ((uint64_t)words[1] << 16) | words[2];
    }
    return ESP_OK;
}
