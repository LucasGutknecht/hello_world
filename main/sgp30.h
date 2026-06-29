// ============================================================================
//  sgp30.h  -  Interface PUBLICA do driver do sensor SGP30
// ----------------------------------------------------------------------------
//  Em C, um modulo costuma ter dois arquivos:
//    - .h (header): DECLARA o que o modulo oferece (tipos e assinaturas de
//                   funcoes). E o "contrato" que outros arquivos leem via #include.
//    - .c (source): IMPLEMENTA essas funcoes (o codigo de verdade).
//  Quem usa o driver (ex.: main.c) so precisa de "#include sgp30.h" para conhecer
//  as funcoes; nao precisa ver o conteudo do sgp30.c.
// ============================================================================

// #pragma once: garante que este header seja incluido UMA vez por arquivo,
// mesmo que apareca em varios #include. Evita erros de "definicao duplicada".
#pragma once

// Includes necessarios para as DECLARACOES abaixo (os tipos usados nas assinaturas):
#include <stdint.h>              // uint16_t, uint64_t (inteiros de tamanho fixo)
#include "esp_err.h"            // esp_err_t (codigo de retorno padrao do ESP-IDF)
#include "driver/i2c_master.h" // i2c_master_dev_handle_t, i2c_master_bus_handle_t

// Bloco para compatibilidade com C++: se este header for incluido em um arquivo
// C++, o 'extern "C"' impede o compilador de "decorar" os nomes das funcoes
// (name mangling), permitindo ligar com o codigo C compilado em sgp30.c.
#ifdef __cplusplus
extern "C" {
#endif

// Endereco I2C de 7 bits do SGP30 (fixo, definido pelo fabricante).
#define SGP30_I2C_ADDR  0x58

// Estado do sensor. Por enquanto guarda so o "handle" do dispositivo no
// barramento I2C. Usamos uma struct (em vez de uma variavel solta) para poder
// crescer no futuro sem mudar as assinaturas das funcoes, e para permitir mais
// de um sensor (cada um com seu proprio sgp30_t).
typedef struct {
    i2c_master_dev_handle_t dev;   // identifica este SGP30 dentro do barramento
} sgp30_t;

// Adiciona o SGP30 ao barramento I2C ja inicializado e inicia o algoritmo de
// qualidade do ar (comando Init_air_quality). Apos isso, sgp30_measure_iaq()
// deve ser chamado a cada 1 s para o baseline funcionar.
esp_err_t sgp30_init(sgp30_t *s, i2c_master_bus_handle_t bus);

// Le eCO2 (ppm) e TVOC (ppb). Nos primeiros ~15 s apos o init o sensor retorna
// valores fixos de aquecimento (eCO2=400, TVOC=0).
esp_err_t sgp30_measure_iaq(sgp30_t *s, uint16_t *eco2, uint16_t *tvoc);

// Le o numero de serie de 48 bits (util para diagnostico/confirmar comunicacao).
esp_err_t sgp30_read_serial(sgp30_t *s, uint64_t *serial);

// Fecha o bloco extern "C" aberto la em cima (so existe em compilacao C++).
#ifdef __cplusplus
}
#endif
