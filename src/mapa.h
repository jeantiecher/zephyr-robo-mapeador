/*
 * mapa.h - mapa de ocupação (grade + log-odds) a partir dos ToF e do yaw da IMU
 *
 * Módulo em C puro: não depende de HAL, RTOS nem malloc. Pode ser usado no
 * firmware bare-metal, no Zephyr (C direto) ou no Rust (FFI), e testado no PC.
 *
 * Ideia (a mesma do Segue_linha_e_mapeia.m):
 *   - o robô gira no lugar; a origem do mapa é o centro do robô no início;
 *   - cada leitura de um ToF é um "feixe" que sai da posição do sensor na direção
 *     (yaw + ângulo do sensor);
 *   - as células no caminho do feixe ficam mais "livres" (l_livre) e a célula onde
 *     ele bateu fica mais "ocupada" (l_ocup); sem alvo, o feixe inteiro até livre_mm
 *     conta como livre;
 *   - cada célula guarda o log-odds em ponto fixo (int8, escala 10): 0 = desconhecido.
 *
 * Coordenadas: x = frente do robô no início, y = esquerda; ângulos em graus,
 * positivo = anti-horário (para a esquerda, visto de cima), igual à IMU.
 *
 * Uso:
 *   mapa_cfg_t c; mapa_cfg_padrao(&c);   // ajuste c.sensor[] com a geometria do robô
 *   mapa_inicia(&c);
 *   ...a cada leitura:  mapa_insere(yaw_graus, sensor, distancia_mm);
 *   ...no fim:          mapa_cabecalho_texto(); mapa_linha_texto(i) para cada linha; mapa_fim_texto()
 */
#ifndef MAPA_H
#define MAPA_H

#include <stdint.h>

#define MAPA_N_MAX       80     // maior grade suportada (80 x 80 células, 6,4 KB de RAM)
#define MAPA_N_SENSORES  4

typedef struct {
	float ang_graus;   // direção do sensor em relação à frente do robô
	float x_mm;        // posição do sensor a partir do centro do robô (x = frente)
	float y_mm;        //                                              (y = esquerda)
} mapa_sensor_t;

typedef struct {
	uint16_t n;              // células por lado (<= MAPA_N_MAX); a origem fica na célula n/2
	uint16_t cel_mm;         // tamanho de cada célula (mm)
	uint16_t min_mm;         // leituras abaixo disso são descartadas (ruído do ToF muito perto)
	uint16_t max_mm;         // leituras acima disso viram "nada à vista"
	uint16_t livre_mm;       // sem alvo: até onde o feixe conta como livre
	int8_t   l_ocup;         // log-odds x10 somado na célula do alvo   (P = 0,9 -> +22)
	int8_t   l_livre;        // log-odds x10 somado nas células livres  (P = 0,3 ->  -8)
	int8_t   l_lim;          // limite do log-odds x10 (+-), evita "travar" a célula
	mapa_sensor_t sensor[MAPA_N_SENSORES];
} mapa_cfg_t;

void mapa_cfg_padrao(mapa_cfg_t *c);          // grade 80 x 20 mm e a geometria atual do robô
int  mapa_inicia(const mapa_cfg_t *c);        // 0 = ok, -1 = configuração inválida
void mapa_zera(void);                         // tudo desconhecido (mantém a configuração)

// uma leitura: yaw da IMU (°), sensor 0..3, distância (mm; 0 = nada à vista)
void mapa_insere(float yaw_graus, uint8_t sensor, uint16_t dist_mm);

// acesso à grade: log-odds x10 da célula (linha = y, coluna = x). Linha 0 = y mais positivo.
int8_t   mapa_celula(uint16_t linha, uint16_t coluna);
uint8_t  mapa_nivel(uint16_t linha, uint16_t coluna);   // 0..15: 0 livre, 7 desconhecido, 15 ocupado
uint16_t mapa_n(void);
uint32_t mapa_n_leituras(void);

// texto para mandar ao PC (protocolo em ferramentas). Devolvem o tamanho escrito (sem o \0).
int mapa_cabecalho_texto(char *buf, int tam);              // "$MAPA;n;cel_mm;livre_mm\r\n"
int mapa_linha_texto(uint16_t linha, char *buf, int tam);  // "$L;ll;<n hex>*CS\r\n"  (tam >= n + 16)
int mapa_fim_texto(char *buf, int tam);                    // "$FIMMAPA;leituras\r\n"

#endif
