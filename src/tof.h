/*
 * tof.h - 4 ToF VL53L0X, lidos pela tarefa dos ToF
 *
 * Cada sensor mede sozinho (modo contínuo) e baixa o INT quando tem medida nova.
 * A interrupção do INT marca o sensor e libera um semáforo; a tarefa acorda, lê só
 * os sensores marcados e, durante a volta de mapeamento, põe cada leitura na fila do mapa.
 */
#ifndef TOF_H
#define TOF_H

#include <stdint.h>
#include "config.h"

struct tof_estado {
	uint8_t  ok;          /* 1 = medindo */
	uint8_t  etapa_erro;  /* 0 ok, senão a etapa da inicialização que falhou */
	uint16_t mm;          /* última distância (mediana de 3; 0 = nada à vista) */
	uint32_t n_int;       /* leituras acordadas pelo INT */
	uint32_t n_resgate;   /* leituras pegas porque o INT não veio no prazo */
	uint32_t n_erro;      /* erros de I2C */
};

void tof_le(int i, struct tof_estado *e);
uint8_t tof_qtd_ok(void);
const char *tof_nome_etapa(uint8_t etapa);

#endif
