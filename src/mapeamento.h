/*
 * mapeamento.h - tarefa do mapa: coordena a volta de 360° e monta a grade
 *
 * Fluxo de uma volta (comando 'm' pelo shell ou tecla 6 do controle):
 *   calibra a IMU (2 s parado) -> grade nova -> $CFG -> giro lento de 360°
 *   -> cada leitura dos ToF chega pela fila e vai para mapa_insere() (+ linha $M)
 *   -> no fim do giro: $FIM e a grade inteira ($MAPA, $L..., $FIMMAPA)
 * A grade só é lida depois que a volta termina, então não precisa de mutex.
 */
#ifndef MAPEAMENTO_H
#define MAPEAMENTO_H

#include <stdint.h>

struct mapeamento_info {
	uint8_t  rodando;
	uint32_t leituras;      /* inseridas na volta atual / última */
	uint32_t perdidas;      /* fila cheia (a tarefa do mapa não deu conta) */
	uint8_t  ult_resultado; /* GIRO_* da última volta */
};

void mapeamento_comando(char c);            /* 'm' = volta, 's' = para, 'c' = calibra */
void mapeamento_info(struct mapeamento_info *i);

/* chamadas de outras tarefas (não bloqueiam) */
void mapeamento_leitura(float yaw, uint8_t sensor, uint16_t mm);   /* tarefa dos ToF */
void mapeamento_giro_fim(uint8_t resultado);                       /* tarefa da IMU */

#endif
