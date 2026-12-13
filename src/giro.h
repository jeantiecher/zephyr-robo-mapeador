/*
 * giro.h - giro lento de 360° do mapeamento (controle de velocidade pela IMU)
 *
 * giro_passo() roda dentro da tarefa hard RT da IMU, a cada amostra (5 ms).
 * Quem pede (outra tarefa) só marca o pedido; a tarefa RT começa no próximo ciclo.
 * No fim, giro.c chama mapeamento_giro_fim(resultado).
 */
#ifndef GIRO_H
#define GIRO_H

#include <stdint.h>

enum { GIRO_NADA, GIRO_OK, GIRO_TIMEOUT, GIRO_INVERTIDO, GIRO_CANCELADO };

void giro_lento(float graus);      /* pede o giro (+ = anti-horário) */
void giro_cancela(void);
uint8_t giro_ocupado(void);
const char *giro_nome(uint8_t r);

void giro_passo(float yaw, float gz);   /* só a tarefa da IMU chama */

#endif
