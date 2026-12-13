/*
 * imu.h - MPU-9250 no SPI1, lida pela tarefa hard real-time (200 Hz, pelo INT data-ready)
 *
 * A interrupção do INT só libera um semáforo; a tarefa de prioridade máxima lê a IMU,
 * calibra e integra o yaw. A tarefa mede o próprio período e o tempo de execução (rt).
 */
#ifndef IMU_H
#define IMU_H

#include <stdint.h>
#include <zephyr/kernel.h>

#define IMU_PERIODO_US   5000    /* 200 Hz */
#define IMU_N_CAL        400     /* 2 s de calibração */

struct imu_estado {
	int      status;        /* 0 ok, <0 erro */
	uint8_t  whoami;
	uint32_t amostras;
	uint32_t erros_spi;
	uint8_t  calibrada;
	uint8_t  calibrando;
	float    yaw_deg;       /* + = anti-horário (esquerda, visto de cima) */
	float    gz_dps;
	float    pitch_deg;     /* + = frente levantada */
};

/* estatística da tarefa de tempo real (tempos em microssegundos) */
struct imu_rt {
	uint32_t n;              /* ciclos medidos */
	uint32_t per_min, per_max, per_med;     /* intervalo entre duas amostras */
	uint32_t exe_min, exe_max, exe_med;     /* tempo de execução de um ciclo */
	uint32_t prazos_perdidos;               /* ciclos que passaram de 1,5 x o período */
	uint32_t timeouts;                      /* INT não chegou em 20 ms */
};

int  imu_inicia(void);
void imu_calibra(void);
int  imu_espera_calibracao(k_timeout_t t);   /* 0 = calibrou */
void imu_zera(void);
void imu_le(struct imu_estado *e);      /* cópia consistente para quem consulta */
void imu_rt_le(struct imu_rt *r);
void imu_rt_zera(void);

/* calibração da escala do yaw: zera, gira 360° à mão, escala = 360 / quanto a IMU mediu */
void  imu_escala_zera(void);
float imu_escala_cru(void);      /* graus medidos desde o zera, sem escala */
float imu_escala(void);
void  imu_escala_define(float e);

#endif
