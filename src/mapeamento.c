/*
 * mapeamento.c - tarefa do mapa (ver mapeamento.h)
 *
 * Objetos do SO usados:
 *   fila_cmd   comandos ('m', 'c') vindos do shell ou do controle
 *   fila_mapa  leituras {yaw, sensor, mm} vindas da tarefa dos ToF
 *   sem_fim    liberado pela tarefa da IMU quando o giro termina
 * A tarefa espera fila_mapa e sem_fim ao mesmo tempo com k_poll (sem polling).
 */
#include <zephyr/kernel.h>
#include <zephyr/shell/shell.h>
#include <zephyr/shell/shell_uart.h>
#include <stdio.h>
#include <stdarg.h>
#include "mapeamento.h"
#include "mapa.h"
#include "giro.h"
#include "imu.h"
#include "tof.h"
#include "motores.h"
#include "config.h"

struct leitura {
	float    yaw;
	uint8_t  sensor;
	uint16_t mm;
};

K_MSGQ_DEFINE(fila_cmd, sizeof(char), 4, 1);
K_MSGQ_DEFINE(fila_mapa, sizeof(struct leitura), 32, 4);
static K_SEM_DEFINE(sem_fim, 0, 1);

static atomic_t rodando;
static atomic_t perdidas;
static volatile uint8_t resultado_giro = GIRO_NADA;
static uint8_t ult_resultado = GIRO_NADA;

/* ---------- saída pelo Bluetooth (mesma UART do shell) ---------- */
static void manda(const char *fmt, ...)
{
	const struct shell *sh = shell_backend_uart_get_ptr();
	char buf[96];
	va_list ap;
	va_start(ap, fmt);
	vsnprintf(buf, sizeof(buf), fmt, ap);
	va_end(ap);
	shell_fprintf(sh, SHELL_NORMAL, "%s", buf);
}

static void manda_grade(void)
{
	const struct shell *sh = shell_backend_uart_get_ptr();
	static char buf[MAPA_N_MAX + 24];
	if (mapa_cabecalho_texto(buf, sizeof(buf))) shell_fprintf(sh, SHELL_NORMAL, "%s", buf);
	for (uint16_t l = 0; l < mapa_n(); l++)
		if (mapa_linha_texto(l, buf, sizeof(buf))) shell_fprintf(sh, SHELL_NORMAL, "%s", buf);
	if (mapa_fim_texto(buf, sizeof(buf))) shell_fprintf(sh, SHELL_NORMAL, "%s", buf);
}

/* ---------- chamadas das outras tarefas ---------- */
void mapeamento_leitura(float yaw, uint8_t sensor, uint16_t mm)
{
	if (!atomic_get(&rodando)) return;
	struct leitura l = { yaw, sensor, mm };
	if (k_msgq_put(&fila_mapa, &l, K_NO_WAIT) != 0) atomic_inc(&perdidas);
}

void mapeamento_giro_fim(uint8_t r)
{
	resultado_giro = r;
	k_sem_give(&sem_fim);
}

void mapeamento_comando(char c)
{
	if (c == 's') {               /* parar age na hora, de qualquer tarefa */
		giro_cancela();
		motores_para();
		return;
	}
	k_msgq_put(&fila_cmd, &c, K_NO_WAIT);
}

void mapeamento_info(struct mapeamento_info *i)
{
	i->rodando = (uint8_t)atomic_get(&rodando);
	i->leituras = mapa_n_leituras();
	i->perdidas = (uint32_t)atomic_get(&perdidas);
	i->ult_resultado = ult_resultado;
}

/* ---------- uma volta ---------- */
static int calibra(void)
{
	manda("calibrando a IMU: NAO mexa no robo (2 s)\r\n");
	imu_calibra();
	if (imu_espera_calibracao(K_SECONDS(5)) != 0) {
		manda("IMU nao calibrou (ver 'robo imu')\r\n");
		return -1;
	}
	manda("IMU calibrada\r\n");
	return 0;
}

static void volta(void)
{
	mapa_cfg_t c;

	motores_para();
	if (tof_qtd_ok() == 0) { manda("nenhum ToF funcionando (ver 'robo tof')\r\n"); return; }
	if (calibra() != 0) return;

	mapa_cfg_padrao(&c);
	c.sensor[0] = (mapa_sensor_t){ TOF1_ANG, TOF1_X, TOF1_Y };
	c.sensor[1] = (mapa_sensor_t){ TOF2_ANG, TOF2_X, TOF2_Y };
	c.sensor[2] = (mapa_sensor_t){ TOF3_ANG, TOF3_X, TOF3_Y };
	c.sensor[3] = (mapa_sensor_t){ TOF4_ANG, TOF4_X, TOF4_Y };
	mapa_inicia(&c);
	manda("$CFG;%d;%d;%d;%d;%d;%d;%d;%d;%d;%d;%d;%d\r\n",
	      TOF1_ANG, TOF2_ANG, TOF3_ANG, TOF4_ANG, TOF1_X, TOF1_Y, TOF2_X, TOF2_Y,
	      TOF3_X, TOF3_Y, TOF4_X, TOF4_Y);

	k_msgq_purge(&fila_mapa);
	k_sem_reset(&sem_fim);
	atomic_set(&perdidas, 0);
	resultado_giro = GIRO_NADA;
	imu_zera();
	giro_lento(360.0f);           /* a tarefa da IMU começa no próximo ciclo, já com yaw = 0 */
	atomic_set(&rodando, 1);

	struct k_poll_event ev[2] = {
		K_POLL_EVENT_INITIALIZER(K_POLL_TYPE_MSGQ_DATA_AVAILABLE, K_POLL_MODE_NOTIFY_ONLY, &fila_mapa),
		K_POLL_EVENT_INITIALIZER(K_POLL_TYPE_SEM_AVAILABLE, K_POLL_MODE_NOTIFY_ONLY, &sem_fim),
	};
	uint16_t ultimo[TOF_N] = { 0 };
	int64_t t_m = 0;
	struct leitura l;

	while (1) {
		k_poll(ev, 2, K_FOREVER);     /* dorme até chegar leitura ou o giro acabar */

		while (k_msgq_get(&fila_mapa, &l, K_NO_WAIT) == 0) {
			mapa_insere(l.yaw, l.sensor, l.mm);
			ultimo[l.sensor] = l.mm;
			/* linha crua para o PC, no máximo a cada 50 ms (9600 baud não dá para todas) */
			if (k_uptime_get() - t_m >= 50) {
				t_m = k_uptime_get();
				manda("$M;%ld;%u;%u;%u;%u\r\n", (long)(l.yaw * 10.0f),
				      ultimo[0], ultimo[1], ultimo[2], ultimo[3]);
			}
		}
		ev[0].state = K_POLL_STATE_NOT_READY;

		if (k_sem_take(&sem_fim, K_NO_WAIT) == 0) break;
		ev[1].state = K_POLL_STATE_NOT_READY;
	}
	atomic_set(&rodando, 0);
	motores_para();
	while (k_msgq_get(&fila_mapa, &l, K_NO_WAIT) == 0) mapa_insere(l.yaw, l.sensor, l.mm);

	ult_resultado = resultado_giro;
	uint8_t ok = (resultado_giro == GIRO_OK);
	manda(ok ? "$FIM\r\n" : "$FIM;incompleto\r\n");
	manda_grade();                /* manda mesmo incompleta: mostra o que deu */
	manda("volta: %s, %u leituras, %ld perdidas\r\n", giro_nome(resultado_giro),
	      (unsigned)mapa_n_leituras(), (long)atomic_get(&perdidas));
}

static void tarefa_mapa(void *a, void *b, void *c)
{
	char cmd;
	while (1) {
		k_msgq_get(&fila_cmd, &cmd, K_FOREVER);
		if (cmd == 'm') volta();
		else if (cmd == 'c') calibra();
	}
}

K_THREAD_DEFINE(mapa_id, 3072, tarefa_mapa, NULL, NULL, NULL, PRIO_MAPA, 0, 0);
