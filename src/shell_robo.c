/*
 * shell_robo.c - comandos próprios no shell
 *
 *   robo imu        yaw, gz, pitch e status da IMU
 *   robo rt         estatística da tarefa hard RT (período, execução, prazos perdidos)
 *   robo rt zera    zera a estatística
 *   robo cal        recalibra a IMU (robô parado, 2 s)
 *   robo zera       yaw = 0
 *   robo escala     calibra a escala do yaw: 'robo escala zera', gira 360° à mão, 'robo escala fim'
 *   robo tof        estado e distância dos 4 ToF
 *   robo mapa       começa a volta de 360° (igual à tecla 6 do controle)
 *   robo para       para a volta e os motores (tecla 3)
 *
 * Os do kernel vêm prontos: kernel thread list, kernel thread stacks, kernel heap, kernel uptime.
 * O shell roda com prioridade baixa: só lê cópias feitas sob spinlock, não atrasa a tarefa RT.
 */
#include <zephyr/kernel.h>
#include <zephyr/shell/shell.h>
#include <stdlib.h>
#include <math.h>
#include "imu.h"
#include "tof.h"
#include "giro.h"
#include "mapeamento.h"

static int cmd_imu(const struct shell *sh, size_t argc, char **argv)
{
	struct imu_estado e;
	imu_le(&e);
	shell_print(sh, "status %d  ID 0x%02X  amostras %u  erros SPI %u",
		    e.status, e.whoami, e.amostras, e.erros_spi);
	shell_print(sh, "%s", e.calibrando ? "calibrando..." : (e.calibrada ? "calibrada" : "SEM calibracao"));
	shell_print(sh, "yaw %.2f graus  gz %.2f graus/s  pitch %.1f graus",
		    (double)e.yaw_deg, (double)e.gz_dps, (double)e.pitch_deg);
	return 0;
}

static int cmd_rt(const struct shell *sh, size_t argc, char **argv)
{
	struct imu_rt r;
	imu_rt_le(&r);
	if (r.n == 0) { shell_print(sh, "sem amostras ainda"); return 0; }
	shell_print(sh, "tarefa imu (hard RT, periodo %u us, prioridade 0)", IMU_PERIODO_US);
	shell_print(sh, "  ciclos            %u", r.n);
	shell_print(sh, "  periodo  min/med/max  %u / %u / %u us  (jitter %d us)",
		    r.per_min, r.per_med, r.per_max, (int)(r.per_max - r.per_min));
	shell_print(sh, "  execucao min/med/max  %u / %u / %u us  (%u%% do periodo no pior caso)",
		    r.exe_min, r.exe_med, r.exe_max, r.exe_max * 100 / IMU_PERIODO_US);
	shell_print(sh, "  prazos perdidos   %u   timeouts do INT %u", r.prazos_perdidos, r.timeouts);
	return 0;
}

static int cmd_rt_zera(const struct shell *sh, size_t argc, char **argv)
{
	imu_rt_zera();
	shell_print(sh, "estatistica zerada");
	return 0;
}

static int cmd_cal(const struct shell *sh, size_t argc, char **argv)
{
	mapeamento_comando('c');
	return 0;
}

static int cmd_zera(const struct shell *sh, size_t argc, char **argv)
{
	imu_zera();
	shell_print(sh, "yaw = 0");
	return 0;
}

static int cmd_tof(const struct shell *sh, size_t argc, char **argv)
{
	struct tof_estado e;
	for (int i = 0; i < TOF_N; i++) {
		tof_le(i, &e);
		shell_print(sh, "ToF %d: %-12s %4u mm  int %u  resgate %u  erros %u", i + 1,
			    tof_nome_etapa(e.etapa_erro), e.mm, e.n_int, e.n_resgate, e.n_erro);
	}
	return 0;
}

static int cmd_mapa(const struct shell *sh, size_t argc, char **argv)
{
	struct mapeamento_info m;
	mapeamento_info(&m);
	if (m.rodando) { shell_print(sh, "a volta ja esta rodando"); return 0; }
	mapeamento_comando('m');
	return 0;
}

static int cmd_mapa_info(const struct shell *sh, size_t argc, char **argv)
{
	struct mapeamento_info m;
	mapeamento_info(&m);
	shell_print(sh, "%s  leituras %u  perdidas %u  ultima volta: %s",
		    m.rodando ? "RODANDO" : "parado", m.leituras, m.perdidas, giro_nome(m.ult_resultado));
	return 0;
}

static int cmd_para(const struct shell *sh, size_t argc, char **argv)
{
	mapeamento_comando('s');
	shell_print(sh, "parado");
	return 0;
}

static int cmd_escala(const struct shell *sh, size_t argc, char **argv)
{
	shell_print(sh, "escala atual %.4f  (girou %.1f graus sem escala desde o zera)",
		    (double)imu_escala(), (double)imu_escala_cru());
	shell_print(sh, "uso: robo escala zera -> gire 360 graus a mao, devagar -> robo escala fim [graus]");
	return 0;
}

static int cmd_escala_zera(const struct shell *sh, size_t argc, char **argv)
{
	imu_escala_zera();
	shell_print(sh, "zerado: gire o robo %s graus a mao (marca no chao) e mande 'robo escala fim'",
		    "360");
	return 0;
}

static int cmd_escala_fim(const struct shell *sh, size_t argc, char **argv)
{
	float graus = (argc > 1) ? strtof(argv[1], NULL) : 360.0f;
	float medido = fabsf(imu_escala_cru());
	if (medido < 90.0f) { shell_print(sh, "a IMU so mediu %.1f graus: gire mais", (double)medido); return 0; }
	float e = graus / medido;
	imu_escala_define(e);
	shell_print(sh, "girou %.1f, IMU mediu %.1f -> escala %.4f (em uso ate reiniciar)",
		    (double)graus, (double)medido, (double)e);
	shell_print(sh, "para fixar: ESCALA_YAW %.4ff no src/config.h", (double)e);
	return 0;
}

SHELL_STATIC_SUBCMD_SET_CREATE(sub_escala,
	SHELL_CMD(zera, NULL, "comeca a medida", cmd_escala_zera),
	SHELL_CMD(fim, NULL, "termina: fim [graus girados, padrao 360]", cmd_escala_fim),
	SHELL_SUBCMD_SET_END);

SHELL_STATIC_SUBCMD_SET_CREATE(sub_mapa,
	SHELL_CMD(info, NULL, "estado da ultima volta", cmd_mapa_info),
	SHELL_SUBCMD_SET_END);

SHELL_STATIC_SUBCMD_SET_CREATE(sub_rt,
	SHELL_CMD(zera, NULL, "zera a estatistica", cmd_rt_zera),
	SHELL_SUBCMD_SET_END);

SHELL_STATIC_SUBCMD_SET_CREATE(sub_robo,
	SHELL_CMD(imu, NULL, "estado da IMU", cmd_imu),
	SHELL_CMD(rt, &sub_rt, "estatistica da tarefa hard RT", cmd_rt),
	SHELL_CMD(cal, NULL, "recalibra a IMU", cmd_cal),
	SHELL_CMD(zera, NULL, "zera o yaw", cmd_zera),
	SHELL_CMD(escala, &sub_escala, "calibracao da escala do yaw", cmd_escala),
	SHELL_CMD(tof, NULL, "estado dos ToF", cmd_tof),
	SHELL_CMD(mapa, &sub_mapa, "volta de mapeamento (mapa info = estado)", cmd_mapa),
	SHELL_CMD(para, NULL, "para a volta e os motores", cmd_para),
	SHELL_SUBCMD_SET_END);

SHELL_CMD_REGISTER(robo, &sub_robo, "comandos do robo", NULL);
