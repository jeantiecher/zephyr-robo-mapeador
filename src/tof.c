/*
 * tof.c - 4 ToF VL53L0X (ver tof.h). Inicialização e filtro iguais ao tof.c do bare-metal
 * (modo PRECISO), com a API da ST que vem no Zephyr (módulo hal_st).
 */
#include <zephyr/kernel.h>
#include <zephyr/drivers/i2c.h>
#include <zephyr/drivers/gpio.h>
#include <zephyr/logging/log.h>
#include "vl53l0x_api.h"
#include "tof.h"
#include "imu.h"
#include "mapeamento.h"

LOG_MODULE_REGISTER(tof, LOG_LEVEL_INF);

#define END_PADRAO   0x29          /* endereço de fábrica (7 bits) */
#define T_RESGATE_MS (TOF_PERIODO_MS + 20)

#define NO DT_NODELABEL(tofs)
static const struct device *const i2c = DEVICE_DT_GET(DT_NODELABEL(i2c1));
static const struct gpio_dt_spec xshut[TOF_N] = {
	GPIO_DT_SPEC_GET_BY_IDX(NO, xshut_gpios, 0), GPIO_DT_SPEC_GET_BY_IDX(NO, xshut_gpios, 1),
	GPIO_DT_SPEC_GET_BY_IDX(NO, xshut_gpios, 2), GPIO_DT_SPEC_GET_BY_IDX(NO, xshut_gpios, 3),
};
static const struct gpio_dt_spec pino_int[TOF_N] = {
	GPIO_DT_SPEC_GET_BY_IDX(NO, int_gpios, 0), GPIO_DT_SPEC_GET_BY_IDX(NO, int_gpios, 1),
	GPIO_DT_SPEC_GET_BY_IDX(NO, int_gpios, 2), GPIO_DT_SPEC_GET_BY_IDX(NO, int_gpios, 3),
};
static const uint8_t endereco[TOF_N] = { 0x2A, 0x2B, 0x2C, 0x2D };   /* 0x54..0x5A em 8 bits */

static struct gpio_callback cb[TOF_N];
static K_SEM_DEFINE(sem_tof, 0, 1);
static atomic_t pendentes;                  /* bit i = sensor i com medida nova */

static VL53L0X_Dev_t dev[TOF_N];
static struct tof_estado est[TOF_N];
static struct k_spinlock trava;
static int64_t t_ult[TOF_N];
static uint8_t perdas[TOF_N];
static uint16_t hist[TOF_N][3];
static uint8_t i_hist[TOF_N];

static void int_isr(const struct device *port, struct gpio_callback *c, uint32_t pinos)
{
	for (int i = 0; i < TOF_N; i++)
		if (c == &cb[i]) atomic_set_bit(&pendentes, i);
	k_sem_give(&sem_tof);
}

void tof_le(int i, struct tof_estado *e)
{
	k_spinlock_key_t k = k_spin_lock(&trava);
	*e = est[i];
	k_spin_unlock(&trava, k);
}

uint8_t tof_qtd_ok(void)
{
	uint8_t n = 0;
	for (int i = 0; i < TOF_N; i++) n += est[i].ok;
	return n;
}

const char *tof_nome_etapa(uint8_t etapa)
{
	static const char *const nome[] = { "ok", "sem resposta", "endereco", "DataInit", "StaticInit",
		"calib ref", "SPADs", "modo", "pino INT", "limites", "tempos", "VCSEL", "start" };
	return etapa < ARRAY_SIZE(nome) ? nome[etapa] : "?";
}

/* roda todas as etapas (algumas devolvem aviso mesmo dando certo) e guarda a primeira que reclamou */
static uint8_t configura(VL53L0X_Dev_t *d, uint8_t *etapa)
{
	uint32_t spads; uint8_t abertura, vhv, fase;
	*etapa = 0;
#define ETAPA(n, cmd) do { if ((cmd) != VL53L0X_ERROR_NONE && *etapa == 0) *etapa = (n); } while (0)
	ETAPA(3, VL53L0X_DataInit(d));
	ETAPA(4, VL53L0X_StaticInit(d));
	ETAPA(5, VL53L0X_PerformRefCalibration(d, &vhv, &fase));
	ETAPA(6, VL53L0X_PerformRefSpadManagement(d, &spads, &abertura));
	ETAPA(7, VL53L0X_SetDeviceMode(d, VL53L0X_DEVICEMODE_CONTINUOUS_RANGING));
	ETAPA(8, VL53L0X_SetGpioConfig(d, 0, VL53L0X_DEVICEMODE_CONTINUOUS_RANGING,
				       VL53L0X_GPIOFUNCTIONALITY_NEW_MEASURE_READY,
				       VL53L0X_INTERRUPTPOLARITY_LOW));
	ETAPA(9, VL53L0X_SetLimitCheckEnable(d, VL53L0X_CHECKENABLE_SIGMA_FINAL_RANGE, 1));
	ETAPA(9, VL53L0X_SetLimitCheckEnable(d, VL53L0X_CHECKENABLE_SIGNAL_RATE_FINAL_RANGE, 1));
	ETAPA(9, VL53L0X_SetLimitCheckValue(d, VL53L0X_CHECKENABLE_SIGMA_FINAL_RANGE,
					    (FixPoint1616_t)(TOF_SIGMA_MM * 65536)));
	ETAPA(9, VL53L0X_SetLimitCheckValue(d, VL53L0X_CHECKENABLE_SIGNAL_RATE_FINAL_RANGE,
					    (FixPoint1616_t)(TOF_SINAL_MCPS * 65536.0f)));
	ETAPA(10, VL53L0X_SetMeasurementTimingBudgetMicroSeconds(d, TOF_BUDGET_US));
	ETAPA(10, VL53L0X_SetInterMeasurementPeriodMilliSeconds(d, TOF_PERIODO_MS));
	ETAPA(11, VL53L0X_SetVcselPulsePeriod(d, VL53L0X_VCSEL_PERIOD_PRE_RANGE, 14));
	ETAPA(11, VL53L0X_SetVcselPulsePeriod(d, VL53L0X_VCSEL_PERIOD_FINAL_RANGE, 10));
#undef ETAPA
	if (VL53L0X_StartMeasurement(d) != VL53L0X_ERROR_NONE) { if (*etapa == 0) *etapa = 12; return 0; }
	return 1;
}

static void inicia_sensores(void)
{
	for (int i = 0; i < TOF_N; i++) {
		gpio_pin_configure_dt(&xshut[i], GPIO_OUTPUT_INACTIVE);   /* desliga todos */
		gpio_pin_configure_dt(&pino_int[i], GPIO_INPUT);
		est[i].etapa_erro = 1;
		perdas[i] = 255;
	}
	k_msleep(10);

	/* liga um por vez: enquanto só ele está ligado, responde no endereço de fábrica */
	for (int i = 0; i < TOF_N; i++) {
		gpio_pin_set_dt(&xshut[i], 1);
		k_msleep(10);
		dev[i].i2c = i2c;
		dev[i].I2cDevAddr = END_PADRAO;
		dev[i].comms_type = 1;
		dev[i].comms_speed_khz = 400;

		uint8_t id = 0;
		if (VL53L0X_RdByte(&dev[i], VL53L0X_REG_IDENTIFICATION_MODEL_ID, &id) != VL53L0X_ERROR_NONE
		    || id != 0xEE) {
			est[i].etapa_erro = 1;
			gpio_pin_set_dt(&xshut[i], 0);    /* desligado para não atrapalhar os próximos */
			continue;
		}
		if (VL53L0X_SetDeviceAddress(&dev[i], endereco[i] * 2) != VL53L0X_ERROR_NONE) {
			est[i].etapa_erro = 2;
			gpio_pin_set_dt(&xshut[i], 0);
			continue;
		}
		dev[i].I2cDevAddr = endereco[i];
		if (configura(&dev[i], &est[i].etapa_erro)) {
			est[i].ok = 1;
			t_ult[i] = k_uptime_get();
			gpio_init_callback(&cb[i], int_isr, BIT(pino_int[i].pin));
			gpio_add_callback(pino_int[i].port, &cb[i]);
			gpio_pin_interrupt_configure_dt(&pino_int[i], GPIO_INT_EDGE_TO_ACTIVE);
		}
		LOG_INF("ToF %d: %s", i + 1, tof_nome_etapa(est[i].etapa_erro));
	}
}

static uint16_t mediana3(uint16_t a, uint16_t b, uint16_t c)
{
	if (a > b) { uint16_t t = a; a = b; b = t; }
	if (b > c) b = c;
	return (a > b) ? a : b;
}

/* lê uma medida, filtra e manda para o mapa (se a volta estiver rodando) */
static void le(int i, uint8_t pelo_int)
{
	VL53L0X_RangingMeasurementData_t m;
	uint16_t d = 0;
	uint8_t erro = 0;

	if (VL53L0X_GetRangingMeasurementData(&dev[i], &m) == VL53L0X_ERROR_NONE) {
		if (m.RangeStatus == 0 && m.RangeMilliMeter > 0 && m.RangeMilliMeter <= TOF_MAX_MM)
			d = m.RangeMilliMeter;
	} else {
		erro = 1;
	}
	VL53L0X_ClearInterruptMask(&dev[i], 0);
	t_ult[i] = k_uptime_get();

	/* yaw no MEIO da medida (ela durou TOF_BUDGET_US) */
	struct imu_estado e;
	imu_le(&e);
	float yaw = e.yaw_deg - e.gz_dps * (TOF_BUDGET_US * 0.5e-6f);

	k_spinlock_key_t k = k_spin_lock(&trava);
	if (erro) est[i].n_erro++;
	if (pelo_int) est[i].n_int++; else est[i].n_resgate++;
	if (d == 0) {
		/* inválida: segura o último valor e só diz "nada" depois de TOF_N_PERDAS seguidas */
		if (perdas[i] < 255) perdas[i]++;
		if (perdas[i] >= TOF_N_PERDAS) est[i].mm = 0;
	} else {
		if (perdas[i] >= TOF_N_PERDAS) hist[i][0] = hist[i][1] = hist[i][2] = d;
		perdas[i] = 0;
		hist[i][i_hist[i]] = d;
		i_hist[i] = (i_hist[i] + 1) % 3;
		est[i].mm = mediana3(hist[i][0], hist[i][1], hist[i][2]);
	}
	uint16_t mm = est[i].mm;
	k_spin_unlock(&trava, k);

	if (!erro) mapeamento_leitura(yaw, (uint8_t)i, mm);   /* fila, sem esperar */
}

static void tarefa_tof(void *a, void *b, void *c)
{
	if (!device_is_ready(i2c)) { LOG_ERR("I2C1 nao pronto"); return; }
	inicia_sensores();
	LOG_INF("%u ToF ok", tof_qtd_ok());

	while (1) {
		/* dorme até algum INT; o prazo só serve para resgatar um sensor que perdeu o INT */
		k_sem_take(&sem_tof, K_MSEC(T_RESGATE_MS));
		uint32_t bits = (uint32_t)atomic_clear(&pendentes);
		int64_t agora = k_uptime_get();

		for (int i = 0; i < TOF_N; i++) {
			if (!est[i].ok) continue;
			if (bits & BIT(i)) {
				le(i, 1);
			} else if (agora - t_ult[i] > T_RESGATE_MS) {
				uint8_t pronto = 0;
				if (VL53L0X_GetMeasurementDataReady(&dev[i], &pronto) != VL53L0X_ERROR_NONE)
					est[i].n_erro++;
				if (pronto) le(i, 0);
				else t_ult[i] = agora;
			}
		}
	}
}

K_THREAD_DEFINE(tof_id, 2048, tarefa_tof, NULL, NULL, NULL, PRIO_TOF, 0, 0);
