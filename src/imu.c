/*
 * imu.c - MPU-9250 no SPI1 + tarefa hard real-time (ver imu.h)
 *
 * Mesma configuração e mesma matemática do firmware bare-metal (projetos/eu: mpu9250.c, imu.c):
 * DLPF 41 Hz, 200 Hz, giro ±2000 °/s, acelerômetro ±16 g, yaw no eixo X com sinal -1.
 */
#include <zephyr/kernel.h>
#include <zephyr/drivers/spi.h>
#include <zephyr/drivers/gpio.h>
#include <zephyr/logging/log.h>
#include <math.h>
#include <string.h>
#include "imu.h"
#include "giro.h"
#include "config.h"

LOG_MODULE_REGISTER(imu, LOG_LEVEL_INF);

/* ---------- ajustes (iguais ao config_robo.h do bare-metal) ---------- */
#define EIXO_YAW      0        /* X na vertical */
#define SINAL_YAW     (-1.0f)
#define SINAL_VERT    (-1.0f)
#define EIXO_FRENTE   1        /* CONFERIR (igual ao bare-metal) */
#define SINAL_FRENTE  1.0f
#define GYRO_LSB_DPS  16.4f
#define TS            (IMU_PERIODO_US / 1e6f)

/* ---------- registradores ---------- */
#define R_SMPLRT_DIV    0x19
#define R_CONFIG        0x1A
#define R_GYRO_CONFIG   0x1B
#define R_ACCEL_CONFIG  0x1C
#define R_ACCEL_CONFIG2 0x1D
#define R_INT_PIN_CFG   0x37
#define R_INT_ENABLE    0x38
#define R_ACCEL_XOUT_H  0x3B
#define R_USER_CTRL     0x6A
#define R_PWR_MGMT_1    0x6B
#define R_PWR_MGMT_2    0x6C
#define R_WHO_AM_I      0x75

#define IMU_NODE DT_NODELABEL(imu)
static const struct spi_dt_spec spi =
	SPI_DT_SPEC_GET(IMU_NODE, SPI_WORD_SET(8) | SPI_TRANSFER_MSB | SPI_OP_MODE_CONTROLLER);
static const struct gpio_dt_spec pino_int = GPIO_DT_SPEC_GET(IMU_NODE, int_gpios);
static struct gpio_callback cb_int;

static K_SEM_DEFINE(sem_int, 0, 1);         /* a interrupção do INT libera; a tarefa espera */
static K_SEM_DEFINE(sem_cal, 0, 1);         /* liberado quando a calibração termina */
static struct k_spinlock trava;              /* protege as cópias para o shell */

static struct imu_estado est = { .status = -1 };
static struct imu_rt rt;
static uint64_t soma_per, soma_exe;
static volatile uint8_t pede_cal, pede_zera, pede_rt_zera, pede_escala_zera;
static float escala = ESCALA_YAW;           /* começa no config.h; robo escala fim muda até reiniciar */
static float yaw_cru;                        /* yaw sem a escala, para medir a escala */

/* ---------- SPI ---------- */
static int escreve(uint8_t reg, uint8_t val)
{
	uint8_t tx[2] = { reg & 0x7F, val };
	const struct spi_buf b = { .buf = tx, .len = 2 };
	const struct spi_buf_set s = { .buffers = &b, .count = 1 };
	return spi_write_dt(&spi, &s);
}

static int le(uint8_t reg, uint8_t *dst, size_t n)
{
	uint8_t tx[16] = { reg | 0x80 }, rx[16];
	if (n > 15) return -EINVAL;
	const struct spi_buf bt = { .buf = tx, .len = n + 1 };
	const struct spi_buf br = { .buf = rx, .len = n + 1 };
	const struct spi_buf_set st = { .buffers = &bt, .count = 1 };
	const struct spi_buf_set sr = { .buffers = &br, .count = 1 };
	int r = spi_transceive_dt(&spi, &st, &sr);
	if (r == 0) memcpy(dst, rx + 1, n);
	return r;
}

static void int_isr(const struct device *d, struct gpio_callback *c, uint32_t pinos)
{
	k_sem_give(&sem_int);   /* só acorda a tarefa: nada de SPI na interrupção */
}

int imu_inicia(void)
{
	int err = 0;
	uint8_t id = 0;

	if (!spi_is_ready_dt(&spi) || !gpio_is_ready_dt(&pino_int)) return -ENODEV;

	k_msleep(100);
	err |= escreve(R_PWR_MGMT_1, 0x80);     /* reset */
	k_msleep(100);
	err |= escreve(R_PWR_MGMT_1, 0x01);     /* clock do PLL do giro */
	err |= escreve(R_USER_CTRL, 0x10);      /* só SPI */
	k_msleep(10);
	err |= le(R_WHO_AM_I, &id, 1);          /* lê duas vezes (a 1ª às vezes falha) */
	err |= le(R_WHO_AM_I, &id, 1);
	est.whoami = id;
	if (err) return -EIO;
	if (id != 0x71 && id != 0x73 && id != 0x70) return -ENODEV;

	err |= escreve(R_PWR_MGMT_2, 0x00);
	err |= escreve(R_CONFIG, 0x03);         /* DLPF giro 41 Hz */
	err |= escreve(R_SMPLRT_DIV, 4);        /* 200 Hz */
	err |= escreve(R_GYRO_CONFIG, 0x18);    /* ±2000 °/s */
	err |= escreve(R_ACCEL_CONFIG, 0x18);   /* ±16 g */
	err |= escreve(R_ACCEL_CONFIG2, 0x03);
	err |= escreve(R_INT_PIN_CFG, 0x10);    /* ativo alto, pulso, limpa em qualquer leitura */
	err |= escreve(R_INT_ENABLE, 0x01);     /* data-ready */
	if (err) return -EIO;

	gpio_pin_configure_dt(&pino_int, GPIO_INPUT);
	gpio_init_callback(&cb_int, int_isr, BIT(pino_int.pin));
	gpio_add_callback(pino_int.port, &cb_int);
	gpio_pin_interrupt_configure_dt(&pino_int, GPIO_INT_EDGE_TO_ACTIVE);
	return 0;
}

void imu_calibra(void)  { k_sem_reset(&sem_cal); pede_cal = 1; }

int imu_espera_calibracao(k_timeout_t t) { return k_sem_take(&sem_cal, t); }
void imu_zera(void)     { pede_zera = 1; }
void imu_rt_zera(void)  { pede_rt_zera = 1; }
void imu_escala_zera(void) { pede_escala_zera = 1; }
float imu_escala_cru(void) { return yaw_cru; }
float imu_escala(void)  { return escala; }
void imu_escala_define(float e) { escala = e; }

void imu_le(struct imu_estado *e)
{
	k_spinlock_key_t k = k_spin_lock(&trava);
	*e = est;
	k_spin_unlock(&trava, k);
}

void imu_rt_le(struct imu_rt *r)
{
	k_spinlock_key_t k = k_spin_lock(&trava);
	*r = rt;
	k_spin_unlock(&trava, k);
}

static inline uint32_t ciclos_us(uint32_t c)
{
	return (uint32_t)k_cyc_to_us_floor64(c);
}

/* ---------- tarefa hard real-time ---------- */
static void tarefa_imu(void *a, void *b, void *c)
{
	uint8_t buf[14];
	int16_t acc[3], gyr[3];
	int32_t soma_cal = 0;
	uint16_t n_cal = 0;
	float gz_offset = 0.0f, pitch_bruto = 0.0f, pitch_zero = 0.0f;
	uint32_t t_ant = 0;

	est.status = imu_inicia();
	if (est.status) { LOG_ERR("IMU nao respondeu (%d, ID %02X)", est.status, est.whoami); return; }
	LOG_INF("IMU ok, ID %02X", est.whoami);
	le(R_ACCEL_XOUT_H, buf, 14);      /* limpa um INT pendente */
	pede_cal = 1;
	rt.per_min = rt.exe_min = UINT32_MAX;

	while (1) {
		if (k_sem_take(&sem_int, K_MSEC(20)) != 0) {   /* INT não chegou: conta e segue */
			rt.timeouts++;
			continue;
		}
		uint32_t t0 = k_cycle_get_32();

		/* período desde a amostra anterior */
		if (t_ant) {
			uint32_t per = ciclos_us(t0 - t_ant);
			if (per < rt.per_min) rt.per_min = per;
			if (per > rt.per_max) rt.per_max = per;
			soma_per += per;
			if (per > IMU_PERIODO_US * 3 / 2) rt.prazos_perdidos++;
		}
		t_ant = t0;

		if (le(R_ACCEL_XOUT_H, buf, 14)) { est.erros_spi++; continue; }
		for (int i = 0; i < 3; i++) {
			acc[i] = (int16_t)((buf[2 * i] << 8) | buf[2 * i + 1]);
			gyr[i] = (int16_t)((buf[8 + 2 * i] << 8) | buf[9 + 2 * i]);
		}

		/* pitch pelo acelerômetro (filtro de ~25 ms) */
		float p = atan2f(SINAL_FRENTE * acc[EIXO_FRENTE], SINAL_VERT * acc[EIXO_YAW]) * 57.29578f;
		pitch_bruto += 0.2f * (p - pitch_bruto);

		if (pede_rt_zera) {
			pede_rt_zera = 0;
			memset(&rt, 0, sizeof(rt));
			rt.per_min = rt.exe_min = UINT32_MAX;
			soma_per = soma_exe = 0;
		}
		if (pede_cal) { pede_cal = 0; soma_cal = 0; n_cal = 0; est.calibrando = 1; }

		k_spinlock_key_t k = k_spin_lock(&trava);
		est.amostras++;
		if (est.calibrando) {
			soma_cal += gyr[EIXO_YAW];
			if (++n_cal >= IMU_N_CAL) {
				gz_offset = (float)soma_cal / IMU_N_CAL;
				pitch_zero = pitch_bruto;
				est.yaw_deg = 0.0f;
				est.calibrada = 1;
				est.calibrando = 0;
				k_sem_give(&sem_cal);
			}
		} else if (est.calibrada) {
			float w = SINAL_YAW * ((float)gyr[EIXO_YAW] - gz_offset) / GYRO_LSB_DPS;
			yaw_cru += w * TS;
			est.gz_dps = w * escala;
			est.yaw_deg += est.gz_dps * TS;
		}
		if (pede_zera) { pede_zera = 0; est.yaw_deg = 0.0f; }
		if (pede_escala_zera) { pede_escala_zera = 0; yaw_cru = 0.0f; }
		est.pitch_deg = pitch_bruto - pitch_zero;
		float yaw = est.yaw_deg, gz = est.gz_dps;
		uint8_t pronta = est.calibrada && !est.calibrando;
		k_spin_unlock(&trava, k);

		/* controle do giro lento, no mesmo ciclo da amostra */
		if (pronta) giro_passo(yaw, gz);

		/* tempo de execução deste ciclo */
		uint32_t exe = ciclos_us(k_cycle_get_32() - t0);
		if (exe < rt.exe_min) rt.exe_min = exe;
		if (exe > rt.exe_max) rt.exe_max = exe;
		soma_exe += exe;
		rt.n++;
		rt.exe_med = (uint32_t)(soma_exe / rt.n);
		if (rt.n > 1) rt.per_med = (uint32_t)(soma_per / (rt.n - 1));
	}
}

/* prioridade máxima entre as preemptivas: nada da aplicação a atrasa */
K_THREAD_DEFINE(imu_rt_id, 2048, tarefa_imu, NULL, NULL, NULL, PRIO_IMU, 0, 0);
