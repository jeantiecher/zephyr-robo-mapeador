/*
 * motores.c - pontes H no TIM8 (igual ao motores.c do bare-metal)
 */
#include <zephyr/kernel.h>
#include <zephyr/drivers/pwm.h>
#include "motores.h"
#include "config.h"

#define NO DT_NODELABEL(motores)
static const struct pwm_dt_spec pwm[4] = {
	PWM_DT_SPEC_GET_BY_IDX(NO, 0), PWM_DT_SPEC_GET_BY_IDX(NO, 1),
	PWM_DT_SPEC_GET_BY_IDX(NO, 2), PWM_DT_SPEC_GET_BY_IDX(NO, 3),
};

static void escreve(int i, int v)
{
	if (v < 0) v = 0;
	if (v > PWM_MAX_ABS) v = PWM_MAX_ABS;
	/* período de 1000 passos: pulso = v/1000 do período */
	pwm_set_pulse_dt(&pwm[i], (uint32_t)((uint64_t)pwm[i].period * v / 1000));
}

void motores_aplica(int dr, int df, int er, int ef)
{
#if LADO_INVERTIDO
	int t;
	t = dr; dr = er; er = t;
	t = df; df = ef; ef = t;
#endif
	escreve(0, dr);
	escreve(1, df);
	escreve(2, er);
	escreve(3, ef);
}

void motores_para(void)
{
	motores_aplica(0, 0, 0, 0);
}

int motores_inicia(void)
{
	for (int i = 0; i < 4; i++)
		if (!pwm_is_ready_dt(&pwm[i])) return -ENODEV;
	motores_para();
	return 0;
}
