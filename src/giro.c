/*
 * giro.c - giro lento do mapeamento (mesma lógica do modo "lento" do giro.c do bare-metal)
 *
 * Velocidade constante MAPA_VEL_DPS: a cada 5 ms o PWM sobe ou desce proporcional ao erro de
 * velocidade (integral do erro). Termina quando o yaw passa do alvo, sem frear no alvo.
 */
#include <zephyr/kernel.h>
#include "giro.h"
#include "motores.h"
#include "mapeamento.h"
#include "config.h"

static atomic_t pedido_cancela;
static volatile float pedido_graus;
static atomic_t pedido_novo;

static uint8_t ativo;
static float alvo, sentido, pwm;
static uint32_t n;

void giro_lento(float graus)
{
	pedido_graus = graus;
	atomic_set(&pedido_novo, 1);
}

void giro_cancela(void)   { atomic_set(&pedido_cancela, 1); }
uint8_t giro_ocupado(void){ return ativo || atomic_get(&pedido_novo); }

const char *giro_nome(uint8_t r)
{
	switch (r) {
	case GIRO_OK:        return "ok";
	case GIRO_TIMEOUT:   return "nao completou (timeout)";
	case GIRO_INVERTIDO: return "SENTIDO INVERTIDO";
	case GIRO_CANCELADO: return "cancelado";
	default:             return "-";
	}
}

static void motor(float u)   /* u > 0 = anti-horário */
{
#if GIRO_INVERTE
	u = -u;
#endif
	int p = (int)(u >= 0 ? u : -u);
	if (p > MAPA_PWM_MAX) p = MAPA_PWM_MAX;
	if (p > 0 && p < GIRO_PWM_MIN) p = GIRO_PWM_MIN;
	if (u >= 0) motores_aplica(0, p, p, 0);   /* direita frente, esquerda ré */
	else        motores_aplica(p, 0, 0, p);
}

static void fim(uint8_t r)
{
	ativo = 0;
	motores_para();
	mapeamento_giro_fim(r);   /* só põe um aviso numa fila: não bloqueia */
}

void giro_passo(float yaw, float gz)
{
	if (atomic_cas(&pedido_novo, 1, 0)) {
		alvo = yaw + pedido_graus;
		sentido = (pedido_graus >= 0) ? 1.0f : -1.0f;
		pwm = GIRO_PWM_MIN;
		n = 0;
		atomic_set(&pedido_cancela, 0);
		ativo = 1;
	}
	if (!ativo) {
		atomic_set(&pedido_cancela, 0);
		return;
	}
	if (atomic_cas(&pedido_cancela, 1, 0)) { fim(GIRO_CANCELADO); return; }

	float e = alvo - yaw;
	n++;
	if (n > 60 && e * sentido > 360.0f + 30.0f) { fim(GIRO_INVERTIDO); return; }
	if (n * 5 > MAPA_TIMEOUT_MS)                 { fim(GIRO_TIMEOUT); return; }
	if (e * sentido <= 0.0f)                     { fim(GIRO_OK); return; }

	pwm += (MAPA_VEL_DPS - gz * sentido) * MAPA_KV;
	if (pwm < GIRO_PWM_MIN) pwm = GIRO_PWM_MIN;
	if (pwm > MAPA_PWM_MAX) pwm = MAPA_PWM_MAX;
	motor(sentido * pwm);
}
