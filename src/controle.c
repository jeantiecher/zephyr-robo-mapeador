/*
 * controle.c - controle remoto IR (Sony, 11 bits): o "botão" do robô
 *
 * A interrupção do pino do TSOP (as duas bordas) mede a rajada e o espaço com o contador
 * de ciclos e decodifica o quadro (mesma classificação do controle_ir.c do bare-metal).
 * Com o quadro completo, põe a tecla numa fila; a tarefa do controle acorda e age:
 *   6 = começa a volta de mapeamento   3 = para   5 = recalibra a IMU
 */
#include <zephyr/kernel.h>
#include <zephyr/drivers/gpio.h>
#include <zephyr/logging/log.h>
#include "mapeamento.h"
#include "config.h"

LOG_MODULE_REGISTER(controle, LOG_LEVEL_INF);

#define BOTAO_3  520
#define BOTAO_5  264
#define BOTAO_6  1288

static const struct gpio_dt_spec tsop = GPIO_DT_SPEC_GET(DT_NODELABEL(controle_ir), gpios);
static struct gpio_callback cb;
K_MSGQ_DEFINE(fila_tecla, sizeof(int16_t), 4, 2);

static uint32_t t_ini_rajada, t_fim_rajada, rajada_us;
static uint8_t  tem_rajada, estado;
static int16_t  dado, anterior = -1;

static inline uint32_t us_desde(uint32_t c0, uint32_t c1)
{
	return (uint32_t)k_cyc_to_us_floor32(c1 - c0);
}

static int8_t classifica(uint32_t hi, uint32_t lo)
{
	if (lo < 200 || lo > 1200) return -1;   /* espaço: 0,2 a 1,2 ms */
	if (hi < 300)  return -1;               /* rajada curta demais = ruído */
	if (hi < 990)  return 0;                /* bit 0 (~0,6 ms) */
	if (hi < 1800) return 1;                /* bit 1 (~1,2 ms) */
	if (hi < 3200) return 2;                /* cabeçalho (~2,4 ms) */
	return -1;
}

static void tsop_isr(const struct device *port, struct gpio_callback *c, uint32_t pinos)
{
	uint32_t agora = k_cycle_get_32();

	if (gpio_pin_get_dt(&tsop) == 0) {          /* fim da rajada */
		rajada_us = us_desde(t_ini_rajada, agora);
		t_fim_rajada = agora;
		tem_rajada = 1;
		return;
	}
	/* começo de rajada: fecha o par (rajada anterior, espaço) */
	t_ini_rajada = agora;
	if (!tem_rajada) return;
	tem_rajada = 0;

	int8_t s = classifica(rajada_us, us_desde(t_fim_rajada, agora));
	if (s == 2) { estado = 1; dado = 0; return; }
	if (estado == 0) return;
	if (s < 0) { estado = 0; return; }

	dado = (int16_t)((dado << 1) | s);
	if (++estado > 11) {
		if (dado == anterior)                    /* dois quadros iguais seguidos */
			k_msgq_put(&fila_tecla, &dado, K_NO_WAIT);
		anterior = dado;
		estado = 0;
	}
}

static void tarefa_controle(void *a, void *b, void *c)
{
	int16_t tecla;
	int64_t t_ult = 0;

	if (!gpio_is_ready_dt(&tsop)) return;
	gpio_pin_configure_dt(&tsop, GPIO_INPUT);
	gpio_init_callback(&cb, tsop_isr, BIT(tsop.pin));
	gpio_add_callback(tsop.port, &cb);
	gpio_pin_interrupt_configure_dt(&tsop, GPIO_INT_EDGE_BOTH);

	while (1) {
		k_msgq_get(&fila_tecla, &tecla, K_FOREVER);   /* dorme até apertarem uma tecla */
		int64_t agora = k_uptime_get();
		uint8_t nova = (agora - t_ult) > 300;        /* segurar a tecla repete o quadro a cada 45 ms */
		t_ult = agora;
		if (!nova) continue;

		switch (tecla) {
		case BOTAO_6: LOG_INF("controle: 6 (volta)"); mapeamento_comando('m'); break;
		case BOTAO_3: LOG_INF("controle: 3 (para)");  mapeamento_comando('s'); break;
		case BOTAO_5: LOG_INF("controle: 5 (calibra)"); mapeamento_comando('c'); break;
		default:      LOG_INF("controle: tecla %d", tecla); break;
		}
	}
}

K_THREAD_DEFINE(controle_id, 1024, tarefa_controle, NULL, NULL, NULL, PRIO_CONTROLE, 0, 0);
