/*
 * eu_zephyr - modo de mapeamento do robô no Zephyr (trabalho de Sistemas Embarcados)
 *
 * Só o mapeamento: a luta continua no firmware bare-metal (projetos/eu).
 *
 * Tarefas (menor número = mais prioritária):
 *   imu      0  hard RT  INT da IMU a 200 Hz: lê, integra o yaw e controla o giro lento   [imu.c, giro.c]
 *   tof      2  soft RT  INT dos 4 ToF: lê, filtra e põe na fila do mapa                   [tof.c]
 *   mapa     4  soft RT  coordena a volta, monta a grade, manda pelo Bluetooth            [mapeamento.c]
 *   controle 6  botão    tecla do controle IR: 6 volta, 3 para, 5 calibra                  [controle.c]
 *   main    10  LED      pisca o LED2 a 1 Hz (guia de temporização)
 *   shell   14  console  no HC-05: kernel thread list/stacks, kernel heap, robo ...        [shell_robo.c]
 */
#include <zephyr/kernel.h>
#include <zephyr/drivers/gpio.h>
#include "motores.h"

static const struct gpio_dt_spec led = GPIO_DT_SPEC_GET(DT_ALIAS(led0), gpios);

int main(void)
{
	motores_inicia();

	if (!gpio_is_ready_dt(&led)) return 0;
	gpio_pin_configure_dt(&led, GPIO_OUTPUT_INACTIVE);

	while (1) {
		gpio_pin_toggle_dt(&led);
		k_msleep(500);          /* dorme: não é polling */
	}
}
