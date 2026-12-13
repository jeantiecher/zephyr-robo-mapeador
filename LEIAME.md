# eu_zephyr: modo de mapeamento do robô no Zephyr

Trabalho de Sistemas Embarcados. Só tem o mapeamento; a luta continua no firmware bare-metal (`projetos/eu`).

## Tarefas

| Tarefa | Prio | Tipo | Acordada por | Faz |
|---|---|---|---|---|
| imu | 0 | hard RT (5 ms) | semáforo do INT da IMU | lê a MPU-9250, integra o yaw, controla o giro lento; mede período, jitter e execução |
| tof | 2 | soft RT | semáforo dos INT dos 4 ToF | lê o sensor que avisou, filtra (mediana de 3), põe {yaw, sensor, mm} na fila do mapa |
| mapa | 4 | soft RT | fila de comandos; `k_poll` na fila de leituras + semáforo de fim do giro | calibra, gira 360°, `mapa_insere()`, manda `$M` e a grade |
| controle | 6 | botão | fila de teclas (interrupção do receptor IR) | 6 = volta, 3 = para, 5 = calibra |
| main | 10 | LED | `k_msleep` | pisca o LED2 a 1 Hz |
| shell | 14 | console | UART | comandos abaixo |

Nenhuma tarefa da aplicação fica perguntando em laço: todas dormem num objeto do SO. O shell e o log têm a prioridade mais baixa e o log é adiado, então não atrasam a tarefa de tempo real.

## Shell (HC-05, 9600)

- `kernel thread list`: tarefas e runtime de cada uma
- `kernel thread stacks`: uso das pilhas
- `kernel heap`: heap livre
- `robo rt`: período, jitter, tempo de execução e prazos perdidos da tarefa hard RT (`robo rt zera` zera)
- `robo imu`, `robo tof`: estado dos sensores
- `robo cal`: recalibra a IMU (2 s parado)
- `robo mapa`: começa a volta (`robo mapa info` mostra o estado)
- `robo para`: para a volta e os motores

As linhas da volta seguem o protocolo do `mapa_pc.py` (`$CFG`, `$M`, `$FIM`, `$MAPA`, `$L`, `$FIMMAPA`). As linhas que não começam com `$` são ignoradas.

## Compilar

```powershell
$env:ZEPHYR_BASE = 'C:\zephyrproject\zephyr'
$env:ZEPHYR_TOOLCHAIN_VARIANT = 'gnuarmemb'
$env:GNUARMEMB_TOOLCHAIN_PATH = (Split-Path (Split-Path (Get-Command arm-none-eabi-gcc).Source))
$env:PATH = 'C:\zephyrproject\.venv\Scripts;' + $env:PATH
west build -b nucleo_f446re .
```

Para gravar: `STM32_Programmer_CLI -c port=SWD mode=UR -w build\zephyr\zephyr.elf -v -rst`

## Arquivos

- `boards/nucleo_f446re.overlay`: pinos e clock do robô (16 MHz → 150 MHz) e o TIM8, que falta no dtsi do F446
- `src/config.h`: ajustes (giro lento, ToF, geometria dos sensores, prioridades)
- `src/mapa.c/h`: cópia de `projetos/eu/mapeamento` (o original fica lá)
- `src/vl53l0x/`: camada de plataforma da API da ST sobre o I2C do Zephyr (a API vem do módulo hal_st)

## A conferir no robô

- O sentido do giro: se girar ao contrário, mude `GIRO_INVERTE`.
- `MAPA_KV` e `MAPA_PWM_MAX`.
- A geometria dos ToF (`TOFn_*`), que ainda está chutada.
- A escala do yaw (`ESCALA_YAW` em `imu.c`), que ainda não foi calibrada.
