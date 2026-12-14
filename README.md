# Robô mapeador com Zephyr RTOS (STM32F446)

> ⚠️ **Status: ainda não testado no robô.** O firmware compila (Zephyr 4.5.0, 101 KB de Flash, 39 KB de RAM) e o algoritmo de mapeamento foi validado em simulação no PC, mas o teste no hardware ainda está pendente. O roteiro do teste está em [`ROTEIRO_TESTE.md`](ROTEIRO_TESTE.md). Este README será atualizado com fotos, vídeo e o erro medido na arena.

Firmware de um robô de mini sumô que fica parado no centro da arena, gira 360° devagar e monta uma **grade de ocupação** com 4 sensores ToF. No fim da volta, o mapa vai por Bluetooth para o PC, que desenha a grade e estima a posição e o tamanho de cada objeto.

Trabalho final de Sistemas Embarcados (Engenharia de Computação, UTFPR Pato Branco, 2026/2), feito em grupo. O firmware em Zephyr é o modo de mapeamento; a luta continua num firmware bare-metal separado.

![Simulação com 4 objetos: leituras cruas à esquerda, grade de ocupação à direita](docs/simulacao_4_objetos.png)

*Resultado em simulação (dados sintéticos, não do robô): à esquerda a nuvem de pontos dos 4 ToF, à direita a grade de ocupação. Círculos verdes são os objetos estimados; vermelhos, os reais.*

## Destaques

- **Zephyr RTOS** em placa própria: overlay de device tree para o clock (cristal de 16 MHz → 150 MHz), os pinos do robô e o TIM8, que falta no `stm32f446.dtsi`; bindings próprios para IMU, ToFs, motores e controle IR.
- **Tarefa hard real-time de 5 ms** disparada pela interrupção da IMU (MPU-9250 via SPI): integra o yaw e controla a velocidade do giro no mesmo ciclo. Mede o próprio período, jitter, tempo de execução e prazos perdidos (`robo rt` no shell).
- **Nenhuma tarefa em polling:** todas dormem em semáforo, fila, `k_poll` ou `k_msleep`. Quem produz leituras nunca bloqueia (`K_NO_WAIT`, com contagem de perdas).
- **4 × VL53L0X por I2C com interrupção**, filtro de mediana e camada de plataforma da API da ST sobre o I2C do Zephyr.
- **Mapeamento em C puro** (`src/mapa.c`, sem HAL, RTOS nem malloc), testável no PC.
- **Ferramentas no PC** (Python): simulador da volta, visualizador ao vivo pelo Bluetooth e cálculo do erro contra objetos medidos com régua. Em simulação, o erro médio do centro dos objetos ficou em ~6 mm, sem objetos falsos.

## Arquitetura

| Tarefa | Prioridade | Tipo | Acordada por | Faz |
|---|---|---|---|---|
| `imu` | 0 | hard RT, 5 ms | semáforo do INT da IMU | lê a MPU-9250, integra o yaw, controla o giro, mede o próprio tempo |
| `tof` | 2 | soft RT | semáforo dos INT dos 4 ToF | lê o sensor que avisou, filtra e põe {yaw, sensor, mm} na fila do mapa |
| `mapa` | 4 | soft RT | fila de comandos; `k_poll` na fila de leituras e no fim do giro | calibra, gira 360°, monta a grade e envia |
| `controle` | 6 | evento | fila de teclas (interrupção do receptor IR) | começa, para e calibra |
| `main` | 10 | LED | `k_msleep` | pisca o LED a 1 Hz |
| `shell` | 14 | console | UART (HC-05) | comandos do kernel e do robô |

```
INT IMU ──sem──▶ [imu] ──yaw (spinlock)──▶ [tof]
                   │ └─PWM─▶ motores
                   └──sem_fim──────────────────┐
INT ToF ──sem──▶ [tof] ──fila_mapa {yaw, sensor, mm}──▶ [mapa] ──▶ UART (HC-05)
INT IR  ──fila_tecla──▶ [controle] ──fila_cmd──▶ [mapa]
UART    ──▶ [shell] ──fila_cmd──▶ [mapa]
```

Detalhes de cada requisito, do protocolo e do mapeamento em [`DOCUMENTO_GRUPO.md`](DOCUMENTO_GRUPO.md).

## Hardware

STM32F446RE · MPU-9250 (SPI) · 4 × VL53L0X (I2C) · 2 pontes H (TIM8, 10 kHz) · HC-05 (UART, 9600) · receptor IR (TSOP)

## Compilar e gravar

Precisa de um workspace do Zephyr (4.5.0) e do `arm-none-eabi-gcc`.

```powershell
$env:ZEPHYR_BASE = 'C:\zephyrproject\zephyr'
$env:ZEPHYR_TOOLCHAIN_VARIANT = 'gnuarmemb'
$env:GNUARMEMB_TOOLCHAIN_PATH = (Split-Path (Split-Path (Get-Command arm-none-eabi-gcc).Source))
west build -b nucleo_f446re .
STM32_Programmer_CLI -c port=SWD mode=UR -w build\zephyr\zephyr.elf -v -rst
```

## Testar o mapeamento sem o robô

```bash
cd pc
gcc -O2 -Wall -I../src ../src/mapa.c teste_mapa.c -o teste_mapa -lm
python gera_sintetico.py --obj=250,0,33 --obj=-150,200,33 | ./teste_mapa | python mapa_pc.py - --so-arena
```

Com o robô: `python mapa_pc.py COM5 --so-arena` (porta do HC-05). Precisa de `numpy`, `matplotlib` e, ao vivo, `pyserial`.

## Próximos passos

- [ ] Testar no robô seguindo o [`ROTEIRO_TESTE.md`](ROTEIRO_TESTE.md)
- [ ] Calibrar a escala do yaw e medir a geometria real dos ToF
- [ ] Medir o erro do mapa na arena com objetos reais e publicar os números
- [ ] Fotos, vídeo da volta e prints do `robo rt` (jitter da tarefa de tempo real)
