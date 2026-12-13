# Robô mapeador no Zephyr: arquitetura e requisitos

Trabalho final de Sistemas Embarcados 2026/2, opção 2 (proposta do grupo, aprovada em 08/12/2026).

Situação em 13/12/2026: o firmware está escrito e compila (Zephyr 4.5.0, STM32F446RE), mas ainda não foi testado no robô. Os números de erro abaixo vêm de simulação.

## 1. O que o robô faz

O robô fica parado num ponto da arena de sumô (dohyo de 77 cm), gira 360° devagar sobre o próprio eixo e mede distâncias com 4 sensores ToF. Cada leitura vira um feixe numa grade de ocupação. No fim da volta, o mapa vai pelo Bluetooth para o PC, que mostra a grade e estima a posição e o tamanho de cada objeto.

Hardware usado:

| Peça | Ligação | Uso |
|---|---|---|
| STM32F446RE, cristal de 16 MHz, 150 MHz | | |
| MPU-9250 | SPI1 (PA5, PB4, PA7), CS PC4, INT PB6 | yaw (giroscópio) a 200 Hz |
| 4 × VL53L0X | I2C1 (PB8, PB7), XSHUT PA1/PA0/PC3/PC2, INT PA2/PC1/PC5/PA8 | distâncias, 25 Hz cada |
| 2 pontes H | TIM8 CH1 a CH4 (PC6 a PC9), 10 kHz | motores |
| HC-05 | USART1 (PA9, PA10), 9600 | shell e envio do mapa |
| receptor IR (TSOP) | PB3 | controle remoto: o "botão" |
| LED2 | PB14 | pisca de temporização |

## 2. Tarefas

| Tarefa | Prioridade | Tipo | Espera por | Faz |
|---|---|---|---|---|
| `imu` | 0 | hard real-time, 5 ms | semáforo liberado pela interrupção do INT da IMU | lê a IMU, calibra, integra o yaw, roda o controle de velocidade do giro e mede o próprio tempo |
| `tof` | 2 | soft real-time | semáforo liberado pela interrupção de qualquer INT dos ToF | lê o sensor que avisou, filtra (mediana de 3) e põe a leitura na fila do mapa |
| `mapa` | 4 | soft real-time | fila de comandos; durante a volta, `k_poll` na fila de leituras e no semáforo de fim do giro | calibra, manda girar, insere as leituras na grade e envia o resultado |
| `controle` | 6 | botão | fila de teclas preenchida pela interrupção do receptor IR | tecla 6 começa a volta, 3 para, 5 calibra |
| `main` | 10 | LED | `k_msleep(500)` | pisca o LED2 a 1 Hz |
| `shell` | 14 (a mais baixa) | console | UART | comandos do kernel e do robô |

Prioridade menor significa mais importante. A `imu` tem a maior prioridade de todas: quando o INT chega, ela tira qualquer outra tarefa da CPU.

### Como as tarefas conversam

```
INT IMU ──sem──▶ [imu] ──yaw (spinlock)──▶ [tof]
                   │ └─PWM─▶ motores
                   └──sem_fim──────────────────┐
INT ToF ──sem──▶ [tof] ──fila_mapa {yaw, sensor, mm}──▶ [mapa] ──▶ UART (HC-05)
INT IR  ──fila_tecla──▶ [controle] ──fila_cmd──▶ [mapa]
UART    ──▶ [shell] ──fila_cmd──▶ [mapa]      [shell] ──lê cópias (spinlock)── imu, tof
```

- O yaw e o estado dos sensores são lidos por cópia, dentro de um spinlock curto. A tarefa de tempo real nunca espera por outra.
- Quem produz leituras nunca bloqueia: põe na fila com `K_NO_WAIT` e conta as perdas. Se a tarefa do mapa atrasar, ela perde leituras, mas não atrasa os sensores.
- O comando "parar" age na hora, de qualquer tarefa: marca o cancelamento e a `imu` solta os motores no ciclo seguinte.

## 3. Onde está cada requisito

| Requisito | Onde está |
|---|---|
| RTOS diferente do FreeRTOS | Zephyr 4.5.0 |
| ≥ 1 tarefa hard real-time | `imu` (`src/imu.c`): período de 5 ms definido pelo hardware (INT da IMU), com o controle do giro (`src/giro.c`) dentro do mesmo ciclo |
| ≥ 2 tarefas soft real-time | `tof` (`src/tof.c`) e `mapa` (`src/mapeamento.c`) |
| Shell: tarefas instaladas | `kernel thread list` |
| Shell: heap livre | `kernel heap` |
| Shell: runtime das tarefas | `kernel thread list` (com `CONFIG_THREAD_RUNTIME_STATS`) e `kernel thread stacks` |
| Shell: informações das tarefas de tempo real | `robo rt`: período mínimo, médio e máximo, jitter, tempo de execução, prazos perdidos e timeouts |
| Impressão não intrusiva | shell e log com a menor prioridade; log adiado (`CONFIG_LOG_MODE_DEFERRED`); a tarefa hard RT não imprime nada |
| Tarefa do LED | `main` (`src/main.c`) |
| Tarefa disparada por botão | `controle` (`src/controle.c`), com o controle IR no lugar do botão (o robô não tem botão na placa) |
| Sem polling | toda tarefa dorme num semáforo, fila, `k_poll` ou `k_msleep`. Exceção: a `tof` acorda sozinha se um INT atrasar mais de 60 ms, para não perder um sensor que falhou |

### Medição de tempo real

A cada ciclo, a `imu` lê o contador de ciclos da CPU (`k_cycle_get_32`, 150 MHz) no começo e no fim do processamento:

- período: tempo entre dois ciclos (o esperado é 5000 µs);
- jitter: período máximo menos o mínimo;
- execução: quanto o ciclo levou (leitura do SPI, contas e PWM);
- prazo perdido: ciclo que demorou mais de 1,5 × o período.

`robo rt zera` zera os contadores. Para o relatório, vale medir com o robô parado e durante uma volta, com o shell sendo usado ao mesmo tempo, para mostrar que o console não mexe no jitter.

## 4. O mapeamento

### Volta

1. Calibra a IMU (2 s parado: média do giroscópio).
2. Zera o yaw e cria uma grade nova (80 × 80 células de 20 mm).
3. Gira 360° a 45 °/s. A cada 5 ms, o PWM sobe ou desce conforme a diferença entre a velocidade medida e a desejada.
4. Cada leitura de ToF vai para `mapa_insere(yaw, sensor, mm)`. O yaw usado é o do meio da medida (o ToF leva 33 ms para medir e o robô continua girando).
5. No fim, manda a grade inteira pelo Bluetooth.

### Contrato do `mapa.c`

`mapa.c` é C puro: não usa HAL, RTOS nem malloc. O original fica em `projetos/eu/mapeamento/` e a cópia em `src/mapa.c`.

- Só uma tarefa chama `mapa_insere()`: a `mapa`.
- A grade só é lida depois que a volta termina, então não precisa de mutex.
- Ângulos em graus, positivo para a esquerda (visto de cima), igual à IMU. Origem no centro do robô no começo da volta; x para a frente.
- A geometria dos sensores fica em `src/config.h` (`TOFn_ANG`, `TOFn_X`, `TOFn_Y`) e vai no `$CFG`.

### Protocolo (texto, 9600 baud)

```
$CFG;a1;a2;a3;a4;x1;y1;x2;y2;x3;y3;x4;y4   geometria dos ToF -> mapa novo
$M;yaw_x10;d1;d2;d3;d4                      leitura crua (no máximo a cada 50 ms)
$FIM   ou   $FIM;incompleto                 fim da volta
$MAPA;n;cel_mm;livre_mm                     começo da grade
$L;ll;<n dígitos hex>*CS                    uma linha: 0 livre, 7 desconhecido, F ocupado
$FIMMAPA;leituras                           fim da grade
```

As linhas que não começam com `$` (prompt do shell, log) são ignoradas pelo PC.

### No PC (`projetos/eu/mapeamento/pc/mapa_pc.py`)

```
python mapa_pc.py COM5 --so-arena                                   ao vivo pelo Bluetooth
python mapa_pc.py volta.txt --so-arena --obj 250,0,33 --obj -150,200,33 --salva mapa.png
```

O programa mostra a nuvem de pontos e a grade, e estima cada objeto como um círculo (verde). O ToF mede o ponto mais perto dentro de um cone de ~25°, então um objeto aparece mais largo do que é: girando, o sensor o enxerga por (25° + tamanho angular do objeto). O programa desconta o cone e também o fato de os sensores estarem à frente do centro de giro, o que faz o objeto atravessar o cone mais rápido do que o robô gira.

Com `--obj x,y,r` (posições medidas com régua, origem no centro da arena), ele imprime o erro de cada objeto.

Resultado na simulação (3 a 4 objetos, ruído do ToF de 3 % + 3 mm e 3 % de leituras falhas):

| Caso | Erro médio do centro | Erro do raio |
|---|---|---|
| robô no centro | 5 mm | ±2 mm |
| robô fora do centro, deriva da IMU de 0,2 °/s, robô balançando 10 mm | 19 mm | até −7 mm |
| só pela grade (sem a correção do cone) | 17 mm | não estima |

## 5. Compilar e gravar

Instalação (já feita no notebook onde o firmware foi feito): workspace em `C:\zephyrproject` com só os módulos necessários (cmsis, cmsis_6, hal_stm32, hal_st, picolibc), e compilador do STM32CubeIDE.

```powershell
$env:ZEPHYR_BASE = 'C:\zephyrproject\zephyr'
$env:ZEPHYR_TOOLCHAIN_VARIANT = 'gnuarmemb'
$env:GNUARMEMB_TOOLCHAIN_PATH = (Split-Path (Split-Path (Get-Command arm-none-eabi-gcc).Source))
$env:PATH = 'C:\zephyrproject\.venv\Scripts;' + $env:PATH
west build -b nucleo_f446re .
STM32_Programmer_CLI -c port=SWD mode=UR -w build\zephyr\zephyr.elf -v -rst
```

Ocupa 101 KB de Flash (19 %) e 39 KB de RAM (30 %).

Detalhes que dão trabalho se esquecidos:

- O robô usa a placa `nucleo_f446re` do Zephyr com um overlay (`boards/nucleo_f446re.overlay`) que troca o clock (cristal de 16 MHz, sem o clock do ST-Link) e os pinos.
- O `stm32f446.dtsi` do Zephyr não descreve o TIM8. O nó dele está no overlay, copiado do F405.
- A API do VL53L0X vem do módulo hal_st. A camada que liga a API ao I2C do Zephyr está em `src/vl53l0x/`.

## 6. O que falta

Com o robô:

- [ ] gravar e testar na ordem: LED, shell, `robo imu` e `robo rt`, `robo tof`, `robo mapa`;
- [ ] conferir o sentido do giro (`GIRO_INVERTE`) e afinar `MAPA_KV` e `MAPA_PWM_MAX`;
- [ ] medir a posição e o ângulo dos 4 ToF e calibrar a escala do yaw;
- [ ] fazer voltas com objetos medidos com régua e anotar o erro real;
- [ ] tirar prints do shell (`kernel thread list`, `kernel heap`, `robo rt`) para o relatório.

Do grupo:

- [ ] escolher os objetos da arena (claros, foscos, com pelo menos 5 cm);
- [ ] dividir o relatório e a apresentação.
