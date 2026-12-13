# Roteiro do primeiro teste no robô

Siga na ordem: cada passo depende do anterior. Faça os passos 1 a 5 com o robô suspenso (rodas sem tocar no chão).

**Antes de gravar.** Desligue a bateria, ligue só o ST-Link e grave:

```powershell
STM32_Programmer_CLI -c port=SWD mode=UR -w build\zephyr\zephyr.elf -v -rst
```

Depois ligue a bateria e tire o ST-Link. No celular (ou no PC, se o HC-05 estiver pareado), abra um terminal serial a 9600, com fim de linha CR ou CR+LF.

## 1. LED

O LED2 deve piscar a cada meio segundo.

Se não piscar, o firmware não está rodando. Confira se a gravação terminou com "verified" e se o clock está certo (cristal de 16 MHz no overlay).

## 2. Shell

Aperte Enter no terminal: deve aparecer `robo:~$`. Mande `kernel thread list`: devem aparecer as tarefas `imu_rt_id`, `tof_id`, `mapa_id`, `controle_id`, `main`, `shell_uart`, `logging` e `idle`.

Se não aparecer nada, confira os 9600 e o pareamento. Se aparecer lixo, a velocidade ou o clock estão errados.

**Print 1 para o relatório:** `kernel thread list`, `kernel thread stacks`, `kernel heap`.

## 3. IMU

Mande `robo imu`. O esperado:

- `status 0`, `ID 0x71` (ou 0x73), `amostras` subindo a cada comando;
- `calibrada`, e o yaw quase parado com o robô quieto.

Gire o robô com a mão para a esquerda: o yaw tem que **subir**. Se descer, troque `SINAL_YAW` em `src/imu.c`.

Mande `robo rt`. O período médio deve ficar perto de 5000 µs e o jitter em poucas dezenas de µs; prazos perdidos e timeouts devem estar em 0. Se `timeouts` subir, o INT da IMU (PB6) não está chegando.

**Print 2:** `robo rt` com o robô parado. Depois mande `robo rt zera`, use o shell à vontade por 1 minuto (`kernel thread list` várias vezes) e mande `robo rt` de novo. Se o jitter não mudar, isso mostra que o console não atrapalha a tarefa de tempo real.

## 4. Escala do yaw

Marque no chão a direção da frente do robô.

1. `robo escala zera`
2. Gire o robô 360° à mão, devagar, até a marca.
3. `robo escala fim`

O valor deve ficar entre 0,95 e 1,05. Repita 3 vezes e use a média em `ESCALA_YAW`, no `src/config.h`. Se der uns 2 (ou 0,5), a sensibilidade do giroscópio está errada.

## 5. ToF

Mande `robo tof`. Os 4 sensores devem aparecer como `ok`, com `int` subindo e distâncias que fazem sentido (ponha a mão na frente de cada um).

| O que aparece | Causa provável |
|---|---|
| `sem resposta` | fio ou solda do sensor, XSHUT, alimentação |
| `ok`, mas `int` parado e `resgate` subindo | o INT daquele sensor não chega (fio ou pino errado no overlay) |
| erros subindo | mau contato no I2C |

Anote qual ToF é qual (1 a 4) e se a ordem bate com `config.h`.

## 6. Motores e sentido do giro

Ainda com o robô suspenso, mande `robo mapa`. Ele calibra por 2 s e começa a girar devagar. Mande `robo para` depois de alguns segundos.

- Se as rodas giram para fazer o robô virar à **esquerda**, está certo.
- Se giram ao contrário, ponha `GIRO_INVERTE 1` em `config.h`, compile e grave de novo.
- Se uma roda não gira ou as duas vão para frente, as pontes H estão trocadas: confira `LADO_INVERTIDO` em `config.h`.

O controle IR (passo opcional): tecla 6 começa a volta, 3 para. Mesmo resultado que os comandos.

## 7. Volta no chão

Ponha o robô no centro da arena, sem objetos, e mande `robo mapa`. Ele deve dar uma volta inteira em cerca de 8 s e parar, mandando `$FIM` e a grade.

- Se gira aos trancos ou para no meio: `volta: nao completou`. Aumente `MAPA_PWM_MAX` ou `MAPA_KV` em `config.h`.
- Se gira rápido demais ou oscila: diminua `MAPA_KV`.
- Para conferir a volta, `robo mapa info` mostra quantas leituras entraram e quantas se perderam (perdidas tem que ficar perto de 0).

## 8. Geometria dos ToF

Meça com régua, a partir do centro de giro do robô (o ponto que fica parado quando ele gira no lugar):

- x (para a frente) e y (para a esquerda) de cada sensor, em mm;
- o ângulo para onde cada um aponta (0 = frente, 90 = esquerda, -90 = direita).

Coloque os valores em `TOFn_ANG`, `TOFn_X` e `TOFn_Y`, no `config.h`.

## 9. Mapa com objetos

Ponha 2 ou 3 objetos na arena e meça a posição do centro de cada um com régua (origem no centro da arena, x para onde a frente do robô aponta no começo). Com o robô no centro e o HC-05 pareado no PC:

```
python mapa_pc.py COM5 --so-arena --grava volta.txt
```

Comece a volta pela tecla 6 do controle (o PC está usando a porta do Bluetooth, então o terminal do celular não conecta). Depois, para medir o erro:

```
python mapa_pc.py volta.txt --so-arena --obj 250,0,33 --obj -150,200,33 --salva mapa.png
```

Se os círculos saírem maiores ou menores que os objetos, ajuste `--fov` (o padrão é 25).

**Print 3:** a figura do mapa e a tabela de erro.
