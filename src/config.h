/*
 * config.h - ajustes do robô no modo de mapeamento (valores iguais ao config_robo.h do bare-metal)
 */
#ifndef CONFIG_ROBO_H
#define CONFIG_ROBO_H

/* ---------- motores ---------- */
#define LADO_INVERTIDO   1       /* troca roda direita <-> esquerda (igual ao bare-metal) */
#define PWM_MAX_ABS      999     /* PWM vai de 0 a 999 */

/* ---------- giro lento do mapeamento (tarefa hard RT, a cada 5 ms) ---------- */
#define MAPA_VEL_DPS     45.0f   /* 360° em ~8 s */
#define MAPA_KV          0.05f   /* PWM por °/s de erro, a cada amostra */
#define MAPA_PWM_MAX     450
#define GIRO_PWM_MIN     170     /* menor PWM que ainda gira o robô */
#define GIRO_INVERTE     0       /* 1 se girar para o lado contrário */
#define MAPA_TIMEOUT_MS  20000

/* ---------- IMU ---------- */
#define ESCALA_YAW       1.000f  /* AJUSTAR: valor que o 'robo escala fim' mostrar */

/* ---------- ToF (modo PRECISO do bare-metal) ---------- */
#define TOF_N            4
#define TOF_BUDGET_US    33000   /* tempo de cada medida */
#define TOF_PERIODO_MS   40      /* 25 Hz */
#define TOF_SINAL_MCPS   0.75f
#define TOF_SIGMA_MM     25
#define TOF_MAX_MM       2000
#define TOF_N_PERDAS     5       /* inválidas seguidas até dizer "nada" */

/* geometria dos ToF (AJUSTAR: medir no robô). Ângulo: 0 = frente, + = esquerda. mm a partir do centro */
#define TOF1_ANG   0
#define TOF1_X     45
#define TOF1_Y     20
#define TOF2_ANG   0
#define TOF2_X     45
#define TOF2_Y     (-20)
#define TOF3_ANG   90
#define TOF3_X     0
#define TOF3_Y     45
#define TOF4_ANG   (-90)
#define TOF4_X     0
#define TOF4_Y     (-45)

/* ---------- prioridades das tarefas (menor = mais prioritária) ---------- */
#define PRIO_IMU         0       /* hard RT */
#define PRIO_TOF         2
#define PRIO_MAPA        4
#define PRIO_CONTROLE    6
/* main (LED) = 10 (prj.conf), shell = a mais baixa */

#endif
