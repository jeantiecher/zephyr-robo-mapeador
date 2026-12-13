/* motores.h - 4 PWM das pontes H (0..999 cada) */
#ifndef MOTORES_H
#define MOTORES_H

int  motores_inicia(void);
void motores_aplica(int dr, int df, int er, int ef);   /* ré direita, frente direita, ré esq., frente esq. */
void motores_para(void);

#endif
