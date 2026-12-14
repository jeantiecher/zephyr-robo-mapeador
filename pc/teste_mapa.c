/*
 * teste_mapa.c - roda o módulo mapa.c no PC, fazendo o papel do robô
 *
 * Lê do stdin as linhas que o robô manda durante a volta ($CFG e $M), entrega cada
 * leitura ao mapa_insere() e, no fim ($FIM ou fim do arquivo), imprime a grade no
 * mesmo protocolo que o robô vai usar ($MAPA / $L / $FIMMAPA). As outras linhas
 * passam direto (o visualizador usa #OBJ e #POSE do gerador sintético).
 *
 * Compilar (dentro de pc/):  gcc -O2 -Wall -I../src ../src/mapa.c teste_mapa.c -o teste_mapa -lm
 * Usar:      python gera_sintetico.py | ./teste_mapa > saida.txt
 */
#include "mapa.h"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

static void manda_grade(void)
{
	char buf[MAPA_N_MAX + 32];
	mapa_cabecalho_texto(buf, sizeof(buf)); fputs(buf, stdout);
	for (uint16_t i = 0; i < mapa_n(); i++) { mapa_linha_texto(i, buf, sizeof(buf)); fputs(buf, stdout); }
	mapa_fim_texto(buf, sizeof(buf)); fputs(buf, stdout);
}

int main(void)
{
	mapa_cfg_t c;
	mapa_cfg_padrao(&c);
	mapa_inicia(&c);

	char lin[512];
	int tem_dados = 0;
	while (fgets(lin, sizeof(lin), stdin))
	{
		if (strncmp(lin, "$CFG;", 5) == 0)
		{
			int v[12];
			if (sscanf(lin + 5, "%d;%d;%d;%d;%d;%d;%d;%d;%d;%d;%d;%d",
			           &v[0], &v[1], &v[2], &v[3], &v[4], &v[5], &v[6], &v[7], &v[8], &v[9], &v[10], &v[11]) == 12)
			{
				for (int i = 0; i < 4; i++)
					c.sensor[i] = (mapa_sensor_t){ (float)v[i], (float)v[4 + 2 * i], (float)v[5 + 2 * i] };
				mapa_inicia(&c);       // mapa novo com a geometria recebida
				tem_dados = 0;
			}
			fputs(lin, stdout);
		}
		else if (strncmp(lin, "$M;", 3) == 0)
		{
			long yaw10; int d[4];
			if (sscanf(lin + 3, "%ld;%d;%d;%d;%d", &yaw10, &d[0], &d[1], &d[2], &d[3]) == 5)
			{
				for (int i = 0; i < 4; i++) mapa_insere(yaw10 / 10.0f, (uint8_t)i, (uint16_t)d[i]);
				tem_dados = 1;
			}
			fputs(lin, stdout);
		}
		else if (strncmp(lin, "$FIM", 4) == 0)
		{
			fputs(lin, stdout);
			manda_grade();
			tem_dados = 0;
		}
		else fputs(lin, stdout);
	}
	if (tem_dados) manda_grade();
	return 0;
}
