/*
 * mapa.c - mapa de ocupação com log-odds (ver mapa.h)
 */
#include "mapa.h"
#include <math.h>
#include <string.h>

#define GRAUS_P_RAD  0.017453292519943295f

static mapa_cfg_t cfg;
static int8_t     grade[MAPA_N_MAX][MAPA_N_MAX];   // [linha][coluna], linha 0 = y mais positivo
static uint32_t   n_leituras;
static uint8_t    pronto = 0;

void mapa_cfg_padrao(mapa_cfg_t *c)
{
	memset(c, 0, sizeof(*c));
	c->n        = 80;      // 80 x 20 mm = 1,6 m de lado (+-80 cm): cobre o dohyo de 77 cm saindo da borda
	c->cel_mm   = 20;
	c->min_mm   = 30;
	c->max_mm   = 800;
	c->livre_mm = 600;
	c->l_ocup   = 22;      // 10 * ln(0,9 / 0,1)
	c->l_livre  = -8;      // 10 * ln(0,3 / 0,7)
	c->l_lim    = 100;     // P entre 0,00005 e 0,99995
	// geometria atual do robô (config_robo.h: TOFn_ANG, TOFn_X, TOFn_Y)
	c->sensor[0] = (mapa_sensor_t){   0.0f, 45.0f,  20.0f };   // ToF 1: frontal esquerdo
	c->sensor[1] = (mapa_sensor_t){   0.0f, 45.0f, -20.0f };   // ToF 2: frontal direito
	c->sensor[2] = (mapa_sensor_t){  90.0f,  0.0f,  45.0f };   // ToF 3: lateral esquerdo
	c->sensor[3] = (mapa_sensor_t){ -90.0f,  0.0f, -45.0f };   // ToF 4: lateral direito
}

int mapa_inicia(const mapa_cfg_t *c)
{
	if (c->n < 4 || c->n > MAPA_N_MAX || c->cel_mm == 0 || c->l_lim <= 0) return -1;
	cfg = *c;
	pronto = 1;
	mapa_zera();
	return 0;
}

void mapa_zera(void)
{
	memset(grade, 0, sizeof(grade));
	n_leituras = 0;
}

// soma d no log-odds da célula (cx, cy) em coordenadas de grade (cy cresce para +y)
static void soma(int cx, int cy, int d)
{
	int lin = (int)cfg.n - 1 - cy;
	int v = grade[lin][cx] + d;
	if (v >  cfg.l_lim) v =  cfg.l_lim;
	if (v < -cfg.l_lim) v = -cfg.l_lim;
	grade[lin][cx] = (int8_t)v;
}

static int dentro(int cx, int cy)
{
	return cx >= 0 && cy >= 0 && cx < (int)cfg.n && cy < (int)cfg.n;
}

static int celula(float mm)   // mm -> índice de célula (a origem fica na célula n/2)
{
	return (int)floorf(mm / (float)cfg.cel_mm) + (int)(cfg.n / 2);
}

void mapa_insere(float yaw_graus, uint8_t sensor, uint16_t dist_mm)
{
	if (!pronto || sensor >= MAPA_N_SENSORES) return;
	if (dist_mm != 0 && dist_mm < cfg.min_mm) return;          // perto demais: não confia

	const mapa_sensor_t *s = &cfg.sensor[sensor];
	float yaw = yaw_graus * GRAUS_P_RAD;
	float cy = cosf(yaw), sy = sinf(yaw);

	// posição do sensor no mundo (o robô gira no lugar, centro na origem)
	float px = s->x_mm * cy - s->y_mm * sy;
	float py = s->x_mm * sy + s->y_mm * cy;

	// direção e comprimento do feixe
	uint8_t acertou = (dist_mm != 0 && dist_mm <= cfg.max_mm);
	float   d = acertou ? (float)dist_mm : (float)cfg.livre_mm;
	float   a = (yaw_graus + s->ang_graus) * GRAUS_P_RAD;
	float   ex = px + d * cosf(a);
	float   ey = py + d * sinf(a);

	// Bresenham da célula do sensor até a célula do fim do feixe
	int x0 = celula(px), y0 = celula(py);
	int x1 = celula(ex), y1 = celula(ey);
	int dx =  (x1 > x0) ? x1 - x0 : x0 - x1;
	int dy = -((y1 > y0) ? y1 - y0 : y0 - y1);
	int sx = (x0 < x1) ? 1 : -1;
	int sy_ = (y0 < y1) ? 1 : -1;
	int err = dx + dy;

	for (;;)
	{
		int fim = (x0 == x1 && y0 == y1);
		if (!dentro(x0, y0)) break;                            // saiu da grade: não volta mais
		if (fim && acertou) soma(x0, y0, cfg.l_ocup);          // onde o feixe bateu
		else                soma(x0, y0, cfg.l_livre);         // caminho livre
		if (fim) break;
		int e2 = 2 * err;
		if (e2 >= dy) { err += dy; x0 += sx; }
		if (e2 <= dx) { err += dx; y0 += sy_; }
	}
	n_leituras++;
}

int8_t mapa_celula(uint16_t linha, uint16_t coluna)
{
	if (!pronto || linha >= cfg.n || coluna >= cfg.n) return 0;
	return grade[linha][coluna];
}

uint8_t mapa_nivel(uint16_t linha, uint16_t coluna)
{
	int l = mapa_celula(linha, coluna);
	// 7 = desconhecido; +l_lim -> 15 (ocupado), -l_lim -> 0 (livre)
	int v = 7 + (l * 8 + (l >= 0 ? cfg.l_lim / 2 : -cfg.l_lim / 2)) / cfg.l_lim;
	if (v < 0)  v = 0;
	if (v > 15) v = 15;
	return (uint8_t)v;
}

uint16_t mapa_n(void)          { return cfg.n; }
uint32_t mapa_n_leituras(void) { return n_leituras; }

// ---------- texto para o PC ----------

static int escreve_num(char *p, uint32_t v)   // sem printf (leve no microcontrolador)
{
	char t[10];
	int n = 0, k = 0;
	do { t[n++] = (char)('0' + v % 10); v /= 10; } while (v);
	while (n) p[k++] = t[--n];
	return k;
}

static const char HEX[] = "0123456789ABCDEF";

int mapa_cabecalho_texto(char *buf, int tam)
{
	if (tam < 32) return 0;
	int k = 0;
	memcpy(buf, "$MAPA;", 6); k = 6;
	k += escreve_num(buf + k, cfg.n);        buf[k++] = ';';
	k += escreve_num(buf + k, cfg.cel_mm);   buf[k++] = ';';
	k += escreve_num(buf + k, cfg.livre_mm);
	buf[k++] = '\r'; buf[k++] = '\n'; buf[k] = 0;
	return k;
}

int mapa_linha_texto(uint16_t linha, char *buf, int tam)
{
	if (linha >= cfg.n || tam < (int)cfg.n + 16) return 0;
	int k = 0;
	buf[k++] = '$'; buf[k++] = 'L'; buf[k++] = ';';
	buf[k++] = (char)('0' + (linha / 10) % 10);
	buf[k++] = (char)('0' + linha % 10);
	buf[k++] = ';';
	for (uint16_t c = 0; c < cfg.n; c++) buf[k++] = HEX[mapa_nivel(linha, c)];
	uint8_t cs = 0;                                   // checksum NMEA: XOR entre '$' e '*'
	for (int i = 1; i < k; i++) cs ^= (uint8_t)buf[i];
	buf[k++] = '*'; buf[k++] = HEX[cs >> 4]; buf[k++] = HEX[cs & 15];
	buf[k++] = '\r'; buf[k++] = '\n'; buf[k] = 0;
	return k;
}

int mapa_fim_texto(char *buf, int tam)
{
	if (tam < 24) return 0;
	int k = 0;
	memcpy(buf, "$FIMMAPA;", 9); k = 9;
	k += escreve_num(buf + k, n_leituras);
	buf[k++] = '\r'; buf[k++] = '\n'; buf[k] = 0;
	return k;
}
