"""
mapa_pc.py - mostra o mapa do robô: nuvem de pontos crua x grade de ocupação (log-odds)

Fontes:
  python mapa_pc.py saida.txt              arquivo (ex.: saída do teste_mapa)
  python mapa_pc.py COM5                   Bluetooth do robô (pip install pyserial)
  python gera_sintetico.py | teste_mapa | python mapa_pc.py -     (stdin)

Opções:
  --inicio x,y,ang   onde o robô começou na arena (mm, mm, °). Padrão 0,0,0 (centro, olhando para +x).
                     O gerador sintético já manda isso (#POSE).
  --salva nome.png   salva a figura
  --sem-janela       não abre a janela (só salva / imprime o erro)
  --so-arena         ignora o que estiver fora do dohyo (pessoas, mesa, parede)
  --obj x,y,r        objeto real medido com régua (mm, origem = centro da arena); pode repetir.
                     Com ele, imprime o erro do centro e do raio de cada objeto estimado.
  --fov graus        largura efetiva do cone do ToF (padrão 25), usada para corrigir o alargamento
  --raio mm          raio conhecido dos objetos (se todos forem iguais, melhora a estimativa)
  --grava volta.txt  ao vivo: grava tudo o que chega (para rodar de novo com --obj depois)

Objetos estimados (círculos verdes): cada trecho contínuo de leituras de um ToF vira um círculo.
O cone faz o ToF "ver" o objeto por (fov + tamanho angular) graus; tirando o fov sobra o tamanho
real. Veja estima_objetos().

Protocolo (texto, uma linha por mensagem, 9600 baud):
  $CFG;a1;a2;a3;a4;x1;y1;x2;y2;x3;y3;x4;y4  geometria dos ToF (°, mm) -> começa um mapa novo
  $M;yaw_x10;d1;d2;d3;d4                     leitura crua: yaw (décimos de °) e distâncias (mm, 0 = nada)
  $FIM                                       fim da volta
  $MAPA;n;cel_mm;livre_mm                    começo da grade (n x n células)
  $L;ll;<n hex>*CS                           linha ll da grade: 0 = livre, 7 = desconhecido, F = ocupado
                                             (linha 0 = y mais positivo); CS = XOR entre '$' e '*'
  $FIMMAPA;leituras                          fim da grade
  #POSE;x;y;ang  /  #OBJ;x;y;r               só no sintético: pose inicial e objetos reais
"""
import argparse
import math
import sys
import threading

import numpy as np
import matplotlib.pyplot as plt
from matplotlib.colors import LinearSegmentedColormap

RAIO_ARENA = 385
BORDA = 25
CORES = ["tab:blue", "tab:green", "tab:orange", "tab:purple"]


class Estado:
    def __init__(self, inicio):
        self.lock = threading.Lock()
        self.pose = inicio
        self.cfg = {"ang": [0, 0, 90, -90], "pos": [(45, 20), (45, -20), (0, 45), (0, -45)]}
        self.objetos = []
        self.pontos = [[] for _ in range(4)]
        self.cru = [[] for _ in range(4)]   # (yaw, d) de cada $M, com os zeros (para achar os trechos)
        self.yaw = 0.0
        self.grade = None          # matriz n x n de níveis 0..15
        self.cel = 20
        self.linhas_ok = 0
        self.linhas_ruins = 0
        self.leituras = 0
        self.mudou = True

    def trata(self, linha):
        linha = linha.strip()
        if not linha:
            return
        p = linha.split(";")
        with self.lock:
            try:
                if p[0] == "#POSE":
                    self.pose = tuple(float(v) for v in p[1:4])
                elif p[0] == "#OBJ":
                    self.objetos.append(tuple(float(v) for v in p[1:4]))
                elif p[0] == "$CFG" and len(p) >= 13:
                    v = [int(x) for x in p[1:13]]
                    self.cfg = {"ang": v[0:4], "pos": [(v[4], v[5]), (v[6], v[7]), (v[8], v[9]), (v[10], v[11])]}
                    self.pontos = [[] for _ in range(4)]
                    self.cru = [[] for _ in range(4)]
                    self.grade = None
                elif p[0] == "$M" and len(p) >= 6:
                    self.yaw = int(p[1]) / 10.0
                    for i, d in enumerate(int(x) for x in p[2:6]):
                        self.cru[i].append((self.yaw, d))
                        if d > 0:
                            self.pontos[i].append(self._ponto(self.yaw, i, d))
                elif p[0] == "$MAPA":
                    n, self.cel = int(p[1]), int(p[2])
                    self.grade = np.full((n, n), 7, dtype=np.uint8)
                    self.linhas_ok = self.linhas_ruins = 0
                elif p[0] == "$L" and self.grade is not None:
                    self._linha(linha)
                elif p[0] == "$FIMMAPA":
                    self.leituras = int(p[1]) if len(p) > 1 else 0
                    print(f"[grade recebida: {self.linhas_ok} linhas ok, {self.linhas_ruins} com erro, "
                          f"{self.leituras} leituras]")
                elif p[0] == "$FIM":
                    print("[fim da volta]")
                elif not linha.startswith("$"):
                    print("robô:", linha)
            except (ValueError, IndexError):
                print("linha estranha:", linha)
            self.mudou = True

    def _ponto(self, yaw, i, d):
        """ponto batido pelo feixe, no referencial do robô no início (mm)"""
        a = math.radians(yaw)
        sx, sy = self.cfg["pos"][i]
        px = sx * math.cos(a) - sy * math.sin(a)
        py = sx * math.sin(a) + sy * math.cos(a)
        b = math.radians(yaw + self.cfg["ang"][i])
        return (px + d * math.cos(b), py + d * math.sin(b))

    def _linha(self, linha):
        corpo, _, cs = linha[1:].partition("*")
        calc = 0
        for ch in corpo:
            calc ^= ord(ch)
        p = corpo.split(";")
        n = self.grade.shape[0]
        if cs[:2].upper() != f"{calc:02X}" or len(p) < 3 or len(p[2]) != n:
            self.linhas_ruins += 1
            return
        self.grade[int(p[1])] = [int(c, 16) for c in p[2]]
        self.linhas_ok += 1


def para_mundo(pose, x, y):
    """referencial do robô no início -> arena"""
    rx, ry, th = pose
    t = math.radians(th)
    return (rx + x * math.cos(t) - y * math.sin(t), ry + x * math.sin(t) + y * math.cos(t))


def erro_objetos(est):
    """compara as células ocupadas com os objetos reais (só no sintético)"""
    if est.grade is None or not est.objetos:
        return None
    n = est.grade.shape[0]
    occ = []
    for lin in range(n):
        for col in range(n):
            if est.grade[lin, col] >= 11:
                x = (col - n // 2 + 0.5) * est.cel
                y = (n - 1 - lin - n // 2 + 0.5) * est.cel
                occ.append(para_mundo(est.pose, x, y))
    res = []
    usados = set()
    for (cx, cy, r) in est.objetos:
        perto = [(i, abs(math.hypot(x - cx, y - cy) - r)) for i, (x, y) in enumerate(occ)
                 if math.hypot(x - cx, y - cy) < r + 3 * est.cel]
        usados.update(i for i, _ in perto)
        res.append((cx, cy, r, len(perto), np.mean([e for _, e in perto]) if perto else None))
    falsos = len(occ) - len(usados)
    return res, falsos, len(occ)


def na_arena(x, y, folga=0.0):
    return math.hypot(x, y) <= RAIO_ARENA + folga


def trechos(cru, min_amostras=3):
    """divide as leituras de um sensor em trechos contínuos (mesmo objeto): lista de [(yaw, d), ...].
    Um zero isolado (falha de leitura) não quebra o trecho; um salto grande de distância quebra."""
    res, atual, zeros = [], [], 0
    for yaw, d in cru:
        if d <= 0:
            zeros += 1
            if zeros > 1 and atual:
                res.append(atual)
                atual = []
            continue
        zeros = 0
        if atual and abs(d - atual[-1][1]) > max(60, 0.15 * d):
            res.append(atual)
            atual = []
        atual.append((yaw, d))
    if atual:
        res.append(atual)
    # volta completa: um objeto que estava na frente no começo aparece partido (começo + fim)
    if len(res) >= 2 and cru and cru[0][1] > 0 and cru[-1][1] > 0:
        ini, fim = res[0], res[-1]
        if (ini[0] is cru[0] or ini[0] == cru[0]) and fim[-1] == cru[-1] \
                and fim[-1][0] - ini[0][0] >= 340 and abs(fim[-1][1] - ini[0][1]) <= max(60, 0.15 * ini[0][1]):
            res = res[1:-1] + [fim + [(y + 360.0, d) for y, d in ini]]
    return [t for t in res if len(t) >= min_amostras]


def estima_objetos(est, fov=25.0, raio_fixo=None, so_arena=False):
    """objetos como círculos, a partir das leituras cruas (corrige o alargamento do cone).

    O ToF devolve o ponto mais perto dentro de um cone de ~fov graus, então, girando, ele "vê" um
    objeto durante (fov + tamanho angular do objeto) graus: é por isso que a nuvem e a grade
    alargam os objetos. Para cada trecho contínuo de leituras:
      - direção do centro = meio do trecho;
      - distância até a frente do objeto = as leituras mais curtas (percentil 20);
      - tamanho angular real = largura do trecho - fov  ->  raio = d * s / (1 - s), s = sen(ang/2).
    Trechos de sensores diferentes que caem no mesmo lugar são juntados (média ponderada)."""
    with est.lock:
        cru = [list(c) for c in est.cru]
        pose = est.pose
    achados = []    # (x, y, r, peso) no referencial da arena
    for i in range(4):
        # quanto o sensor está à frente do centro de giro, na direção em que aponta
        sx, sy = est.cfg["pos"][i]
        ang = math.radians(est.cfg["ang"][i])
        a_off = sx * math.cos(ang) + sy * math.sin(ang)
        for t in trechos(cru[i]):
            yaws = [y for y, _ in t]
            ds = sorted(d for _, d in t)
            d = ds[max(0, int(0.2 * (len(ds) - 1)))]
            passo = abs(yaws[-1] - yaws[0]) / max(1, len(yaws) - 1)
            largura = abs(yaws[-1] - yaws[0]) + passo     # n amostras cobrem n passos
            r = raio_fixo if raio_fixo else 0.0
            if not raio_fixo:
                for _ in range(4):
                    # o sensor está a_off à frente do centro de giro: o objeto atravessa o cone
                    # (dc + a_off) / dc vezes mais rápido do que o robô gira
                    dc = d + r
                    largura_s = largura * (dc + a_off) / dc
                    s = math.sin(math.radians(max(0.0, largura_s - fov)) / 2)
                    r = max(10.0, min(150.0, d * s / (1 - s) if s < 0.9 else 150.0))
            meio = (yaws[0] + yaws[-1]) / 2
            x, y = para_mundo(pose, *est._ponto(meio, i, d + r))
            if so_arena and not na_arena(x, y):
                continue
            achados.append([x, y, r, len(t)])
    # junta os que caem perto (o mesmo objeto visto por mais de um ToF)
    grupos = []
    for a in sorted(achados, key=lambda v: -v[3]):
        for g in grupos:
            if math.hypot(a[0] - g[0], a[1] - g[1]) < max(80.0, g[2] + a[2]):
                p = g[3] + a[3]
                g[0] = (g[0] * g[3] + a[0] * a[3]) / p
                g[1] = (g[1] * g[3] + a[1] * a[3]) / p
                g[2] = (g[2] * g[3] + a[2] * a[3]) / p
                g[3] = p
                break
        else:
            grupos.append(list(a))
    return [tuple(g[:3]) for g in grupos if g[3] >= 4]


def compara(reais, estimados, limite=150.0):
    """casa cada objeto real com o estimado mais perto (até `limite` mm do centro)"""
    livres = list(range(len(estimados)))
    linhas = []
    for (cx, cy, r) in reais:
        melhor = None
        for j in livres:
            ex, ey, er = estimados[j]
            dist = math.hypot(ex - cx, ey - cy)
            if dist < limite and (melhor is None or dist < melhor[1]):
                melhor = (j, dist)
        if melhor:
            livres.remove(melhor[0])
            ex, ey, er = estimados[melhor[0]]
            linhas.append(((cx, cy, r), (ex, ey, er), melhor[1], er - r))
        else:
            linhas.append(((cx, cy, r), None, None, None))
    falsos = [estimados[j] for j in livres]
    return linhas, falsos


def imprime_comparacao(linhas, falsos):
    print("\nobjeto real (x, y, r)     estimado (x, y, r)       erro do centro   erro do raio")
    erros = []
    for (real, est_, ec, er) in linhas:
        cx, cy, r = real
        if est_ is None:
            print(f"  ({cx:5.0f}, {cy:5.0f}, {r:3.0f})     NÃO DETECTADO")
            continue
        ex, ey, rr = est_
        erros.append(ec)
        print(f"  ({cx:5.0f}, {cy:5.0f}, {r:3.0f})     ({ex:5.0f}, {ey:5.0f}, {rr:3.0f})"
              f"        {ec:6.1f} mm      {er:+6.1f} mm")
    if erros:
        print(f"erro médio do centro: {np.mean(erros):.1f} mm   pior: {max(erros):.1f} mm   "
              f"detectados: {len(erros)} de {len(linhas)}")
    print(f"objetos estimados que não existem (falsos): {len(falsos)}"
          + "".join(f"  ({x:.0f}, {y:.0f}, {r:.0f})" for x, y, r in falsos))


def desenha(est, axs, estimados=None, so_arena=False):
    with est.lock:
        pts = [list(p) for p in est.pontos]
        grade = None if est.grade is None else est.grade.copy()
        pose, objs, cel, yaw = est.pose, list(est.objetos), est.cel, est.yaw
    for k, ax in enumerate(axs):
        ax.clear()
        if k == 0:   # nuvem: dohyo preto com a borda branca
            ax.add_patch(plt.Circle((0, 0), RAIO_ARENA, color="0.15", zorder=0))
            ax.add_patch(plt.Circle((0, 0), RAIO_ARENA, fill=False, color="w", lw=4, zorder=1))
        else:        # grade: fundo cinza = desconhecido; arena só como contorno
            ax.set_facecolor("#808080")
            ax.add_patch(plt.Circle((0, 0), RAIO_ARENA, fill=False, color="tab:blue", lw=1.5, zorder=4))
            ax.add_patch(plt.Circle((0, 0), RAIO_ARENA - BORDA, fill=False, color="tab:blue", lw=0.7, ls=":",
                                    zorder=4))
        for (cx, cy, r) in objs:
            ax.add_patch(plt.Circle((cx, cy), r, fill=False, color="r", ls="--", lw=1.5, zorder=5))
        rx, ry, th = pose
        ax.add_patch(plt.Circle((rx, ry), 50, fill=False, color="y", lw=1.5, zorder=6))
        fx, fy = para_mundo(pose, 80 * math.cos(math.radians(yaw)), 80 * math.sin(math.radians(yaw)))
        ax.plot([rx, fx], [ry, fy], "y-", lw=2, zorder=6)
        lim = 820
        ax.set_xlim(-lim, lim)
        ax.set_ylim(-lim, lim)
        ax.set_aspect("equal")
        ax.set_xlabel("x (mm)")
        ax.set_ylabel("y (mm)")

    # nuvem de pontos crua
    for i, p in enumerate(pts):
        if p:
            w = [para_mundo(pose, x, y) for x, y in p]
            if so_arena:
                w = [q for q in w if na_arena(*q)]
            if not w:
                continue
            xs, ys = zip(*w)
            axs[0].scatter(xs, ys, s=5, color=CORES[i], label=f"ToF {i + 1} ({len(w)})", zorder=4)
    axs[0].set_title("Leituras cruas (nuvem de pontos)")
    if any(pts):
        axs[0].legend(loc="upper right", fontsize=7)

    # grade de ocupação (desenhada no referencial do robô e girada para a arena)
    if grade is not None:
        n = grade.shape[0]
        meio = n * cel / 2
        if so_arena:   # fora do dohyo vira "desconhecido"
            for lin in range(n):
                for col in range(n):
                    x = (col - n // 2 + 0.5) * cel
                    y = (n - 1 - lin - n // 2 + 0.5) * cel
                    if not na_arena(*para_mundo(pose, x, y)):
                        grade[lin, col] = 7
        # 0 = livre (branco), 7 = desconhecido (cinza, igual ao fundo), 15 = ocupado (preto)
        cmap = LinearSegmentedColormap.from_list("ocup", [(0, "#ffffff"), (7 / 15, "#808080"), (1, "#000000")])
        tr = (plt.matplotlib.transforms.Affine2D().rotate_deg(pose[2]).translate(pose[0], pose[1])
              + axs[1].transData)
        axs[1].imshow(grade, cmap=cmap, vmin=0, vmax=15, extent=(-meio, meio, -meio, meio),
                      origin="upper", interpolation="nearest", zorder=3, transform=tr)
        axs[1].set_title(f"Mapa de ocupação (log-odds, {cel} mm/célula)")
    else:
        axs[1].set_title("Mapa de ocupação (esperando $MAPA)")

    # objetos estimados como círculos (verde)
    for k, (x, y, r) in enumerate(estimados or []):
        for ax in axs:
            ax.add_patch(plt.Circle((x, y), r, fill=False, color="lime", lw=2, zorder=7))
            ax.plot(x, y, "+", color="lime", ms=8, zorder=7)
        axs[0].annotate(f"{k + 1}", (x, y), color="lime", fontsize=9, xytext=(6, 6), textcoords="offset points")


def le_fonte(est, fonte, grava=None):
    if fonte == "-":
        for ln in sys.stdin:
            est.trata(ln)
    elif fonte.upper().startswith("COM") or fonte.startswith("/dev/"):
        import serial
        s = serial.Serial(fonte, 9600, timeout=0.2)
        print(f"conectado em {fonte}")
        arq = open(grava, "a", encoding="utf-8") if grava else None
        buf = b""
        while True:
            buf += s.read(256)
            while b"\n" in buf:
                ln, buf = buf.split(b"\n", 1)
                txt = ln.decode(errors="replace")
                if arq:
                    arq.write(txt.rstrip("\r") + "\n")
                    arq.flush()
                est.trata(txt)
    else:
        with open(fonte, encoding="utf-8", errors="replace") as f:
            for ln in f:
                est.trata(ln)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("fonte")
    ap.add_argument("--inicio", default="0,0,0")
    ap.add_argument("--salva")
    ap.add_argument("--sem-janela", action="store_true")
    ap.add_argument("--so-arena", action="store_true")
    ap.add_argument("--obj", action="append", default=[])
    ap.add_argument("--fov", type=float, default=25.0)
    ap.add_argument("--raio", type=float)
    ap.add_argument("--grava")
    a = ap.parse_args()

    est = Estado(tuple(float(v) for v in a.inicio.split(",")))
    for o in a.obj:
        est.objetos.append(tuple(float(v) for v in o.split(",")))
    ao_vivo = a.fonte.upper().startswith("COM") or a.fonte.startswith("/dev/")

    if not ao_vivo:
        le_fonte(est, a.fonte)
        estimados = estima_objetos(est, a.fov, a.raio, a.so_arena)
        fig, axs = plt.subplots(1, 2, figsize=(13, 6.5))
        desenha(est, axs, estimados, a.so_arena)
        print(f"\n{len(estimados)} objeto(s) estimado(s) como círculo:")
        for k, (x, y, r) in enumerate(estimados):
            print(f"  {k + 1}: centro ({x:5.0f}, {y:5.0f}) mm, raio {r:3.0f} mm")
        if est.objetos:
            imprime_comparacao(*compara(est.objetos, estimados))
        r = erro_objetos(est)
        if r:
            res, falsos, total = r
            print("\n(grade) objeto (x, y, raio)  células ocupadas   erro até a borda do objeto")
            for (cx, cy, rr, nc, e) in res:
                txt = f"{e:6.1f} mm" if e is not None else "NÃO DETECTADO"
                print(f"  ({cx:5.0f}, {cy:5.0f}, {rr:3.0f})        {nc:5d}            {txt}")
            print(f"células ocupadas longe de qualquer objeto (falsos): {falsos} de {total}")
        fig.tight_layout()
        if a.salva:
            fig.savefig(a.salva, dpi=130)
            print(f"[figura salva: {a.salva}]")
        if not a.sem_janela:
            plt.show()
        return

    threading.Thread(target=le_fonte, args=(est, a.fonte, a.grava), daemon=True).start()
    plt.ion()
    fig, axs = plt.subplots(1, 2, figsize=(13, 6.5))
    while plt.fignum_exists(fig.number):
        if est.mudou:
            est.mudou = False
            desenha(est, axs, estima_objetos(est, a.fov, a.raio, a.so_arena), a.so_arena)
            fig.tight_layout()
        plt.pause(0.3)


if __name__ == "__main__":
    main()
