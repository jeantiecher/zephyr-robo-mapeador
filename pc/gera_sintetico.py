"""
gera_sintetico.py - simula uma volta de 360° do robô na arena e gera as linhas
que ele mandaria pelo Bluetooth ($CFG, $M, $FIM), para testar o mapa.c sem robô.

O resultado é conhecido (objetos em posições escolhidas), então dá para conferir
se o mapa sai certo e medir o erro.

Modelo:
  - arena de sumô: disco de 770 mm, SEM parede (os ToF só veem os objetos);
  - objetos = cilindros (latas, por exemplo): x, y, raio em mm (origem = centro da arena);
  - VL53L0X: cone de 25°, devolve o alvo mais perto dentro do cone, alcance de 1200 mm,
    ruído ~3 % + 3 mm, e às vezes falha (devolve 0 = nada);
  - giro: 45 °/s (MAPA_VEL_DPS), uma linha $M a cada 40 ms (ToF a 25 Hz no modo PRECISO);
  - opcional: deriva da IMU e "passeio" do centro do robô durante o giro.

Uso:
  python gera_sintetico.py > leituras.txt
  python gera_sintetico.py --robo 0,0,0 --obj 250,0,33 --obj -150,200,33 --obj 0,-300,50
  python gera_sintetico.py --robo -250,0,0 --deriva 0.2 --passeio 10
"""
import argparse
import math
import random

TOF = [  # ângulo (°), x (mm), y (mm) - igual ao config_robo.h
    (0, 45, 20),
    (0, 45, -20),
    (90, 0, 45),
    (-90, 0, -45),
]
FOV = 25.0        # cone do VL53L0X (°)
ALCANCE = 1200    # mm
RAIO_ARENA = 385


def raio_cilindro(px, py, ux, uy, cx, cy, r):
    """distância do ponto P, na direção u, até o cilindro (ou None)"""
    fx, fy = px - cx, py - cy
    b = fx * ux + fy * uy
    c = fx * fx + fy * fy - r * r
    disc = b * b - c
    if disc < 0:
        return None
    t = -b - math.sqrt(disc)
    if t < 0:
        t = -b + math.sqrt(disc)
    return t if t > 0 else None


def mede(px, py, ang, objetos, rng):
    melhor = None
    passos = 11
    for k in range(passos):
        a = math.radians(ang - FOV / 2 + FOV * k / (passos - 1))
        ux, uy = math.cos(a), math.sin(a)
        for (cx, cy, r) in objetos:
            t = raio_cilindro(px, py, ux, uy, cx, cy, r)
            if t is not None and (melhor is None or t < melhor):
                melhor = t
    if melhor is None or melhor > ALCANCE:
        return 0
    if rng.random() < 0.03:          # falha de leitura
        return 0
    d = melhor + rng.gauss(0, 0.03 * melhor + 3)
    return max(1, int(round(d)))


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--robo", default="0,0,0", help="x,y (mm) e ângulo (°) do robô no início")
    ap.add_argument("--obj", action="append", help="x,y,raio (mm) de um objeto; pode repetir")
    ap.add_argument("--vel", type=float, default=45.0, help="velocidade do giro (°/s)")
    ap.add_argument("--deriva", type=float, default=0.0, help="deriva da IMU (°/s)")
    ap.add_argument("--passeio", type=float, default=0.0, help="quanto o centro do robô passeia (mm, desvio)")
    ap.add_argument("--semente", type=int, default=1)
    a = ap.parse_args()

    rng = random.Random(a.semente)
    rx, ry, rth = (float(v) for v in a.robo.split(","))
    objetos = [tuple(float(v) for v in o.split(",")) for o in (a.obj or [])]
    if not objetos:   # cenário padrão: 2 latas e um pote maior
        objetos = [(250, 0, 33), (-150, 200, 33), (0, -300, 50)]

    print(f"#POSE;{rx:.0f};{ry:.0f};{rth:.0f}")
    for (cx, cy, r) in objetos:
        print(f"#OBJ;{cx:.0f};{cy:.0f};{r:.0f}")
    angs = [t[0] for t in TOF]
    pos = [v for t in TOF for v in t[1:]]
    print("$CFG;" + ";".join(str(v) for v in angs + pos))

    dt = 0.040
    yaw = 0.0          # o que a IMU acha
    real = 0.0         # quanto girou de verdade
    t = 0.0
    while yaw < 360.0:
        real += a.vel * dt
        t += dt
        yaw = real + a.deriva * t
        cx = rx + rng.gauss(0, a.passeio) if a.passeio else rx
        cy = ry + rng.gauss(0, a.passeio) if a.passeio else ry
        th = math.radians(rth + real)
        ds = []
        for (ang, sx, sy) in TOF:
            px = cx + sx * math.cos(th) - sy * math.sin(th)
            py = cy + sx * math.sin(th) + sy * math.cos(th)
            ds.append(mede(px, py, rth + real + ang, objetos, rng))
        print(f"$M;{int(round(yaw * 10))};{ds[0]};{ds[1]};{ds[2]};{ds[3]}")
    print("$FIM")


if __name__ == "__main__":
    main()
