"""
Separa o glTF exportado do Onshape (Assembly 1 de "Montagem do Tetris") nas peças
que o AdvantageScope precisa:

  model.glb    chassi + suportes do inclinador (não se mexem)
  model_0.glb  braço: torre do elevador, gira no eixo do inclinador
  model_1.glb  carro do elevador: corre ao longo da torre
  model_2.glb  garra: gira/inclina no topo do carro (pivô diferencial)

Tudo é convertido para o referencial do robô do WPILib (X para frente, Y para a
esquerda, Z para cima, origem no centro do chassi, no chão) e impresso no fim os
pontos de articulação medidos no CAD, que vão para ModeloRobo.java e config.json.

Uso:  python3 separar_modelo.py assembly1.glb pasta_de_saida
"""
import json, math, os, sys
import numpy as np
from glbtool import Glb

CELULA_M = 0.004   # simplificação: junta vértices a menos de 4 mm (arquivos ~10x menores)
FERRAGENS = ['Locknut', 'Socket', 'Low M', 'Washer', 'BHCS', 'SHCS', 'Button', 'Origin Cube']

def nome(g, i): return g.j['nodes'][i].get('name', '')
def filhos(g, i): return g.j['nodes'][i].get('children', [])
def acha(g, pai, prefixo):
    r = [i for i in filhos(g, pai) if nome(g, i).startswith(prefixo)]
    assert len(r) == 1, (prefixo, r); return r[0]
def centro(g, i):
    lo, hi = g.bbox(i); return (lo + hi) / 2
def ferragem(g, i): return any(f in nome(g, i) for f in FERRAGENS)

def eh_da_garra(g, i):
    n = nome(g, i)
    if any(k in n for k in ['suporte de inclinação', 'guarra com diferencial', 'Engrenagem cônica21',
                            'Solid1 <2>', 'base policarbonato']):
        return True
    if any(k in n for k in ['fixador eixo superior', 'Chain', 'Tube']):
        return False
    return centro(g, i)[2] > 0.85

def eh_do_carro(g, i):
    n = nome(g, i); z = centro(g, i)[2]
    if any(k in n for k in ['Tube 2"x1"x6"', 'suporte spark max', 'SPARK MAX', 'tensionador',
                            'batente tpu', 'base batente pla', 'batente fim de curso',
                            'coroa fixa carro móvel', 'Churro (0.556"']):
        return True
    if n.startswith('Elevator Corner Bracket'): return z > 0.25
    if n.startswith('am-4875') or n.startswith('Part 9'): return z < 0.5
    return False

def main(entrada, saida):
    g = Glb(entrada)
    raiz = g.j['scenes'][0]['nodes'][0]
    elevador = acha(g, raiz, 'elevador')
    garra_cj = acha(g, elevador, 'differential drive')
    inclinador = acha(g, raiz, 'INCLINER COMPLETO')
    eixo = acha(g, inclinador, '1/2" Hex (25.153"')
    eixo_garra = acha(g, garra_cj, '1/2" Churro (7.282"')
    giro_garra = acha(g, garra_cj, 'Engrenagem cônica21')

    base, braco, carro, garra = [], [], [], []
    for i in filhos(g, raiz):
        if i != elevador and not ferragem(g, i): base.append(i)
    for i in filhos(g, elevador):
        if i == garra_cj or ferragem(g, i): continue
        (carro if eh_do_carro(g, i) else braco).append(i)
    for i in filhos(g, garra_cj):
        if ferragem(g, i): continue
        (garra if eh_da_garra(g, i) else carro).append(i)

    # CAD -> robô: centro do chassi na origem, chão em z=0, frente = +X do CAD (lado da bateria;
    # conferido pela equipe no AdvantageScope)
    pontos = np.vstack([g.points(i, 7) for i in base])
    cx, cy = (pontos[:, 0].min() + pontos[:, 0].max()) / 2, (pontos[:, 1].min() + pontos[:, 1].max()) / 2
    chao = pontos[:, 2].min()
    X = np.array([[1, 0, 0, -cx], [0, 1, 0, -cy], [0, 0, 1, -chao], [0, 0, 0, 1]], float)
    def robo(p): return (X @ np.append(p, 1))[:3]

    os.makedirs(saida, exist_ok=True)
    for arq, grupo in [('model.glb', base), ('model_0.glb', braco), ('model_1.glb', carro), ('model_2.glb', garra)]:
        g.write(os.path.join(saida, arq), [(i, X) for i in grupo], celula=CELULA_M)
        print(f'{arq}: {len(grupo)} peças, {os.path.getsize(os.path.join(saida, arq)) / 1e6:.1f} MB')

    pivo = np.round(robo(centro(g, eixo)), 4); pivo[1] = 0.0
    c = centro(g, eixo_garra); c[1] = centro(g, giro_garra)[1]
    garra_p = np.round(robo(c), 4); garra_p[1] = 0.0
    d = garra_p - pivo

    # componentes: cada peça é levada até a origem pelo seu eixo (o robô publica a pose do eixo)
    def zerado(p): return [float(-v) + 0.0 for v in p]
    config = {
        'name': '9169 Tetris', 'isFTC': False, 'rotations': [], 'position': [0, 0, 0], 'cameras': [],
        'components': [{'zeroedRotations': [], 'zeroedPosition': zerado(p)} for p in (pivo, pivo, garra_p)],
    }
    with open(os.path.join(saida, 'config.json'), 'w') as f:
        json.dump(config, f, indent=2); f.write('\n')

    print('Copie para frc.robot.ModeloRobo:')
    print(json.dumps({
        'PIVO_INCLINADOR': pivo.tolist(),
        'PIVO_GARRA': garra_p.tolist(),
        'distancia_pivo_garra_m': round(math.hypot(d[0], d[2]), 5),
        'angulo_braco_no_cad_graus': round(math.degrees(math.atan2(d[2], d[0])), 2),
        'tamanho_robo_m': [round(np.ptp(pontos[:, 0]), 3), round(np.ptp(pontos[:, 1]), 3)],
    }, indent=2))

if __name__ == '__main__':
    main(sys.argv[1], sys.argv[2])
