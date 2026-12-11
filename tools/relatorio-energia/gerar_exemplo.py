#!/usr/bin/env python3
"""
Gera um .wpilog de EXEMPLO (dados inventados) no mesmo formato que o EnergyLogger
do robo grava. Serve para testar a pagina index.html sem precisar do robo.

Uso:  python3 gerar_exemplo.py exemplo.wpilog
      python3 gerar_exemplo.py --sessoes 8 --pasta exemplos   (varias partidas, para comparar)
      --akit: grava no formato do AdvantageKit (nomes em /RealOutputs/Energia/..., hora em
              /SystemStats/EpochTimeMicros e arquivos akit_AA-MM-DD_HH-MM-SS_qK.wpilog)

A "partida" simulada tem: 10 s desabilitado, 15 s de autonomo, 2 s desabilitado,
135 s de teleop e 5 s desabilitado. Ela inclui de proposito alguns problemas para
os alertas aparecerem: pivo travado, queda de tensao com brownout, par do elevador
desequilibrado, manipulador esquentando, tracao no limite de corrente e o motor 18
sem configuracao (limite 80 A, modo coast).

Com --sessoes N, gera N partidas (FRC_20261202_HHMMSS_qK.wpilog, 20 min entre elas)
com variacao natural e uma piora proposital: nas 3 ultimas o intake esquenta mais e
segura a peca o dobro do tempo; nas 4 ultimas a corrente para segurar do Elevador E
sobe 0,2 A por partida (piora lenta, para o aviso de tendencia). Tambem gera curta.wpilog (10 s habilitado) e lixo.wpilog
(arquivo invalido), que a comparacao deve ignorar.
So usa a biblioteca padrao do Python.
"""
import datetime
import json
import os
import math
import random
import struct
import sys


class WpilogWriter:
    def __init__(self, path):
        self.f = open(path, "wb")
        self.f.write(b"WPILOG" + struct.pack("<HI", 0x0100, 0))
        self.ids = {}
        self.tipos = {}
        self.ultimo = {}

    @staticmethod
    def _n(v, maxlen):
        for n in range(1, maxlen + 1):
            if v < (1 << (8 * n)):
                return n
        raise ValueError(v)

    def _registro(self, eid, ts, payload):
        il, pl, tl = self._n(eid, 4), self._n(len(payload), 4), self._n(ts, 8)
        h = (il - 1) | ((pl - 1) << 2) | ((tl - 1) << 4)
        self.f.write(bytes([h]) + eid.to_bytes(il, "little") + len(payload).to_bytes(pl, "little")
                     + ts.to_bytes(tl, "little") + payload)

    def entrada(self, nome, tipo, ts, meta=""):
        eid = len(self.ids) + 1
        self.ids[nome] = eid
        self.tipos[nome] = tipo
        nb, tb, mb = nome.encode(), tipo.encode(), meta.encode()
        p = (bytes([0]) + struct.pack("<I", eid) + struct.pack("<I", len(nb)) + nb
             + struct.pack("<I", len(tb)) + tb + struct.pack("<I", len(mb)) + mb)
        self._registro(0, ts, p)

    def update(self, nome, ts, v, sempre=False):
        if not sempre and self.ultimo.get(nome) == v:
            return
        self.ultimo[nome] = v
        tipo = self.tipos[nome]
        if tipo == "double":
            p = struct.pack("<d", v)
        elif tipo == "boolean":
            p = bytes([1 if v else 0])
        elif tipo in ("string", "json"):
            p = v.encode()
        elif tipo == "int64":
            p = struct.pack("<q", v)
        elif tipo == "double[]":
            p = struct.pack(f"<{len(v)}d", *v)
        else:
            raise ValueError(tipo)
        self._registro(self.ids[nome], ts, p)


def r(v, passo):
    return round(round(v / passo) * passo, 6)


def main(path, sessao=None, total=1, fases=None, inicio=None, akit=False):
    """sessao: indice 1..total (None = exemplo unico). inicio: datetime UTC da sessao.
    akit: formato do AdvantageKit (o robo grava assim desde que passou a usar o Logger)."""
    random.seed(9169 if sessao is None else 9169 + sessao)
    piora_intake = sessao is not None and sessao > total - 3
    # piora lenta (0,2 A por partida, abaixo do minimo de 1 A): testa o aviso de TENDENCIA
    piora_elev = 0.0 if sessao is None else max(0, sessao - (total - 4)) * 0.2
    w = WpilogWriter(path)
    motores = [
        dict(id=13, nome="Elevador E", mecanismo="Elevador", tipo="SparkMax", limite=40, tipoLimite="motor", limiteLido=40, idleLido="kBrake", par="elevador"),
        dict(id=14, nome="Elevador D", mecanismo="Elevador", tipo="SparkMax", limite=40, tipoLimite="motor", limiteLido=40, idleLido="kBrake", par="elevador"),
        dict(id=15, nome="Ângulo E", mecanismo="Ângulo", tipo="SparkMax", limite=40, tipoLimite="motor", limiteLido=40, idleLido="kBrake", par="angulo"),
        dict(id=16, nome="Ângulo D", mecanismo="Ângulo", tipo="SparkMax", limite=40, tipoLimite="motor", limiteLido=40, idleLido="kBrake", par="angulo"),
        dict(id=17, nome="Pivô A", mecanismo="Pivô", tipo="SparkMax", limite=40, tipoLimite="motor", limiteLido=40, idleLido="kBrake", par=None),
        dict(id=18, nome="Pivô B", mecanismo="Pivô", tipo="SparkMax", limite=40, tipoLimite="motor", limiteLido=80, idleLido="kCoast", par=None),
        dict(id=19, nome="Manipulador", mecanismo="Manipulador", tipo="SparkMax", limite=40, tipoLimite="motor", limiteLido=40, idleLido="kBrake", par=None),
    ]
    for i, m in enumerate(["FE", "FD", "TE", "TD"]):
        motores.append(dict(id=10 * (i + 1), nome=f"Tração {m}", mecanismo="Tração swerve", tipo="TalonFX", limite=70, tipoLimite="supply", limiteLido=None, idleLido=None, par=None))
        motores.append(dict(id=10 * (i + 1) + 1, nome=f"Direção {m}", mecanismo="Direção swerve", tipo="TalonFX", limite=60, tipoLimite="estator", limiteLido=None, idleLido=None, par=None))

    P = "/RealOutputs/Energia/" if akit else "Energia/"
    t0 = 500_000
    for nome, tipo in [("Bateria/Tensao", "double"), ("PDH/CorrenteTotal", "double"), ("PDH/Canais", "double[]"),
                       ("PDH/Temperatura", "double"), ("Brownout", "boolean"), ("Modo", "string"),
                       ("Comandos", "string"), ("Mapa", "string")]:
        w.entrada(P + nome, tipo, t0)
    for m in motores:
        for c in ["Corrente", "Tensao", "Saida", "Temperatura", "Velocidade"]:
            w.entrada(f"{P}Motor/{m['id']}/{c}", "double", t0)
        if m["tipo"] == "TalonFX":
            w.entrada(f"{P}Motor/{m['id']}/CorrenteEstator", "double", t0)
    w.update(P + "Mapa", t0, json.dumps({"pdhId": 1, "motores": motores}, ensure_ascii=False))
    if inicio is not None:  # a hora real chega quando a Driver Station conecta
        hora = "/SystemStats/EpochTimeMicros" if akit else "systemTime"   # AdvantageKit / DataLogManager
        w.entrada(hora, "int64", t0)
        w.update(hora, t0, int(inicio.timestamp() * 1e6))

    fases = fases or [(10, "Desabilitado"), (15, "Autônomo"), (2, "Desabilitado"), (135, "Teleop"), (5, "Desabilitado")]
    inicio_tele = 27.0
    temp = {m["id"]: 24.0 + random.random() * 2 for m in motores}
    descarga = 0.0
    dt = 0.02
    t = 0.0
    passo = 0
    cmd_atual = None
    for dur, modo in fases:
        fim = t + dur
        while t < fim - 1e-9:
            ts = t0 + int(t * 1e6)
            hab = modo != "Desabilitado"
            tt = t - inicio_tele  # tempo de teleop
            I = {}   # corrente do motor (A)
            S = {}   # saida aplicada
            V = {}   # velocidade RPM
            comandos = ""
            # --- swerve ---
            for i in range(4):
                d, s = 10 * (i + 1), 10 * (i + 1) + 1
                if hab:
                    acel = max(0.0, math.sin(t * 0.9 + i * 0.3)) ** 3
                    base = 8 + 45 * acel + random.gauss(0, 2)
                    if modo == "Teleop" and 101.5 < tt < 103.5:
                        base = 72 + random.gauss(0, 1.5)   # sprint: tracao no limite + queda de tensao
                    if modo == "Teleop" and 30 < tt < 31.5 and i == 0:
                        base = 69.5                         # FE no limite
                    I[d] = max(0.0, base)
                    S[d] = min(1.0, 0.15 + 0.8 * acel)
                    V[d] = 5800 * S[d]
                    I[s] = abs(6 * math.sin(t * 3 + i) + random.gauss(0, 1))
                    S[s] = 0.1 * math.sin(t * 3 + i)
                    V[s] = 400 * math.cos(t * 3 + i)
                else:
                    for k in (d, s):
                        I[k], S[k], V[k] = 0.0, 0.0, 0.0
            # --- elevador ---
            for k in (13, 14):
                I[k], S[k], V[k] = 0.0, 0.0, 0.0
            if hab:
                for k in (13, 14):
                    I[k], S[k] = 3.0 + random.gauss(0, 0.15), 0.05  # segurando contra a gravidade
                I[13] += piora_elev
                if modo == "Teleop" and (40 < tt < 43 or 98 < tt < 103):
                    comandos = "Elevator_CMD"
                    for k in (13, 14):
                        I[k], S[k], V[k] = 30 + random.gauss(0, 2), 0.8, 4200
                if modo == "Teleop" and 70 < tt < 72.5:
                    comandos = "Elevator_CMD"
                    I[13], S[13], V[13] = 35.0, 0.7, 2000
                    I[14], S[14], V[14] = 8.0, 0.7, 2000
            # --- angulo ---
            for k in (15, 16):
                I[k], S[k], V[k] = (4.0, 0.08, 0.0) if hab else (0.0, 0.0, 0.0)
            # --- pivo ---
            for k in (17, 18):
                I[k], S[k], V[k] = (2.0, 0.02, 0.0) if hab else (0.0, 0.0, 0.0)
            if modo == "Teleop" and 55 < tt < 61:
                comandos = "Pivo_CMD"
                I[17], S[17], V[17] = 39.5 + random.gauss(0, 0.3), 0.5, 0.0  # travado
                I[18], S[18], V[18] = 22.0, -0.3, 0.0
            # --- manipulador ---
            # ciclo de 20 s: coleta (2 s girando), segura a peca parado a 15% (6 s, ou 12 s
            # quando piora), solta. Segurar parado e o que mais esquenta o motor.
            I[19], S[19], V[19] = (0.0, 0.0, 0.0)
            segura = 12 if piora_intake else 6
            fase = tt % 20
            if modo == "Teleop" and fase < 2:
                comandos = comandos or "Intake_CMD"
                I[19], S[19], V[19] = 20 + random.gauss(0, 1.5), 0.5, 1500
            elif modo == "Teleop" and fase < 2 + segura:
                I[19], S[19], V[19] = 34 + random.gauss(0, 1), 0.15, 0.0
            if modo == "Autônomo":
                comandos = "Auto: testeA"

            # --- bateria / PDH ---
            supply = {}
            for m in motores:
                k = m["id"]
                supply[k] = I[k] if m["tipo"] == "TalonFX" else abs(S[k]) * I[k]
            total = sum(supply.values()) + (3.2 if True else 0)
            descarga += total * dt / 3600 * 0.012
            vbat = 12.9 - descarga - 0.017 * total + random.gauss(0, 0.02)
            if modo == "Teleop" and 101.8 < tt < 102.4:
                vbat = min(vbat, 6.7)
            brown = vbat < 6.8

            for m in motores:
                k = m["id"]
                temp[k] += (I[k] ** 2 * 0.00009 - (temp[k] - 25) * 0.004) * dt * 3
                if k == 19 and modo == "Teleop":
                    temp[k] += (0.9 if sessao is None else 0.25 + random.uniform(-0.03, 0.03)) * dt
                    if piora_intake:
                        temp[k] += 0.2 * dt  # piora proposital: ~+20 C a mais
                base = f"{P}Motor/{k}/"
                w.update(base + "Corrente", ts, r(supply[k] if m["tipo"] == "TalonFX" else I[k], 0.1))
                w.update(base + "Tensao", ts, r(vbat, 0.05))
                w.update(base + "Saida", ts, r(S[k], 0.01))
                w.update(base + "Temperatura", ts, r(temp[k], 1))
                w.update(base + "Velocidade", ts, r(V[k], 10))
                if m["tipo"] == "TalonFX":
                    w.update(base + "CorrenteEstator", ts, r(I[k] * 1.6, 0.1))
            w.update(P + "Bateria/Tensao", ts, r(vbat, 0.01))
            w.update(P + "PDH/CorrenteTotal", ts, r(total, 0.1))
            if passo % 10 == 0:
                w.update(P + "PDH/Canais", ts, [r(supply.get(c, 0.0), 0.1) for c in [10, 11, 20, 21, 30, 31, 40, 41, 13, 14, 15, 16, 17, 18, 19]] + [0.0] * 8 + [3.2])
                w.update(P + "PDH/Temperatura", ts, r(30 + descarga * 2, 1))
            w.update(P + "Brownout", ts, brown)
            w.update(P + "Modo", ts, modo)
            if comandos != cmd_atual:
                cmd_atual = comandos
                w.update(P + "Comandos", ts, comandos, sempre=True)
            t += dt
            passo += 1
    w.f.close()


def varias(n, pasta, akit=False):
    os.makedirs(pasta, exist_ok=True)
    base = datetime.datetime(2026, 12, 2, 9, 0, 0, tzinfo=datetime.timezone.utc)
    for k in range(1, n + 1):
        inicio = base + datetime.timedelta(minutes=20 * (k - 1))
        nome = f"akit_{inicio:%y-%m-%d_%H-%M-%S}_q{k}.wpilog" if akit else f"FRC_{inicio:%Y%m%d_%H%M%S}_q{k}.wpilog"
        main(os.path.join(pasta, nome), sessao=k, total=n, inicio=inicio, akit=akit)
    main(os.path.join(pasta, "curta.wpilog"), sessao=0, total=n,
         fases=[(3, "Desabilitado"), (10, "Teleop"), (2, "Desabilitado")])
    with open(os.path.join(pasta, "lixo.wpilog"), "wb") as f:
        f.write(bytes(random.Random(1).getrandbits(8) for _ in range(2000)))


if __name__ == "__main__":
    args = sys.argv[1:]
    akit = "--akit" in args
    if akit:
        args.remove("--akit")
    if "--sessoes" in args:
        n = int(args[args.index("--sessoes") + 1])
        pasta = args[args.index("--pasta") + 1] if "--pasta" in args else "exemplos"
        varias(n, pasta, akit=akit)
    else:
        main(args[0] if args else "exemplo.wpilog", akit=akit)
