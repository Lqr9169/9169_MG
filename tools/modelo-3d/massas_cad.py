"""
Massas e centros de massa do que o inclinador gira, tirados do CAD (Onshape).

Separa o elevador ("Elevador de corrente", dentro do Assembly 1 de "Montagem do Tetris") em:
  torre  fica presa no inclinador, não sobe
  carro  sobe pela torre
  garra  pivô diferencial, no topo do carro
com as mesmas regras de separar_modelo.py, e mede tudo em relação ao eixo do inclinador
(o eixo sextavado de 25" do INCLINER COMPLETO), com a torre em pé como no CAD.

No fim imprime as linhas para colar em
src/main/java/frc/robot/subsystems/Incliner/InclinerConstants.java.

Como a massa é calculada: o BOM do Onshape tem a massa de cada peça (inclusive as de biblioteca,
como motores e rolamentos, que guardam a massa como propriedade), e o Part Studio de cada peça
diz onde fica o centro dela. Peças sem massa no CAD contam como zero: o total sai um pouco
abaixo da balança (o Onshape somou 12,5 kg no elevador; este script ~11,3 kg).

Uso:
  python3 massas_cad.py
Fora do ambiente da equipe, crie uma chave em https://dev-portal.onshape.com/keys e rode com
  ONSHAPE_ACCESS_KEY=... ONSHAPE_SECRET_KEY=... python3 massas_cad.py
"""
import base64, collections, json, math, os, sys, time, urllib.error, urllib.parse, urllib.request

API = "https://cad.onshape.com/api/v10"
# "Montagem do Tetris" → Assembly 1
TETRIS = dict(d="233f7f83bb02de9e617cf6ae", w="259a8015777f2999c8840c78", e="adf2ef8f025fe281ce2205f3")
# "Elevador de corrente" (a montagem que o Assembly 1 usa)
ELEVADOR = dict(d="19a5cbfe10321fcc42a22038", w="f4b877cf88be014b1b585a53", e="c9183952ceeff80489d495e5")


def get(caminho, **q):
    url = API + caminho + ("?" + urllib.parse.urlencode(q, doseq=True) if q else "")
    req = urllib.request.Request(url, headers={"Accept": "application/json"})
    chave, segredo = os.environ.get("ONSHAPE_ACCESS_KEY"), os.environ.get("ONSHAPE_SECRET_KEY")
    if chave and segredo:
        req.add_header("Authorization", "Basic " + base64.b64encode(f"{chave}:{segredo}".encode()).decode())
    for tentativa in range(6):
        try:
            with urllib.request.urlopen(req, timeout=120) as r:
                return json.load(r)
        except urllib.error.HTTPError as e:
            if e.code == 429:            # muitas chamadas: espera e tenta de novo
                time.sleep(2 ** tentativa)
                continue
            if e.code in (400, 403, 404):   # peça de biblioteca sem acesso ou sem Part Studio: segue sem ela
                print(f"  aviso: {e.code} em {caminho}", file=sys.stderr)
                return None
            raise
    raise RuntimeError("Onshape não respondeu: " + url)


# ---------- matrizes 4x4 sem numpy ----------
def mat(t): return [t[0:4], t[4:8], t[8:12], t[12:16]]
def mul(a, b): return [[sum(a[i][k] * b[k][j] for k in range(4)) for j in range(4)] for i in range(4)]
def aplica(m, p): return [sum(m[i][k] * (list(p) + [1.0])[k] for k in range(4)) for i in range(3)]


def massa_kg(texto):
    if not isinstance(texto, str): return 0.0
    v, _, un = texto.partition(" ")
    try: v = float(v)
    except ValueError: return 0.0
    return {"g": v / 1000, "kg": v, "lb": v * 0.45359237}.get(un.strip(), 0.0)


def centroides(linhas):
    """Centro de cada peça no próprio Part Studio, agrupando as chamadas por Part Studio."""
    estudios = collections.defaultdict(set)
    for _, _, src, _ in linhas:
        cfg = (src.get("distinctConfigurations") or [""])[0]
        estudios[(src["documentId"], (src.get("wvmType") or "v")[0], src["wvmId"], src["elementId"], cfg)].add(src["partId"])
    cent = {}
    for (d, t, wvm, e, cfg), pecas in estudios.items():
        q = {"partId": sorted(pecas), "massAsGroup": "false"}
        if cfg: q["configuration"] = cfg
        r = get(f"/partstudios/d/{d}/{t}/{wvm}/e/{e}/massproperties", **q) or {}
        for pid, b in r.get("bodies", {}).items():
            if b.get("centroid"): cent[(d, e, pid)] = b["centroid"][:3]
        time.sleep(0.1)
    return cent


# mesmas regras de separar_modelo.py (aqui por nome e altura média das peças do nó)
def eh_da_garra(n, z):
    if any(k in n for k in ['suporte de inclinação', 'guarra com diferencial', 'Engrenagem cônica21', 'Solid1 <2>', 'base policarbonato']): return True
    if any(k in n for k in ['fixador eixo superior', 'Chain', 'Tube']): return False
    return z > 0.85


def eh_do_carro(n, z):
    if any(k in n for k in ['Tube 2"x1"x6"', 'suporte spark max', 'SPARK MAX', 'tensionador', 'batente tpu', 'base batente pla',
                            'batente fim de curso', 'coroa fixa carro móvel', 'Churro (0.556"']): return True
    if n.startswith('Elevator Corner Bracket'): return z > 0.25
    if n.startswith('am-4875') or n.startswith('Part 9'): return z < 0.5
    return False


def main():
    t, el = TETRIS, ELEVADOR
    print("lendo o CAD...", file=sys.stderr)
    a1 = get(f"/assemblies/d/{t['d']}/w/{t['w']}/e/{t['e']}", includeNonSolids="true")
    r1 = a1["rootAssembly"]
    T1 = {tuple(o["path"]): mat(o["transform"]) for o in r1["occurrences"]}
    inst_elev = next(i for i in r1["instances"] if i["name"].startswith("elevador"))
    Te = T1[(inst_elev["id"],)]

    # eixo do inclinador: centro do eixo sextavado de 25" do INCLINER COMPLETO
    inc = next(i for i in r1["instances"] if i["name"].startswith("INCLINER COMPLETO"))
    sub_inc = next(s for s in a1["subAssemblies"] if s["elementId"] == inc["elementId"])
    eixo = next(i for i in sub_inc["instances"] if i["name"].startswith('1/2" Hex (25.153"'))
    ver = ("v", eixo["documentVersion"]) if eixo.get("documentVersion") else ("m", eixo["documentMicroversion"])
    q = {"partId": eixo["partId"]}
    if eixo.get("configuration"): q["configuration"] = eixo["configuration"]
    r = get(f"/partstudios/d/{eixo['documentId']}/{ver[0]}/{ver[1]}/e/{eixo['elementId']}/massproperties", **q)
    centro_eixo = next(iter(r["bodies"].values()))["centroid"][:3]
    pivo = aplica(T1[(inc["id"], eixo["id"])], centro_eixo)

    ed = get(f"/assemblies/d/{el['d']}/w/{el['w']}/e/{el['e']}", includeNonSolids="true")
    ra = ed["rootAssembly"]
    T = {tuple(o["path"]): mat(o["transform"]) for o in ra["occurrences"]}
    nomes = {i["id"]: i["name"] for i in ra["instances"]}
    for s in ed["subAssemblies"]:
        for i in s["instances"]: nomes[i["id"]] = i["name"]

    bom = get(f"/assemblies/d/{el['d']}/w/{el['w']}/e/{el['e']}/bom", indented="false", generateIfAbsent="true")
    H = {h["id"]: h["name"] for h in bom["headers"]}
    linhas = []
    for row in bom["rows"]:
        v = {H.get(k, k): x for k, x in row["headerIdToValue"].items()}
        linhas.append((v.get("Name"), massa_kg(v.get("Mass")), row["itemSource"], row.get("relatedOccurrences", [])))
    cent = centroides(linhas)

    oc = []
    for nome, kg, src, occs in linhas:
        c = cent.get((src["documentId"], src["elementId"], src["partId"]), [0.0, 0.0, 0.0])
        for o in occs:
            p = tuple(o.split("."))
            pos = aplica(mul(Te, T[p]), c) if p in T else None
            oc.append(dict(nome=nome, kg=kg, path=p, pos=pos))
    # cópias de padrão sem posição própria: média das iguais
    for x in oc:
        if x["pos"] is None:
            irmas = [y["pos"] for y in oc if y["pos"] and y["nome"] == x["nome"] and y["path"][0] == x["path"][0]] \
                 or [y["pos"] for y in oc if y["pos"] and y["nome"] == x["nome"]]
            if irmas: x["pos"] = [sum(c) / len(irmas) for c in zip(*irmas)]

    zs = collections.defaultdict(list)
    for x in oc:
        if not x["pos"]: continue
        zs[x["path"][:1]].append(x["pos"][2])
        if nomes.get(x["path"][0], "").startswith("differential drive") and len(x["path"]) > 1:
            zs[x["path"][:2]].append(x["pos"][2])
    media = lambda k: sum(zs[k]) / len(zs[k])

    grupos = {g: [] for g in ("torre", "carro", "garra")}
    sem_posicao = 0.0
    for x in oc:
        if not x["pos"]: sem_posicao += x["kg"]; continue
        n0 = nomes.get(x["path"][0], "?")
        if n0.startswith("differential drive") and len(x["path"]) > 1:
            g = "garra" if eh_da_garra(nomes.get(x["path"][1], "?"), media(x["path"][:2])) else "carro"
        else:
            g = "carro" if eh_do_carro(n0, media(x["path"][:1])) else "torre"
        grupos[g].append(x)

    print(f"eixo do inclinador (Assembly 1, m): {[round(v, 4) for v in pivo]}")
    print(f"massa sem posição (ficou de fora): {sem_posicao:.3f} kg")
    res = {}
    for g, xs in grupos.items():
        m = sum(x["kg"] for x in xs)
        cx = sum(x["kg"] * (x["pos"][0] - pivo[0]) for x in xs) / m
        cz = sum(x["kg"] * (x["pos"][2] - pivo[2]) for x in xs) / m
        I = sum(x["kg"] * ((x["pos"][0] - pivo[0]) ** 2 + (x["pos"][2] - pivo[2]) ** 2) for x in xs)
        res[g] = (m, cx, cz, I)
        print(f"{g:6s} {m:6.3f} kg   CG: x={cx:+.3f} z={cz:+.3f} m   I no eixo ~{I:.3f} kg.m2")
    m = sum(v[0] for v in res.values())
    cx = sum(v[0] * v[1] for v in res.values()) / m
    cz = sum(v[0] * v[2] for v in res.values()) / m
    print(f"TOTAL  {m:6.3f} kg   CG: x={cx:+.3f} z={cz:+.3f} m")
    # onde a gravidade troca de lado com o carro embaixo (torre inclinada phi para a frente)
    print(f"equilíbrio: {math.degrees(math.atan2(-cx, cz)):.1f}° para a frente da vertical")

    (mt, xt, zt, It), (mc, xc, zc, Ic), (mg, xg, zg, Ig) = res["torre"], res["carro"], res["garra"]
    mm = mc + mg
    print("\n// ---- cole em InclinerConstants.java ----")
    print(f"public static final double TORRE_MASSA_KG = {mt:.3f};")
    print(f"public static final double TORRE_CG_X_M = {xt:.3f};")
    print(f"public static final double TORRE_CG_Z_M = {zt:.3f};")
    print(f"public static final double TORRE_INERCIA = {It:.3f};")
    print(f"public static final double MOVEL_MASSA_KG = {mc:.3f} + {mg:.3f};")
    print(f"public static final double MOVEL_CG_X_M = {(mc * xc + mg * xg) / mm:.3f};")
    print(f"public static final double MOVEL_CG_Z_M = {(mc * zc + mg * zg) / mm:.4f};")
    print(f"public static final double MOVEL_INERCIA = {Ic:.3f} + {Ig:.3f};")


if __name__ == "__main__":
    main()
