# Modelo 3D do robô para o AdvantageScope

Gera `advantagescope/Robot_9169/` (os 4 `.glb` e o `config.json`) a partir da Assembly 1 do
documento "Montagem do Tetris" no Onshape. Só precisa rodar de novo quando o CAD mudar.

## 1. Exportar a montagem do Onshape (glTF)

Precisa de uma chave da API do Onshape (dev-portal.onshape.com → API keys, só leitura).
**Não coloque a chave em arquivo do repositório**: use variáveis de ambiente no terminal.

```bash
export ONSHAPE_ACCESS=...   # access key
export ONSHAPE_SECRET=...   # secret key
```

```bash
curl -u "$ONSHAPE_ACCESS:$ONSHAPE_SECRET" -H "Accept: model/gltf-binary" -o assembly1.glb "https://cad.onshape.com/api/v10/assemblies/d/233f7f83bb02de9e617cf6ae/w/259a8015777f2999c8840c78/e/adf2ef8f025fe281ce2205f3/gltf?outputSeparateFaceNodes=false"
```

(Ou no Onshape: botão direito na aba **Assembly 1 → Export… → GLTF/GLB**.)

## 2. Separar as partes

Precisa de Python 3 com `numpy` (`pip install numpy`).

```bash
python3 separar_modelo.py assembly1.glb ../../advantagescope/Robot_9169
```

O script:
- separa chassi, torre do elevador, carro e garra (regras em `eh_do_carro` / `eh_da_garra`);
- tira parafusos, porcas e arruelas e simplifica a malha (vértices a menos de 4 mm viram um só),
  para os arquivos ficarem pequenos;
- passa tudo para o referencial do robô (X frente, Y esquerda, Z cima, origem no centro, no chão);
- escreve o `config.json` e imprime os eixos medidos.

## 3. Atualizar o código

Copie `PIVO_INCLINADOR` e `PIVO_GARRA` impressos pelo script para `frc.robot.ModeloRobo`.
O teste `ModeloRoboTest.configDoAdvantageScopeUsaOsMesmosEixos` falha se o `config.json` e o
`ModeloRobo` ficarem diferentes.

```bash
bash ./gradlew test
```

## 4. Massas do inclinador (feedforward e simulação)

`massas_cad.py` lê o CAD direto do Onshape e calcula massa, centro de massa e inércia da torre,
do carro e da garra em relação ao eixo do inclinador. O feedforward de gravidade do
`Incliner_Sub` e a simulação usam esses números.

```bash
python3 tools/modelo-3d/massas_cad.py
```

Copie as linhas impressas no fim para `InclinerConstants.java`. Fora do ambiente da equipe,
precisa de uma chave da API do Onshape (`ONSHAPE_ACCESS_KEY` e `ONSHAPE_SECRET_KEY`).
Peças sem massa no CAD contam como zero, então o total sai um pouco abaixo do real.
