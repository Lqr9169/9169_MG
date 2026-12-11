# Simulação do robô

Serve para **testar a lógica** (botões, sequências, autos) e **ajustar PID** sem o robô.
O swerve já vem simulado pela CTRE. Elevador, inclinador, pivô e intake são simulados com a
física do WPILib e os dados do CAD (pacote `frc.robot.simulation`). Nada disso roda no robô real.

## Rodar

1. No WPILib VS Code: **Ctrl+Shift+P → "WPILib: Simulate Robot Code"** → marque **Sim GUI** → OK.
2. Na janela do Sim GUI:
   - em **Joysticks**, arraste o seu controle Xbox (ou "Keyboard 0") para o **Joystick[0]**;
   - em **Robot State**, escolha **Teleoperated**.
3. Os botões funcionam como no robô (A, X, Y, B, Start, Back, com e sem o bumper esquerdo).

## Ver no AdvantageScope

**File → Connect to Simulator**, depois monte as abas (botão **+**):

| Aba | O que arrastar | O que mostra |
|---|---|---|
| **Mechanism** | `SmartDashboard/Mecanismos` | vista de lado: elevador subindo, braço do inclinador girando, garra |
| **3D Field** | `DriveState/Pose` (robô) e `Robot/Componentes` (partes móveis) | o robô do CAD no campo, com torre, carro e garra se mexendo (ver "Modelo 3D" abaixo) |
| **Line Graph** | `SmartDashboard/Robot/Elevator/Position`, `SmartDashboard/Robot/Incliner/Angle`, `SmartDashboard/Robot/In_Out/Corrente`, `Sim/Bateria` | posição × tempo, para ver se o PID chega no alvo, passa do ponto ou oscila |
| **Swerve** | `DriveState/ModuleStates` e `DriveState/ModuleTargets` | as rodas |

## Modelo 3D do robô

O modelo do CAD (Onshape) está em `advantagescope/Robot_9169/`, separado em 4 partes:

| Arquivo | Parte | Como se mexe |
|---|---|---|
| `model.glb` | chassi, swerve, bateria, suportes do inclinador | anda com o robô |
| `model_0.glb` | torre do elevador | gira no eixo do inclinador |
| `model_1.glb` | carro do elevador | corre ao longo da torre |
| `model_2.glb` | garra | inclina e gira no topo do carro |

**Instalar (uma vez por computador):**
1. AdvantageScope → **App → Use Custom Assets Folder** → escolha a pasta `advantagescope` deste
   repositório (a pasta *de cima*, não a `Robot_9169`). Assim o modelo fica junto com o código.
   - Alternativa: **App → Show Assets Folder** e copie a pasta `Robot_9169` para lá.
2. Reinicie o AdvantageScope.

**Usar:**
1. Abra uma aba **3D Field**.
2. Arraste `DriveState/Pose` para **Poses** e troque o tipo do robô para **9169 Tetris**.
3. Arraste `Robot/Componentes` para cima do robô (**Component**).

Funciona igual **na simulação, conectado ao robô e no `.wpilog` depois da partida**: o
`ComponentesLogger` lê os sensores (encoder do elevador, encoder do inclinador, pivô) e publica
`Robot/Componentes` nos dois lugares. A conta está em `frc.robot.ModeloRobo`.

**Conferir no robô:** com o robô parado, compare o modelo com o real. Se a garra girar ou inclinar
para o lado errado, troque o sinal de `SINAL_ROTACAO_GARRA` / `SINAL_INCLINACAO_GARRA` em
`ModeloRobo`. Se o CAD mudar, gere tudo de novo com `tools/modelo-3d` (ver o README de lá).

## Elevador: inclinação da torre e caracterização

**O que mudou na simulação:** a torre pode estar em pé ou deitada. O peso do carro agora conta
como **peso × cos(inclinação)**: em pé (0°) ele puxa tudo; deitada (90°) não puxa o carro ao
longo do trilho. O controle do robô usa a mesma conta, então o elevador não tenta subir sozinho
com a torre deitada.

**Medir kS e kG no robô (torre em pé):**

1. Deixe a torre **em pé** e o robô **habilitado**.
2. No Elastic, aperte o botão **Elevator/Caracterizar**.
3. Espere. O `Estado` passa por:
   - **Posicionando**: o carro sobe até −5 rotações e espera parar (precisa de espaço para
     descer depois; apoiado no fundo a medida não funciona);
   - **Subindo**: a tensão sobe devagar até o carro subir de verdade;
   - **Descendo**: a tensão diminui até ele descer de verdade;

   e o comando **para sozinho**. Um passo isolado do encoder ou a folga da corrente não contam
   como "andou". Ao terminar (ou ao ser abortado ou interrompido) o carro **fica onde está**:
   ele não volta a nenhum objetivo antigo.
4. Leia em **Elevator/Caracterizacao**:
   - `Estado`: deve dizer **Concluído**;
   - `KS` e `KG`: o atrito e o peso medidos, em volts (começam cada rodada como NaN, então um
     Recusado ou Abortado nunca mostra números de rodadas antigas);
   - `SubirV` e `DescerV`: as tensões em que o carro começou a subir e a descer.
5. Coloque os valores em `ElevatorConstants.KS` e `ElevatorConstants.KG` e teste o elevador.

Se o `Estado` disser:
- **Recusado: torre inclinada**: a torre passou de 10° (para qualquer lado). Ponha-a em pé e tente de novo.
- **Abortado: limite de tensão ou de curso**: passou de 6 V ou chegou perto do topo (−20
  rotações). Veja se o carro não está preso antes de tentar de novo.
- **Abortado: não chegou na posição inicial**: em 5 s o carro não chegou (e parou) em −5
  rotações. Veja se o elevador está ligado e livre.

O log de `Elevator/` (no AdvantageScope) mostra a tensão de cada parte: PID, atrito, peso e
velocidade.

## Pivô e intake

**Pivô (garra com dois motores):** inclinação = (B − A) / 2 e rotação = (A + B) / 2. Limites:
**−52..25°** na inclinação e **−10..190°** na rotação (o curso real **não foi medido**: confira no robô).
A garra tem de estar na **posição 0 quando o robô é ligado**. Se a leitura derivar (ou se ligou com a
garra fora do 0), ponha a garra no 0 e aperte **Pivo/ZerarAqui** no dashboard **com o robô
desabilitado**. Habilitado, o botão não faz nada (só mostra um aviso no Driver Station): zerar com o
controle rodando daria um tranco nos motores.

O SparkMax de cada motor do pivô tem limite de corrente de **30 A** (`PivotConstants.LIMITE_CORRENTE`),
menor que os 40 A dos outros NEO: se a garra bater no chassi ou o curso real acabar antes dos limites do
código, o motor esquenta menos. Na simulação, com 30 A, a garra segura uma carga de até ~3,25 V
no motor (3,5 V já não segura). Esse máximo quase não depende da redução: parado, cada 1 V de carga
pede ~9 A no NEO. Mas, com a redução nova (~13,8:1), os mesmos volts no motor são ~3,6× mais torque
na garra do que eram com a antiga. Só suba esse limite depois de ver no robô se ela segura a peça.

**Redução do pivô (`PivotGearBoxA/B`):** em 11/12 cada motor ganhou um estágio a mais: agora é
MAXPlanetary 5:1 + 4:1 (o cartucho "4:1" é **3,61:1** de verdade; planetário, não inverte o sentido).
Os valores no código são uma **ESTIMATIVA**: a medida antiga × 3,61 (A = 3,8095 × 3,61 ≈ **13,75**,
B = 3,8333 × 3,61 ≈ **13,84**). Com isso a garra fica ~3,6× mais lenta e mais forte; a velocidade
livre dela cai para ~2470 °/s (os perfis usam 90 °/s na inclinação e 180 °/s na rotação, bem abaixo).
O `KV_*` sai da redução sozinho. **Meça de novo** assim, com o robô desabilitado:

1. Ponha a garra na posição 0 e, no **REV Hardware Client**, zere a posição do encoder dos SparkMax
   **17 (A)** e **18 (B)**.
2. Incline a garra **90° à mão**. O A deve ir para ≈ −x rotações e o B para ≈ +x (sinais opostos).
   Volte ao 0 e **gire** a garra 90°: os dois devem andar com o **mesmo sinal**. (Se o curso da
   inclinação não chegar a 90°, use a rotação de 90°.)
3. Redução = rotações lidas / 0,25 (90° = 0,25 volta da saída). Faça para o A e para o B e troque
   `PivotGearBoxA` e `PivotGearBoxB` em `PivotConstants`, marcando a origem como EQUIPE.
4. Rode `bash ./gradlew test` de novo: os ganhos foram achados na simulação com a estimativa.

**Botão B:** funciona enquanto estiver apertado. Solto **antes** de pegar a peça, a garra volta ao
transporte. Depois que pegou a peça, a volta sempre termina, mesmo soltando o B. No autônomo
"coleta" não há botão: sem peça em 3 s, ele desiste e volta ao transporte.

**Intake:** puxa com `Tensao_Intake` (6 V). Segurando a peça usa `Tensao_Hold` (2,4 V) com limite de
corrente de **15 A** (`Intake/LimiteCorrente`), para o motor não esquentar parado. Nos outros estados o
limite volta a 40 A.

**O que olhar no log (AdvantageScope):**

| Chave | O que mostra |
|---|---|
| `Pivo/Inclinacao/Objetivo`, `Perfil`, `Posicao` | para onde pediu, o caminho suave até lá e onde a garra está |
| `Pivo/Inclinacao/TensaoPID`, `TensaoIntegral`, `TensaoAtrito`, `TensaoPeso`, `TensaoVelocidade` | cada parte da tensão (a integral já está dentro da `TensaoPID`) |
| `Pivo/Inclinacao/Estado`, `Pivo/Rotacao/Estado` | `Desabilitado` ou `Controlando` |
| `Pivo/Rotacao/...` | o mesmo para a rotação (sem integral nem peso) |
| `Pivot/correnteAmps`, `Pivot/temperaturaC` | corrente e temperatura dos motores A e B |
| `Pivo/TensaoA`, `Pivo/TensaoB` | tensão final em cada motor |
| `Intake/Estado` | Puxando, ComPeca, Soltando ou Parado |
| `Intake/Corrente`, `Intake/LimiteCorrente`, `Intake/TemPeca` | corrente, limite em uso e se tem peça |

As chaves antigas `Robot/Pivot/EncoderA`, `EncoderB`, `Angle_A`, `Angle_B` e `Output*` **foram
removidas**. Se algum widget do Elastic usava essas chaves, aponte-o de novo (hoje existem
`Robot/Pivot/RotacaoAtual` e `Robot/Pivot/InclinacaoAtual`).

**Integral (o "I" do PID):** soma o erro que sobra com o tempo; se a garra fica parada um pouco
fora do alvo (por exemplo, a peça empurrando), essa soma cresce e empurra até ela voltar. No pivô a
integral **só age depois que o perfil chega no objetivo**: enquanto a garra se move ela fica zerada,
para não acumular o atraso do movimento e passar do alvo no fim.

**Ajustar a inclinação (`PivotConstants`):** hoje `KP_INC` 0,3, `KD_INC` 0,003, `KI_INC` 1,0,
`IZONE_INC_GRAUS` 20° (parada, a integral só soma com erro menor que isso) e integral limitada a ±4 V
(`INTEGRAL_MAX_INC_VOLTS`). `KS_INC` e `KG_INC`
começam em **0**. Na rotação, `KP_ROT` = 0,0015 × 12 × 3,61 ≈ 0,065 (o ganho antigo × 3,61, para a
garra responder como antes com a redução nova) e `KS_ROT` 0,3. Esses ganhos foram refeitos em 11/12
para a redução nova (com a antiga eram `KD_INC` 0,015, `KI_INC` 2,0 e `KP_ROT` 0,018; com a redução
nova o `KD_INC` 0,015 faz a garra oscilar). Na sim, KP e KD ±30% continuam passando nos testes. Eles
vieram de uma simulação **sem atrito** e de uma redução **estimada**, então são **estimativas**: o
robô real pode se comportar diferente.

1. Teste com a garra segura, mexendo **um ganho por vez** e em passos pequenos.
2. Veja `Pivo/Inclinacao/Posicao` contra `Perfil` e as tensões (`TensaoPID`, `TensaoIntegral`).
3. Para vencer o atrito, suba `KS_INC` aos poucos (por exemplo 0,1 V por vez).
4. Para o peso da garra, suba `KG_INC` aos poucos e confira o sinal antes (veja o comentário no `Pivot_Sub`).
5. `TensaoIntegral` deve ficar em **0 durante o movimento** e só mudar depois que `Perfil` chega no
   `Objetivo`. Se, parada, a garra balançar em volta do alvo, reduza `KI_INC`.

**Antes do primeiro teste no robô (pivô e intake):**

- [ ] Medir o curso real da garra **à mão** (robô desabilitado): leve até cada batente, leia
      `Robot/Pivot/InclinacaoAtual` e `RotacaoAtual` e troque `INC_*` e `ROT_*` em `PivotConstants`
      (com uns graus de folga antes do batente).
- [ ] Medir a **redução nova** do pivô (17 e 18) com o passo a passo acima e trocar `PivotGearBoxA/B`.
- [ ] Garra na **posição 0 ao ligar** o robô (ou zerar com **Pivo/ZerarAqui**, desabilitado).
- [ ] Reapontar os widgets do Elastic que usavam as chaves antigas (`Robot/Pivot/EncoderA`, `Angle_A`,
      `Output*`...) para as novas.
- [ ] Durante o teste, olhar `Pivot/temperaturaC` e `Pivot/correnteAmps` (pivô) e `Intake/Corrente`.
- [ ] Se a peça for tirada **à mão com o robô desabilitado**, o código ainda acha que tem peça: ao
      habilitar, o rolo gira devagar (2,4 V, 15 A) para segurá-la. Aperte **Back** (`Absolute0`) logo
      depois de habilitar (desabilitado o botão não roda). Lembre que o Back também leva elevador,
      inclinador e garra para a posição padrão.

## Peça no intake

- Na simulação, coletando (saída > 0,3) por 0,25 s, a peça "entra": a roda trava e a corrente sobe
  até 40 A. (A simulação não aplica o limite de 15 A do robô.)
- O robô detecta a peça assim (o mesmo código roda na simulação): ignora os primeiros **0,25 s** do
  rolo ligado (pico da partida) e, depois, a corrente tem de ficar **≥ 26 A por 0,1 s seguidos**. Aí o
  `Intake_CMD` termina e o rolo passa a segurar.
- Soltar (saída negativa) tira a peça.
- Para pôr ou tirar a peça à mão: mude `Sim/TemPeca` no dashboard (no AdvantageScope ou no Sim GUI → NetworkTables).

## Ajustar PID na simulação

1. Rode a simulação e coloque a posição no **Line Graph**.
2. Aperte o botão que leva o mecanismo a uma posição e veja a curva: demora demais? passa do alvo? oscila?
3. Mude o `PIDController` do subsistema (`Elevator_Sub`, `Incliner_Sub`, `Pivot_Sub`), rode de novo e compare.
4. Só depois teste no robô, com cuidado. A simulação é tão boa quanto os números do `SimConstants`.

## Números da física (`SimConstants`)

Cada número diz de onde veio: CAD, EQUIPE, CÓDIGO ou **ESTIMATIVA**. Meça e corrija as estimativas:

| Constante | Hoje | Como medir |
|---|---|---|
| `ELEV_MASSA_CARRO_KG` | 2,0 kg | pese o carro do elevador sem o inclinador |
| `ELEV_ALTURA_MAX_M` | 0,40 m | curso total do elevador |
| `INC_OFFSET_HORIZONTAL_GRAUS` | 0° | leia `Robot/Incliner/Angle` com o braço na horizontal |
| `INC_MIN_GRAUS` / `INC_MAX_GRAUS` | 15° / 90° | ângulos dos batentes do braço |
| `PIVO_REDUCAO_A` / `_B` (= `PivotGearBoxA/B`) | ~13,75 / ~13,84 (ESTIMATIVA) | encoders 17/18 com a garra girada 90° à mão (ver "Pivô e intake") |
| `PIVO_INERCIA` | 0,02 kg·m² | CAD da garra (momento de inércia em torno do eixo) |
| `INTAKE_REDUCAO`, `INTAKE_INERCIA`, `INTAKE_TEMPO_PEGAR_S` | 1, 0,0005, 0,25 s | redução do intake e tempo real para a peça entrar |

**Limitação conhecida:** a física do inclinador ainda trata a torre como vertical, com a carga
igual à altura do carro. No CAD é o contrário: o inclinador (no chassi) gira a torre inteira, e o
elevador sobe inclinado, levando só o carro e a garra. O desenho 3D já segue o CAD; a física do
inclinador fica para uma próxima correção. (O peso do elevador já segue a inclinação; veja a seção "Elevador: inclinação da torre e caracterização", acima.)

Os testes (`bash ./gradlew test`) conferem os sentidos e as unidades de cada mecanismo.
Rode-os depois de mudar a física.
