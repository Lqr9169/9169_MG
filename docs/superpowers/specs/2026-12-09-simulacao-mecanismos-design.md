# Simulação dos Mecanismos — Design

Data: 2026-12-09 · Equipe 9169 · Repositório: 9169_MG · Branch: `feature/simulacao-mecanismos`
(parte de `feature/relatorio-energia`, que já tem a organização nova do `main`).

## Por que

A equipe quer usar a simulação do WPILib + AdvantageScope para duas coisas:

1. **Testar a lógica sem o robô:** botões, sequências (`sequential_Intake`, `sequential_OutTake`),
   autos do PathPlanner, levando os mecanismos às posições certas e na ordem certa.
2. **Ajustar PID antes de ir ao robô:** para isso a simulação precisa se comportar
   parecido com o robô de verdade (massa, redução, gravidade), com dados tirados do CAD
   do Onshape.

Hoje só o swerve tem física (simulação da CTRE já embutida no `CommandSwerveDrivetrain`).
Elevador, inclinador, pivô e intake ficam parados na simulação.

## Objetivos

- Em `simulateJava`, os quatro mecanismos se movem com física:
  - **Elevador** (SparkMax 13 + seguidor 14): `ElevatorSim`, com gravidade.
  - **Inclinador** (SparkMax 15 + seguidor 16, Through Bore no DIO 0): `SingleJointedArmSim`, com gravidade.
  - **Pivô diferencial** (SparkMax 17 e 18): dois eixos — rotação e inclinação — calculados
    pelo diferencial a partir dos dois motores, cada um com seu próprio `DCMotorSim`.
  - **Intake** (SparkMax 19): `DCMotorSim` da roda, com uma **peça simulada** que trava a roda.
- Os sensores que o código já lê passam a mostrar a física:
  encoders dos SparkMax (via `SparkMaxSim` da REV), o Through Bore (`DutyCycleEncoderSim`),
  o fim de curso do elevador (`DIOSim` no DIO 1) e a corrente do intake.
- **Nenhuma mudança no comportamento do robô real:** tudo o que é simulação roda só em
  `simulationPeriodic()` / `RobotBase.isSimulation()`. O controle (PID no roboRIO) continua
  sendo o mesmo código dos subsistemas.
- Visualização no AdvantageScope:
  - `Mechanism2d` com elevador + inclinador + pivô (vista de lado);
  - posições 3D de cada parte móvel (`Pose3d[]`, "component poses"), já preparando o
    próximo projeto (modelo 3D do robô vindo do CAD).
- Valores físicos num só lugar (`SimConstants`), com a origem de cada número (CAD, código
  ou estimativa), para a equipe corrigir quando medir no robô.

## Não-objetivos

- Modelo 3D do robô no AdvantageScope (exportar `.glb` do Onshape): é o **próximo** projeto.
- Peças do jogo no campo, colisões, maple-sim.
- Mudar o controle dos mecanismos (PID, rampas, limites) — a simulação serve para ajustá-los
  depois, não muda nada agora.
- Gravar a posição do swerve no `.wpilog` (opção "a" da conversa, fica para depois).

## Anti-objetivos (seria fracasso mesmo funcionando)

- Qualquer efeito no robô real (código de simulação rodando no roboRIO, CAN extra, mais tempo de loop).
- Física "bonita" mas com unidades diferentes das do código: o encoder do elevador simulado
  precisa andar nas mesmas rotações (0 a −26,7) que o real, o Through Bore nos mesmos graus
  (23° a 80°), o pivô com as mesmas constantes `PivotGearBoxA/B`. Senão as posições das
  constantes não significam nada na simulação.
- Esconder números chutados: toda estimativa fica marcada como estimativa.

## Abordagens consideradas

| | Abordagem | Trade-off |
|---|---|---|
| **1 (escolhida pela equipe)** | **Física do WPILib (`ElevatorSim`, `SingleJointedArmSim`, `DCMotorSim`) ligada aos SparkMax por `SparkMaxSim`, com dados do CAD** | Serve para lógica e para PID; padrão das equipes FRC; sem biblioteca nova; swerve da CTRE intocado. Precisa de bons números de massa/redução. |
| 2 | Simulação cinemática (vai à posição a velocidade fixa) | Simples, mas não serve para ajustar PID — descartada. |
| 3 | maple-sim (física completa, peças no campo) | Mais realista, mas troca a simulação do swerve da CTRE e é uma biblioteca nova. Fica para depois. |

## Dados físicos (do Onshape, documento "Montagem do Tetris", Assembly 1)

| Item | Valor | Origem |
|---|---|---|
| Robô inteiro | 35,2 kg | CAD (massproperties) |
| Inclinador (INCLINER COMPLETO) | 4,19 kg; centro de massa a 0,176 m do eixo (junta "Revolute 1", eixo Y) | CAD |
| Inclinador — redução | 2 NEO, cada um com 3 × MAXPlanetary 5:1 (125:1) + MAX 90° (1:1) + corrente #25 18t → 60t: **≈ 417:1** | CAD (BOM) + confirmado pela equipe |
| Garra diferencial (pivô + intake) | 6,94 kg (documento "Garra Diferencial", `differential drive.iam (1)`), **na ponta do braço do inclinador, a 55,148 cm do eixo**; não está montada na Assembly 1 | CAD + equipe |
| Pivô — redução | `PivotGearBoxA = 3,8095`, `PivotGearBoxB = 3,8333` rotações do motor por volta da saída | código (`PivotConstants`) |
| Elevador (conjunto) | 12,5 kg ao todo; a massa que sobe é o carro + inclinador (4,19 kg) + garra (6,94 kg) | CAD; massa do carro separada do conjunto no CAD |
| Elevador — redução | caixa **9:1**, coroa do motor **18t** e coroas móveis **20t**, corrente #25 (passo 6,35 mm) → **1,27 cm por rotação do motor**; "Mat3" (−26,7 rot) ≈ 34 cm do fundo | equipe |
| Intake | NEO, potências 0,5 (coleta), 0,15 (segurar), −0,6 (soltar); o comando acha a peça com corrente ≥ 39 A | código |
| SparkMax | limite de corrente 40 A (`Constants.LIMITE_CORRENTE_SPARK`), brake | código |

## Como cada mecanismo é simulado

- **Elevador:** `ElevatorSim(DCMotor.getNEO(2), redução, massa do carro, raio da coroa, alturas mín/máx, gravidade)`.
  Entrada: tensão do SparkMax 13 (`appliedOutput × tensão da bateria`). Saída: altura → convertida
  para rotações do motor e escrita no encoder do SparkMax 13 (negativo para cima, como no código).
  O fim de curso (DIO 1, ativo em `false`) fica em `false` quando a altura está no fundo.
- **Inclinador:** `SingleJointedArmSim(DCMotor.getNEO(2), redução, momento de inércia do CAD,
  comprimento do braço, limites 23°–80° + folga, gravidade)`. Saída: ângulo → escrito no
  `DutyCycleEncoderSim` do DIO 0 respeitando o deslocamento `0,729` e o `setInverted(true)` do código,
  para que `encoder.get() * 360` dê o mesmo ângulo que no robô.
- **Pivô diferencial:** um `DCMotorSim` por motor (17 e 18) com a carga da garra; cada um atualiza o
  encoder do seu SparkMax. Rotação e inclinação saem do próprio código do `Pivot_Sub`
  (média e meia diferença), sem física extra de acoplamento nesta versão.
- **Intake:** `DCMotorSim` da roda. Uma peça simulada: ao coletar (potência > 0) por um curto tempo, a
  peça "entra" e a roda trava; com a roda travada, a corrente sobe até o limite de 40 A — isso faz o
  `Intake_CMD` terminar pelo mesmo critério do robô (≥ 39 A). Soltar (potência < 0) tira a peça.
  Um botão no dashboard (`Sim/TemPeca`) permite pôr ou tirar a peça à mão.
- **Seguidores (14, 16):** os SparkMax seguidores não são simulados à parte; a força dos dois motores
  já está no modelo (`DCMotor.getNEO(2)`).
- **Bateria:** `BatterySim` com a corrente somada dos mecanismos, para a queda de tensão aparecer.

## Onde fica no código

- Pacote novo `frc.robot.simulation`: `SimConstants` (números + origem), uma classe por mecanismo e
  uma `RobotSim` que junta tudo e publica a visualização.
- `Robot.simulationInit()` cria a `RobotSim`; `Robot.simulationPeriodic()` chama `RobotSim.update(0.02)`.
- Os subsistemas ganham, no máximo, um getter para a simulação acessar o que precisa (sem mudar a lógica).
- Testes JUnit (o projeto já tem `wpi.java.configureTestTasks`) para cada modelo: sentido do movimento,
  gravidade puxando para baixo sem potência, conversão de unidades igual à do código, intake chegando a
  ≥ 39 A com a peça.

## Visualização no AdvantageScope

- `SmartDashboard/Mecanismos` (`Mechanism2d`): torre do elevador, carro subindo, braço do inclinador
  girando sobre o carro, pivô na ponta.
- `Sim/Componentes` (`Pose3d[]`): elevador, inclinador, pivô — na ordem que o modelo 3D vai usar.
- `Sim/TemPeca` (booleano), `Sim/Bateria` (tensão simulada).
- README curto em `tools/` ou `docs/` com o passo a passo: Simulate Robot Code → Sim GUI → AdvantageScope
  → abas (Mechanism, 3D Field, Line Graph) — o mesmo da explicação da conversa.

## Decisões de quem escreveu o design (podem ser revistas)

- Dados do CAD como ponto de partida; números que faltam ficam em `SimConstants` com "ESTIMATIVA".
- Pivô sem acoplamento físico entre os eixos nesta versão (cada motor com sua carga).
- Peça simulada automática no intake + botão manual `Sim/TemPeca`.
- Momento de inércia do inclinador: inércia do CAD em torno do eixo + garra como massa na ponta
  (6,94 kg × 0,551 m²). Torque de gravidade no pior caso ≈ 45 N·m.
- O inclinador e a garra sobem junto com o carro do elevador (a junta do inclinador está no conjunto
  do elevador no CAD), então entram na massa do `ElevatorSim`.
- Redução do inclinador fica como está (417:1, ~18× mais torque do que o necessário com 40 A, ~1 s de
  23° a 80°). A simulação permite testar outra redução mudando só o `SimConstants`.

## Deixado para quem construir

- Estrutura interna das classes de simulação.
- Visual do `Mechanism2d`.
