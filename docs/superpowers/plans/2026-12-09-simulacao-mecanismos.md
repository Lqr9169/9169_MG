# Simulação dos Mecanismos — Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** Em `simulateJava`, elevador, inclinador, pivô diferencial e intake se movem com física do WPILib, os sensores que o código já lê mostram essa física, e o AdvantageScope mostra os mecanismos.

**Architecture:** Pacote novo `frc.robot.simulation`, uma classe por mecanismo. Cada classe lê a saída do SparkMax pelo `SparkMaxSim` da REV, roda o modelo físico e escreve de volta nos sensores: encoder do SparkMax, `DutyCycleEncoderSim` e `DIOSim`. A `RobotSim` junta tudo (bateria, `Mechanism2d`, `Pose3d[]`) e é chamada só em `Robot.simulationPeriodic()`. Os subsistemas não mudam.

**Tech Stack:** Java 17, WPILib 2026.2.1 (`ElevatorSim`, `SingleJointedArmSim`, `DCMotorSim`, `BatterySim`, `DIOSim`, `DutyCycleEncoderSim`, `Mechanism2d`), REVLib 2026.0.5 (`com.revrobotics.sim.SparkMaxSim`), JUnit 5 (já no `build.gradle`).

**Spec:** `docs/superpowers/specs/2026-12-09-simulacao-mecanismos-design.md`

## Global Constraints

- Nada de simulação roda no robô real: a `RobotSim` só é criada em `simulationInit()`. Nenhuma classe de `frc.robot.simulation` é instanciada fora disso ou dos testes.
- Unidades iguais às do código: o encoder do elevador vai de 0 (fundo) a **negativo para cima** (−26,7 rotações = "Mat3"). O inclinador fica em graus de `encoder.get() * 360` (23° a 80°). O pivô usa `PivotGearBoxA = 3.8095202445983887` e `PivotGearBoxB = 3.833329677581787` rotações do motor por volta.
- Sentidos (tirados do PID dos subsistemas): elevador com saída **negativa sobe**; inclinador com saída **positiva aumenta o ângulo**; intake com saída **positiva coleta**.
- Elevador: **1,27 cm por rotação do motor** (caixa 9:1, coroa de 18 dentes, corrente #25, passo 0,00635 m). Fim de curso no DIO 1, **`false` = apertado** (no fundo).
- Inclinador: redução **125 × 60/18 ≈ 416,67**. Inclinador 4,19 kg com CG a 0,176 m do eixo. Garra 6,94 kg a 0,55148 m do eixo.
- Massa que sobe no elevador: carro (ESTIMATIVA 2,0 kg) + 4,19 + 6,94.
- Limite de corrente dos SparkMax: `Constants.LIMITE_CORRENTE_SPARK` (40 A). O `Intake_CMD` termina com corrente ≥ 39 A.
- Todo número que não veio do CAD, da equipe ou do código fica marcado `// ESTIMATIVA` no `SimConstants`.
- Commits terminam com as linhas de atribuição da sessão; nenhum ID de modelo em arquivos do repositório.

## Review Focus

1. **Testes que usam o mesmo ID de CAN em sequência.** Criar um `SparkMax` com um ID já aberto quebra o HAL. Todo teste fecha os SparkMax no `@AfterEach`. Cada classe de teste usa IDs próprios (de 50 em diante), nunca os do robô.
2. **Robô desabilitado na simulação.** Com o robô desabilitado, o `SparkMaxSim` não aplica a saída, e o elevador precisa **descer pela gravidade** até o fundo, apertando o fim de curso, sem ficar com a altura negativa. Teste na Task 1.
3. **Elevador encostado no fundo e no topo.** A altura nunca passa de 0 nem do máximo, e o encoder nunca fica positivo. Teste na Task 1.
4. **`DutyCycleEncoderSim.set()`** precisa dar o mesmo valor em `encoder.get()`, mesmo com `setInverted(true)` e o deslocamento 0,729 do código. Teste na Task 2 com um `DutyCycleEncoder` montado igual ao do `Incliner_Sub`.
5. **Bateria simulada caindo demais e travando a física.** A tensão nunca fica abaixo de 6 V nem acima de 12,5 V, mesmo com corrente alta. Teste na Task 5.

---

### Task 1: Constantes e simulação do elevador

**Files:**
- Create: `src/main/java/frc/robot/simulation/SimConstants.java`
- Create: `src/main/java/frc/robot/simulation/ElevatorSimulation.java`
- Create: `src/test/java/frc/robot/simulation/SimTestUtil.java`
- Test: `src/test/java/frc/robot/simulation/ElevatorSimulationTest.java`

**Interfaces:**
- Produces:
  - `SimConstants` com `public static final double`. Elevador: `ELEV_METROS_POR_ROTACAO = 18 * 0.00635 / 9.0`, `ELEV_REDUCAO = 9.0`, `ELEV_RAIO_COROA_M = 18 * 0.00635 / (2 * Math.PI)`, `ELEV_MASSA_CARRO_KG = 2.0` (ESTIMATIVA), `ELEV_MASSA_KG = ELEV_MASSA_CARRO_KG + INC_MASSA_KG + GARRA_MASSA_KG`, `ELEV_ALTURA_MAX_M = 0.40` (ESTIMATIVA), `ELEV_FIM_DE_CURSO_M = 0.005`. Inclinador, garra, pivô e intake ficam nas tasks seguintes, mas `INC_MASSA_KG = 4.19` e `GARRA_MASSA_KG = 6.94` entram aqui. Também `DT = 0.02`.
  - `public ElevatorSimulation(SparkMax lider, DIOSim fimDeCurso)`
  - `public void update(double dtSegundos, double tensaoBateria)`
  - `public double getAlturaMetros()`
  - `public double getCorrenteAmps()`
  - `public void setAlturaMetros(double altura)` (só para testes e para começar no fundo)
- `SimTestUtil` (só teste): `static void iniciarHal()` (`HAL.initialize(500, 0)`, `DriverStationSim.setEnabled(true)`, `DriverStationSim.notifyNewData()`), `static void desabilitar()` e `static void rodar(Runnable passo, double segundos)` (chama `passo` a cada `SimConstants.DT`).

- [ ] **Step 1: Write the failing tests** em `ElevatorSimulationTest` (SparkMax IDs 50 e DIO 9; `@AfterEach` fecha o SparkMax e o `DigitalInput`):
  - `subirComSaidaNegativa`: `spark.set(-0.5)` + 1 s de `update(DT, 12)` → `getAlturaMetros() > 0.05`, e `spark.getEncoder().getPosition()` ≈ `-getAlturaMetros() / ELEV_METROS_POR_ROTACAO` (tolerância 1e-3).
  - `desceSozinhoDesabilitado`: `setAlturaMetros(0.3)`, desabilitar, 2 s → `getAlturaMetros() < 0.01`, `getAlturaMetros() >= 0`, encoder `<= 0`.
  - `fimDeCursoApertadoSoNoFundo`: na altura 0 → `new DigitalInput(9).get() == false`; em 0.10 m → `true`.
  - `naoPassaDoTopo`: `spark.set(-1)` por 5 s → `getAlturaMetros() <= ELEV_ALTURA_MAX_M + 1e-6`.

- [ ] **Step 2: Run** `bash ./gradlew test --tests 'frc.robot.simulation.ElevatorSimulationTest' --no-daemon -q`
  Expected: FAIL (compilation: `ElevatorSimulation` não existe).

- [ ] **Step 3: Implement** `SimConstants` e `ElevatorSimulation`. Use `new SparkMaxSim(lider, DCMotor.getNEO(2))` e `new ElevatorSim(DCMotor.getNEO(2), ELEV_REDUCAO, ELEV_MASSA_KG, ELEV_RAIO_COROA_M, 0, ELEV_ALTURA_MAX_M, true, 0)`. No `update`: a entrada é `-sparkSim.getAppliedOutput() * tensaoBateria` (negativo sobe). Rode `elevador.update(dt)`. Converta a velocidade em RPM do motor (`-v / ELEV_METROS_POR_ROTACAO * 60`) e chame `sparkSim.iterate(rpm, tensaoBateria, dt)`. Escreva `sparkSim.setPosition(-altura / ELEV_METROS_POR_ROTACAO)` e `fimDeCurso.setValue(altura > ELEV_FIM_DE_CURSO_M)`.

- [ ] **Step 4: Run** o comando do Step 2. Expected: os 4 testes passam.

- [ ] **Step 5: Commit** `feat(sim): simulação do elevador`

### Task 2: Simulação do inclinador

**Files:**
- Modify: `src/main/java/frc/robot/simulation/SimConstants.java`
- Create: `src/main/java/frc/robot/simulation/InclinerSimulation.java`
- Test: `src/test/java/frc/robot/simulation/InclinerSimulationTest.java`

**Interfaces:**
- Consumes: `SimConstants.INC_MASSA_KG`, `GARRA_MASSA_KG`, `DT`; `SimTestUtil`.
- Produces:
  - Constantes: `INC_REDUCAO = 125.0 * 60.0 / 18.0`, `INC_CG_M = 0.176`, `GARRA_DISTANCIA_M = 0.55148`, `INC_MOMENTO_INERCIA = INC_MASSA_KG*INC_CG_M² + GARRA_MASSA_KG*GARRA_DISTANCIA_M²`, `INC_BRACO_EQUIVALENTE_M = 3 * INC_MOMENTO_INERCIA / (2 * (INC_MASSA_KG*INC_CG_M + GARRA_MASSA_KG*GARRA_DISTANCIA_M))` (com comentário: faz o `SingleJointedArmSim`, que supõe uma barra uniforme, ter o mesmo torque de gravidade real), `INC_OFFSET_HORIZONTAL_GRAUS = 0.0` (ESTIMATIVA: ângulo do encoder quando o braço está na horizontal), `INC_MIN_GRAUS = 15`, `INC_MAX_GRAUS = 90`, `INC_INICIAL_GRAUS = 45`.
  - `public InclinerSimulation(SparkMax lider, DutyCycleEncoderSim encoder)`
  - `public void update(double dtSegundos, double tensaoBateria)`
  - `public double getAnguloGraus()` (ângulo no padrão do código, `encoder.get() * 360`)
  - `public double getCorrenteAmps()`
  - `public void setAnguloGraus(double graus)`

- [ ] **Step 1: Write the failing tests** (SparkMax ID 51; encoder `new DutyCycleEncoder(8, 1.0, 0.729)` com `setInverted(true)`, igual ao `Incliner_Sub`):
  - `encoderMostraOAngulo`: `setAnguloGraus(60)` + um `update` com saída 0 → `encoder.get() * 360` ≈ 60 (tolerância 0.5).
  - `saidaPositivaAumentaAngulo`: começa em 30°, `spark.set(0.6)` por 1 s → `getAnguloGraus() > 30`.
  - `gravidadePuxaParaBaixoSemTorque`: desabilitado, começa em 60° → depois de 2 s `getAnguloGraus() < 60` e `>= INC_MIN_GRAUS - 1e-6`.
  - `correnteAltaSegurando`: braço a 45° com saída suficiente para ficar parado (0,0–0,1, escolha empírica no teste: a corrente informada pelo modelo fica entre 0 e 40 A) → `getCorrenteAmps()` entre 0 e `Constants.LIMITE_CORRENTE_SPARK`.

- [ ] **Step 2: Run** `bash ./gradlew test --tests 'frc.robot.simulation.InclinerSimulationTest' --no-daemon -q`. Expected: FAIL (compilation).

- [ ] **Step 3: Implement** com `new SingleJointedArmSim(DCMotor.getNEO(2), INC_REDUCAO, INC_MOMENTO_INERCIA, INC_BRACO_EQUIVALENTE_M, rad(INC_MIN − offset), rad(INC_MAX − offset), true, rad(INC_INICIAL − offset))`. O ângulo do código é `graus(sim.getAngleRads()) + INC_OFFSET_HORIZONTAL_GRAUS`; escreva `encoder.set(anguloCodigo / 360.0)`. A entrada é `sparkSim.getAppliedOutput() * tensaoBateria`. Atualize o `sparkSim.iterate` com o RPM do motor (`velocidade do braço em rad/s × INC_REDUCAO × 60 / 2π`).

- [ ] **Step 4: Run** o comando do Step 2. Expected: PASS. Se `encoderMostraOAngulo` falhar por causa da inversão ou do deslocamento, compense dentro de `InclinerSimulation` (o `get()` do código tem que dar o ângulo) e registre a regra num comentário.

- [ ] **Step 5: Commit** `feat(sim): simulação do inclinador`

### Task 3: Simulação do pivô diferencial

**Files:**
- Modify: `src/main/java/frc/robot/simulation/SimConstants.java`
- Create: `src/main/java/frc/robot/simulation/PivotSimulation.java`
- Test: `src/test/java/frc/robot/simulation/PivotSimulationTest.java`

**Interfaces:**
- Produces:
  - Constantes: `PIVO_REDUCAO_A = PivotConstants.PivotGearBoxA`, `PIVO_REDUCAO_B = PivotConstants.PivotGearBoxB`, `PIVO_INERCIA = 0.02` (ESTIMATIVA, kg·m² por motor).
  - `public PivotSimulation(SparkMax a, SparkMax b)`
  - `public void update(double dtSegundos, double tensaoBateria)`
  - `public double getAnguloAGraus()`, `public double getAnguloBGraus()` (mesma conta do `Pivot_Sub`: `posição / gearbox * 360`)
  - `public double getRotacaoGraus()` (`(A+B)/2`), `public double getInclinacaoGraus()` (`(B−A)/2`)
  - `public double getCorrenteAmps()` (soma dos dois)

- [ ] **Step 1: Write the failing tests** (IDs 52 e 53):
  - `mesmoSentidoGira`: `a.set(0.3)`, `b.set(0.3)` por 1 s → `getRotacaoGraus() > 10` e `|getInclinacaoGraus()| < 1`.
  - `sentidosOpostosInclina`: `a.set(-0.3)`, `b.set(0.3)` → `getInclinacaoGraus() > 10` e `|getRotacaoGraus()| < 1`.
  - `encoderIgualAoCodigo`: depois do movimento, `a.getEncoder().getPosition() / PIVO_REDUCAO_A * 360` ≈ `getAnguloAGraus()`.

- [ ] **Step 2: Run** `bash ./gradlew test --tests 'frc.robot.simulation.PivotSimulationTest' --no-daemon -q`. Expected: FAIL (compilation).

- [ ] **Step 3: Implement** com um `DCMotorSim(LinearSystemId.createDCMotorSystem(DCMotor.getNEO(1), PIVO_INERCIA, reducao), DCMotor.getNEO(1))` por motor. Escreva a posição do motor (rotações da saída × redução) no `SparkMaxSim` de cada um e chame `iterate`.

- [ ] **Step 4: Run** o comando do Step 2. Expected: PASS.

- [ ] **Step 5: Commit** `feat(sim): simulação do pivô diferencial`

### Task 4: Simulação do intake com peça

**Files:**
- Modify: `src/main/java/frc/robot/simulation/SimConstants.java`
- Create: `src/main/java/frc/robot/simulation/IntakeSimulation.java`
- Test: `src/test/java/frc/robot/simulation/IntakeSimulationTest.java`

**Interfaces:**
- Produces:
  - Constantes: `INTAKE_REDUCAO = 1.0` (ESTIMATIVA), `INTAKE_INERCIA = 0.0005` (ESTIMATIVA), `INTAKE_SAIDA_COLETANDO = 0.3`, `INTAKE_TEMPO_PEGAR_S = 0.25`.
  - `public IntakeSimulation(SparkMax motor)`
  - `public void update(double dtSegundos, double tensaoBateria)`
  - `public boolean temPeca()`, `public void setTemPeca(boolean tem)`
  - `public double getCorrenteAmps()`
- Regras:
  - saída > `INTAKE_SAIDA_COLETANDO` por `INTAKE_TEMPO_PEGAR_S` → pega a peça;
  - saída < 0 → solta a peça;
  - com peça, a roda fica parada (velocidade 0);
  - a corrente é a do modelo, limitada a `Constants.LIMITE_CORRENTE_SPARK`, e fica em `sparkSim.setMotorCurrent(...)`, para `motor.getOutputCurrent()` (que o `In_Out_Sub` lê) mostrar o mesmo valor.

- [ ] **Step 1: Write the failing tests** (ID 54):
  - `coletarPegaPecaECorrenteSobe`: `motor.set(0.5)` por 0,5 s → `temPeca()` e `motor.getOutputCurrent() >= 39` e `<= 40`. Esse é o critério do `Intake_CMD`.
  - `semPecaCorrenteBaixa`: `motor.set(0.5)` por 0,1 s → `!temPeca()` e `motor.getOutputCurrent() < 39`.
  - `soltarTiraPeca`: `setTemPeca(true)`, `motor.set(-0.6)` por 0,1 s → `!temPeca()`.
  - `segurarComPoucaSaidaNaoSolta`: `setTemPeca(true)`, `motor.set(0.15)` (o `Metodoverica`) por 1 s → `temPeca()` ainda verdadeiro.

- [ ] **Step 2: Run** `bash ./gradlew test --tests 'frc.robot.simulation.IntakeSimulationTest' --no-daemon -q`. Expected: FAIL (compilation).

- [ ] **Step 3: Implement** com um `DCMotorSim` (NEO, `INTAKE_INERCIA`, `INTAKE_REDUCAO`). Com peça, chame `setState(posição, 0)` a cada passo. A corrente com a roda parada é `DCMotor.getNEO(1).getCurrent(0, tensão aplicada)`, limitada a 40 A.

- [ ] **Step 4: Run** o comando do Step 2. Expected: PASS.

- [ ] **Step 5: Commit** `feat(sim): simulação do intake com peça`

### Task 5: RobotSim, visualização e ligação no Robot

**Files:**
- Create: `src/main/java/frc/robot/simulation/RobotSim.java`
- Modify: `src/main/java/frc/robot/Robot.java` (adicionar `simulationInit()` e `simulationPeriodic()`)
- Test: `src/test/java/frc/robot/simulation/RobotSimTest.java`

**Interfaces:**
- Consumes: as quatro classes acima; `RobotContainer` (`ElevatorSub.Elevator_SPKE`, `InclinerSub.Angle_SPKE`, `PivotSub.Pivot1/Pivot2`, `In_Out_Sub.Manipulator_SPK`); `Elevator_Sub.LimitSwitch` e `Incliner_Sub.encoder` (estáticos).
- Produces:
  - `public RobotSim(SparkMax elevador, DIOSim fimDeCurso, SparkMax inclinador, DutyCycleEncoderSim encoderInclinador, SparkMax pivoA, SparkMax pivoB, SparkMax intake)`
  - `public static RobotSim doContainer(RobotContainer c)`
  - `public void update(double dtSegundos)`
  - `public double getTensaoBateria()`
  - `public Pose3d[] getComponentes()`
  - `public ElevatorSimulation elevador()`, `inclinador()`, `pivo()`, `intake()`
- Publica:
  - `SmartDashboard` `"Mecanismos"` (`Mechanism2d`): torre, carro e braço;
  - NT `"Sim/Componentes"` (`StructArrayPublisher<Pose3d>`), na ordem: elevador, inclinador, garra;
  - `"Sim/TemPeca"` (booleano editável no dashboard; se mudar, chama `intake().setTemPeca`);
  - `"Sim/Bateria"` (tensão).

- [ ] **Step 1: Write the failing tests** (IDs 55 a 60, DIO 7, encoder no DIO 6):
  - `bateriaNaFaixa`: todos os motores em `set(1)` por 1 s → `6 <= getTensaoBateria() <= 12.5`; parado → `> 12`.
  - `componentesSeguemAFisica`: com o elevador em 0,2 m → `getComponentes().length == 3` e `getComponentes()[0].getZ()` ≈ 0,2.
  - `elevadorLevaOInclinador`: `getComponentes()[1].getZ()` ≈ altura do elevador + a altura do eixo do inclinador (constante `INC_EIXO_ALTURA_M`, ESTIMATIVA 0,30) quando o elevador muda.

- [ ] **Step 2: Run** `bash ./gradlew test --tests 'frc.robot.simulation.RobotSimTest' --no-daemon -q`. Expected: FAIL (compilation).

- [ ] **Step 3: Implement** `RobotSim`:
  - tensão da bateria: `BatterySim.calculateDefaultBatteryLoadedVoltage(correntes...)` limitada a [6, 12.5];
  - grave a tensão em `RoboRioSim.setVInVoltage`;
  - atualize os 4 mecanismos com essa tensão;
  - monte o `Mechanism2d` e as `Pose3d` (rotação do inclinador em torno de Y; garra na ponta, a `GARRA_DISTANCIA_M`).

  No `Robot`:
  - campo `private RobotSim robotSim;`
  - `simulationInit()`: `robotSim = RobotSim.doContainer(container);` e começa com o elevador no fundo;
  - `simulationPeriodic()`: `robotSim.update(SimConstants.DT);`.

- [ ] **Step 4: Run** `bash ./gradlew test --no-daemon -q` (todos os testes) e `bash ./gradlew compileJava --no-daemon -q`. Expected: tudo passa.

- [ ] **Step 5: Run** a simulação por 90 s, sem tela: `timeout 120 bash ./gradlew simulateJava --no-daemon -q > sim.log 2>&1`.
  Expected: `Robot program starting` aparece e não há `Exception` nem `Error` (além do aviso de DISPLAY do GLFW).

- [ ] **Step 6: Commit** `feat(sim): RobotSim com bateria, Mechanism2d e posições 3D`

### Task 6: Passo a passo de uso

**Files:**
- Create: `docs/simulacao.md`

- [ ] **Step 1:** Escrever o passo a passo:
  - **Simular:** WPILib: Simulate Robot Code → Sim GUI → Keyboard 0 no Joystick[0] (ou um controle Xbox de verdade) → Teleoperated.
  - **Abrir no AdvantageScope:** Connect to Simulator → aba **Mechanism** com `SmartDashboard/Mecanismos` → aba **3D Field** com `DriveState/Pose` e `Sim/Componentes` → **Line Graph** com `Robot/Elevator/Position`, `Robot/Incliner/Angle` e `Robot/In_Out/Volts`.
  - **Peça no intake:** `Sim/TemPeca`.
  - **Ajustar a física:** `SimConstants`, com a lista das ESTIMATIVAS para medir no robô.
  - **Ajustar PID na simulação:** mude o PID no subsistema, rode, compare no gráfico e só depois teste no robô.

- [ ] **Step 2: Run** `bash ./gradlew test --no-daemon -q`. Expected: PASS.

- [ ] **Step 3: Commit** `docs: como usar a simulação dos mecanismos`
