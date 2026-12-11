# Elevador no padrão do inclinador — plano de implementação

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** Trocar o P puro do elevador por controle em volts com perfil e feedforward (atrito + peso × cos da inclinação + velocidade), na camada IO do AdvantageKit, para que o elevador chegue em todos os setpoints e nenhum `Elevator_CMD` trave.

**Architecture:** Espelho do inclinador: `ElevatorIO`/`ElevatorIOSpark` isolam o hardware; `Elevator_Sub` faz perfil + PID + feedforward a cada 20 ms e recebe a inclinação física da torre por um `DoubleSupplier`; a `ElevatorSimulation` passa a aplicar o peso × cos da inclinação para os testes de malha fechada.

**Tech Stack:** Java 17, WPILib 2025 (`ProfiledPIDController`, `DCMotor`, `ElevatorSim`), REVLib (SparkMax), AdvantageKit (`@AutoLog`, `Logger`), JUnit 5. Build: `./gradlew test` com `JAVA_HOME=/c/Users/Public/wpilib/2026/jdk`.

**Spec:** `docs/superpowers/specs/2026-12-11-elevador-padrao-inclinador-design.md`

## Global Constraints

- Posição e objetivo em **rotações do motor, negativo = sobe**; nenhum valor de `Elev_*` em `Constants.java` muda.
- Subir = **tensão negativa**. Termo de peso = **−KG × cos(inclinação física em graus)**.
- Objetivo limitado a **[−22, 0]** rotações.
- Fim de curso: **DIO 1, `false` = apertado** → zera o encoder e corta só tensão positiva (descer). Não mexe no objetivo.
- Passando de −22: corta só tensão negativa (subir).
- `TENSAO_MAX = 8.4` V; tolerância de "chegou" `0.5` rot.
- Ganhos iniciais: `KP = 0.039 × 12`, `KS = 0.3`, `KG = 0.2`, `KV = 12 / (5676 / 60)`, perfil `60` rot/s e `200` rot/s².
- Sequências (`sequential_*`, `Absolute0`) e seus `.withTimeout` **não mudam**.
- Comentários e nomes em português, cada constante com a origem (CAD, EQUIPE, CÓDIGO, ESTIMATIVA), como em `InclinerConstants`.
- Continua publicando `Robot/Elevator/Position` e `Robot/Elevator/LimitSwitch` (o Elastic usa).

## Review Focus

1. Habilitar com o carro no meio do curso e a torre deitada: nada de tranco nem subida sozinha → teste `habilitarNaoDaTranco` (Task 2).
2. Fim de curso apertado e um comando pede para subir: o objetivo do comando vale (hoje era sobrescrito) → teste `fimDeCursoNaoApagaOObjetivo` (Task 2).
3. O encoder é zerado pelo fim de curso enquanto o carro desce: o perfil recomeça da posição nova, sem salto de tensão → teste `zerarNoFimDeCursoReiniciaOPerfil` (Task 2).
4. Caracterização disparada com a torre inclinada: mediria kG errado → recusa acima de 10° → teste `caracterizacaoRecusaTorreInclinada` (Task 4).
5. Inclinador sem sensor: `Incliner_Sub.getAnguloGraus()` já mantém o último valor com `FonteAngulo.NENHUMA`, então o supplier herda isso; nenhum teste novo, só conferir na revisão que o supplier lê `getAnguloGraus()`.

---

### Task 1: Constantes, camada IO e configuração dos SparkMax

**Files:**
- Modify: `src/main/java/frc/robot/subsystems/Elevator/ElevatorConstants.java`
- Create: `src/main/java/frc/robot/subsystems/Elevator/ElevatorIO.java`
- Create: `src/main/java/frc/robot/subsystems/Elevator/ElevatorIOSpark.java`

**Interfaces:**
- Produces:
  - `ElevatorConstants`: `Elev_ME = 13`, `Elev_MD = 14`, `FIM_DE_CURSO_DIO = 1`, `POSICAO_MIN_ROT = 0.0`, `POSICAO_MAX_SUBIDA_ROT = -22.0`, `KP`, `KI = 0`, `KD = 0`, `KS`, `KG`, `KV`, `VELOCIDADE_MAX`, `ACELERACAO_MAX`, `TENSAO_MAX`, `TOLERANCIA_ROT = 0.5`, `BANDA_MORTA_KS_ROT = 0.15`, `static double tensaoPeso(double inclinacaoFisicaGraus)` = `-KG * cos(toRadians(inclinacao))`.
  - `ElevatorIO` com `@AutoLog class ElevatorIOInputs { boolean fimDeCursoApertado; double posicaoRotacoes; double velocidadeRotacoesPorSeg; double tensaoAplicadaVolts; double[] correnteAmps = {0,0}; double[] temperaturaC = {0,0}; }` e métodos default `updateInputs(ElevatorIOInputs)`, `setTensao(double volts)`, `zerarEncoder()`.
  - `ElevatorIOSpark()` e `ElevatorIOSpark(int idLider, int idSeguidor, int dioFimDeCurso)` (para testes); `lider()`, `seguidor()`, `fimDeCurso()` (DigitalInput), `close()`.

- [ ] **Step 1:** Write `ElevatorConstants` with the values from Global Constraints, each commented with its origin. `KG` comment: conta 7,2 kg, coroa 18T #25, 9:1, 2 NEO; log de 11/12 segurou com ~2% em −19,4.
- [ ] **Step 2:** Write `ElevatorIO` (padrão de `InclinerIO`, javadoc em português em cada campo).
- [ ] **Step 3:** Write `ElevatorIOSpark`. Move the elevator SparkMax configuration out of `Robot.robotInit` (`globalConfig` brake + `LIMITE_CORRENTE_SPARK`; seguidor `follow(idLider, true)`). Use the same protected `configurar(...)` as `InclinerIOSpark` (try/catch + `DriverStation.reportError`). `updateInputs`: `fimDeCursoApertado = !fimDeCurso.get()`; posição/velocidade do encoder do líder (velocidade rpm/60). `setTensao` → `lider.setVoltage`. `zerarEncoder` → `setPosition(0)` (+ o sim da REV em simulação, como em `InclinerIOSpark.sincronizarEncoderMotor`).
- [ ] **Step 4:** Run `./gradlew build -x test` → BUILD SUCCESSFUL (ainda não usado por ninguém).
- [ ] **Step 5:** Commit `Elevador: constantes, camada IO e SparkMax configurados no IO`.

### Task 2: Novo `Elevator_Sub` e ligação no robô

**Files:**
- Rewrite: `src/main/java/frc/robot/subsystems/Elevator/Elevator_Sub.java`
- Modify: `src/main/java/frc/robot/commands/Elevator_CMD.java`
- Modify: `src/main/java/frc/robot/RobotContainer.java` (criação do elevador; campo novo `public final ElevatorIOSpark elevatorHardware`, nulo no replay, como `inclinerHardware`)
- Modify: `src/main/java/frc/robot/Robot.java` (remover o bloco `// ELEVATOR CONFIG //` e os campos `LeaderElv`/`FollowElv`)
- Modify: `src/main/java/frc/robot/EnergyLogger.java:61-62` (usar `container.elevatorHardware.lider()/seguidor()`)
- Modify: `src/main/java/frc/robot/simulation/RobotSim.java` (`doContainer`: `c.elevatorHardware.lider()`, `new DIOSim(c.elevatorHardware.fimDeCurso())`)
- Test: `src/test/java/frc/robot/subsystems/Elevator/Elevator_SubTest.java`

**Interfaces:**
- Consumes: Task 1 (`ElevatorIO`, `ElevatorConstants`).
- Produces: `Elevator_Sub(ElevatorIO io, DoubleSupplier inclinacaoFisicaGraus)`; `setObjetivo(double rot)` (limita a [−22, 0]); `getObjetivo()`; `getPosicao()` (rot, mesmo nome de hoje); `noObjetivo()`; `setTensaoManual(Double volts)` (não nulo = ignora o controle e aplica essa tensão, ainda com os cortes de fim de curso e topo; `null` volta ao controle e reinicia o perfil); `getVelocidade()` (rot/s).
- RobotContainer: `ElevatorSub = new Elevator_Sub(io, () -> InclinerConstants.anguloFisico(this.InclinerSub.getAnguloGraus()))`.

- [ ] **Step 1: Write the failing tests** in `Elevator_SubTest`, com uma `IOFalsa` (campos `posicao`, `velocidade`, `fimDeCurso`, `volts`, `zerado`) e `habilitar(boolean)` como em `Incliner_SubTest`; `inclinacao` controlada pelo teste:
  - `objetivoForaDosLimitesFicaNoLimite`: `setObjetivo(-30)` → `getObjetivo() == -22`; `setObjetivo(5)` → `0`.
  - `desabilitadoSeguraAPosicaoAtual`: posição −7, desabilitado, `periodic()` → `getObjetivo() == -7`, `volts == 0`.
  - `habilitarNaoDaTranco`: posição −10, inclinação 90, desabilita, `periodic`, habilita, `periodic` → `|volts| < 0.5`.
  - `pesoProporcionalAoCosDaInclinacao`: `tensaoPeso(0) == -KG`, `tensaoPeso(90)` ≈ 0 (1e-9), `tensaoPeso(60) == -KG/2` (1e-9).
  - `atritoEmpurraParadoComErroForaDaBandaMorta` (o caso do B): posição −0.24, objetivo −1, velocidade 0, inclinação 0; rodar `periodic` até o perfil acabar (~1 s de ciclos sem mexer a posição) → `volts <= -(KS + KG) + 1e-6` (empurra para cima pelo menos atrito + peso).
  - `dentroDaBandaMortaSemAtrito`: posição −1.1, objetivo −1 → a parte de atrito é 0 (logar `Elevator/TensaoAtrito` e ler via getter de teste `getTensaoAtrito()`, package-private).
  - `fimDeCursoZeraECortaSoADescida`: `fimDeCurso = true`, objetivo 0, posição +0.3 → `zerado == true`; `volts <= 0`.
  - `fimDeCursoNaoApagaOObjetivo`: fim de curso apertado, `setObjetivo(-20)`, `periodic` → `getObjetivo() == -20` e `volts < 0`.
  - `noTopoCortaSoASubida`: posição −22.5, objetivo −22 → `volts >= 0`.
  - `zerarNoFimDeCursoReiniciaOPerfil`: habilitado descendo com objetivo −1, posição −0.5; fim de curso aperta (`posicao = 0`) → no ciclo seguinte `|volts| < KS + KG + 0.5` (sem salto do perfil antigo).
  - `noObjetivoUsaTolerancia`: objetivo −20.025, posição −19.6 → `true`; −19.4 → `false`.
- [ ] **Step 2:** Run `./gradlew test --tests "*Elevator_SubTest*"` → FAIL (compilação: construtor novo não existe).
- [ ] **Step 3:** Rewrite `Elevator_Sub`, seguindo a estrutura de `Incliner_Sub.periodic`: `updateInputs` + `Logger.processInputs("Elevator", inputs)`; fim de curso → `io.zerarEncoder()` e `pid.reset(0, 0)`; desabilitado → objetivo = posição limitada; ao habilitar (ou sair do modo manual) → `pid.reset(posicao, 0)`; habilitado → `pid.setGoal(objetivo)`, `pidVolts = pid.calculate(posicao)`, atrito = `KS × signum(velocidade do perfil)` quando `|v| > 1e-3`, senão `KS × signum(objetivo − posicao)` se `|erro| > BANDA_MORTA_KS_ROT`, senão 0; peso = `tensaoPeso(inclinacao)`; velocidade = `KV × v`; soma limitada a ±`TENSAO_MAX`; depois os cortes de fim de curso/topo. Logs da spec (`Elevator/Objetivo`, `Perfil`, `Posicao`, `TensaoPID`, `TensaoAtrito`, `TensaoPeso`, `TensaoVelocidade`, `TensaoPedida`, `Estado`, `FimDeCurso`) + `Robot/Elevator/Position` e `Robot/Elevator/LimitSwitch` (valor como hoje: `true` = solto) no Logger e no SmartDashboard.
- [ ] **Step 4:** Update `Elevator_CMD`: `initialize` → `setObjetivo(setpoint)`; `isFinished` → `ElevatorSub.noObjetivo()`; remover `execute`/`erro`.
- [ ] **Step 5:** Wire `RobotContainer`, `Robot`, `EnergyLogger`, `RobotSim` as listed in Files. No replay: `new ElevatorIO() {}`.
- [ ] **Step 6:** Run `./gradlew test` → todos passam (incluindo `RobotSimTest` e `ElevatorSimulationTest`, ainda com a sim antiga).
- [ ] **Step 7:** Commit `Elevador: controle em volts com perfil e feedforward (atrito, peso, velocidade)`.

### Task 3: Simulação com a inclinação e testes de malha fechada

**Files:**
- Modify: `src/main/java/frc/robot/simulation/ElevatorSimulation.java`
- Modify: `src/main/java/frc/robot/simulation/RobotSim.java` (`update`: passar `InclinerConstants.anguloFisico(inclinador.getAnguloGraus())` ao elevador)
- Modify: `src/test/java/frc/robot/simulation/ElevatorSimulationTest.java` (chamadas `update(dt, 12.0)` → `update(dt, 12.0, 0.0)`)
- Create: `src/test/java/frc/robot/simulation/ElevatorMalhaFechadaTest.java`

**Interfaces:**
- Consumes: Task 2 (`Elevator_Sub`, `ElevatorIOSpark(idLider, idSeguidor, dio)`).
- Produces: `ElevatorSimulation.update(double dtSegundos, double tensaoBateria, double inclinacaoFisicaGraus)` (a versão de 2 parâmetros some).

- [ ] **Step 1: Write the failing tests** in `ElevatorMalhaFechadaTest` (montagem como `InclinerMalhaFechadaTest`: `ElevatorIOSpark` com `SimTestUtil.novoIdCan()`, DIO livre, `ElevatorSimulation(io.lider(), new DIOSim(io.fimDeCurso()))`, `Elevator_Sub(io, () -> inclinacao)`; `passo()` = `sub.periodic(); fisica.update(DT, 12.0, inclinacao)`):
  - `casoDoBotaoB`: carro em −0.24 (`setAlturaMetros(0.24 × ELEV_METROS_POR_ROTACAO)`), inclinação 0, habilitado, `setObjetivo(-1)`, rodar 2 s → `noObjetivo()` e `|getPosicao() + 1| < 0.5`.
  - `casoDaMatriz3EmPeEDeitada`: do fundo, objetivo −20.025, inclinação 0, 3 s → `noObjetivo()`; repetir com inclinação 90.
  - `deitadaNaoSobeSozinho`: carro em −10, inclinação 90, habilitado sem mudar o objetivo, 2 s → posição varia menos de 0.3.
  - `elevatorCmdTermina`: agendar `new Elevator_CMD(sub, -20.025)` com o `CommandScheduler` e rodar 3 s → comando terminou.
  - Em `ElevatorSimulationTest`: `deitadoOPesoNaoPuxa`: altura 0.2, inclinação 90, tensão 0, 1 s → altura varia menos de 0.005 m.
- [ ] **Step 2:** Run `./gradlew test --tests "*Elevator*"` → FAIL (assinatura nova de `update`).
- [ ] **Step 3:** Change `ElevatorSimulation`: `ElevatorSim` com `simulateGravity = false`; o peso entra como tensão equivalente subtraída da entrada: `DCMotor.getNEO(2).getVoltage(ELEV_MASSA_KG × 9.81 × cos(inclinação) × ELEV_RAIO_COROA_M / ELEV_REDUCAO, 0)`. Atualizar o javadoc.
- [ ] **Step 4:** Update `RobotSim.update` e `ElevatorSimulationTest`.
- [ ] **Step 5:** Run `./gradlew test` → todos passam.
- [ ] **Step 6:** Commit `Simulação do elevador com a inclinação da torre; testes do B e da Matriz 3`.

### Task 4: Caracterização de kS e kG

**Files:**
- Create: `src/main/java/frc/robot/commands/ElevatorCaracterizacao_CMD.java`
- Modify: `src/main/java/frc/robot/RobotContainer.java` (`SmartDashboard.putData("Elevator/Caracterizar", new ElevatorCaracterizacao_CMD(ElevatorSub, () -> InclinerConstants.anguloFisico(InclinerSub.getAnguloGraus())))`)
- Test: `src/test/java/frc/robot/commands/ElevatorCaracterizacao_CMDTest.java`

**Interfaces:**
- Consumes: Task 2 (`setTensaoManual(Double)`, `getVelocidade()`, `getPosicao()`), Task 3 (sim para o teste).
- Produces: `ElevatorCaracterizacao_CMD(Elevator_Sub, DoubleSupplier inclinacaoFisicaGraus)`; `static double[] calcular(double subirV, double descerV)` → `{kS, kG}` com `kS = (subir − descer)/2`, `kG = (subir + descer)/2`, ambos medidos como "volts empurrando para cima" (positivo = para cima).

- [ ] **Step 1: Write the failing tests:**
  - `contaDoKsEKg`: `calcular(0.5, -0.1)` → `{0.3, 0.2}` (1e-9).
  - `caracterizacaoRecusaTorreInclinada`: inclinação 30 → o comando termina no primeiro ciclo sem chamar `setTensaoManual` com valor não nulo, e loga `Elevator/Caracterizacao/Estado = "Recusado: torre inclinada"`.
  - `naSimulacaoAchaOPesoDoModelo`: com a montagem de `ElevatorMalhaFechadaTest`, inclinação 0, rodar o comando até terminar (máx. 60 s) → kG medido dentro de 0.05 V da tensão de peso do modelo (`getVoltage(...)` da Task 3) e kS < 0.05 (a sim não tem atrito).
- [ ] **Step 2:** Run `./gradlew test --tests "*Caracterizacao*"` → FAIL.
- [ ] **Step 3:** Implement the command as a state machine: recusa se `inclinação > 10°`; `SUBINDO`: rampa de 0.25 V/s empurrando para cima até `getVelocidade() < -0.5` rot/s → guarda `subirV`; `DESCENDO`: rampa diminuindo o empurrão a 0.25 V/s até `getVelocidade() > 0.5` → guarda `descerV`; aborta se `|tensão| > 6` ou `getPosicao() < -20`; ao terminar (ou interromper) `setTensaoManual(null)`. Publica `Elevator/Caracterizacao/KS`, `KG`, `SubirV`, `DescerV`, `Estado` no Logger e no SmartDashboard.
- [ ] **Step 4:** Run `./gradlew test` → todos passam.
- [ ] **Step 5:** Commit `Elevador: caracterização de kS e kG pelo dashboard`.

### Task 5: Verificação final e documentação

**Files:**
- Modify: `docs/simulacao.md` (seção do elevador: inclinação na simulação, como rodar a caracterização)

- [ ] **Step 1:** Run `./gradlew build` → BUILD SUCCESSFUL, todos os testes passam.
- [ ] **Step 2:** Rodar a simulação (`./gradlew simulateJava`) brevemente e conferir no log que `Elevator/*` aparece. Se a GUI não estiver disponível, registrar que só os testes validaram.
- [ ] **Step 3:** Atualizar `docs/simulacao.md` e escrever no fim da spec, em "Para validar no robô", os nomes exatos do botão e das chaves do dashboard.
- [ ] **Step 4:** Commit `docs: elevador novo na simulação e caracterização`. **Não fazer deploy** sem o usuário pedir.
