# Pivô e intake no padrão do inclinador: plano de implementação

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** a garra (pivô diferencial) segura a inclinação e a rotação pedidas com controle em volts, perfil e feedforward. O intake trabalha em volts, detecta a peça com confiança e a segura. O B funciona enquanto estiver apertado.

**Architecture:** espelho do inclinador e do elevador.
- **Pivô:** `PivotIO` (AdvantageKit, `@AutoLog`) com `PivotIOSpark` (SparkMax 17 e 18), e `Pivot_Sub` com dois `ProfiledPIDController` (rotação e inclinação) em coordenadas diferenciais, misturados em tensão para A e B.
- **Intake:** `IntakeIO` com `IntakeIOSpark` (SparkMax 19). O `In_Out_Sub` guarda o estado "tem peça" e um comando padrão segura a peça.
- **B:** `whileTrue` na parte "até a peça". A volta para o transporte é agendada à parte.

**Tech Stack:** Java 17, WPILib 2025, REVLib (SparkMax), AdvantageKit, JUnit 5. Build: `JAVA_HOME=/c/Users/Public/wpilib/2026/jdk bash ./gradlew test`.

**Spec:** `docs/superpowers/specs/2026-12-11-pivo-intake-padrao-design.md`

## Global Constraints

- Setpoints e posições da garra em **graus da garra**, com os mesmos sinais de hoje: `rotação = (A + B) / 2`, `inclinação = (B − A) / 2`, ângulo de cada lado = `posição do motor / PivotGearBoxX × 360`. Os valores `Inc_*`, `Rot*` e `Ang_*` de `Constants` **não mudam**.
- **Limites do objetivo:**
  - inclinação **[−52, +25]**;
  - rotação **[−10, 190]**;
  - **sem soft limits** nos SparkMax 17 e 18.
- **Tensão:** A = voltsRot − voltsInc e B = voltsRot + voltsInc. Se `max(|A|,|B|) > TENSAO_MAX`, os dois são escalados pela mesma razão.
- **Referência:** a garra liga na posição 0. Botão no dashboard **`Pivo/ZerarAqui`**.
- **Chaves que continuam:** `Robot/Pivot/RotacaoAtual`, `Robot/Pivot/InclinacaoAtual`, `Robot/In_Out/Corrente` e `Robot/In_Out/Position`.
- **Chaves novas:**
  - sob `Pivo/Rotacao/` e `Pivo/Inclinacao/`: `Objetivo`, `Perfil`, `Posicao`, `TensaoPID`, `TensaoAtrito`, `TensaoVelocidade` e `Estado`; `TensaoPeso` só na inclinação;
  - `Pivo/TensaoA` e `Pivo/TensaoB`;
  - `Intake/Estado`, com os valores `Puxando`, `ComPeca`, `Soltando` e `Parado`;
  - `Intake/TensaoPedida`.
- **Intake em volts:** as constantes `Speed_*` viram `Tensao_*` = fração × 12, e `Intake_CMD` e `OutTake_CMD` recebem volts.
- **Peça:** corrente ≥ 26 A por 0,1 s seguidos, contando só após 0,25 s do rolo ligado. Para segurar: `Tensao_Hold` (0,2 × 12 = 2,4 V).
- **kG** do pivô começa em **0**: o termo existe, mas fica desligado.
- Constantes com origem: CAD, EQUIPE, CÓDIGO ou ESTIMATIVA (como `InclinerConstants`).
- Comentários e nomes em português, como no resto do código.
- **Nunca rodar `gradlew deploy`.** Commit ao fim de cada tarefa, no branch `feature/pivo-intake-padrao`.

## Review Focus

1. **Rotação e inclinação pedidas juntas, perto do limite de tensão.** A mistura escalada tem de manter a razão entre A e B. Teste na Tarefa 2.
2. **Gatilhos segurados por segundos.** O objetivo para no limite (−52 / +25) e não acumula além. Teste na Tarefa 2.
3. **B solto no meio da coleta, sem peça.** O rolo para, a garra e o inclinador voltam ao transporte e nada fica girando. Teste na Tarefa 5.
4. **Pico de corrente ao ligar o rolo.** Não conta como peça. Teste na Tarefa 4.
5. **Habilitar depois de desabilitado, com a garra movida à mão.** Sem tranco: o objetivo é a posição atual. Teste na Tarefa 2.

---

### Tarefa 1: camada IO e constantes do pivô

**Files:**
- Create: `src/main/java/frc/robot/subsystems/Manipulator/Pivot/PivotIO.java`, `PivotIOSpark.java`
- Modify: `src/main/java/frc/robot/subsystems/Manipulator/Pivot/PivotConstants.java`, `src/main/java/frc/robot/Robot.java` (tirar a config do Pivot1 e do Pivot2)
- Test: `src/test/java/frc/robot/simulation/PivotIOSparkTest.java`

**Interfaces:**
- Produces:
  - `PivotIO.PivotIOInputs`, com `double[] posicaoRotacoes`, `velocidadeRotacoesPorSeg`, `tensaoAplicadaVolts`, `correnteAmps` e `temperaturaC`, todos com 2 posições [A, B];
  - `PivotIO`: `updateInputs(PivotIOInputs)`, `setTensoes(double voltsA, double voltsB)` e `zerarEncoders()`, todos `default` vazios;
  - `PivotIOSpark`: construtores `PivotIOSpark()` (IDs 17 e 18) e `PivotIOSpark(int idA, int idB)` (testes); métodos `SparkMax motorA()`, `motorB()` e `close()`.
- `PivotConstants`:
  - mantém `Inc_Up`, `Inc_Down`, `PivotGearBoxA` e `PivotGearBoxB`;
  - novos: `INC_MIN_GRAUS = -52`, `INC_MAX_GRAUS = 25`, `ROT_MIN_GRAUS = -10`, `ROT_MAX_GRAUS = 190`, `TENSAO_MAX = 10.0`, `LIMITE_CORRENTE = 40`;
  - ganhos `KP_INC`, `KP_ROT`, `KS_INC`, `KS_ROT`, `KV_INC`, `KV_ROT`, `KG_INC = 0`;
  - perfis `VEL_MAX_INC`, `ACEL_MAX_INC`, `VEL_MAX_ROT`, `ACEL_MAX_ROT`;
  - `TOLERANCIA_INC_GRAUS = 3`, `TOLERANCIA_ROT_GRAUS = 5`, `BANDA_MORTA_KS_GRAUS`;
  - `static double grausDoMotor(double rotacoesMotor, double reducao)` = rot / reducao × 360.

  Valores iniciais:
  - `KP_INC` dá ~4 V com 10° de erro (0,4 V/°);
  - `KP_ROT` = 0,0015 × 12;
  - `KV` = 12 / (5676 / 60 / redução × 360);
  - perfis e kS como ESTIMATIVA.

- [ ] **Passo 1: testes que falham**, em `PivotIOSparkTest`:
  - `setTensoesAplicaCadaLado`: `setTensoes(3, -3)` → após `updateInputs`, `tensaoAplicadaVolts` ≈ {3, −3} (simulação REV com bateria 12 V);
  - `zerarEncodersZeraOsDois`: posição dos dois lados = 0.
- [ ] **Passo 2:** `bash ./gradlew test --tests '*PivotIOSparkTest'`. Esperado: FALHA de compilação.
- [ ] **Passo 3: implementar.**
  - Config: brake, `smartCurrentLimit(LIMITE_CORRENTE)` e **sem soft limits**.
  - `configure` com `ResetSafeParameters` / `PersistParameters` dentro de try/catch, com `Alert` de erro em caso de falha (igual ao `InclinerIOSpark`).
  - Tensão via `setVoltage`.
  - Tirar do `Robot.robotInit` os blocos "PIVOT CONFIG 1/2".
- [ ] **Passo 4:** rodar os testes. Esperado: PASSA.
- [ ] **Passo 5:** commit "Pivô: camada IO, constantes e SparkMax configurados no IO".

### Tarefa 2: Pivot_Sub com controle em volts e comandos

**Files:**
- Modify: `Pivot_Sub.java` (reescrever), `commands/Tilt_CMD.java`, `commands/Rotation_CMD.java`, `RobotContainer.java`, `ComponentesLogger.java`, `EnergyLogger.java`, `simulation/RobotSim.java` (só a ligação: `c.pivotHardware.motorA()` / `motorB()`)
- Test: `src/test/java/frc/robot/subsystems/Manipulator/Pivot_SubTest.java`

**Interfaces:**
- Consumes: Tarefa 1.
- Produces:
  - `Pivot_Sub(PivotIO io, DoubleSupplier anguloTorreFisicoGraus)`;
  - `setRotacao(double)` e `setInclinacao(double)`, com o objetivo cortado nos limites;
  - `ajustarInclinacao(double deltaGraus)`: soma ao objetivo, cortado;
  - `getRotacao()`, `getInclinacao()`, `getObjetivoRotacao()` e `getObjetivoInclinacao()`;
  - `rotacaoNoObjetivo()` e `inclinacaoNoObjetivo()`;
  - `zerarAqui()`;
  - `static double[] misturar(double voltsRot, double voltsInc, double max)`, que devolve {A, B} já escalado.
- `RobotContainer`:
  - `public final PivotIOSpark pivotHardware` (nulo no replay);
  - `PivotSub = new Pivot_Sub(io, () -> InclinerConstants.anguloFisico(InclinerSub.getAnguloGraus()))`, com o mesmo padrão de lambda do elevador;
  - os gatilhos (sem o bumper esquerdo) chamam `ajustarInclinacao(±1)` a cada ciclo, com `whileTrue` + `Commands.run`. A leitura do joystick **sai** de `Pivot_Sub.periodic`;
  - `SmartDashboard.putData("Pivo/ZerarAqui", Commands.runOnce(PivotSub::zerarAqui).ignoringDisable(true))`.
- `ComponentesLogger` usa `getRotacao()` e `getInclinacao()`.
- `EnergyLogger` usa `pivotHardware.motorA()` e `motorB()` se não for nulo.

- [ ] **Passo 1: testes que falham** (IO falsa como em `Elevator_SubTest`):
  - `misturaSoRotacao`: `misturar(4, 0, 10)` → {4, 4};
  - `misturaSoInclinacao`: `misturar(0, 3, 10)` → {−3, 3};
  - `misturaEscalaMantendoRazao`: `misturar(8, 6, 10)` → {2·10/14, 14·10/14} = {1,4286, 10};
  - `objetivoCortadoNosLimites`: `setInclinacao(80)` → `getObjetivoInclinacao() == 25`; `setRotacao(-90)` → −10;
  - `gatilhoNaoPassaDoLimite`: 500 × `ajustarInclinacao(1)` → objetivo 25;
  - `desabilitadoSeguraAPosicao`: IO com A = −10°, B = 10° (inclinação 10), desabilitado, `periodic()` → objetivo de inclinação 10 e tensões {0, 0};
  - `habilitarNaoDaTranco`: depois do caso acima, habilitar e rodar 1 ciclo → `|A|,|B| < 0,5`;
  - `kSAgeParadoComErro`: habilitado, objetivo de inclinação 15, posição 10 parada, depois de o perfil terminar → `|tensão de inclinação| ≥ KS_INC`; com erro abaixo de `BANDA_MORTA_KS_GRAUS`, o termo de atrito é 0;
  - `zerarAquiZera`: `zerarAqui()` → a IO recebeu `zerarEncoders()` e os objetivos ficam em 0.
- [ ] **Passo 2:** rodar. Esperado: FALHA.
- [ ] **Passo 3: implementar.**
  - Os ângulos A e B vêm de `grausDoMotor`.
  - `voltsInc = PID + kS·sinal(vel do perfil, ou do erro se o perfil parou e |erro| > banda) + kV·vel + KG_INC·cos(ângulo da garra em relação ao chão)`. Com `KG_INC = 0`, o termo é zero; deixar a conta comentada com o sinal a confirmar.
  - Desabilitado: objetivo = posição, `pid.reset(posição)` e tensão 0.
  - Gravar no log todas as chaves da Global Constraints.
  - `Tilt_CMD`: `initialize` chama `setInclinacao`, e `isFinished` usa `inclinacaoNoObjetivo()`. O mesmo no `Rotation_CMD`.
- [ ] **Passo 4:** `bash ./gradlew test`. Esperado: tudo PASSA.
- [ ] **Passo 5:** commit "Pivô: controle em volts com perfil e feedforward, limites e botão de zerar".

### Tarefa 3: simulação do pivô com carga e malha fechada

**Files:**
- Modify: `simulation/PivotSimulation.java`
- Test: `src/test/java/frc/robot/simulation/PivotMalhaFechadaTest.java` e ajustes em `PivotSimulationTest.java`, se quebrar

**Interfaces:**
- Produces: `PivotSimulation.setCargaInclinacaoVolts(double volts)`, que soma `−volts` ao lado A e `+volts` ao lado B. É uma carga equivalente que empurra a inclinação, como a peça.

- [ ] **Passo 1: testes que falham**, em `PivotMalhaFechadaTest` (padrão `ElevatorMalhaFechadaTest`):
  - `seguraQuinzeComAPecaEmpurrando`: habilitar, `setInclinacao(15)`, rodar 1,5 s; `setCargaInclinacaoVolts(3)` e rodar mais 2 s → `|inclinação − 15| ≤ 3` no fim;
  - `rotacaoVaiEVolta`: `Rotation_CMD(180)` agendado → termina em ≤ 3 s; depois `Rotation_CMD(0)` → termina em ≤ 3 s.
- [ ] **Passo 2:** rodar. Esperado: FALHA (`setCargaInclinacaoVolts` não existe).
- [ ] **Passo 3: implementar** a carga. Ajustar `KP_INC` ou `KS_INC` em `PivotConstants` só se o teste mostrar que o valor inicial não segura, e anotar no comentário da constante.
- [ ] **Passo 4:** `bash ./gradlew test`. Esperado: PASSA.
- [ ] **Passo 5:** commit "Simulação do pivô com carga na inclinação; testes de malha fechada".

### Tarefa 4: intake em volts, detecção da peça e segurar

**Files:**
- Create: `subsystems/Manipulator/Intake_OutTake/IntakeIO.java`, `IntakeIOSpark.java`
- Modify:
  - `In_Out_Sub.java`, `In_Out_Constants.java`;
  - `commands/Intake_CMD.java`, `commands/OutTake_CMD.java`;
  - quem chama: `RobotContainer`, `NamedCommandsRegistry`, `sequential_*`, `Absolute0`;
  - `Robot.java` (tirar a config do In_Out);
  - `EnergyLogger.java`, `simulation/RobotSim.java`, `simulation/IntakeSimulation.java` (comentário de 39 A → 26 A).
- Test: `src/test/java/frc/robot/subsystems/Manipulator/In_Out_SubTest.java`

**Interfaces:**
- Produces:
  - `IntakeIO.IntakeIOInputs` com `posicaoRotacoes`, `velocidadeRotacoesPorSeg`, `tensaoAplicadaVolts`, `correnteAmps` e `temperaturaC`; `setTensao(double)`;
  - `IntakeIOSpark()` (ID 19) e `IntakeIOSpark(int id)`, com `motor()` e `close()`;
  - `In_Out_Sub(IntakeIO io)`:
    - `puxar(double volts)`: estado `Puxando`, zera o tempo;
    - `soltar(double volts)`: estado `Soltando`, `temPeca = false`;
    - `parar()`;
    - `boolean pegouPeca()`: true a partir do ciclo em que a detecção confirma; muda para `ComPeca` e `temPeca = true`;
    - `boolean temPeca()`;
    - `limparPeca()`;
    - campo `corrente` mantido.
  - Comando padrão (registrado no construtor do `RobotContainer`): `Tensao_Hold` se `temPeca()`, senão 0.
  - `In_Out_Constants`:
    - `Tensao_Intake = 6.0`, `Tensao_Outtake = -7.2`, `Tensao_OuttakeT = -2.4`, `Tensao_Hold = 2.4`;
    - `LIMITE_PECA_AMPS = 26`, `TEMPO_PECA_S = 0.1`, `TEMPO_IGNORAR_PARTIDA_S = 0.25`.
- `Intake_CMD(In_Out_Sub, double volts)`: `initialize` → `puxar(volts)`; `isFinished` → `pegouPeca()`; `end` → não desliga se pegou (o comando padrão segura), senão `parar()`.
- `OutTake_CMD(In_Out_Sub, double volts)`: chama `soltar(volts)` e mantém o tempo de 0,2 s.
- `Absolute0` chama `limparPeca()`.

- [ ] **Passo 1: testes que falham** (IO falsa com corrente programável, um ciclo = 0,02 s):
  - `picoNaPartidaNaoConta`: puxar; corrente 40 A nos ciclos 1 a 5 (0,1 s), depois 13 A → `pegouPeca()` sempre false;
  - `correnteAltaSeguidaConta`: puxar; 13 A até 0,3 s e depois 30 A → false até completar 0,1 s seguidos, depois true;
  - `correnteAltaInterrompidaNaoConta`: 30 A por 0,06 s, 13 A, 30 A por 0,06 s → false;
  - `depoisDePegarSegura`: depois de pegar, o comando padrão manda `Tensao_Hold` à IO;
  - `soltarLimpaAPeca`: `soltar(-7.2)` → `temPeca()` false e tensão −7,2;
  - `desabilitadoSemTensao`: desabilitado com peça → a IO recebe 0, e `temPeca()` continua true.
- [ ] **Passo 2:** rodar. Esperado: FALHA.
- [ ] **Passo 3: implementar** e trocar todas as chamadas `Speed_*` → `Tensao_*`.
- [ ] **Passo 4:** `bash ./gradlew test`. Esperado: tudo PASSA, incluindo `IntakeSimulationTest` e `RobotSimTest`.
- [ ] **Passo 5:** commit "Intake: camada IO em volts, peça detectada com tempo e rolo segurando a peça".

### Tarefa 5: B enquanto apertado e autônomo `coleta`

**Files:**
- Modify: `commands/sequential_Intake.java`, `RobotContainer.java`, `NamedCommandsRegistry.java`
- Test: `src/test/java/frc/robot/simulation/ColetaTest.java`

**Interfaces:**
- Consumes: Tarefas 2 e 4.
- Produces:
  - `sequential_Intake.ateAPeca(...)`: só a parte até a peça (elevador → rotação + inclinador → rolo puxa + garra inclina até `pegouPeca`);
  - `sequential_Intake.voltarAoTransporte(...)`: inclinador `Ang_Default`, `Tilt_CMD(Inc_Default)` e `Rotation_CMD(Rot0)`, com os tempos limite de hoje (0,5 s em cada passo da garra). Se cancelado sem peça, o rolo para.
  - Teleop:

    ```java
    joystick.b().whileTrue(ateAPeca(...).finallyDo(() -> voltarAoTransporte(...).schedule()))
    ```

    Com a peça, `ateAPeca` termina sozinho, e o `finallyDo` agenda a volta, que não depende do botão.
  - Autônomo `coleta`: `ateAPeca(...).withTimeout(3.0).andThen(voltarAoTransporte(...))`, com os mesmos argumentos de hoje (`Rot180`).

- [ ] **Passo 1: testes que falham** (`RobotContainer` em simulação, ou os subsistemas com IOs simuladas como em `RobotSimTest`):
  - `soltarBSemPecaParaORolo`: agenda `ateAPeca` com finallyDo e cancela após 1 s → o rolo fica com tensão 0, o estado do intake é `Parado`, e em ≤ 2 s o objetivo de inclinação da garra é `Inc_Default`, o de rotação é `Rot0` e o do inclinador é `Ang_Default`;
  - `comPecaTerminaESegura`: `Sim/TemPeca` liberado; com a peça entrando, `ateAPeca` termina, `temPeca()` é true e a volta roda até o fim;
  - `autonomoDesisteEm3s`: sem peça, o comando do autônomo termina em ≤ 3,5 s e o rolo para.
- [ ] **Passo 2:** rodar. Esperado: FALHA.
- [ ] **Passo 3: implementar.** Remover o `.withTimeout(1.5)` do elevador só se o novo elevador já garantir que termina; senão, manter.
- [ ] **Passo 4:** `bash ./gradlew test`. Esperado: tudo PASSA.
- [ ] **Passo 5:** commit "Coleta: B enquanto apertado, volta ao transporte e tempo limite no autônomo".

### Tarefa 6: documentação

**Files:** Modify: `docs/simulacao.md`

- [ ] **Passo 1:** nova seção "Pivô e intake":
  - botão `Pivo/ZerarAqui`;
  - chaves `Pivo/...` e `Intake/Estado`;
  - B enquanto apertado;
  - como ajustar `KP_INC` e `KG_INC` olhando o log;
  - limites −52..25 e −10..190 (o curso real não foi medido).

  Na seção "Peça no intake", trocar "saída > 0,3" pelo critério novo.
- [ ] **Passo 2:** `bash ./gradlew test`. Esperado: PASSA.
- [ ] **Passo 3:** commit "docs: pivô e intake novos na simulação".
