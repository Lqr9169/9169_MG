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
| **3D Field** | `DriveState/Pose` (robô) e `Sim/Componentes` (partes móveis) | o robô no campo; com o modelo 3D do CAD (próximo passo), as partes se mexem |
| **Line Graph** | `SmartDashboard/Robot/Elevator/Position`, `SmartDashboard/Robot/Incliner/Angle`, `SmartDashboard/Robot/In_Out/Volts`, `Sim/Bateria` | posição × tempo, para ver se o PID chega no alvo, passa do ponto ou oscila |
| **Swerve** | `DriveState/ModuleStates` e `DriveState/ModuleTargets` | as rodas |

## Peça no intake

- Coletando (saída > 0,3) por 0,25 s, a peça "entra": a roda trava, a corrente sobe até 40 A e o
  `Intake_CMD` termina como no robô (≥ 39 A).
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
| `INC_EIXO_ALTURA_M` | 0,30 m | altura do eixo do inclinador com o elevador no fundo (só visual) |
| `PIVO_INERCIA` | 0,02 kg·m² | CAD da garra (momento de inércia em torno do eixo) |
| `INTAKE_REDUCAO`, `INTAKE_INERCIA`, `INTAKE_TEMPO_PEGAR_S` | 1, 0,0005, 0,25 s | redução do intake e tempo real para a peça entrar |

Os testes (`bash ./gradlew test`) conferem os sentidos e as unidades de cada mecanismo.
Rode-os depois de mudar a física.
