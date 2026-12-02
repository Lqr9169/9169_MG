# Relatório de Energia do Robô — Design

Data: 2026-12-02 · Equipe 9169 · Repositório: 9169_MG

## Por que

A equipe percebeu **alto consumo de energia** no robô e quer entender **o que acontece
durante o uso**. A análise é feita **depois** do treino/partida, não ao vivo.
A equipe não sabe usar o AdvantageScope e quer algo **personalizado**, que entregue
respostas prontas em vez de uma ferramenta genérica de gráficos.

## Objetivos

1. O robô grava, em cada sessão, tudo que é preciso para entender o consumo.
2. Uma página web, onde se arrasta o arquivo de log, mostra um relatório pronto:
   - resumo da sessão (duração, tensão inicial/final/mínima, energia total em Wh,
     corrente média e pico);
   - **quem gastou mais energia**, por mecanismo (barras com %);
   - **alertas** com horário e contexto (o que mais estava ativo naquele momento);
   - gráfico de tensão e corrente total ao longo do tempo, com faixas de
     desabilitado / autônomo / teleop;
   - gráfico por mecanismo (corrente e temperatura), para investigar um alerta.

## Não-objetivos

- Monitoramento ao vivo durante a partida.
- Substituir o AdvantageScope para análise geral (odometria, visão etc.).
- Ler arquivos `.hoot` da CTRE (formato fechado).
- Comparar várias sessões entre si (pode vir depois; ver "Futuro").

## Anti-objetivos (seria fracasso mesmo funcionando)

- Exigir instalação de qualquer coisa no computador de quem lê o relatório.
- Relatório que só mostra gráficos crus, sem dizer onde está o problema.
- Logging que deixe o loop do robô lento (overruns de 20 ms) ou encha o roboRIO.

## Abordagens consideradas

| | Abordagem | Trade-off |
|---|---|---|
| **A (escolhida)** | **Página HTML única, arrasta-e-solta o `.wpilog`, leitura em JavaScript** | Zero instalação, roda offline em qualquer computador/celular, pode ir para GitHub Pages. Quem mantiver precisa de JS. |
| B | Script Python que gera HTML | Python é fácil para alunos, mas exige instalar Python + libs em cada máquina. |
| C | App desktop Java | Mesma linguagem do robô, mas interface gráfica Java é muito mais trabalho sem ganho. |

A equipe escolheu **A**.

## Parte 1 — Código do robô (gravação)

Usar o logging nativo do WPILib (`DataLogManager` + `DriverStation.startDataLog`),
que grava `.wpilog` no pendrive do roboRIO (se houver) ou em `/home/lvuser/logs`.
**Não** usar AdvantageKit (está nos vendordeps mas exigiria reestruturar o código).

Criar uma classe nova `frc.robot.EnergyLogger` (chamada no `robotPeriodic`) que grava
a cada ciclo (50 Hz) com entradas `DoubleLogEntry` sob o prefixo `Energia/`:

- **Bateria/PDH** — o robô usa **PDH (REV, 24 canais)** (confirmado pela equipe).
  `new PowerDistribution(1, ModuleType.kRev)` — ID 1 é o padrão de fábrica; deixar
  o ID numa constante `Constants.PDH_ID` para ajuste fácil. Mapa canal→motor ainda
  não é conhecido: energia dos mecanismos usa a estimativa pelos motores.
  `Energia/Bateria/Tensao`, `Energia/PDH/CorrenteTotal`, `Energia/PDH/Canal/<n>`
  (array de correntes de todos os canais), `Energia/PDH/Temperatura`.
- **Brownout**: `RobotController.isBrownedOut()` e contador de brownouts.
- **Por motor**, nome legível + mecanismo:
  - TalonFX (swerve, IDs 10/11, 20/21, 30/31, 40/41): corrente de alimentação
    (supply), corrente do estator, tensão de alimentação, temperatura, duty cycle.
    Ler via `StatusSignal`s já disponíveis nos módulos do `CommandSwerveDrivetrain`.
  - SparkMax (13/14 elevador, 15/16 ângulo, 17/18 pivô, 19 manipulador):
    `getOutputCurrent()`, `getBusVoltage()`, `getAppliedOutput()`, `getMotorTemperature()`.
- **Velocidade** (decisão do builder-check): velocidade do encoder de cada motor
  (`getEncoder().getVelocity()` no SparkMax, velocidade do rotor no TalonFX), em
  `Energia/Motor/<nome>/Velocidade`, para o alerta de "travado".
- **Configuração real dos SparkMax** (decisão do builder-check): no início, ler de
  volta de cada SparkMax o limite de corrente e o modo idle via `configAccessor`
  e incluir no `Energia/Mapa`, para a página detectar motor sem configuração.
- **Contexto**: modo do robô já é gravado pelo `DriverStation.startDataLog`;
  adicionar o nome dos comandos ativos (`CommandScheduler` onCommandInitialize/
  onCommandFinish/onCommandInterrupt → `Energia/Comandos` string).
- **Mapa de mecanismos**: gravar uma vez, no início, uma string JSON
  `Energia/Mapa` com `{motor -> mecanismo, canal PDH se conhecido}`, para a
  página não precisar de configuração.

Manter as leituras do SmartDashboard que já existem.

## Parte 2 — Página do relatório

- Um arquivo `tools/relatorio-energia/index.html` (HTML + JS + CSS embutidos, sem
  build, sem npm). Biblioteca de gráficos embutida no próprio arquivo para
  funcionar offline.
- Lê o `.wpilog` no navegador (parser próprio do formato WPILOG v1.0, documentado
  em `wpiutil/doc/datalog.adoc`).
- Interface em **português**.

### Cálculos

- **Potência por motor** (W):
  - TalonFX: `tensão_alimentação × corrente_supply`.
  - SparkMax: `|applied_output| × bus_voltage × output_current` (aproximação da
    potência de entrada, pois o SparkMax mede a corrente do motor).
- **Energia** (Wh) = integral da potência no tempo (trapézios), por motor →
  somada por mecanismo. Energia total pela bateria = `tensão × corrente_total PDH`.
- Mecanismos: Tração swerve, Direção swerve, Elevador, Ângulo, Pivô, Manipulador,
  "Outros" (diferença entre o total do PDH e a soma dos motores — roboRIO, rádio,
  Limelight, perdas).

### Alertas (regras iniciais)

| Alerta | Regra |
|---|---|
| Queda de tensão | tensão < 7,5 V (aviso) / brownout (crítico) |
| Mecanismo travado / segurando força | corrente > 20 A por > 2 s com \|saída aplicada\| > 0,05 e \|velocidade\| < 50 RPM no motor |
| Par desequilibrado (elevador 13/14, ângulo 15/16) | correntes em módulo diferem > 2× (e > 10 A) por > 1 s. Compara só o módulo: os seguidores são invertidos (`follow(..., true)`), sinais opostos são normais |
| Motor sem configuração | limite de corrente lido do SparkMax diferente do esperado (40 A) — alerta fixo no topo |
| Motor no limite de corrente | corrente ≥ 95% do limite configurado por > 1 s |
| Temperatura alta | > 70 °C (aviso) / > 90 °C (crítico) |
| Pico total | corrente total PDH > 250 A |

Cada alerta mostra horário (mm:ss desde enable), modo, comandos ativos no momento
e um botão que leva ao gráfico daquele trecho. Limites ficam numa tabela no topo do
script, fáceis de ajustar.

### Esboço do relatório (aprovado na conversa)

Ordem das seções, de cima para baixo:

```
Sessão: 2026-12-02 treino 3        Duração: 2:31     Bateria: 12.9V → 11.4V
Energia total: 41 Wh   Corrente média: 68 A   Pico: 312 A

Quem gastou mais energia
  Tração swerve   ████████████████  52%
  Elevador        ██████            19%
  Direção swerve  ███               10%
  Pivô / Ângulo   ██                 8%
  Manipulador     ██                 7%  ...

Alertas
  ⚠ 1:42  Tensão caiu para 6.9V (elevador subindo + swerve acelerando)
  ⚠ 0:55  Pivô em 40 A por 6 s parado → travado contra algo?
  ⚠ Motor do manipulador chegou a 78 °C

[gráfico: tensão e corrente ao longo do tempo, com faixas de auto/teleop]
[gráficos por mecanismo: corrente e temperatura de cada motor]
```

### Uso

1. Pegar o `.wpilog` (pendrive do roboRIO ou baixar via Driver Station/SFTP).
2. Abrir `index.html` (local ou GitHub Pages da equipe).
3. Arrastar o arquivo → relatório aparece.
4. Botão "Imprimir/Salvar PDF" para registrar.

## Observação encontrada ao ler o código (fora do escopo, mas relevante)

`Pivo_Sub.Mrot2` (CAN 18) é criado mas **não recebe `configure(...)`** em
`Robot.robotInit`, então fica sem o limite de 40 A e sem modo brake configurado
pelo código. Isso pode contribuir para o alto consumo. A ferramenta deve deixar isso
visível; a correção é decisão da equipe.

Decisões tomadas por quem escreveu o design (podem ser revistas):
- **Pivô (17/18) fica fora do alerta de par desequilibrado**: ele é diferencial
  (cada motor tem saída própria: rotação ± inclinação), então correntes e sinais
  diferentes são esperados. Os dois motores ainda passam pelos alertas de
  travado, limite e temperatura individualmente.
- "Praticamente parado" = < 50 RPM no motor.

## Deixado para quem construir

- Estrutura interna do JS, escolha da biblioteca de gráficos (leve, embutível).
- Estilo visual, desde que siga a ordem e o conteúdo do esboço abaixo.
- Como obter os `StatusSignal`s dos TalonFX sem prejudicar a odometria.

## Futuro

- Comparar sessões (bateria A × B, antes × depois de mudança).
- Mapa de canais do PDH editável na página.
