# Elevador no padrão do inclinador — design

Data: 11/12/2026 · Branch de partida: `claude/kind-pascal-17i6rz`

## Por que

O controle atual do elevador é um P puro (`kP = 0,039`, saída −1..1, rampa e limite ±0,7).
Perto do objetivo, o P dá pouca saída e não vence o atrito parado, então o elevador para
antes de chegar. O `Elevator_CMD` só termina com erro ≤ 0,5 rotação e fica esperando para
sempre, travando a sequência inteira. Isso foi visto nos logs de 11/12:

- **Botão B (coleta):** elevador parado em −0,24 com objetivo −1. Uma saída de 3% não moveu
  o elevador, e o B não fazia nada. Hoje está remendado com `.withTimeout(1.5)` em `sequential_Intake`.
- **Matriz 3:** objetivo −20,03, parou em −19,40 (erro 0,63). A sequência de pontuar ficou presa
  até alguém apertar o reset (Absolute0).

A equipe quer o elevador no mesmo padrão do inclinador: controle em volts, perfil de
movimento, feedforward, camada IO do AdvantageKit, tudo visível no AdvantageScope e
funcionando na simulação.

## O que é sucesso

- O elevador chega em todos os setpoints atuais (`Elev_Default`, `Elev_Tower*`, `Elev_Mat*`)
  dentro da tolerância, com qualquer inclinação da torre, e o `Elevator_CMD` termina.
- Sem tranco ao habilitar, sem passar do objetivo de forma visível.
- No AdvantageScope dá para ver objetivo, perfil, posição e as partes da tensão (PID, atrito,
  peso, velocidade) para entender qualquer problema.

## Fora do escopo

- Mudar as sequências de comandos (`sequential_*`, `Absolute0`) ou seus tempos limite. O
  `.withTimeout(1.5)` do B fica como rede de segurança.
- Mudar os valores dos setpoints em `Constants`.
- Controle dentro do SparkMax (MAXMotion).

## O que seria falha mesmo funcionando

- Feedforward de peso que empurra o carro com a torre deitada: lá o peso não age no trilho.
- Trocar a unidade dos setpoints e obrigar a equipe a reaprender os números.
- O elevador descer com força contra o fundo, ou subir além do topo, por erro de sinal ou
  de encoder.

## Abordagens consideradas

| | Abordagem | Prós | Contras |
|---|---|---|---|
| **A (escolhida)** | Controle no roboRIO, igual ao inclinador: `ElevatorIO` + `ElevatorIOSpark`, `ProfiledPIDController`, volts, FF = atrito + peso × cos(inclinação) + velocidade | Mesmo padrão do inclinador; tudo no log; testável na simulação | Laço a 50 Hz (suficiente aqui) |
| B | MAXMotion no SparkMax (1 kHz), roboRIO manda objetivo + termo de peso | Laço mais rápido | Padrão diferente; difícil de ver no log e de simular; depende de configuração gravada no SparkMax (o 15 já recusou parâmetros) |
| C (descartada) | `ElevatorFeedforward` da WPILib com kG constante | Simples | Empurra o carro para cima com a torre deitada |

A equipe escolheu A.

## Decisões

**Unidades.** Setpoints e posição continuam em **rotações do motor, negativo = sobe**, como
hoje. Os números de `Constants` não mudam. A conversão para metros
(`SimConstants.ELEV_METROS_POR_ROTACAO`, 1,27 cm por rotação) só entra no modelo 3D e na
simulação.

**Estrutura (espelho do inclinador):**

- `ElevatorIO` (interface com `@AutoLog`): `fimDeCursoApertado`, `posicaoRotacoes`,
  `velocidadeRotacoesPorSeg`, `tensaoAplicadaVolts`, `correnteAmps[2]`, `temperaturaC[2]`.
  Métodos: `updateInputs`, `setTensao(volts)`, `zerarEncoder()`. Vazia no replay.
- `ElevatorIOSpark`: SparkMax 13 (líder) e 14 (seguidor, invertido) e fim de curso no DIO 1.
  A configuração dos dois SparkMax sai do `Robot.robotInit` e vem para cá, como no
  inclinador: brake, limite de corrente, `follow`, configure protegido com aviso no Driver Station.
  Mantém `lider()`, `seguidor()` e `fimDeCurso()` para o EnergyLogger e a simulação.
- `Elevator_Sub(ElevatorIO, DoubleSupplier inclinacaoFisicaGraus)`: recebe a inclinação da
  torre (0 = em pé, 90 = deitada; vem de `InclinerConstants.anguloFisico` do ângulo do
  inclinador). API pública: `setObjetivo(rot)`, `getObjetivo()`, `getPosicao()` (nome mantido,
  usado pelo modelo 3D e pelo inclinador), `noObjetivo()`.
- `Elevator_CMD`: `initialize` → `setObjetivo`; `isFinished` → `noObjetivo()`. Deixa de ler o
  encoder direto.

**Controle (a cada 20 ms, habilitado):**

```
volts = PID(posição → perfil)
      + kS × sinal(velocidade do perfil, ou do erro quando o perfil já parou)
      + kG × cos(inclinação física) × (sinal de "subir")
      + kV × velocidade do perfil
limitado a ±TENSAO_MAX
```

- **Sinal:** subir = tensão negativa, como no código atual. O termo de peso entra como
  **−kG × cos(inclinação física)**. Passando de 90° (intake em ~92°), o cos fica um pouco
  negativo e o termo empurra levemente para baixo, o que é fisicamente certo. *(minha decisão)*
- **Inclinador sem sensor** (`FonteAngulo.NENHUMA`): usa o último ângulo conhecido para o
  termo de peso. *(minha decisão)*
- O kS também age **parado com erro acima de uma pequena banda morta**. Era exatamente o
  caso do B e da Matriz 3: o perfil já terminou, sobra erro, e o P sozinho não vence o atrito.
  Sem essa banda morta, o kS faria o carro tremer em volta do objetivo.
- Desabilitado: o objetivo vira a posição atual, como no inclinador. Ao habilitar, o perfil
  recomeça de onde o carro está, parado.
- `TENSAO_MAX` ≈ 8,4 V, o equivalente ao ±0,7 que o Rubem escolheu.

**Fim de curso (DIO 1, `false` = apertado):**

- Apertado → zera o encoder.
- Apertado → corta só a tensão que empurra para baixo (positiva). A que sobe passa.
- Muda o comportamento atual: hoje o código força `setpoint = Elev_Default` a cada ciclo com
  o fim de curso apertado. Isso some, porque sobrescrevia o objetivo que o comando tinha acabado de pedir.
  *(minha decisão; avisar o Rubem)*

**Limites:** objetivo limitado a `[−22, 0]` rotações. Embaixo é o fim de curso (0). Em cima,
**−22**, decidido pela equipe em 11/12: fica logo acima da Matriz 3 (−20,03), o setpoint mais
alto em uso. O curso real do carro não foi medido; a simulação usa 0,40 m (≈ −31,5 rot).
Passando de −22, corta só a tensão que sobe (mais negativa).

**Ganhos iniciais (conta, a confirmar no robô):**

- kG ≈ 0,2 V: peso 7,2 kg, coroa 18T #25, 9:1, 2 NEO. O log confirma ~2% de saída segurando
  em −19,4 com a torre a ~45° reais.
- kS: medido no robô com o modo de caracterização (abaixo). Começa em 0,3 V.
- kV pelo NEO livre: 12 V / (5676 rpm / 60) ≈ 0,127 V por rot/s.
- kP em volts por rotação: começa em 0,039 × 12 ≈ 0,47. Ajuste no robô.
- Perfil: velocidade e aceleração máximas como ESTIMATIVA. Ponto de partida ~60 rot/s e
  ~200 rot/s², ajustar para ficar próximo da velocidade atual com saída 0,7 e rampa 3/s.

**Caracterização de kS e kG (modo de teste):** um comando disparado pelo
Elastic/SmartDashboard, com o robô habilitado e a **torre em pé**:

1. sobe a tensão devagar (~0,25 V/s) até o carro começar a subir e grava essa tensão;
2. desce a tensão até o carro começar a descer e grava essa tensão;
3. kS = (subir − descer)/2 e kG = (subir + descer)/2.

Resultado no log e no dashboard. Para sozinho se passar de um limite de tensão ou de curso.

**Log:** os mesmos nomes do inclinador sob `Elevator/`: `Objetivo`, `Perfil`, `Posicao`,
`TensaoPID`, `TensaoAtrito`, `TensaoPeso`, `TensaoVelocidade`, `TensaoPedida`, `Estado`
(Desabilitado / Controlando / NoFimDeCurso / NoTopo) e `FimDeCurso`. Continua publicando
`Robot/Elevator/Position` e `Robot/Elevator/LimitSwitch`, que o Elastic já usa.

**Simulação:** a `ElevatorSimulation` passa a considerar a inclinação. Gravidade da
`ElevatorSim` desligada, com o peso aplicado como força × cos(inclinação). O `RobotSim` já
passa a altura ao inclinador; agora passa também o ângulo ao elevador.

**Testes (JUnit, como os do inclinador):**

- subsistema com IO falso: limites, fim de curso zera e corta só a descida, desabilitado
  segura a posição, kG proporcional ao cos da inclinação (zero deitada), kS age com erro
  parado acima da banda morta;
- malha fechada com a simulação: chega em −1 saindo de −0,24 (o caso do B) e em −20,03
  (Matriz 3) com a torre em pé e deitada, e o `Elevator_CMD` termina.

## Fica a cargo de quem implementar

- Valores exatos da banda morta do kS e da tolerância de "chegou" (hoje 0,5 rot; manter se
  os testes passarem).
- Como quebrar a dependência circular na construção (inclinador usa a altura do elevador, e
  o elevador usa o ângulo do inclinador). Sugestão: lambdas lidas depois de tudo criado.
- Detalhes de nomes internos e organização das constantes (`ElevatorConstants`, no estilo de
  `InclinerConstants`, com origem de cada número: CAD, EQUIPE, CÓDIGO, ESTIMATIVA).

## Para validar no robô

1. Rodar a caracterização com a torre em pé e colocar kS e kG medidos nas constantes.
2. Testar B, A, X, Y e tower: o elevador chega e as sequências seguem sem travar.
3. Conferir com a torre deitada (intake) que o carro não sobe sozinho.
4. Botão no Elastic: **Elevator/Caracterizar** (com o robô habilitado e a torre em pé).
5. Chaves do resultado no dashboard, em `Elevator/Caracterizacao/`: `Estado`, `KS`, `KG`,
   `SubirV` e `DescerV`. Estados possíveis: "Concluído", "Recusado: torre inclinada" (torre
   acima de 10°), "Abortado: limite de tensão ou de curso" (acima de 6 V ou perto de −20 rot).
