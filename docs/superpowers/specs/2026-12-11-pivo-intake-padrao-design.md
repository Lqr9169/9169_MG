# Pivô e intake no padrão do inclinador: design

Data: 11/12/2026 · Branch: `feature/pivo-intake-padrao` (a partir do `main` em `cf41290`)

## Por que

A garra não segura a inclinação pedida. No log de 11/12 (sessão das 14:36, 31 apertos do B):
- o objetivo da inclinação era 15, mas, com o rolo puxando a peça, a garra ficou entre **40 e 70**;
- a saída de correção foi só de 3 a 4%.

A equipe confirmou que **isso não é esperado**.

Hoje o pivô usa um P puro em fração da bateria:
- Kp de 0,0025 por grau na inclinação, saída limitada a ±0,2;
- Kp de 0,0015 por grau na rotação, saída limitada a ±0,5.

Ele não tem compensação de peso, e rotação e inclinação dividem o mesmo Kp e o mesmo limite.

O intake também tem problemas:
- liga numa fração fixa da bateria;
- detecta a peça com uma leitura isolada de corrente ≥ 26 A;
- desliga o rolo depois de pegar;
- sem peça, deixa o B girando o rolo para sempre.

A equipe quer o pivô e o intake no **mesmo padrão do inclinador e do elevador**: volts, perfil, feedforward, camada IO do AdvantageKit, tudo no log e funcionando na simulação.

## O que é sucesso

- A garra chega na inclinação e na rotação pedidas e **fica lá** com o rolo puxando a peça. No B, fica dentro da tolerância de 15 durante a coleta.
- O B funciona **enquanto estiver apertado**:
  - soltar cancela e a garra volta;
  - se a peça entrar antes, a sequência termina sozinha e o rolo continua segurando a peça.
- A peça é detectada com a bateria cheia ou fraca, e o pico ao ligar o rolo não conta como peça.
- No AdvantageScope dá para ver objetivo, perfil, posição e as partes da tensão de rotação e de inclinação, além do estado do intake (`Puxando`, `ComPeca`, `Soltando`, `Parado`).

## Fora do escopo

- Sensores novos. **Não há encoder absoluto nem sensor de peça**, e não há batente (EQUIPE).
- Mudar os valores dos setpoints em `Constants` (`Inc_*`, `Rot*`) ou a unidade deles (graus da garra, como hoje).
- Mudar as sequências de pontuar (`sequential_OutTake`, `sequential_outTake_Auto`, `Absolute0`), além de trocar o motor do rolo para volts.
- Controle dentro do SparkMax.

## O que seria falha mesmo funcionando

- A garra passar do curso porque um objetivo, ou os gatilhos, não têm limite.
- O B travar a sequência quando a peça não vem.
- O rolo segurando a peça esquentar o motor (corrente alta parado por muito tempo).
- O autônomo `coleta` mudar de comportamento: ele não tem "botão apertado".

## Abordagens consideradas

| | Abordagem | Prós | Contras |
|---|---|---|---|
| **A (escolhida)** | Mesmo padrão do inclinador e do elevador: `PivotIO` + `PivotIOSpark`, dois `ProfiledPIDController` (rotação e inclinação) em volts, FF de atrito, peso e velocidade, limites; intake com `IntakeIO` em volts | Igual ao resto do robô; tudo no log; testável na simulação | Reescreve o `Pivot_Sub` e o `In_Out_Sub` |
| B | Consertar o `Pivot_Sub` atual: separar os ganhos, subir o Kp, somar o peso, limites, gravar o objetivo | Rápido | Padrão diferente; sem replay; difícil de simular |
| C | Posição dentro dos SparkMax (1 kHz) | Mais rígido contra a peça | Pouco visível no log; depende de configuração gravada; difícil de simular; a equipe já recusou para o elevador |

A equipe escolheu A.

## Decisões

### Referência (EQUIPE: sem encoder, sem batente)

- O robô **liga com a garra na posição 0** (inclinação 0, rotação 0). O código assume isso na partida, como hoje.
- Um botão no Elastic, **Pivo/ZerarAqui**, zera rotação e inclinação na posição atual. É para quando a garra está visivelmente na posição 0 e a leitura derivou.
- Sem batente, os **limites ficam no código**: o objetivo de cada eixo é cortado. *(minha decisão)* **Sem soft limits nos SparkMax**: no diferencial, um limite por motor cortaria combinações legítimas de rotação + inclinação.
- **Curso de cada eixo** (CÓDIGO, decidido pela equipe em 11/12): a faixa dos setpoints em uso, com 10° de folga para cada lado. O curso real não foi medido.
  - Inclinação: **−52 a +25**. Em uso vai de −42 (`Inc_Tower1`) a +15 (`Inc_Intake`).
  - Rotação: **−10 a 190**. Em uso vai de 0 (`Rot0`) a 180 (`Rot180`).

### Estrutura (espelho do inclinador)

- **`PivotIO`** (`@AutoLog`):
  - leituras dos dois motores: `posicaoRotacoes[2]`, `velocidadeRotacoesPorSeg[2]`, `tensaoAplicadaVolts[2]`, `correnteAmps[2]`, `temperaturaC[2]`;
  - métodos `setTensoes(voltsA, voltsB)` e `zerarEncoders()`;
  - vazia no replay.
- **`PivotIOSpark`**: SparkMax 17 (A) e 18 (B). A configuração sai do `Robot.robotInit` e vem para cá:
  - brake e limite de corrente;
  - configure protegido, com aviso no Driver Station.

  Mantém `motorA()` e `motorB()` para o `EnergyLogger` e a simulação.
- **`PivotConstants`**: no estilo do `InclinerConstants`, com a origem de cada número (CAD, EQUIPE, CÓDIGO, ESTIMATIVA). As reduções ficam como hoje (`PivotGearBoxA/B`).
- **`Pivot_Sub(PivotIO, DoubleSupplier anguloInclinadorFisicoGraus)`**:
  - API: `setRotacao(graus)`, `setInclinacao(graus)`, `getRotacao()`, `getInclinacao()`, `rotacaoNoObjetivo()`, `inclinacaoNoObjetivo()`, `zerarAqui()`;
  - continua expondo `rotAtual` e `incAtual`, ou getters equivalentes, para o `ComponentesLogger` e o modelo 3D;
  - as contas ficam as de hoje: `rotação = (A + B) / 2` e `inclinação = (B − A) / 2`.
- **`Tilt_CMD` / `Rotation_CMD`**: `initialize` chama `setInclinacao` / `setRotacao`, e `isFinished` usa `inclinacaoNoObjetivo()` / `rotacaoNoObjetivo()`.

### Controle do pivô (a cada 20 ms, habilitado)

Cada eixo (rotação e inclinação) tem seu próprio perfil e seu próprio PID, com ganhos separados:

```
voltsRot = PIDrot(rotação → perfilRot) + kSrot·sinal + kVrot·velPerfilRot
voltsInc = PIDinc(inclinação → perfilInc) + kSinc·sinal + kVinc·velPerfilInc + peso(inclinação, inclinador)
voltsA   = voltsRot − voltsInc
voltsB   = voltsRot + voltsInc
```

Cada `voltsA` e `voltsB` é limitado a ±`TENSAO_MAX`. O limite é **proporcional**: se um dos dois passa do limite, os dois são reduzidos na mesma razão, para não distorcer a mistura de rotação e inclinação.

- **Peso da garra:** o termo `peso` é `kG × cos(ângulo da garra em relação ao chão)`. Esse ângulo combina a inclinação da garra com o ângulo físico da torre, que vem do inclinador. Hoje o kG é desconhecido: **começa em 0** (ESTIMATIVA), e o termo e o sinal ficam prontos para ajustar no robô.

  Se o peso, a combinação ou o sinal não puderem ser definidos com segurança a partir do CAD e do `ModeloRobo`, o builder deixa o termo desligado e documenta. O que segura a garra contra a peça é o PID com ganho certo.
- **kS:** age também **parado com erro acima de uma banda morta**, como no elevador (o caso do B: a peça empurra e o P sozinho não vence).
- **Ganhos iniciais** (conta, a confirmar no robô):
  - kP na inclinação: forte o bastante para ~4 V com 10° de erro, para segurar contra a peça;
  - kP na rotação: começa no equivalente ao atual × 12;
  - kV: pelo NEO livre e a redução (`12 / (5676/60 / redução × 360)` V por °/s).
- **Desabilitado:** o objetivo vira a posição atual. Ao habilitar, o perfil recomeça parado.
- **Limites do objetivo:** cortados nos limites de cada eixo. **Os gatilhos** continuam ajustando a inclinação, mas dentro do limite e com velocidade limitada.

### Intake

- **`IntakeIO`** (`@AutoLog`): `posicaoRotacoes`, `velocidadeRotacoesPorSeg`, `tensaoAplicadaVolts`, `correnteAmps`, `temperaturaC`, e o método `setTensao(volts)`. A implementação real é o `IntakeIOSpark`, com o SparkMax 19.
- **`In_Out_Sub`** passa a trabalhar em **volts**:
  - as constantes `Speed_*` viram tensões equivalentes (fração × 12 V), com nomes `Tensao_*`. `Intake_CMD` e `OutTake_CMD` passam a receber volts. Quem chama (`RobotContainer`, `NamedCommandsRegistry`, sequências, `Absolute0`) só troca a constante. *(minha decisão)*
  - o campo `corrente` e a chave `Robot/In_Out/Corrente` continuam.
- **Peça detectada:** corrente ≥ `LIMITE_PECA_AMPS` **por `TEMPO_PECA_S` seguidos**, contando só depois de `TEMPO_IGNORAR_PARTIDA_S` desde que o rolo ligou. Ponto de partida: 26 A, 0,1 s e 0,25 s, a ajustar com o log.
- **Segurar:** depois de pegar, o rolo fica em `TENSAO_SEGURAR` (o equivalente ao `Speed_Hold` de hoje, ~2,4 V), com limite de corrente baixo. *(minha decisão)* Isso é um estado do `In_Out_Sub` ("tem peça"). O comando padrão do subsistema aplica a tensão de segurar enquanto o estado vale. O estado:
  - acaba quando um comando de soltar roda, ou no reset (`Absolute0`);
  - continua depois de desabilitar e habilitar de novo;
  - desabilitado, o motor não recebe tensão.
- **Estados no log:** `Puxando`, `ComPeca`, `Soltando` e `Parado`.

### Botão B e autônomo

- **Teleop:** `joystick.b().whileTrue(...)`. A sequência:
  1. elevador;
  2. rotação + inclinador;
  3. rolo puxa + garra inclina, até a peça;
  4. segura;
  5. volta à posição de transporte.

  Soltar o B **antes da peça** cancela: o rolo para e a garra e o inclinador voltam à posição de transporte. A posição de transporte é a do fim da sequência: `Ang_Default`, `Inc_Default` e `Rot0`. Soltar **depois da peça** não interrompe a volta.

  *(minha decisão)* Na prática:
  - o `whileTrue` cobre só a parte "até a peça";
  - a volta é agendada como um comando próprio, ao terminar ou ao ser cancelado (`finallyDo` / `handleInterrupt`);
  - o botão solto não a cancela.
- **Autônomo `coleta`:** fica com "até a peça" e ganha **tempo limite** (ESTIMATIVA: 3 s), porque não há botão. O `segura` continua existindo.

### Log

- Sob `Pivo/`: `Rotacao/` e `Inclinacao/`, cada um com `Objetivo`, `Perfil`, `Posicao`, `TensaoPID`, `TensaoAtrito`, `TensaoPeso` (só inclinação), `TensaoVelocidade` e `Estado`; mais `TensaoA` e `TensaoB`.
- Sob `Intake/`: `Estado`, `Corrente` e `TensaoPedida`.
- As chaves `Robot/Pivot/RotacaoAtual`, `Robot/Pivot/InclinacaoAtual` e `Robot/In_Out/Corrente` **continuam** (o Elastic usa).

### Simulação

- A `PivotSimulation` passa a receber as tensões pelo IO, e ganha uma carga externa opcional na inclinação para simular a peça empurrando.
- A simulação do intake mantém a "peça entra" de hoje (`Sim/TemPeca`).

### Testes (JUnit, como os do inclinador e do elevador)

- **Subsistema com IO falso:**
  - mistura A/B (só rotação → A = B; só inclinação → A = −B);
  - limite proporcional preserva a razão;
  - objetivo cortado nos limites;
  - desabilitado segura a posição;
  - `zerarAqui` zera;
  - kS age com erro parado acima da banda morta.
- **Malha fechada com a simulação:** com uma carga empurrando a inclinação, a garra fica dentro da tolerância de 15. Rotação 0 → 180 → 0 chega e o comando termina.
- **Intake:**
  - pico de corrente nos primeiros 0,25 s não conta;
  - corrente alta por 0,1 s conta;
  - depois de pegar, a tensão vira a de segurar;
  - **B solto antes da peça cancela e o rolo para.**

## Fica a cargo de quem implementar

- Valores exatos da banda morta do kS, das tolerâncias (hoje: 3° na inclinação, 5° na rotação; manter se os testes passarem) e do perfil (velocidade e aceleração, ESTIMATIVA).
- Organização interna das constantes e nomes privados.
- Se o termo de peso entra ligado ou fica em kG = 0 (ver "Peso da garra").

## Para validar no robô

1. Ligar o robô com a garra na posição 0. Conferir no Elastic que rotação e inclinação mostram ~0.
2. Apertar e segurar o B com peça: a garra fica perto de 15 com o rolo puxando, a sequência termina e a peça fica presa.
3. Apertar o B e soltar sem peça: o rolo para e a garra volta.
4. A, X, Y e tower: a garra chega e as sequências seguem.
5. Ajustar o kP de inclinação e o kG olhando `Pivo/Inclinacao/` no AdvantageScope.
