# Comparação de Partidas — Design

Data: 2026-12-02 · Equipe 9169 · Repositório: 9169_MG
Complementa: `2026-12-02-relatorio-energia-design.md` (relatório de uma sessão, já feito).

## Por que

A equipe quer **perceber mudanças de comportamento dos subsistemas ao longo das partidas,
para prever e evitar problemas** antes que eles aconteçam em jogo (manutenção preditiva).
Exemplo real da equipe: **o motor do intake aquecia muito**. Um aumento gradual de
temperatura, de corrente ou de desequilíbrio entre partidas deve aparecer antes da falha.

## Objetivos

1. Na mesma página `tools/relatorio-energia/index.html`, ao arrastar **vários** `.wpilog`
   de uma vez, abrir o modo **Comparar partidas**.
2. Para cada sessão, calcular **indicadores de saúde comparáveis entre partidas**. Eles
   não dependem de quanto o robô foi usado (ver "Indicadores").
3. Mostrar no topo **"O que mudou"**: os indicadores fora do normal, em frases simples,
   do mais grave para o menos grave.
4. Mostrar cada indicador como uma linha ao longo das sessões, com a faixa normal
   sombreada, agrupados por subsistema.
5. Clicar numa sessão abre o relatório individual dela, que já existe.

## Não-objetivos

- Guardar histórico na página, no navegador ou na nuvem (a equipe escolheu arrastar os
  arquivos a cada vez).
- Separar várias partidas que estejam no mesmo arquivo: **1 arquivo = 1 ponto**.
- Previsão estatística sofisticada ou aprendizado de máquina.
- Mudar o código do robô (os dados que o `EnergyLogger` já grava são suficientes).

## Anti-objetivos (seria fracasso mesmo funcionando)

- Avisos demais: se tudo vira alerta, a equipe para de olhar. É preferível perder um
  aviso fraco a gerar ruído.
- Comparar totais de energia ou de corrente: eles dependem de quanto o mecanismo foi
  usado, não da saúde dele.
- Ficar lento ou travar o navegador com cerca de 30 arquivos de ~5 MB.
- Quebrar o modo de um arquivo só.

## Abordagens consideradas

| | Abordagem | Trade-off |
|---|---|---|
| **A (escolhida pela equipe)** | **Arrastar vários `.wpilog` de uma vez; a página compara na hora** | Simples, offline, nada guardado. A equipe precisa manter os logs numa pasta (o pendrive já faz isso). 30 arquivos levam alguns segundos. |
| B | A página guarda um histórico de resumos no navegador | Prático, mas só existe naquele computador e some se o navegador for limpo. |
| C | Histórico compartilhado na nuvem | Todos veem o mesmo histórico, mas depende de internet e deixa de ser um HTML offline. |

## Sessões

- **Ordem:** cronológica. A data vem da entrada `systemTime` do log (int64, µs desde
  1970), gravada pelo `DataLogManager` quando a Driver Station passa a hora. Sem ela, usa
  a data no nome do arquivo (`FRC_AAAAMMDD_HHMMSS…`). Sem nenhuma das duas, a ordem em
  que os arquivos foram arrastados.
- **Nome mostrado:** se o nome do arquivo trouxer a partida do FMS (por exemplo `_q12`,
  `_p3`, `_e5`), mostrar "Q12", "Treino 3", "Elim. 5"; senão, data e hora ("02/12 14:31").
- **Sessões que ficam fora da comparação:** menos de 20 s habilitado, ou log sem
  `Energia/Mapa`. Elas aparecem numa linha "ignoradas: …" com o motivo.

## Indicadores (por sessão, só com o robô habilitado)

Cada indicador só é calculado quando houver dados suficientes na sessão (mínimo indicado).
Se não houver, fica vazio naquela sessão (sem ponto na linha) e não conta para o normal.

| Subsistema | Indicador | Como calcular | Mínimo |
|---|---|---|---|
| Todos os SparkMax | **Corrente para segurar** | mediana de \|corrente\| quando \|velocidade\| < 50 RPM e \|saída\| > 0,02 | 2 s de amostras |
| Todos os motores | **Corrente em movimento** | mediana de \|corrente\| quando \|velocidade\| > 300 RPM | 2 s |
| Todos os motores | **Aquecimento** | temperatura máxima − temperatura no início da sessão (°C) | — |
| Todos os motores | **Temperatura máxima** (°C) | máximo da sessão | — |
| Pares (elevador 13/14, ângulo 15/16) | **Desequilíbrio** | mediana de \|I_a\| / \|I_b\| (maior ÷ menor) quando os dois > 5 A | 2 s |
| Tração swerve | **Módulo destoando** | para cada módulo: mediana da razão entre a corrente dele e a média dos 4 com o robô andando (média > 10 A) | 5 s |
| Intake (CAN 19) | **Tempo segurando peça** | segundos com \|corrente\| > 10 A, \|velocidade\| < 50 RPM e \|saída\| > 0,02 | — |
| Intake | **Corrente segurando peça** | mediana de \|corrente\| no estado acima | 1 s |
| Intake | **Coletas** | quantas vezes entrou no estado "segurando peça" (após ≥ 0,5 s fora dele) | — |
| Bateria | **Tensão mínima** (V) | mínimo habilitado | — |
| Bateria | **Resistência aparente** (mΩ) | inclinação da reta tensão × corrente total (mínimos quadrados) com o robô habilitado; mede bateria + cabos + conectores | 10 s com corrente variando > 50 A |
| Robô | **Eventos** | contagem de alertas do relatório individual por tipo (travado, limite, temperatura, brownout) | — |

O intake segue a mesma regra dos outros motores e ainda ganha os 3 indicadores próprios,
porque é o problema conhecido da equipe. A tabela de limites (`LIMITES`) ganha os números
acima (50 RPM, 300 RPM, 0,02, 10 A etc.) para ajuste fácil.

## O que é "fora do normal"

Para cada indicador, a sessão é comparada com o **normal**, calculado a partir das sessões
**anteriores** a ela:

- normal = mediana das anteriores; espalhamento = MAD (desvio absoluto mediano) × 1,4826;
- **fora do normal** quando o valor passa do normal + 3 × espalhamento **e** a diferença
  também passa de um mínimo absoluto por tipo (1 A para corrente, 5 °C para temperatura,
  0,15 no desequilíbrio, 3 mΩ na resistência, 0,3 V na tensão mínima, que é o único
  indicador em que "pior" é **menor**);
- só avalia quando houver **pelo menos 3 sessões anteriores** com aquele indicador;
- **tendência:** também avisa quando o indicador piora em **4 sessões seguidas** e a
  última está acima do normal, mesmo sem passar do limite.

Os avisos de "O que mudou" falam do **conjunto arrastado**, e a última sessão vem primeiro.
Exemplo: "Intake (CAN 19): aqueceu 41 °C em Q14; o normal é 22 °C (Q8–Q13)".
"Eventos" não usam essa regra: a contagem só aparece no gráfico.

## Tela do modo Comparar

```
Comparar partidas: 12 sessões (02/12 09:10 → 02/12 17:45)   [ignoradas: 2 — curtas]

O que mudou
  ⚠ Q14  Intake (CAN 19) aqueceu 41 °C — normal 22 °C (Q8–Q13)            [ver Q14]
  ⚠ Q14  Intake segurou peça por 74 s — normal 31 s
  ↗ Q11→Q14  Elevador E: corrente para segurar subindo 4 partidas seguidas
  (nada fora do normal → "Nenhuma mudança fora do normal nestas sessões.")

[Subsistema: Intake | Elevador | Ângulo | Pivô | Tração | Direção | Bateria]
  ┌ Aquecimento (°C) ──────────┐ ┌ Tempo segurando peça (s) ─┐
  │ ░faixa normal░  ●──●──●──● │ │ ...                        │
  └ Q8  Q9  Q10 ... Q14 ───────┘ └────────────────────────────┘
  (pontos fora do normal destacados; passar o mouse mostra o valor)

Sessões
  | Sessão | Data | Habilitado | Energia (Wh) | Tensão mín | Eventos | [abrir] |
```

- Os gráficos de cada subsistema são **pequenos múltiplos**: um por indicador e uma linha
  por motor, com o mesmo eixo X (sessões em ordem).
- **Voltar:** do relatório de uma sessão aberto pela comparação, um botão "← voltar à
  comparação" retorna sem precisar arrastar os arquivos de novo.
- Arrastar arquivos de novo substitui o conjunto.

## Desempenho

Ler os arquivos **um de cada vez**, mostrando o progresso ("Lendo 7 de 30…"). De cada
um, guardar **só os indicadores e o resumo**, descartando as séries para não estourar a
memória. Ao abrir uma sessão, ler o arquivo de novo (o objeto `File` continua guardado).
Meta: menos de 1 s por arquivo de 5 MB num notebook comum.

## Fora do escopo, mas encontrado (decisão da equipe)

O intake provavelmente esquenta por causa do código: `Intake_CMD.end()` chama
`Metodoverica()`, que deixa o motor ligado em 15% **sem parar** enquanto segura a peça.
Com a peça presa, o motor fica forçando parado. A comparação vai mostrar isso no
indicador "Tempo segurando peça". Corrigir é uma mudança separada.

## Decisões de quem escreveu o design (podem ser revistas)

- Todos os números de corte (50 RPM, 300 RPM, 3 × espalhamento, 3 sessões anteriores,
  4 seguidas, mínimos absolutos), escolhidos para gerar poucos avisos falsos.
- 1 arquivo = 1 ponto, mesmo que tenha mais de uma partida.
- Resistência aparente da bateria incluída: é o melhor sinal de bateria ou conector ruim
  que dá para tirar do log, mesmo sem saber qual bateria era.

## Deixado para quem construir

- Estrutura interna do JS; reaproveitar `lerWpilog` e `analisar`.
- Visual dos pequenos múltiplos, mantendo o estilo da página.
- Atualizar `gerar_exemplo.py` para gerar várias sessões com um intake piorando aos
  poucos, para testar.
