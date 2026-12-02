# Comparação de Partidas — Plano de Implementação

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** Ao arrastar vários `.wpilog`, a página do relatório de energia compara as sessões e aponta indicadores de saúde que saíram do normal.

**Architecture:** Tudo continua num único `tools/relatorio-energia/index.html` (offline, sem dependências). Funções puras novas (`calcularIndicadores`, `avaliarSessoes`, `nomeSessao`, `lerSessao`) ficam no `<script>` ao lado de `lerWpilog`/`analisar` e são testadas por um script Node + Playwright que abre a página e as chama via `page.evaluate`. `gerar_exemplo.py` passa a gerar um conjunto de sessões com degradação conhecida para os testes.

**Tech Stack:** HTML/CSS/JS sem bibliotecas; Python 3 (só biblioteca padrão) para gerar logs; Node + Playwright (já instalado no ambiente de desenvolvimento; não é necessário para usar a página).

**Spec:** `docs/superpowers/specs/2026-12-02-comparacao-partidas-design.md`

## Global Constraints

- Um único arquivo `index.html`, offline, sem bibliotecas externas e sem `npm`/build.
- Interface em português.
- Modo de **1 arquivo** continua exatamente como hoje.
- 1 arquivo = 1 ponto; sessões com menos de **20 s** habilitado ou sem `Energia/Mapa` são ignoradas com motivo.
- Fora do normal: valor além de **mediana + 3 × MAD × 1,4826** das sessões **anteriores** **e** diferença acima do mínimo absoluto; só com **≥ 3** sessões anteriores; tendência = piora em **4 sessões seguidas** com a última acima da mediana.
- Mínimos absolutos: corrente **1 A**, temperatura/aquecimento **5 °C**, desequilíbrio/razão **0,15**, resistência **3 mΩ**, tensão mínima **0,3 V** (único em que pior = menor), tempo segurando **5 s**, coletas **não avaliadas** (só gráfico), eventos **não avaliados**.
- Cortes de estado (vão para `LIMITES`): parado < **50 RPM**, movendo > **300 RPM**, saída > **0,02**, segurando peça > **10 A**, par > **5 A**, swerve andando média > **10 A**, mínimos de amostra **2 s** (1 s para corrente segurando peça, 5 s swerve, 10 s resistência com variação > **50 A**), coleta = novo estado após **≥ 0,5 s** fora.
- Leitura de arquivos um de cada vez com progresso; guardar só indicadores/resumo; meta < 1 s por arquivo de 5 MB.

## Review Focus

1. Arrastar **um** arquivo deve abrir o relatório individual como antes (sem modo comparação). → teste em Task 4.
2. Um arquivo corrompido ou que não é `.wpilog` no meio do conjunto vira "ignorada: arquivo inválido" e o resto funciona. → teste em Task 4.
3. Indicador ausente numa sessão (mecanismo não usado) fica `null`, não `0`, e não entra na mediana. → teste em Task 2 e Task 3.
4. Sessões idênticas (MAD = 0) não geram aviso por diferenças minúsculas; o mínimo absoluto protege. → teste em Task 3.
5. Sem `systemTime` e com nome fora do padrão, a ordem é a de arraste e o nome é o do arquivo. → teste em Task 4.

---

## Estrutura de arquivos

- Modify: `tools/relatorio-energia/index.html` — novas funções puras, modo comparação (HTML/CSS/JS).
- Modify: `tools/relatorio-energia/gerar_exemplo.py` — opção de gerar várias sessões.
- Create: `tools/relatorio-energia/teste/testar.js` — testes (Node + Playwright), um bloco por task.
- Modify: `tools/relatorio-energia/README.md` — seção "Comparar partidas".

Executar todos os testes: `node tools/relatorio-energia/teste/testar.js` (gera os logs numa pasta temporária, abre a página em Chromium headless, imprime `OK`/`FALHOU` por teste e sai com código ≠ 0 se algum falhar).

---

### Task 1: Gerador de várias sessões + esqueleto de testes

**Files:**
- Modify: `tools/relatorio-energia/gerar_exemplo.py`
- Create: `tools/relatorio-energia/teste/testar.js`

**Interfaces:**
- Produces: `python3 gerar_exemplo.py --sessoes N --pasta DIR` gera `N` arquivos `DIR/FRC_20261202_HHMMSS_qK.wpilog` (K = 1..N, 20 min entre sessões), cada um com entrada `systemTime` (int64, µs desde 1970) e os mesmos problemas do exemplo atual, mais degradação: nas **3 últimas** sessões o intake aquece cerca de **+20 °C** a mais e segura peça o dobro do tempo; nas **4 últimas** a corrente para segurar do Elevador E (CAN 13) sobe **+1,5 A por sessão**. Também gera `DIR/curta.wpilog` (10 s habilitado) e `DIR/lixo.wpilog` (bytes aleatórios). Sem `--sessoes`, comportamento atual (`gerar_exemplo.py arquivo`).
- Produces: `testar.js` exporta nada; tem `teste(nome, async fn)` e `abrirPagina()` que retorna uma `page` com `index.html` carregado via `file://`.

- [ ] **Step 1:** Em `testar.js`, escrever o teste `gerador cria sessões`: roda o gerador com `--sessoes 8` numa pasta temporária e verifica 10 arquivos; na página, `lerWpilog` de `FRC_..._q8.wpilog` retorna `systemTime` (ver Task 4: `log.systemTime` em segundos) maior que o de `q1`.
- [ ] **Step 2:** Rodar `node tools/relatorio-energia/teste/testar.js` → FALHOU (opção `--sessoes` não existe).
- [ ] **Step 3:** Implementar `--sessoes/--pasta` em `gerar_exemplo.py`; `main(path, sessao=None, total=1)` recebe o índice para aplicar a degradação; `WpilogWriter` ganha suporte a `int64` para `systemTime`.
- [ ] **Step 4:** Rodar o teste — o trecho de `systemTime` só passa após a Task 4; até lá, verificar só a contagem de arquivos (marcar o resto com `// Task 4`).
- [ ] **Step 5:** Commit `test: gerador de várias sessões e esqueleto de testes da comparação`.

### Task 2: `calcularIndicadores`

**Files:** Modify `tools/relatorio-energia/index.html` (após `analisar`); Test `teste/testar.js`

**Interfaces:**
- Consumes: `analisar(log, nome)` (já existe; retorna `R` com `motores[*].{id,nome,mecanismo,par,corrente,saida,velocidade,temperatura}`, `hab`, `tensao`, `total`, `alertas`, `N`).
- Produces: `CATALOGO` — array de `{ chave: string, nome: string, un: string, subsistema: string, pior: "maior"|"menor", minimoAbs: number|null }` (`minimoAbs: null` = não avaliado). Chaves: `"<id>:segurar"`, `"<id>:movimento"`, `"<id>:aquecimento"`, `"<id>:tempMax"`, `"par:<par>:desequilibrio"`, `"<id>:modulo"` (só tração), `"19:tempoSegurando"`, `"19:correnteSegurando"`, `"19:coletas"`, `"bateria:tensaoMin"`, `"bateria:resistencia"`, `"eventos:<tipo>"` com tipo ∈ `travado|limite|temperatura|brownout`. `subsistema` = `mecanismo` do motor (intake = `"Manipulador"`), `"Bateria"` ou `"Robô"`.
- Produces: `calcularIndicadores(R): { valores: Object<chave, number|null>, catalogo: CATALOGO }` — o catálogo depende dos motores do `Mapa`, por isso é devolvido junto.
- Produces: cada alerta em `R.alertas` ganha `tipo` ∈ `tensao|brownout|pico|travado|limite|temperatura|par` (alterar `add`/`alertas.push` em `analisar`).

- [ ] **Step 1:** Testes em `testar.js` sobre o log de exemplo atual (`gerar_exemplo.py` sem opções):
  - `valores["19:correnteSegurando"]` entre 30 e 38; `valores["19:tempoSegurando"]` > 20; `valores["19:coletas"]` ≥ 5;
  - `valores["13:segurar"]` entre 2 e 4 (elevador segurando a 3 A);
  - `valores["par:elevador:desequilibrio"]` ≥ 1 e < 1,5 (o episódio de 2,5 s não domina a mediana);
  - `valores["bateria:tensaoMin"]` < 7; `valores["bateria:resistencia"]` entre 5 e 40 (mΩ);
  - `valores["eventos:travado"]` = 1;
  - `valores["15:movimento"] === null` (o ângulo nunca passa de 300 RPM no exemplo) — **Review Focus 3**.
- [ ] **Step 2:** Rodar → FALHOU (`calcularIndicadores` não definida).
- [ ] **Step 3:** Implementar. Mediana simples (ordenar cópia). Resistência: regressão linear de `tensao` × `total` nas amostras habilitadas; resultado = −inclinação × 1000 (mΩ); `null` se < 10 s ou se `max(total) − min(total)` < 50 A. Módulo: chave `"<idTracao>:modulo"`, mediana de `I_módulo / média(I_4 trações)` nas amostras com média > 10 A. Aquecimento: `tempMax −` primeira temperatura finita habilitada.
- [ ] **Step 4:** Rodar → OK.
- [ ] **Step 5:** Commit `feat: indicadores de saúde por sessão`.

### Task 3: `avaliarSessoes`

**Files:** Modify `index.html`; Test `teste/testar.js`

**Interfaces:**
- Consumes: `CATALOGO` (Task 2).
- Produces: `avaliarSessoes(sessoes: Array<{ nome: string, valores: Object<chave, number|null> }>, catalogo): Aviso[]`, com `Aviso = { tipo: "fora"|"tendencia", chave, sessao: number /*índice*/, valor: number, normal: number, de: string, ate: string /*nomes das sessões usadas no normal ou na sequência*/ }`. Ordenação: sessão mais recente primeiro; dentro dela, `fora` antes de `tendencia`, e maior `|valor − normal| / max(espalhamento, minimoAbs)` primeiro.
- Produces: `faixaNormal(valoresAnteriores: number[]): { mediana, espalhamento } | null` (null se < 3 valores).

- [ ] **Step 1:** Testes com números feitos à mão, chave fictícia `{ chave:"x", pior:"maior", minimoAbs:5 }`:
  - `[20,22,21,23,41]` → 1 aviso `fora` na sessão 4, `normal` = 21,5;
  - `[20,22,21]` → nenhum aviso (menos de 3 anteriores);
  - `[30,30,30,30,31]` com `minimoAbs:5` → nenhum (MAD = 0, diferença 1 < 5) — **Review Focus 3/4**;
  - `[20,null,22,21,23,41]` → aviso na sessão 5, normal calculado sem o `null`;
  - `pior:"menor"`, `minimoAbs:0.3`, `[11,11.1,10.9,11,9.5]` → aviso `fora` na sessão 4;
  - tendência: `[10,10,10,11,12,13,14]`, `minimoAbs:5` → aviso `tendencia` com `de`/`ate` = nomes das sessões 3 e 6, sem `fora`;
  - `minimoAbs:null` → nunca gera aviso.
- [ ] **Step 2:** Rodar → FALHOU.
- [ ] **Step 3:** Implementar. Tendência: 4 aumentos seguidos (ou diminuições, se `pior:"menor"`) terminando na sessão avaliada, com a última pior que a mediana das anteriores ao início da sequência, e ≥ 3 valores antes da sequência.
- [ ] **Step 4:** Rodar → OK.
- [ ] **Step 5:** Commit `feat: detecção de indicadores fora do normal e tendências`.

### Task 4: Ler várias sessões (ordem, nome, ignoradas)

**Files:** Modify `index.html`; Test `teste/testar.js`

**Interfaces:**
- Consumes: `lerWpilog`, `analisar`, `calcularIndicadores`.
- Produces: `lerWpilog` passa a devolver também `systemTime: number|null` (segundos desde 1970, do **primeiro** registro da entrada `systemTime`, tipo `int64`).
- Produces: `nomeSessao(nomeArquivo: string, systemTime: number|null): { nome: string, data: Date|null }` — `_q12` → `"Q12"`, `_p3` → `"Treino 3"`, `_e5` → `"Elim. 5"`; senão `"DD/MM HH:MM"` da data; senão o nome do arquivo sem `.wpilog`. Data: `systemTime`; senão `FRC_AAAAMMDD_HHMMSS` do nome; senão `null`.
- Produces: `async lerSessao(arquivo: File, ordem: number): Promise<Sessao>` com `Sessao = { arquivo, ordem, nome, data, ignorada: string|null /*motivo*/, valores, resumo: { tempoHab, energiaTotal, vMin, nEventos } }`. Motivos: `"arquivo inválido"` (exceção de `lerWpilog`), `"sem dados do EnergyLogger"`, `"menos de 20 s habilitado"`.
- Produces: `async abrirVarios(arquivos: File[])` — 1 arquivo → `abrir(arquivo)` (fluxo atual); ≥ 2 → lê um por vez atualizando `#status` ("Lendo 3 de 12…"), ordena por `data` (sem data: por `ordem`, depois das datadas) e chama `montarComparacao(sessoes)` (Task 5). O `<input>` ganha `multiple`; o drop usa todos os `dataTransfer.files`.

- [ ] **Step 1:** Testes: `nomeSessao("FRC_20261202_141500_q12.wpilog", null).nome === "Q12"`; `nomeSessao("treino.wpilog", null)` → nome `"treino"` e `data === null` — **Review Focus 5**; `lerSessao` de `curta.wpilog` → `ignorada === "menos de 20 s habilitado"`; de `lixo.wpilog` → `"arquivo inválido"` — **Review Focus 2**; arrastar (via `setInputFiles`) só o exemplo atual → aparece `#relatorio` e **não** aparece `#comparacao` — **Review Focus 1**; completar o teste de `systemTime` da Task 1.
- [ ] **Step 2:** Rodar → FALHOU.
- [ ] **Step 3:** Implementar.
- [ ] **Step 4:** Rodar → OK (inclusive o teste de desempenho: 8 sessões lidas em < 8 s no total).
- [ ] **Step 5:** Commit `feat: leitura de várias sessões para comparação`.

### Task 5: Tela de comparação

**Files:** Modify `index.html`; Test `teste/testar.js`

**Interfaces:**
- Consumes: `Sessao[]` (Task 4), `avaliarSessoes` e `CATALOGO` (Tasks 2–3), `abrir(arquivo)`.
- Produces: `montarComparacao(sessoes: Sessao[])` preenche `<section id="comparacao">` (novo, irmão de `#relatorio`; os dois nunca visíveis juntos) com:
  - `#cmpTitulo`: "Comparar partidas: N sessões (início → fim)" e, se houver, "ignoradas: K — motivo(s)";
  - `#cmpAvisos`: um `.alerta.aviso` por `Aviso`, texto no formato do spec ("Q14  Intake (CAN 19) aqueceu 41 °C — normal 22 °C (Q8–Q13)"; tendência com "↗"), com botão `ver <sessão>`; vazio → "Nenhuma mudança fora do normal nestas sessões.";
  - `#cmpAbas`: um botão por subsistema presente no catálogo, na ordem Manipulador (rótulo "Intake"), Elevador, Ângulo, Pivô, Tração swerve, Direção swerve, Bateria, Robô;
  - `#cmpGraficos`: pequenos múltiplos em SVG (um por indicador da aba, uma linha por motor, eixo X = sessões), faixa normal sombreada (mediana ± 3 × espalhamento de todas as sessões válidas), pontos de avisos em destaque, valor no `title` do ponto;
  - `#cmpTabela`: Sessão | Data | Habilitado | Energia (Wh) | Tensão mín | Eventos | botão `abrir`.
- Produces: abrir uma sessão chama `abrir(sessao.arquivo)` e mostra o botão `#btnVoltar` ("← voltar à comparação"), que esconde `#relatorio` e mostra `#comparacao` de novo sem reler arquivos.

- [ ] **Step 1:** Testes com as 8 sessões geradas (mais `curta` e `lixo`): título contém "8 sessões" e "ignoradas: 2"; `#cmpAvisos` contém um aviso de `q6`, `q7` ou `q8` com "Intake" e "aqueceu"; contém um aviso de tendência "Elevador E"; a aba "Intake" mostra ≥ 3 gráficos; clicar `abrir` na linha Q8 mostra `#relatorio` e `#btnVoltar`; clicar `#btnVoltar` mostra `#comparacao`; sem erros no console.
- [ ] **Step 2:** Rodar → FALHOU.
- [ ] **Step 3:** Implementar, reaproveitando as classes `.card`, `.alerta`, `.kpi` e as cores `--s1…--s8`; gráficos SVG redesenhados com `ResizeObserver`; tudo legível a 390 px (gráficos empilham numa coluna).
- [ ] **Step 4:** Rodar → OK; tirar screenshots claro/escuro e 390 px e conferir visualmente.
- [ ] **Step 5:** Commit `feat: tela de comparação de partidas`.

### Task 6: Documentação

**Files:** Modify `tools/relatorio-energia/README.md`

- [ ] **Step 1:** Seção "Comparar partidas": como arrastar vários arquivos, o que é "fora do normal", lista dos indicadores em uma linha cada, e `python3 gerar_exemplo.py --sessoes 8 --pasta exemplos` para testar.
- [ ] **Step 2:** Rodar todos os testes → OK.
- [ ] **Step 3:** Commit `docs: comparação de partidas no README`.
