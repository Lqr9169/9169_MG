// Testes do Relatório de Energia (comparação de partidas).
// Uso: node tools/relatorio-energia/teste/testar.js
// Precisa de Node + Playwright (Chromium). Não é necessário para USAR a página.
"use strict";
const { chromium } = require("playwright");
const { execFileSync } = require("child_process");
const fs = require("fs");
const os = require("os");
const path = require("path");

const PASTA = path.resolve(__dirname, "..");
const PAGINA = "file://" + path.join(PASTA, "index.html");
const TMP = fs.mkdtempSync(path.join(os.tmpdir(), "relatorio-teste-"));
const SESSOES = path.join(TMP, "sessoes");
const EXEMPLO = path.join(TMP, "exemplo.wpilog");
// Mesmos dados, no formato do AdvantageKit (o robô grava assim desde que passou a usar o Logger).
const EXEMPLO_AKIT = path.join(TMP, "akit_26-12-02_09-00-00.wpilog");
const SESSOES_AKIT = path.join(TMP, "sessoes-akit");

const testes = [];
const teste = (nome, fn) => testes.push({ nome, fn });
function certo(cond, msg) { if (!cond) throw new Error(msg); }

let browser;
async function abrirPagina() {
  const page = await browser.newPage({ viewport: { width: 1200, height: 900 } });
  page.erros = [];
  page.on("pageerror", e => page.erros.push(String(e)));
  page.on("console", m => { if (m.type() === "error") page.erros.push(m.text()); });
  await page.goto(PAGINA);
  return page;
}
// Lê um arquivo do disco dentro da página como ArrayBuffer (para chamar lerWpilog direto).
async function lerNaPagina(page, arquivo, expr) {
  const b64 = fs.readFileSync(arquivo).toString("base64");
  return page.evaluate(([b64, expr]) => {
    const bin = atob(b64), u8 = new Uint8Array(bin.length);
    for (let i = 0; i < bin.length; i++) u8[i] = bin.charCodeAt(i);
    const buf = u8.buffer;
    return eval(expr);
  }, [b64, expr]);
}
const arquivosSessoes = () => fs.readdirSync(SESSOES).sort().map(f => path.join(SESSOES, f));

// =====================================================================
// Task 1 — gerador
// =====================================================================
teste("gerador cria sessões", async () => {
  const arqs = fs.readdirSync(SESSOES);
  certo(arqs.length === 10, `esperava 10 arquivos, veio ${arqs.length}: ${arqs.join(", ")}`);
  certo(arqs.includes("curta.wpilog") && arqs.includes("lixo.wpilog"), "faltou curta/lixo");
  const q = arqs.filter(a => /^FRC_20261202_\d{6}_q\d+\.wpilog$/.test(a));
  certo(q.length === 8, "nomes das sessões fora do padrão: " + arqs.join(", "));
});

// =====================================================================
// Task 2 — indicadores
// =====================================================================
async function indicadoresExemplo() {
  const page = await abrirPagina();
  const r = await lerNaPagina(page, EXEMPLO,
    `(() => { const R = analisar(lerWpilog(buf), "exemplo.wpilog"); const x = calcularIndicadores(R);
       return { v: x.valores, nTravado: R.alertas.filter(a => a.tipo === "travado").length,
                chaves: x.catalogo.map(c => c.chave) }; })()`);
  await page.close();
  return r;
}
let IND = null;
const ind = async () => (IND ||= await indicadoresExemplo());
const entre = (v, a, b, nome) => certo(typeof v === "number" && v >= a && v <= b, `${nome} = ${v}, esperado entre ${a} e ${b}`);

teste("intake: corrente, tempo segurando e coletas", async () => {
  const { v } = await ind();
  entre(v["19:correnteSegurando"], 30, 38, "19:correnteSegurando");
  certo(v["19:tempoSegurando"] > 20, "19:tempoSegurando = " + v["19:tempoSegurando"]);
  certo(v["19:coletas"] >= 5, "19:coletas = " + v["19:coletas"]);
});
teste("elevador: corrente para segurar e desequilíbrio", async () => {
  const { v } = await ind();
  entre(v["13:segurar"], 2, 4, "13:segurar");
  certo(v["par:elevador:desequilibrio"] >= 1 && v["par:elevador:desequilibrio"] < 1.5, "desequilibrio = " + v["par:elevador:desequilibrio"]);
});
teste("bateria: tensão mínima e resistência", async () => {
  const { v } = await ind();
  certo(v["bateria:tensaoMin"] < 7, "tensaoMin = " + v["bateria:tensaoMin"]);
  entre(v["bateria:resistencia"], 5, 40, "bateria:resistencia (mΩ)");
});
teste("eventos batem com os alertas", async () => {
  const { v, nTravado } = await ind();
  certo(nTravado >= 1 && v["eventos:travado"] === nTravado, `eventos:travado = ${v["eventos:travado"]}, alertas travado = ${nTravado}`);
});
teste("indicador sem dados fica null (ângulo nunca se move)", async () => {
  const { v, chaves } = await ind();
  certo(chaves.includes("15:movimento"), "15:movimento fora do catálogo");
  certo(v["15:movimento"] === null, "15:movimento = " + v["15:movimento"]);
});
teste("tração: módulo destoando perto de 1", async () => {
  const { v } = await ind();
  entre(v["10:modulo"], 0.8, 1.2, "10:modulo");
});

// =====================================================================
// Task 3 — avaliarSessoes
// =====================================================================
async function avaliar(valores, pior = "maior", minimoAbs = 5) {
  const page = await abrirPagina();
  const r = await page.evaluate(([valores, pior, minimoAbs]) => {
    const sessoes = valores.map((v, i) => ({ nome: "S" + i, valores: { x: v } }));
    return avaliarSessoes(sessoes, [{ chave: "x", nome: "X", un: "", subsistema: "T", pior, minimoAbs }]);
  }, [valores, pior, minimoAbs]);
  await page.close();
  return r;
}
teste("fora do normal: salto grande depois de 4 sessões", async () => {
  const a = await avaliar([20, 22, 21, 23, 41]);
  certo(a.length === 1 && a[0].tipo === "fora" && a[0].sessao === 4, JSON.stringify(a));
  certo(Math.abs(a[0].normal - 21.5) < 1e-9 && a[0].de === "S0" && a[0].ate === "S3", JSON.stringify(a[0]));
});
teste("menos de 3 sessões anteriores: sem aviso", async () => {
  const a = await avaliar([20, 22, 21]);
  certo(a.length === 0, JSON.stringify(a));
});
teste("sessões iguais (MAD = 0) e diferença pequena: sem aviso", async () => {
  const a = await avaliar([30, 30, 30, 30, 31]);
  certo(a.length === 0, JSON.stringify(a));
});
teste("null não entra no normal", async () => {
  const a = await avaliar([20, null, 22, 21, 23, 41]);
  certo(a.length === 1 && a[0].sessao === 5 && Math.abs(a[0].normal - 21.5) < 1e-9, JSON.stringify(a));
});
teste("conserta nomes com acentos estragados (código compilado como Windows-1252)", async () => {
  const page = await abrirPagina();
  const r = await page.evaluate(() => ["TraÃ§Ã£o FE", "Ã‚ngulo D", "PivÃ´ A", "DireÃ§Ã£o swerve", "Tração", "Ãgua?", "Elevador E"].map(consertarTexto));
  certo(JSON.stringify(r) === JSON.stringify(["Tração FE", "Ângulo D", "Pivô A", "Direção swerve", "Tração", "Ãgua?", "Elevador E"]), JSON.stringify(r));
});
teste("pior = menor (tensão mínima caindo)", async () => {
  const a = await avaliar([11, 11.1, 10.9, 11, 9.5], "menor", 0.3);
  certo(a.length === 1 && a[0].tipo === "fora" && a[0].sessao === 4, JSON.stringify(a));
});
teste("tendência: piora 4 sessões seguidas", async () => {
  const a = await avaliar([10, 10, 10, 11, 12, 13, 14]);
  certo(a.length === 1 && a[0].tipo === "tendencia" && a[0].sessao === 6 && a[0].de === "S3" && a[0].ate === "S6", JSON.stringify(a));
});
teste("tendência minúscula (abaixo de metade do mínimo) não avisa", async () => {
  const a = await avaliar([1, 1, 1, 1.001, 1.002, 1.003, 1.004], "maior", 0.15);
  certo(a.length === 0, JSON.stringify(a));
});
teste("minimoAbs null nunca avisa", async () => {
  const a = await avaliar([1, 1, 1, 1, 50], "maior", null);
  certo(a.length === 0, JSON.stringify(a));
});

// =====================================================================
// Task 4 — várias sessões
// =====================================================================
// Monta um File dentro da página a partir de um arquivo do disco e roda `expr` (com `arq` disponível).
async function comArquivo(page, arquivo, expr) {
  const b64 = fs.readFileSync(arquivo).toString("base64");
  return page.evaluate(async ([b64, nome, expr]) => {
    const bin = atob(b64), u8 = new Uint8Array(bin.length);
    for (let i = 0; i < bin.length; i++) u8[i] = bin.charCodeAt(i);
    const arq = new File([u8], nome);
    return await eval(expr);
  }, [b64, path.basename(arquivo), expr]);
}
teste("nome da sessão: partida do FMS e arquivo sem padrão", async () => {
  const page = await abrirPagina();
  const r = await page.evaluate(() => [nomeSessao("FRC_20261202_141500_q12.wpilog", null),
    nomeSessao("FRC_20261202_141500_p3.wpilog", null), nomeSessao("treino.wpilog", null)]);
  await page.close();
  certo(r[0].nome === "Q12" && r[1].nome === "Treino 3", JSON.stringify(r));
  certo(r[2].nome === "treino" && r[2].data === null, JSON.stringify(r[2]));
});
teste("systemTime lido do log (q8 depois de q1)", async () => {
  const page = await abrirPagina();
  const arqs = arquivosSessoes().filter(f => /_q[18]\.wpilog$/.test(f));
  const t1 = await lerNaPagina(page, arqs[0], "lerWpilog(buf).systemTime");
  const t8 = await lerNaPagina(page, arqs[1], "lerWpilog(buf).systemTime");
  await page.close();
  certo(t1 > 1.7e9 && t8 - t1 === 7 * 20 * 60, `systemTime q1=${t1} q8=${t8}`);
});
teste("sessão curta e arquivo inválido são ignorados com motivo", async () => {
  const page = await abrirPagina();
  const curta = await comArquivo(page, path.join(SESSOES, "curta.wpilog"), "lerSessao(arq, 0).then(s => s.ignorada)");
  const lixo = await comArquivo(page, path.join(SESSOES, "lixo.wpilog"), "lerSessao(arq, 1).then(s => s.ignorada)");
  const boa = await comArquivo(page, arquivosSessoes()[0], "lerSessao(arq, 2).then(s => [s.ignorada, s.nome, s.resumo.tempoHab, s.valores['19:coletas']])");
  await page.close();
  certo(curta === "menos de 20 s habilitado", "curta: " + curta);
  certo(lixo === "arquivo inválido", "lixo: " + lixo);
  certo(boa[0] === null && boa[1] === "Q1" && boa[2] > 100 && boa[3] > 0, "boa: " + JSON.stringify(boa));
});
teste("um arquivo só abre o relatório individual (sem comparação)", async () => {
  const page = await abrirPagina();
  certo(await page.$("#comparacao") !== null, "#comparacao não existe na página");
  await page.setInputFiles("#arquivo", EXEMPLO);
  await page.waitForSelector("#relatorio:not(.hidden)", { timeout: 15000 });
  certo(!(await page.isVisible("#comparacao")), "#comparacao visível com 1 arquivo");
  certo(page.erros.length === 0, page.erros.join(" | "));
  await page.close();
});
teste("8 sessões lidas em menos de 8 s", async () => {
  const page = await abrirPagina();
  const ini = Date.now();
  await page.setInputFiles("#arquivo", arquivosSessoes());
  await page.waitForSelector("#comparacao:not(.hidden)", { timeout: 30000 });
  const ms = Date.now() - ini;
  certo(ms < 8000, `levou ${ms} ms`);
  certo(page.erros.length === 0, page.erros.join(" | "));
  await page.close();
});

// =====================================================================
// Task 5 — tela de comparação
// =====================================================================
let CMP = null;
async function paginaComparacao() {
  if (CMP) return CMP;
  const page = await abrirPagina();
  await page.setInputFiles("#arquivo", arquivosSessoes());
  await page.waitForSelector("#comparacao:not(.hidden)", { timeout: 30000 });
  return (CMP = page);
}
teste("comparação: título com sessões e ignoradas", async () => {
  const page = await paginaComparacao();
  const t = await page.textContent("#comparacao");
  certo(t.includes("8 sessões") && t.includes("ignoradas: 2"), t.slice(0, 200));
});
teste("comparação: aviso do intake esquentando nas últimas partidas", async () => {
  const page = await paginaComparacao();
  const avisos = await page.$$eval("#cmpAvisos .alerta", els => els.map(e => e.innerText));
  certo(avisos.some(a => /Q[678]/.test(a) && a.includes("Intake") && a.includes("aqueceu")), avisos.join("\n"));
});
teste("comparação: tendência do Elevador E", async () => {
  const page = await paginaComparacao();
  const avisos = await page.$$eval("#cmpAvisos .alerta", els => els.map(e => e.innerText));
  certo(avisos.some(a => a.includes("Elevador E") && a.includes("seguidas")), avisos.join("\n"));
});
teste("comparação: um aviso por indicador (sessões repetidas viram 'também em')", async () => {
  const page = await paginaComparacao();
  const avisos = await page.$$eval("#cmpAvisos .alerta", els => els.map(e => e.innerText));
  const aq = avisos.filter(a => a.includes("aqueceu"));
  certo(aq.length === 1 && /também em/.test(aq[0]) && !avisos.some(a => (a.match(/↗/g) || []).length > 1), avisos.join("\n"));
});
teste("comparação: aba Intake com gráficos", async () => {
  const page = await paginaComparacao();
  await page.click("#cmpAbas button:has-text('Intake')");
  const n = await page.$$eval("#cmpGraficos .mini", els => els.length);
  certo(n >= 3, "gráficos na aba Intake: " + n);
});
teste("comparação: abrir sessão e voltar", async () => {
  const page = await paginaComparacao();
  await page.click("#cmpTabela tr:has-text('Q8') button");
  await page.waitForSelector("#relatorio:not(.hidden)", { timeout: 15000 });
  certo(await page.isVisible("#btnVoltar"), "#btnVoltar não aparece");
  certo(!(await page.isVisible("#comparacao")), "comparação continua visível");
  await page.click("#btnVoltar");
  certo(await page.isVisible("#comparacao") && !(await page.isVisible("#relatorio")), "voltar não funcionou");
  certo(page.erros.length === 0, page.erros.join(" | "));
});

// =====================================================================
// Habilitado × desabilitado e detalhe de "Outros"
// =====================================================================
// No exemplo: 17 s desabilitado (10 + 2 + 5), 150 s habilitado; o canal 23 do PDH puxa 3,2 A sempre.
async function energiaExemplo() {
  const page = await abrirPagina();
  const r = await lerNaPagina(page, EXEMPLO,
    `(() => { const R = analisar(lerWpilog(buf), "exemplo.wpilog");
       const somaMec = m => [...m.values()].reduce((a, b) => a + b, 0);
       const motoresDes = [...R.porMecDes.entries()].filter(e => e[0] !== "Outros").reduce((a, e) => a + e[1], 0);
       return { tempoHab: R.tempoHab, tempoDes: R.tempoDes, total: R.energiaTotal, hab: R.energiaHab, des: R.energiaDes,
                somaHab: somaMec(R.porMecHab), somaDes: somaMec(R.porMecDes), motoresDes,
                outros: R.porMec.get("Outros"), outrosDes: R.porMecDes.get("Outros"),
                detalhe: R.outros }; })()`);
  await page.close();
  return r;
}
let EN = null;
const en = async () => (EN ||= await energiaExemplo());
const perto = (v, alvo, tol, nome) => certo(typeof v === "number" && Math.abs(v - alvo) <= tol, `${nome} = ${v}, esperado ${alvo} ± ${tol}`);

teste("tempo e energia separados em habilitado e desabilitado", async () => {
  const e = await en();
  perto(e.tempoDes, 17, 0.5, "tempoDes (s)");
  perto(e.tempoHab, 150, 0.5, "tempoHab (s)");
  perto(e.hab + e.des, e.total, 1e-6, "hab + des");
  perto(e.somaHab, e.hab, 1e-6, "soma dos mecanismos habilitado");
  perto(e.somaDes, e.des, 1e-6, "soma dos mecanismos desabilitado");
  certo(e.motoresDes < 0.01, "motores gastando desabilitado: " + e.motoresDes);
  // desabilitado só o canal 23: 3,2 A × ~12,5 V × 17 s
  perto(e.outrosDes, 3.2 * 12.5 * 17 / 3600, 0.03, "Outros desabilitado (Wh)");
});
teste("Outros: canal sempre ligado aparece com a energia dele", async () => {
  const { detalhe, outros } = await en();
  const c23 = detalhe.canais.find(c => c.canal === 23);
  certo(c23 && c23.sempreLigado, "canal 23 não marcado como sempre ligado: " + JSON.stringify(c23));
  perto(c23.mediaDes, 3.2, 0.05, "canal 23 média desabilitado (A)");
  certo(!detalhe.canais.some(c => c.sempreLigado && c.canal !== 23), "outro canal marcado como sempre ligado");
  const partes = detalhe.partes.reduce((a, p) => a + p.energia, 0);
  perto(partes, outros, 1e-6, "soma das partes de Outros");
  const p23 = detalhe.partes.find(p => p.canal === 23);
  certo(p23 && p23.energia > 0.8 * outros, `canal 23 = ${p23 && p23.energia} de ${outros} Wh`);
});
teste("Outros: card com canais, nome salvo no navegador", async () => {
  const page = await abrirPagina();
  await page.evaluate(() => { try { localStorage.removeItem("pdhNomes"); } catch (e) {} });
  await page.setInputFiles("#arquivo", EXEMPLO);
  await page.waitForSelector("#relatorio:not(.hidden)", { timeout: 15000 });
  certo(await page.isVisible("#cardOutros"), "#cardOutros não aparece");
  certo(await page.$$eval("#barras .fill.des", els => els.length) > 0, "barras sem a parte desabilitado");
  const kpis = await page.textContent("#kpis");
  certo(/tempo desabilitado/.test(kpis), "falta o KPI tempo desabilitado: " + kpis);
  const sugestoes = await page.$$eval("#sugestoesCanais option", os => os.map(o => o.value));
  for (const n of ["roboRIO", "VRM (rádio + Limelight 3)", "Mini Power Module (CANcoders + Pigeon)"])
    certo(sugestoes.includes(n), "falta a sugestão " + n + ": " + sugestoes.join(", "));
  certo(sugestoes.some(n => n.includes("CAN 19")), "faltam os motores nas sugestões: " + sugestoes.join(", "));
  await page.fill("#tabCanais input[data-canal='23']", "roboRIO + rádio");
  await page.dispatchEvent("#tabCanais input[data-canal='23']", "change");
  certo(/roboRIO \+ rádio/.test(await page.textContent("#partesOutros")), "nome não apareceu no detalhe");
  await page.reload();
  await page.setInputFiles("#arquivo", EXEMPLO);
  await page.waitForSelector("#relatorio:not(.hidden)", { timeout: 15000 });
  certo(await page.inputValue("#tabCanais input[data-canal='23']") === "roboRIO + rádio", "nome não ficou salvo");
  certo(page.erros.length === 0, page.erros.join(" | "));
  await page.close();
});

teste("canais 10 e 20 já vêm com nome (diagrama de força do Tetris)", async () => {
  const page = await abrirPagina();
  const r = await page.evaluate(() => { try { localStorage.removeItem("pdhNomes"); } catch (e) {}
    return [nomeCanal(10), nomeCanal(20), nomeCanal(5)]; });
  certo(r[0] === "Mini Power Module (CANcoders + Pigeon)", "canal 10: " + r[0]);
  certo(r[1] === "VRM (rádio + Limelight 3)", "canal 20: " + r[1]);
  certo(r[2] === "Canal 5", "canal 5: " + r[2]);
  // nome digitado no navegador vale mais que o padrão
  const r2 = await page.evaluate(() => { salvarNomeCanal(20, "VRM novo"); const n = nomeCanal(20); salvarNomeCanal(20, ""); return [n, nomeCanal(20)]; });
  certo(r2[0] === "VRM novo" && r2[1] === "VRM (rádio + Limelight 3)", "troca de nome: " + r2);
  await page.close();
});

// =====================================================================
// Formato do AdvantageKit (akit_*.wpilog)
// =====================================================================
teste("AdvantageKit: mesmos indicadores que o formato antigo", async () => {
  const page = await abrirPagina();
  const akit = await lerNaPagina(page, EXEMPLO_AKIT,
    `(() => calcularIndicadores(analisar(lerWpilog(buf), "akit.wpilog")).valores)()`);
  await page.close();
  const { v } = await ind();
  certo(Object.keys(v).length > 10, "poucos indicadores no exemplo antigo");
  certo(JSON.stringify(akit) === JSON.stringify(v), "indicadores diferentes entre os formatos");
});
teste("AdvantageKit: hora pela EpochTimeMicros e nome akit_ da partida", async () => {
  const page = await abrirPagina();
  const arqs = fs.readdirSync(SESSOES_AKIT).filter(f => /_q[13]\.wpilog$/.test(f)).sort().map(f => path.join(SESSOES_AKIT, f));
  const t1 = await lerNaPagina(page, arqs[0], "lerWpilog(buf).systemTime");
  const t3 = await lerNaPagina(page, arqs[1], "lerWpilog(buf).systemTime");
  const n = await page.evaluate(() => {
    const s = nomeSessao("akit_26-12-02_14-15-00_q12.wpilog", null);
    return [s.nome, s.data && s.data.getTime()];
  });
  await page.close();
  certo(t1 > 1.7e9 && t3 - t1 === 2 * 20 * 60, `systemTime q1=${t1} q3=${t3}`);
  certo(n[0] === "Q12" && n[1] === Date.UTC(2026, 11, 2, 14, 15, 0), "nomeSessao: " + JSON.stringify(n));
});
teste("AdvantageKit: relatório individual e comparação abrem sem erro", async () => {
  const page = await abrirPagina();
  await page.setInputFiles("#arquivo", EXEMPLO_AKIT);
  await page.waitForSelector("#relatorio:not(.hidden)", { timeout: 15000 });
  const sessoes = fs.readdirSync(SESSOES_AKIT).filter(f => f.startsWith("akit_")).map(f => path.join(SESSOES_AKIT, f));
  await page.setInputFiles("#arquivo", sessoes);
  await page.waitForSelector("#comparacao:not(.hidden)", { timeout: 20000 });
  const titulo = await page.textContent("#comparacao");
  certo(/Q1\b/.test(titulo) && /Q3\b/.test(titulo), "comparação sem Q1/Q3: " + titulo.slice(0, 200));
  certo(page.erros.length === 0, page.erros.join(" | "));
  await page.close();
});

// =====================================================================
async function main() {
  execFileSync("python3", ["-I", path.join(PASTA, "gerar_exemplo.py"), EXEMPLO]);
  execFileSync("python3", ["-I", path.join(PASTA, "gerar_exemplo.py"), "--sessoes", "8", "--pasta", SESSOES]);
  execFileSync("python3", ["-I", path.join(PASTA, "gerar_exemplo.py"), "--akit", EXEMPLO_AKIT]);
  execFileSync("python3", ["-I", path.join(PASTA, "gerar_exemplo.py"), "--akit", "--sessoes", "3", "--pasta", SESSOES_AKIT]);
  browser = await chromium.launch();
  let falhas = 0;
  for (const t of testes) {
    try { await t.fn(); console.log("OK      " + t.nome); }
    catch (e) { falhas++; console.log("FALHOU  " + t.nome + "\n        " + String(e.message || e).split("\n")[0]); }
  }
  await browser.close();
  fs.rmSync(TMP, { recursive: true, force: true });
  console.log(`\n${testes.length - falhas}/${testes.length} testes passaram`);
  process.exit(falhas ? 1 : 0);
}
main().catch(e => { console.error(e); process.exit(2); });

module.exports = { teste, abrirPagina, lerNaPagina, arquivosSessoes, certo, EXEMPLO, SESSOES };
