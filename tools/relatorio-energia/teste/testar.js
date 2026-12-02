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
async function main() {
  execFileSync("python3", ["-I", path.join(PASTA, "gerar_exemplo.py"), EXEMPLO]);
  execFileSync("python3", ["-I", path.join(PASTA, "gerar_exemplo.py"), "--sessoes", "8", "--pasta", SESSOES]);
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
