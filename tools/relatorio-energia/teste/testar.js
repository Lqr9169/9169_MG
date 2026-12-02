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
