# Relatório de Energia

Mostra **quem gastou energia** no robô, **quando a bateria sofreu** e **onde está o desperdício**.
Basta arrastar o arquivo de log de um treino ou de uma partida para a página.

## Como usar

1. **Pegue o log no robô.** O `EnergyLogger` grava no log do AdvantageKit, um arquivo
   `akit_*.wpilog` em cada vez que o robô liga, no **pendrive** do roboRIO (`/U/logs`).
   O jeito mais fácil de baixar é pelo AdvantageScope (**File → Download Logs**); também dá
   por SFTP (`sftp lvuser@10.91.69.2`).
   Logs antigos (`FRC_*.wpilog`, de antes do AdvantageKit) continuam abrindo normalmente.
2. **Abra `index.html`** em qualquer navegador (Chrome, Edge, Firefox, celular). Funciona offline;
   o arquivo não é enviado para lugar nenhum.
3. **Arraste o `.wpilog`** para a página. Depois, se quiser registrar, use **Imprimir / Salvar PDF**.

## O que aparece

| Seção | O que mostra |
|---|---|
| Sessão | duração, tensão da bateria, energia (Wh), carga tirada (mAh), corrente média e pico |
| Avisos de configuração | SparkMax sem o limite de corrente ou sem brake; PDH que não respondeu |
| Quem gastou mais energia | Wh e % por mecanismo; “Outros” = roboRIO, rádio, Limelight e perdas |
| Alertas | horário (a partir do primeiro enable), modo, o que mais consumia e os comandos ativos |
| Gráficos | tensão × corrente total, e corrente/temperatura/saída/velocidade por mecanismo |
| Motores | energia, corrente média, pico e temperatura máxima de cada motor |

Nos gráficos, **arraste** para dar zoom e use **duplo clique** para voltar à sessão inteira.
O botão **ver no gráfico** de cada alerta leva direto ao trecho onde ele aconteceu.

## Comparar partidas

Serve para **perceber um subsistema piorando antes de ele falhar** (ex.: o intake esquentando
cada vez mais). Arraste **vários `.wpilog` de uma vez** (ou escolha vários no clique) e a página
abre o modo **Comparar partidas**. Nada fica guardado: para comparar de novo, arraste a pasta de
logs outra vez.

- **Ordem:** pela hora gravada no log (`EpochTimeMicros` no AdvantageKit, `systemTime` nos logs antigos); sem ela, pela data no nome do arquivo.
  Nomes com `_q12`, `_p3`, `_e5` viram “Q12”, “Treino 3”, “Elim. 5”.
- **Ignoradas:** sessões com menos de 20 s habilitado, sem dados do `EnergyLogger` ou com arquivo
  inválido (aparecem com o motivo).
- **Fora do normal:** cada partida é comparada com as **anteriores**. O normal é a mediana
  delas; avisa quando o valor passa do normal + 3 × espalhamento **e** de um mínimo (1 A, 5 °C,
  0,15×, 0,3 V, 3 mΩ, 5 s). Precisa de pelo menos 3 partidas antes.
- **Tendência (↗):** piorou 4 partidas seguidas, mesmo sem passar do limite.
- Clique em **ver Qx** ou **abrir** para ver o relatório daquela sessão; **← voltar à comparação**
  retorna sem reler os arquivos.

Indicadores (só com o robô habilitado; não dependem de quanto o mecanismo foi usado):

- **Corrente para segurar** (SparkMax): mediana da corrente parado (< 50 RPM) com saída ligada.
- **Corrente em movimento:** mediana da corrente acima de 300 RPM.
- **Aquecimento / temperatura máxima:** quanto o motor esquentou na sessão e até onde chegou.
- **Desequilíbrio** (elevador 13/14, ângulo 15/16): quanto um motor puxa a mais que o par.
- **Módulo destoando** (tração swerve): corrente do módulo ÷ média dos 4, com o robô andando.
- **Intake:** tempo segurando peça, corrente segurando peça e número de coletas.
- **Bateria:** tensão mínima e resistência aparente (bateria + cabos + conectores).
- **Eventos:** quantos alertas de cada tipo o relatório individual deu (só no gráfico).

Para testar sem o robô:

```bash
python3 gerar_exemplo.py --sessoes 8 --pasta exemplos
```

Gera 8 partidas (o intake piora nas 3 últimas e o elevador piora devagar), uma sessão curta e um
arquivo inválido. Arraste todos os arquivos da pasta `exemplos` para a página.

## Ajustar os alertas

No início do `<script>` de `index.html` fica a tabela `LIMITES`: tensão mínima, corrente de
“travado”, temperaturas e pico total. Mude os números e recarregue a página.

## Testar sem o robô

```bash
python3 gerar_exemplo.py exemplo.wpilog
```

Isso gera uma partida inventada com vários problemas de propósito, para ver todos os alertas.

## Do lado do robô

- `src/main/java/frc/robot/EnergyLogger.java` grava as entradas `Energia/...` no log do WPILib.
- O ID CAN do PDH fica em `Constants.PDH_ID` (padrão de fábrica: 1).
- O log de uma partida tem uns 5 MB. Um treino longo pode passar de 100 MB, então
  **use um pendrive no roboRIO**.
