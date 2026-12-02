# Relatório de Energia

Mostra **quem gastou energia** no robô, **quando a bateria sofreu** e **onde está o desperdício**.
Basta arrastar o arquivo de log de um treino ou de uma partida para a página.

## Como usar

1. **Pegue o log no robô.** O `EnergyLogger` grava um arquivo `.wpilog` em cada vez que o robô liga:
   - se houver um **pendrive** no roboRIO, em `/u/logs` (recomendado);
   - senão, em `/home/lvuser/logs`. Baixe pela Driver Station (aba de logs) ou por SFTP
     (`sftp lvuser@10.91.69.2`).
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
