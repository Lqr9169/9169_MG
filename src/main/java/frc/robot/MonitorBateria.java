package frc.robot;

import edu.wpi.first.wpilibj.Alert;
import edu.wpi.first.wpilibj.Alert.AlertType;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.RobotController;
import edu.wpi.first.wpilibj.Timer;
import java.util.ArrayDeque;
import org.littletonrobotics.junction.Logger;

/**
 * Avisa no Driver Station quando a bateria parece ruim, olhando o robô DESABILITADO.
 *
 * Por que só desabilitado: parado, o robô puxa pouco (~1,3 A no log de 11/12) e uma bateria boa
 * quase não perde tensão. Habilitado, os motores derrubam a tensão e não dá para saber se é a
 * bateria ou o esforço.
 *
 * Dois avisos:
 * - "descarregando rápido": a tensão cai mais de 0,1 V por minuto, medido em pelo menos 1 minuto
 *   parado. No log de 11/12 às 13:41, uma bateria ruim caiu 0,28 V/min (12,38 → 10,83 V em
 *   5,5 min); as boas ficaram em ~0,03 V/min ou menos;
 * - "baixa": média dos últimos 5 s parado abaixo de 12,0 V.
 */
public class MonitorBateria {

    /** Queda (V/min) a partir da qual a bateria é considerada ruim. */
    static final double QUEDA_MAXIMA_V_POR_MIN = 0.1;
    /** Tempo parado necessário para medir a queda com confiança (s). */
    static final double JANELA_MINIMA_S = 60.0;
    /** Só os últimos 2 min entram na conta: mostra como a bateria está agora. */
    static final double JANELA_MAXIMA_S = 120.0;
    /** Uma amostra a cada 0,5 s basta para a tendência e gasta pouca memória (no máximo 240). */
    static final double INTERVALO_AMOSTRA_S = 0.5;
    /** Tensão em repouso abaixo disto = bateria baixa. */
    static final double TENSAO_BAIXA_V = 12.0;
    /** Tempo (s) da média usada para "baixa": tira o ruído da leitura. */
    static final double JANELA_BAIXA_S = 5.0;

    /** Amostras (tempo, tensão) desde que o robô foi desabilitado. */
    private final ArrayDeque<double[]> amostras = new ArrayDeque<>();
    private double ultimaAmostra = Double.NEGATIVE_INFINITY;
    private double quedaVPorMin = 0.0;
    private boolean descarregandoRapido = false;
    private boolean baixa = false;

    // Criados só no robô (periodic), para os testes não precisarem do Driver Station.
    private Alert alertaQueda;
    private Alert alertaBaixa;

    /**
     * Uma leitura nova. Separado do hardware para poder testar com números dos logs.
     *
     * @param tempoS       relógio em segundos
     * @param volts        tensão da bateria
     * @param desabilitado robô desabilitado neste ciclo
     */
    public void atualizar(double tempoS, double volts, boolean desabilitado) {
        if (!desabilitado) {
            // Habilitado: os motores mexem na tensão. Joga fora a medição e recomeça ao desabilitar.
            // "baixa" fica como estava: continua valendo o que foi medido parado.
            amostras.clear();
            ultimaAmostra = Double.NEGATIVE_INFINITY;
            quedaVPorMin = 0.0;
            descarregandoRapido = false;
            return;
        }

        if (tempoS - ultimaAmostra >= INTERVALO_AMOSTRA_S) {
            amostras.addLast(new double[] {tempoS, volts});
            ultimaAmostra = tempoS;
        }
        while (!amostras.isEmpty() && tempoS - amostras.peekFirst()[0] > JANELA_MAXIMA_S) {
            amostras.removeFirst();
        }

        // ---- descarregando rápido: inclinação da reta que passa pelas amostras ----
        // A reta (mínimos quadrados) usa todas as amostras, então o ruído de ±0,03 V se cancela.
        double duracao = amostras.isEmpty() ? 0 : tempoS - amostras.peekFirst()[0];
        if (duracao >= JANELA_MINIMA_S) {
            quedaVPorMin = -inclinacaoVoltsPorSegundo() * 60.0;   // positivo = tensão caindo
            descarregandoRapido = quedaVPorMin > QUEDA_MAXIMA_V_POR_MIN;
        } else {
            descarregandoRapido = false;   // pouco tempo parado: ainda não dá para afirmar
        }

        // ---- baixa: média dos últimos segundos ----
        double soma = 0;
        int n = 0;
        for (double[] a : amostras) {
            if (tempoS - a[0] <= JANELA_BAIXA_S) { soma += a[1]; n++; }
        }
        if (n > 0) baixa = soma / n < TENSAO_BAIXA_V;
    }

    /** Inclinação (V/s) da reta de mínimos quadrados pelas amostras guardadas. */
    private double inclinacaoVoltsPorSegundo() {
        double t0 = amostras.peekFirst()[0];   // tempos relativos: evita erro de arredondamento
        double n = amostras.size(), st = 0, sv = 0, stt = 0, stv = 0;
        for (double[] a : amostras) {
            double t = a[0] - t0;
            st += t; sv += a[1]; stt += t * t; stv += t * a[1];
        }
        double den = n * stt - st * st;
        return den == 0 ? 0 : (n * stv - st * sv) / den;
    }

    public boolean descarregandoRapido() { return descarregandoRapido; }

    public boolean baixa() { return baixa; }

    /** Quanto a tensão está caindo por minuto, parado (0 enquanto não há 1 minuto de medição). */
    public double quedaVoltsPorMinuto() { return quedaVPorMin; }

    /** Chamado a cada ciclo pelo Robot: lê o hardware, atualiza os avisos e grava no log. */
    public void periodic() {
        if (alertaQueda == null) {
            alertaQueda = new Alert("", AlertType.kWarning);
            alertaBaixa = new Alert("", AlertType.kWarning);
        }
        double volts = RobotController.getBatteryVoltage();
        atualizar(Timer.getFPGATimestamp(), volts, DriverStation.isDisabled());

        alertaQueda.setText(String.format(
            "Bateria descarregando rápido com o robô parado (%.2f V/min) — testar/trocar antes da partida",
            quedaVPorMin));
        alertaQueda.set(descarregandoRapido);
        alertaBaixa.setText(String.format("Bateria baixa: %.2f V em repouso — trocar", volts));
        alertaBaixa.set(baixa);

        Logger.recordOutput("Energia/Bateria/QuedaVPorMin", quedaVPorMin);
        Logger.recordOutput("Energia/Bateria/DescarregandoRapido", descarregandoRapido);
        Logger.recordOutput("Energia/Bateria/Baixa", baixa);
    }
}
