package frc.robot;

import static org.junit.jupiter.api.Assertions.*;

import org.junit.jupiter.api.Test;

/** Números tirados dos logs de 11/12/2026 (bateria boa às 14:00, bateria ruim às 13:41). */
class MonitorBateriaTest {

    private final MonitorBateria monitor = new MonitorBateria();

    /** Simula o robô desabilitado com a tensão caindo numa taxa fixa (V/min), ciclos de 20 ms. */
    private void desabilitado(double segundos, double inicio, double quedaPorMin, double t0) {
        for (double t = 0; t < segundos; t += 0.02) {
            monitor.atualizar(t0 + t, inicio - quedaPorMin * t / 60.0, true);
        }
    }

    @Test
    void bateriaBoaParadaNaoAvisa() {
        // log 13:41, começo: 12,62 → 12,55 em ~2 min (≈ 0,03 V/min)
        desabilitado(180, 12.62, 0.03, 0);
        assertFalse(monitor.descarregandoRapido());
        assertFalse(monitor.baixa());
    }

    @Test
    void bateriaRuimParadaAvisa() {
        // log 13:41, depois de desabilitar: 12,38 → 10,83 em 5,5 min (≈ 0,28 V/min)
        desabilitado(90, 12.38, 0.28, 0);
        assertTrue(monitor.descarregandoRapido());
        assertEquals(0.28, monitor.quedaVoltsPorMinuto(), 0.02);
    }

    @Test
    void precisaDeUmMinutoParadoAntesDeAvisar() {
        desabilitado(30, 12.38, 0.28, 0);
        assertFalse(monitor.descarregandoRapido(), "30 s é pouco para ter certeza");
    }

    @Test
    void ruidoDaLeituraNaoViraAlarme() {
        // a leitura oscila ±0,03 V a cada ciclo com a tensão parada
        for (double t = 0; t < 120; t += 0.02) {
            double ruido = (Math.round(t / 0.02) % 2 == 0) ? 0.03 : -0.03;
            monitor.atualizar(t, 12.50 + ruido, true);
        }
        assertFalse(monitor.descarregandoRapido());
    }

    @Test
    void habilitarRecomecaAMedicao() {
        desabilitado(90, 12.38, 0.28, 0);
        assertTrue(monitor.descarregandoRapido());
        monitor.atualizar(90, 11.5, false);   // habilitou: motores puxam, a queda não diz nada
        assertFalse(monitor.descarregandoRapido());
        desabilitado(30, 12.3, 0.0, 91);
        assertFalse(monitor.descarregandoRapido(), "medição nova ainda não tem 1 minuto");
    }

    @Test
    void tensaoBaixaParadaAvisa() {
        desabilitado(10, 11.8, 0.0, 0);
        assertTrue(monitor.baixa());
    }

    @Test
    void quedaRapidaHabilitadoNaoContaComoBaixa() {
        // uma pancada de corrente derruba a tensão por um instante: não é bateria baixa
        desabilitado(10, 12.5, 0.0, 0);
        monitor.atualizar(10, 10.9, false);
        assertFalse(monitor.baixa());
    }
}
