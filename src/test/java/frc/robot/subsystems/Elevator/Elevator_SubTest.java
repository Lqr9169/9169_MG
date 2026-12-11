package frc.robot.subsystems.Elevator;

import static frc.robot.subsystems.Elevator.ElevatorConstants.*;
import static org.junit.jupiter.api.Assertions.*;

import edu.wpi.first.hal.HAL;
import edu.wpi.first.wpilibj.simulation.DriverStationSim;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;

/** Testa a lógica do elevador sem hardware nenhum: uma IO de mentira no lugar dos SparkMax. */
class Elevator_SubTest {

    /** Finge ser o hardware: o teste escolhe o que os sensores leem e vê a tensão pedida. */
    static class IOFalsa implements ElevatorIO {
        double posicao = 0;
        double velocidade = 0;
        boolean fimDeCurso = false;
        double volts = Double.NaN;
        boolean zerado = false;

        @Override public void updateInputs(ElevatorIOInputs in) {
            in.fimDeCursoApertado = fimDeCurso;
            in.posicaoRotacoes = posicao;
            in.velocidadeRotacoesPorSeg = velocidade;
        }
        @Override public void setTensao(double v) { volts = v; }
        @Override public void zerarEncoder() { zerado = true; }
    }

    private IOFalsa io;
    private Elevator_Sub sub;
    private double inclinacao = 0;

    private static void habilitar(boolean sim) {
        DriverStationSim.setEnabled(sim);
        DriverStationSim.notifyNewData();
    }

    private void ciclos(int n) {
        for (int i = 0; i < n; i++) sub.periodic();
    }

    @BeforeEach
    void setUp() {
        HAL.initialize(500, 0);
        habilitar(false);
        io = new IOFalsa();
        sub = new Elevator_Sub(io, () -> inclinacao);
    }

    @Test
    void objetivoForaDosLimitesFicaNoLimite() {
        sub.setObjetivo(-30);
        assertEquals(-22, sub.getObjetivo(), 1e-9);
        sub.setObjetivo(5);
        assertEquals(0, sub.getObjetivo(), 1e-9);
    }

    @Test
    void desabilitadoSeguraAPosicaoAtual() {
        io.posicao = -7;
        sub.periodic();
        assertEquals(-7, sub.getObjetivo(), 1e-9);
        assertEquals(0, io.volts, 1e-9);
    }

    @Test
    void habilitarNaoDaTranco() {
        io.posicao = -10;
        inclinacao = 90;
        sub.periodic();
        habilitar(true);
        sub.periodic();
        assertTrue(Math.abs(io.volts) < 0.5, "volts = " + io.volts);
    }

    @Test
    void pesoProporcionalAoCosDaInclinacao() {
        assertEquals(-KG, tensaoPeso(0), 1e-9);
        assertEquals(0, tensaoPeso(90), 1e-9);
        assertEquals(-KG / 2, tensaoPeso(60), 1e-9);
    }

    @Test
    void atritoEmpurraParadoComErroForaDaBandaMorta() {
        habilitar(true);
        io.posicao = -0.24;
        sub.periodic();
        sub.setObjetivo(-1);
        ciclos(60);   // perfil acaba, posição não mexe
        assertTrue(io.volts <= -(KS + KG) + 1e-6, "volts = " + io.volts);
    }

    @Test
    void dentroDaBandaMortaSemAtrito() {
        habilitar(true);
        io.posicao = -1.1;
        sub.periodic();
        sub.setObjetivo(-1);
        ciclos(60);
        assertEquals(0, sub.getTensaoAtrito(), 1e-9);
    }

    @Test
    void fimDeCursoZeraECortaSoADescida() {
        habilitar(true);
        io.fimDeCurso = true;
        io.posicao = 0.3;
        sub.setObjetivo(0);
        sub.periodic();
        assertTrue(io.zerado);
        assertTrue(io.volts <= 0, "volts = " + io.volts);
    }

    @Test
    void fimDeCursoNaoApagaOObjetivo() {
        habilitar(true);
        io.fimDeCurso = true;
        sub.setObjetivo(-20);
        sub.periodic();
        assertEquals(-20, sub.getObjetivo(), 1e-9);
        assertTrue(io.volts < 0, "volts = " + io.volts);
    }

    @Test
    void noTopoCortaSoASubida() {
        habilitar(true);
        io.posicao = -22.5;
        sub.setTensaoManual(-3.0);
        sub.periodic();
        assertEquals(0, io.volts, 1e-9);
        sub.setTensaoManual(3.0);   // descer passa
        sub.periodic();
        assertEquals(3.0, io.volts, 1e-9);
    }

    @Test
    void noTopoNoControleTambemNaoSobe() {
        habilitar(true);
        io.posicao = -22.5;
        sub.setObjetivo(-22);
        sub.periodic();
        assertTrue(io.volts >= 0, "volts = " + io.volts);
    }

    @Test
    void zerarNoFimDeCursoReiniciaOPerfil() {
        habilitar(true);
        io.posicao = -3;
        sub.periodic();
        sub.setObjetivo(0);
        ciclos(5);   // descendo, perfil em movimento
        io.fimDeCurso = true;
        io.posicao = 0;
        sub.periodic();
        assertTrue(Math.abs(io.volts) < KS + KG + 0.5, "volts = " + io.volts);
        assertTrue(io.volts <= 0, "volts = " + io.volts);
    }

    @Test
    void noObjetivoUsaTolerancia() {
        habilitar(true);
        io.posicao = -19.6;
        sub.periodic();
        sub.setObjetivo(-20.025);
        sub.periodic();
        assertTrue(sub.noObjetivo());
        io.posicao = -19.4;
        sub.periodic();
        assertFalse(sub.noObjetivo());
    }
}
