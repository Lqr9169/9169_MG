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
        int zeradas = 0;

        @Override public void updateInputs(ElevatorIOInputs in) {
            in.fimDeCursoApertado = fimDeCurso;
            in.posicaoRotacoes = posicao;
            in.velocidadeRotacoesPorSeg = velocidade;
        }
        @Override public void setTensao(double v) { volts = v; }
        @Override public void zerarEncoder() { zerado = true; zeradas++; posicao = 0; }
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
        assertEquals(-KS, sub.getTensaoAtrito(), 1e-9);
    }

    @Test
    void atritoEmpurraParaBaixoParadoComErroForaDaBandaMorta() {
        habilitar(true);
        io.posicao = -0.8;
        sub.periodic();
        sub.setObjetivo(-0.5);
        ciclos(60);
        assertEquals(KS, sub.getTensaoAtrito(), 1e-9);
    }

    @Test
    void dentroDaBandaMortaSemAtrito() {
        habilitar(true);
        io.posicao = -1.1;
        sub.periodic();
        sub.setObjetivo(-1);
        ciclos(60);
        assertEquals(0, sub.getTensaoAtrito(), 1e-9);

        // erro 0,2 (fora da banda de 0,15): atrito volta, com o sinal do erro
        io.posicao = -0.8;
        sub.setObjetivo(-1);
        ciclos(60);
        assertEquals(-KS, sub.getTensaoAtrito(), 1e-9);
        io.posicao = -1.2;
        ciclos(60);
        assertEquals(KS, sub.getTensaoAtrito(), 1e-9);
    }

    @Test
    void fimDeCursoZeraECortaSoADescida() {
        habilitar(true);
        io.fimDeCurso = true;
        io.posicao = 0.3;
        sub.setObjetivo(0);
        ciclos(FIM_DE_CURSO_CICLOS);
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
        ciclos(FIM_DE_CURSO_CICLOS);
        assertTrue(io.zerado);
        assertTrue(Math.abs(io.volts) < KS + KG + 0.5, "volts = " + io.volts);
        assertTrue(io.volts <= 0, "volts = " + io.volts);
    }

    @Test
    void fimDeCursoNaoZeraComMenosDeTresCiclos() {
        habilitar(true);
        io.fimDeCurso = true;
        ciclos(FIM_DE_CURSO_CICLOS - 1);
        assertFalse(io.zerado);
        io.fimDeCurso = false;
        ciclos(1);
        io.fimDeCurso = true;
        ciclos(FIM_DE_CURSO_CICLOS - 1);   // a contagem recomeçou
        assertFalse(io.zerado);
    }

    @Test
    void leituraFalsaDoFimDeCursoLaEmCimaNaoZeraNemSolta() {
        habilitar(true);
        io.posicao = -20;
        sub.periodic();
        sub.setObjetivo(-20);
        ciclos(5);
        io.fimDeCurso = true;
        ciclos(1);
        io.fimDeCurso = false;
        for (int i = 0; i < 10; i++) {
            sub.periodic();
            assertTrue(io.volts >= -(KS + KG + 0.5), "volts = " + io.volts);
        }
        assertFalse(io.zerado);
        assertEquals(-20, sub.getObjetivo(), 1e-9);
    }

    @Test
    void fimDeCursoPresoLaEmCimaNaoZeraENaoCortaOPesoMasAlerta() {
        habilitar(true);
        io.posicao = -20;
        sub.periodic();
        sub.setObjetivo(-20);
        ciclos(5);
        io.fimDeCurso = true;
        for (int i = 0; i < 100; i++) {
            sub.periodic();
            assertTrue(io.volts >= -(KS + KG + 0.5), "volts = " + io.volts);
        }
        assertFalse(io.zerado);
        assertTrue(sub.getFimDeCursoSuspeito());
        assertEquals(-20, sub.getPosicao(), 1e-9);
        // segurando contra a gravidade: o fim de curso falso não corta a tensão que sobe nem a que desce
        sub.setTensaoManual(3.0);
        sub.periodic();
        assertEquals(3.0, io.volts, 1e-9);
        // sensor volta ao normal: alerta some
        io.fimDeCurso = false;
        sub.periodic();
        assertFalse(sub.getFimDeCursoSuspeito());
    }

    @Test
    void fimDeCursoPresoEmbaixoNaoCegaOTopo() {
        habilitar(true);
        io.fimDeCurso = true;   // preso apertado desde o começo, carro em 0
        io.posicao = 0;
        sub.periodic();
        sub.setObjetivo(-20);
        int zeradasForaDaJanela = 0;
        boolean suspeitoVisto = false, passouDoTopo = false;
        for (int i = 0; i < 400; i++) {
            io.posicao -= 0.1;   // o carro se arrasta para cima a cada ciclo
            int antes = io.zeradas;
            sub.periodic();
            if (Math.abs(io.posicao) >= FIM_DE_CURSO_JANELA_ROT && io.zeradas > antes) zeradasForaDaJanela++;
            if (sub.getFimDeCursoSuspeito()) suspeitoVisto = true;
            if (io.posicao <= POSICAO_MAX_SUBIDA_ROT) {
                passouDoTopo = true;
                assertTrue(io.volts >= 0, "volts = " + io.volts + " pos = " + io.posicao);
            }
        }
        assertEquals(1, io.zeradas, "zeradas");
        assertEquals(0, zeradasForaDaJanela);
        assertTrue(suspeitoVisto);
        assertTrue(sub.getFimDeCursoSuspeito());
        assertTrue(passouDoTopo);
    }

    @Test
    void novoAperteDepoisDeSoltarZeraDeNovo() {
        habilitar(true);
        io.fimDeCurso = true;
        ciclos(FIM_DE_CURSO_CICLOS + 5);
        assertEquals(1, io.zeradas);   // uma vez por aperto, mesmo segurando
        io.fimDeCurso = false;
        ciclos(2);
        io.fimDeCurso = true;
        io.posicao = 0.2;
        ciclos(FIM_DE_CURSO_CICLOS);
        assertEquals(2, io.zeradas);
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

    @Test
    void centimetros() {
        assertEquals(1.27, CM_POR_ROTACAO, 1e-9);
        assertEquals(-20, rotacoesDeCm(25.4), 1e-9);              // 25,4 cm = 20 voltas, subindo = negativo
        assertEquals(25.4, cmDeRotacoes(-20), 1e-9);
        assertEquals(27.94, CURSO_MAX_CM, 1e-9);
        sub.setAlturaCm(25.4);
        assertEquals(-20, sub.getObjetivo(), 1e-9);
        sub.setAlturaCm(100);                                     // além do curso: fica no topo
        assertEquals(POSICAO_MAX_SUBIDA_ROT, sub.getObjetivo(), 1e-9);
        io.posicao = -10;
        sub.periodic();
        assertEquals(12.7, sub.getAlturaCm(), 1e-9);
    }

    @Test
    void setpointsDoConstantsCabemNoCurso() {
        double[] alturas = {frc.robot.Constants.Elev_Default, frc.robot.Constants.Elev_Tower1,
            frc.robot.Constants.Elev_Tower2, frc.robot.Constants.Elev_Tower3, frc.robot.Constants.Elev_Mat1,
            frc.robot.Constants.Elev_Mat2, frc.robot.Constants.Elev_Mat3};
        for (double cm : alturas) {
            assertTrue(cm >= 0 && cm <= CURSO_MAX_CM, cm + " cm fora do curso (0 a " + CURSO_MAX_CM + ")");
        }
    }
}
