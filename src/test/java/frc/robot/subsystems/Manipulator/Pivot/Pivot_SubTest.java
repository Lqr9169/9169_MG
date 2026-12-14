package frc.robot.subsystems.Manipulator.Pivot;

import static frc.robot.subsystems.Manipulator.Pivot.PivotConstants.*;
import static org.junit.jupiter.api.Assertions.*;

import edu.wpi.first.hal.HAL;
import edu.wpi.first.wpilibj.simulation.DriverStationSim;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;

/** Testa a lógica do pivô sem hardware nenhum: uma IO de mentira no lugar dos SparkMax. */
class Pivot_SubTest {

    /** Finge ser o hardware: o teste escolhe os ângulos de A e B (em graus) e vê as tensões pedidas. */
    static class IOFalsa implements PivotIO {
        double grausA = 0;
        double grausB = 0;
        double voltsA = Double.NaN;
        double voltsB = Double.NaN;
        int zeradas = 0;

        @Override public void updateInputs(PivotIOInputs in) {
            // graus da garra → voltas dos motores (o contrário das contas do Pivot_Sub)
            in.posicaoRotacoes = rotacoesDosMotores((grausA + grausB) / 2.0, (grausB - grausA) / 2.0);
            in.velocidadeRotacoesPorSeg = new double[] {0, 0};
        }
        @Override public void setTensoes(double a, double b) { voltsA = a; voltsB = b; }
        @Override public void zerarEncoders() { zeradas++; grausA = 0; grausB = 0; }

        /** Coloca a garra numa rotação e inclinação (graus da garra). */
        void posicionar(double rotacao, double inclinacao) {
            grausA = rotacao - inclinacao;
            grausB = rotacao + inclinacao;
        }
    }

    private IOFalsa io;
    private Pivot_Sub sub;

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
        sub = new Pivot_Sub(io, () -> 0.0);
    }

    @Test
    void misturaSoRotacao() {
        assertArrayEquals(new double[] {4, 4}, Pivot_Sub.misturar(4, 0, 10), 1e-9);
    }

    @Test
    void misturaSoInclinacao() {
        assertArrayEquals(new double[] {-3, 3}, Pivot_Sub.misturar(0, 3, 10), 1e-9);
    }

    @Test
    void misturaEscalaMantendoRazao() {
        assertArrayEquals(new double[] {2 * 10.0 / 14, 14 * 10.0 / 14}, Pivot_Sub.misturar(8, 6, 10), 1e-9);
    }

    @Test
    void objetivoCortadoNosLimites() {
        sub.setInclinacao(80);
        assertEquals(INC_MAX_GRAUS, sub.getObjetivoInclinacao(), 1e-9);
        sub.setRotacao(-90);
        assertEquals(ROT_MIN_GRAUS, sub.getObjetivoRotacao(), 1e-9);
    }

    @Test
    void gatilhoNaoPassaDoLimite() {
        for (int i = 0; i < 500; i++) sub.ajustarInclinacao(1);
        assertEquals(INC_MAX_GRAUS, sub.getObjetivoInclinacao(), 1e-9);
    }

    @Test
    void desabilitadoSeguraAPosicao() {
        io.grausA = -10;
        io.grausB = 10;   // inclinação 10, rotação 0
        sub.periodic();
        assertEquals(10, sub.getObjetivoInclinacao(), 1e-9);
        assertEquals(10, sub.getInclinacao(), 1e-9);
        assertEquals(0, io.voltsA, 1e-9);
        assertEquals(0, io.voltsB, 1e-9);
    }

    @Test
    void habilitarNaoDaTranco() {
        io.grausA = -10;
        io.grausB = 10;
        sub.periodic();
        habilitar(true);
        sub.periodic();
        assertTrue(Math.abs(io.voltsA) < 0.5, "A = " + io.voltsA);
        assertTrue(Math.abs(io.voltsB) < 0.5, "B = " + io.voltsB);
    }

    @Test
    void kSAgeParadoComErro() {
        // KS_INC hoje é 0 (ver PivotConstants), então a regra do kS é testada com um kS qualquer.
        double ks = 0.3;
        assertEquals(ks, Pivot_Sub.atrito(ks, 0, 5), 1e-9);                       // parado, longe: sentido do erro
        assertEquals(-ks, Pivot_Sub.atrito(ks, 0, -5), 1e-9);
        assertEquals(0, Pivot_Sub.atrito(ks, 0, BANDA_MORTA_KS_GRAUS / 2), 1e-9); // parado, perto: nada
        assertEquals(-ks, Pivot_Sub.atrito(ks, -10, 5), 1e-9);                    // andando: sentido do perfil

        // no subsistema: parado com erro, a tensão empurra para o objetivo e o atrito é KS_INC
        habilitar(true);
        io.posicionar(0, 10);
        sub.periodic();
        sub.setInclinacao(15);
        ciclos(100);   // perfil acaba, posição não mexe
        assertTrue(sub.getTensaoInclinacao() > 0, "inc = " + sub.getTensaoInclinacao());
        assertEquals(KS_INC, sub.getTensaoAtritoInclinacao(), 1e-9);

        // erro abaixo da banda morta: sem atrito
        io.posicionar(0, 15 - BANDA_MORTA_KS_GRAUS / 2);
        ciclos(100);
        assertEquals(0, sub.getTensaoAtritoInclinacao(), 1e-9);
    }

    @Test
    void integralCresceComErroParadoEPara() {
        habilitar(true);
        io.posicionar(0, 10);
        sub.periodic();
        sub.setInclinacao(15);
        ciclos(100);   // erro de 5° parado por ~1,5 s depois do perfil: a integral soma
        double comIntegral = sub.getTensaoInclinacao();
        assertTrue(comIntegral > KP_INC * 5 + 0.5, "inc = " + comIntegral);
        ciclos(500);   // muito tempo: a integral para no limite
        assertEquals(KP_INC * 5 + INTEGRAL_MAX_INC_VOLTS + KS_INC, sub.getTensaoInclinacao(), 1e-6);
    }

    @Test
    void desabilitarZeraAIntegral() {
        habilitar(true);
        io.posicionar(0, 10);
        sub.periodic();
        sub.setInclinacao(15);
        ciclos(300);
        habilitar(false);
        sub.periodic();
        habilitar(true);
        sub.periodic();
        assertEquals(0, sub.getTensaoInclinacao(), 1e-6);   // objetivo = posição, integral zerada
    }

    @Test
    void integralSoComecaDepoisQueOPerfilChega() {
        habilitar(true);
        io.posicionar(0, 0);
        sub.periodic();
        sub.setInclinacao(-30);
        // A garra fica sempre 3° atrás do perfil, do mesmo lado (atrito no robô real).
        int ciclosAndando = 0;
        for (int i = 0; i < 200 && !sub.perfilInclinacaoNoObjetivo(); i++) {
            io.posicionar(0, sub.getPerfilInclinacao() + 3);
            sub.periodic();
            ciclosAndando++;
            assertEquals(0, sub.getTensaoIntegralInclinacao(), 1e-9, "ciclo " + i + " com o perfil andando");
        }
        assertTrue(ciclosAndando > 20, "o perfil devia levar ~1 s, levou " + ciclosAndando + " ciclos");
        assertTrue(sub.perfilInclinacaoNoObjetivo());

        // Perfil parado em −30 e a garra em −27: agora a integral soma (puxa para baixo).
        io.posicionar(0, -27);
        ciclos(10);
        assertTrue(sub.getTensaoIntegralInclinacao() < -0.1, "integral = " + sub.getTensaoIntegralInclinacao());
    }

    @Test
    void zerarAquiHabilitadoNaoFazNada() {
        io.posicionar(30, 10);
        sub.periodic();
        habilitar(true);
        sub.periodic();
        sub.setRotacao(90);
        sub.setInclinacao(-20);
        sub.zerarAqui();
        assertEquals(0, io.zeradas);
        assertEquals(90, sub.getObjetivoRotacao(), 1e-9);
        assertEquals(-20, sub.getObjetivoInclinacao(), 1e-9);
        assertEquals(30, sub.getRotacao(), 1e-9);
        assertEquals(10, sub.getInclinacao(), 1e-9);
    }

    @Test
    void zerarAquiZera() {
        io.posicionar(30, 10);
        sub.periodic();
        sub.setRotacao(90);
        sub.setInclinacao(-20);
        sub.zerarAqui();
        assertEquals(1, io.zeradas);
        assertEquals(0, sub.getObjetivoRotacao(), 1e-9);
        assertEquals(0, sub.getObjetivoInclinacao(), 1e-9);
        assertEquals(0, sub.getRotacao(), 1e-9);
        assertEquals(0, sub.getInclinacao(), 1e-9);
    }
}
