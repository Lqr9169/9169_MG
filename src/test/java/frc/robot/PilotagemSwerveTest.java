package frc.robot;

import static org.junit.jupiter.api.Assertions.*;

import edu.wpi.first.math.geometry.Rotation2d;
import org.junit.jupiter.api.Test;

class PilotagemSwerveTest {
    private static final double DT = 0.02;

    // ---------- curva do stick ----------
    @Test
    void zonaMortaNaoMexeERobotComecaDeLeve() {
        assertEquals(0, PilotagemSwerve.curva(0.0), 1e-12);
        assertEquals(0, PilotagemSwerve.curva(PilotagemSwerve.ZONA_MORTA * 0.99), 1e-12);
        // logo depois da zona morta a saída começa perto de zero (sem degrau)
        assertTrue(PilotagemSwerve.curva(PilotagemSwerve.ZONA_MORTA + 0.01) < 0.01);
    }

    @Test
    void curvaVaiDeZeroAUmSemPularESimetrica() {
        assertEquals(1, PilotagemSwerve.curva(1.0), 1e-12);
        assertEquals(-1, PilotagemSwerve.curva(-1.0), 1e-12);
        assertEquals(1, PilotagemSwerve.curva(1.3), 1e-12);   // stick nunca passa de 1
        double anterior = 0;
        for (double x = 0; x <= 1.0001; x += 0.01) {
            double y = PilotagemSwerve.curva(x);
            assertTrue(y >= anterior - 1e-12, "a curva tem que só subir: " + x);
            assertTrue(y - anterior < 0.05, "degrau em " + x + ": " + anterior + " → " + y);
            assertEquals(-y, PilotagemSwerve.curva(-x), 1e-12);
            anterior = y;
        }
    }

    @Test
    void metadeDoStickDaMenosQueMetadeDaVelocidade() {
        double meio = PilotagemSwerve.curva(0.5);
        assertTrue(meio > 0.1 && meio < 0.4, "controle fino no começo do curso: " + meio);
    }

    // ---------- rampa de velocidade ----------
    @Test
    void arrancadaLevaOTempoDaAceleracao() {
        PilotagemSwerve p = new PilotagemSwerve();
        double t = 0; double[] v = {0, 0};
        while (v[0] < 2.5 - 1e-9 && t < 5) { v = p.translacao(2.5, 0, DT); t += DT; }
        assertEquals(2.5 / PilotagemSwerve.ACELERACAO, t, 2 * DT);
        // nunca muda mais que aceleração × dt num ciclo
        PilotagemSwerve q = new PilotagemSwerve();
        double[] a = q.translacao(2.5, 0, DT);
        assertEquals(PilotagemSwerve.ACELERACAO * DT, Math.hypot(a[0], a[1]), 1e-9);
    }

    @Test
    void frearEhMaisRapidoQueAcelerar() {
        PilotagemSwerve p = new PilotagemSwerve();
        for (int i = 0; i < 200; i++) p.translacao(2.5, 0, DT);
        double t = 0; double[] v = {2.5, 0};
        while (v[0] > 1e-9 && t < 5) { v = p.translacao(0, 0, DT); t += DT; }
        assertEquals(2.5 / PilotagemSwerve.DESACELERACAO, t, 2 * DT);
        assertTrue(PilotagemSwerve.DESACELERACAO > PilotagemSwerve.ACELERACAO);
    }

    @Test
    void mudarDeDirecaoNaoFazCurvaEmL() {
        // a rampa é no vetor: indo em X e pedindo Y, a velocidade gira suave, sem zerar X antes
        PilotagemSwerve p = new PilotagemSwerve();
        for (int i = 0; i < 200; i++) p.translacao(2.0, 0, DT);
        double[] v = p.translacao(0, 2.0, DT);
        double mudanca = Math.hypot(v[0] - 2.0, v[1]);
        assertTrue(mudanca <= PilotagemSwerve.DESACELERACAO * DT + 1e-9, "mudou demais num ciclo: " + mudanca);
    }

    @Test
    void depoisDeParadoMuitoTempoComecaDoZero() {
        PilotagemSwerve p = new PilotagemSwerve();
        for (int i = 0; i < 200; i++) p.translacao(2.5, 0, DT);
        double[] v = p.translacao(2.5, 0, 1.0);   // ficou 1 s sem rodar (desabilitado)
        assertEquals(PilotagemSwerve.ACELERACAO * DT, Math.hypot(v[0], v[1]), 1e-9);
    }

    @Test
    void giroTambemTemRampa() {
        PilotagemSwerve p = new PilotagemSwerve();
        double w = p.giro(4.0, DT);
        assertEquals(PilotagemSwerve.ACELERACAO_GIRO * DT, w, 1e-9);
    }

    // ---------- segurar a direção ----------
    @Test
    void enquantoGiraNaoSeguraDirecao() {
        PilotagemSwerve p = new PilotagemSwerve();
        assertNull(p.direcaoParaSegurar(true, Rotation2d.fromDegrees(30), 2.0));
    }

    @Test
    void soltarOGiroEsperaORoboParar() {
        PilotagemSwerve p = new PilotagemSwerve();
        p.direcaoParaSegurar(true, Rotation2d.fromDegrees(30), 2.0);
        // soltou o stick mas o robô ainda gira: não trava num ângulo que ele já passou
        assertNull(p.direcaoParaSegurar(false, Rotation2d.fromDegrees(40), 1.5));
        assertNull(p.direcaoParaSegurar(false, Rotation2d.fromDegrees(48), 0.6));
        // parou de girar: segura onde está agora
        Rotation2d alvo = p.direcaoParaSegurar(false, Rotation2d.fromDegrees(52), 0.05);
        assertNotNull(alvo);
        assertEquals(52, alvo.getDegrees(), 1e-9);
        // e continua segurando o mesmo ângulo, mesmo se for empurrado
        assertEquals(52, p.direcaoParaSegurar(false, Rotation2d.fromDegrees(60), 0.4).getDegrees(), 1e-9);
    }

    @Test
    void depoisDeParadoMuitoTempoEsqueceADirecaoTravada() {
        PilotagemSwerve p = new PilotagemSwerve();
        p.direcaoParaSegurar(false, Rotation2d.fromDegrees(10), 0.0);
        p.translacao(0, 0, 1.0);   // voltou do autônomo / desabilitado
        assertEquals(90, p.direcaoParaSegurar(false, Rotation2d.fromDegrees(90), 0.0).getDegrees(), 1e-9);
    }

    // ---------- correção da direção ----------
    private static final double MAX = 4.7;

    @Test
    void erroPequenoNaoCorrigeParaAsRodasNaoFicaremMexendo() {
        PilotagemSwerve p = new PilotagemSwerve();
        assertEquals(0, p.correcaoDirecao(Rotation2d.fromDegrees(2), Rotation2d.fromDegrees(0), MAX), 1e-12);
        assertEquals(0, p.correcaoDirecao(Rotation2d.fromDegrees(-2), Rotation2d.fromDegrees(0), MAX), 1e-12);
    }

    @Test
    void erroGrandeCorrigeParaOLadoCertoEProporcional() {
        PilotagemSwerve p = new PilotagemSwerve();
        double w10 = p.correcaoDirecao(Rotation2d.fromDegrees(10), Rotation2d.fromDegrees(0), MAX);
        assertEquals(PilotagemSwerve.KP_DIRECAO * Math.toRadians(10), w10, 1e-9);
        assertTrue(p.correcaoDirecao(Rotation2d.fromDegrees(-10), Rotation2d.fromDegrees(0), MAX) < 0);
    }

    @Test
    void correcaoPegaOCaminhoMaisCurtoPassandoPor180() {
        PilotagemSwerve p = new PilotagemSwerve();
        double w = p.correcaoDirecao(Rotation2d.fromDegrees(175), Rotation2d.fromDegrees(-175), MAX);
        assertTrue(w < 0, "de -175 para 175 é girar 10° para trás: " + w);
        assertEquals(-PilotagemSwerve.KP_DIRECAO * Math.toRadians(10), w, 1e-9);
    }

    @Test
    void correcaoNuncaPassaDoGiroMaximo() {
        PilotagemSwerve p = new PilotagemSwerve();
        assertEquals(MAX, p.correcaoDirecao(Rotation2d.fromDegrees(170), Rotation2d.fromDegrees(0), MAX), 1e-9);
    }

    @Test
    void quandoComecaACorrigirVaiAteQuaseZeroSemFicarLigandoEDesligando() {
        PilotagemSwerve p = new PilotagemSwerve();
        assertTrue(p.correcaoDirecao(Rotation2d.fromDegrees(5), Rotation2d.fromDegrees(0), MAX) > 0);
        // já corrigindo: 2° ainda corrige (não para na beirada da tolerância)
        assertTrue(p.correcaoDirecao(Rotation2d.fromDegrees(2), Rotation2d.fromDegrees(0), MAX) > 0);
        // chegou perto: para
        assertEquals(0, p.correcaoDirecao(Rotation2d.fromDegrees(0.5), Rotation2d.fromDegrees(0), MAX), 1e-12);
        // parado: 2° de novo não liga
        assertEquals(0, p.correcaoDirecao(Rotation2d.fromDegrees(2), Rotation2d.fromDegrees(0), MAX), 1e-12);
    }

    // ---------- aceleração pela altura do elevador ----------
    @Test
    void elevadorEmbaixoNaoLimita() {
        assertEquals(1.0, PilotagemSwerve.fatorAceleracao(0.0), 1e-12);
        assertEquals(1.0, PilotagemSwerve.fatorAceleracao(PilotagemSwerve.ALTURA_LIVRE_M), 1e-12);
    }

    @Test
    void elevadorEmCimaUsaOMinimoEMeioCaminhoFicaNoMeio() {
        assertEquals(PilotagemSwerve.FATOR_MINIMO, PilotagemSwerve.fatorAceleracao(PilotagemSwerve.ALTURA_CHEIA_M), 1e-12);
        assertEquals(PilotagemSwerve.FATOR_MINIMO, PilotagemSwerve.fatorAceleracao(1.0), 1e-12);
        double meio = (PilotagemSwerve.ALTURA_LIVRE_M + PilotagemSwerve.ALTURA_CHEIA_M) / 2;
        assertEquals((1.0 + PilotagemSwerve.FATOR_MINIMO) / 2, PilotagemSwerve.fatorAceleracao(meio), 1e-9);
        assertTrue(PilotagemSwerve.FATOR_MINIMO > 0.2 && PilotagemSwerve.FATOR_MINIMO < 1.0);
    }

    @Test
    void comElevadorAltoArrancaEFreiaMaisDevagar() {
        PilotagemSwerve p = new PilotagemSwerve();
        p.setAlturaElevador(PilotagemSwerve.ALTURA_CHEIA_M);
        double[] a = p.translacao(2.5, 0, DT);
        assertEquals(PilotagemSwerve.ACELERACAO * PilotagemSwerve.FATOR_MINIMO * DT, a[0], 1e-9);
        for (int i = 0; i < 300; i++) p.translacao(2.5, 0, DT);
        double[] f = p.translacao(0, 0, DT);
        assertEquals(2.5 - PilotagemSwerve.DESACELERACAO * PilotagemSwerve.FATOR_MINIMO * DT, f[0], 1e-9);
    }

    @Test
    void giroNaoDependeDoElevador() {
        PilotagemSwerve p = new PilotagemSwerve();
        p.setAlturaElevador(PilotagemSwerve.ALTURA_CHEIA_M);
        assertEquals(PilotagemSwerve.ACELERACAO_GIRO * DT, p.giro(4.0, DT), 1e-9);
    }

    // ---------- proteção da bateria (brownout) ----------
    @Test
    void bateriaBoaNaoLimitaEFracaUsaOMinimo() {
        assertEquals(1.0, PilotagemSwerve.fatorTensao(12.5), 1e-12);
        assertEquals(1.0, PilotagemSwerve.fatorTensao(PilotagemSwerve.TENSAO_LIVRE_V), 1e-12);
        assertEquals(PilotagemSwerve.FATOR_BATERIA_MINIMO, PilotagemSwerve.fatorTensao(PilotagemSwerve.TENSAO_CRITICA_V), 1e-12);
        assertEquals(PilotagemSwerve.FATOR_BATERIA_MINIMO, PilotagemSwerve.fatorTensao(5.0), 1e-12);
        double meio = (PilotagemSwerve.TENSAO_LIVRE_V + PilotagemSwerve.TENSAO_CRITICA_V) / 2;
        assertEquals((1.0 + PilotagemSwerve.FATOR_BATERIA_MINIMO) / 2, PilotagemSwerve.fatorTensao(meio), 1e-9);
        // a faixa precisa ficar acima do brownout do roboRIO (6,75 V)
        assertTrue(PilotagemSwerve.TENSAO_CRITICA_V > 6.75);
        assertTrue(PilotagemSwerve.TENSAO_LIVRE_V > PilotagemSwerve.TENSAO_CRITICA_V);
    }

    @Test
    void quedaDeTensaoCortaAAceleracaoNaHora() {
        PilotagemSwerve p = new PilotagemSwerve();
        p.setTensaoBateria(PilotagemSwerve.TENSAO_CRITICA_V, DT);
        assertEquals(PilotagemSwerve.FATOR_BATERIA_MINIMO, p.getFatorBateria(), 1e-12);
        double[] a = p.translacao(3.0, 0, DT);
        assertEquals(PilotagemSwerve.ACELERACAO * PilotagemSwerve.FATOR_BATERIA_MINIMO * DT, a[0], 1e-9);
        assertEquals(PilotagemSwerve.ACELERACAO_GIRO * PilotagemSwerve.FATOR_BATERIA_MINIMO * DT, p.giro(6.0, DT), 1e-9);
    }

    @Test
    void depoisDaQuedaVoltaAosPoucos() {
        PilotagemSwerve p = new PilotagemSwerve();
        p.setTensaoBateria(PilotagemSwerve.TENSAO_CRITICA_V, DT);
        p.setTensaoBateria(12.5, DT);   // a tensão volta logo, mas o fator sobe devagar
        assertEquals(PilotagemSwerve.FATOR_BATERIA_MINIMO + PilotagemSwerve.RECUPERACAO_POR_S * DT, p.getFatorBateria(), 1e-9);
        for (int i = 0; i < 100; i++) p.setTensaoBateria(12.5, DT);   // 2 s depois
        assertEquals(1.0, p.getFatorBateria(), 1e-12);
    }

    @Test
    void bateriaEElevadorSeMultiplicamNaTranslacao() {
        PilotagemSwerve p = new PilotagemSwerve();
        p.setAlturaElevador(PilotagemSwerve.ALTURA_CHEIA_M);
        p.setTensaoBateria(PilotagemSwerve.TENSAO_CRITICA_V, DT);
        double[] a = p.translacao(3.0, 0, DT);
        assertEquals(PilotagemSwerve.ACELERACAO * PilotagemSwerve.FATOR_MINIMO * PilotagemSwerve.FATOR_BATERIA_MINIMO * DT, a[0], 1e-9);
    }
}
