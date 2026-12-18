package frc.robot;

import edu.wpi.first.math.geometry.Rotation2d;

/**
 * Deixa a pilotagem da swerve mais suave. Tudo aqui é cálculo puro (sem hardware), para dar
 * para testar.
 *
 * <ul>
 *   <li>{@link #curva}: zona morta + curva quadrática no stick. Metade do curso dá ~1/4 da
 *       velocidade, então o piloto tem controle fino perto do zero e ainda chega na máxima.
 *   <li>{@link #translacao}: rampa no vetor de velocidade. Limita a aceleração, o que tira os
 *       trancos e a corrente de arrancada (que derrubava a bateria). Frear é mais rápido que
 *       acelerar, para o robô não "escorregar" depois de soltar o stick.
 *   <li>{@link #giro}: a mesma rampa para a rotação.
 *   <li>{@link #direcaoParaSegurar}: só trava a direção depois que o robô parou de girar. Antes
 *       ela travava no instante em que o stick era solto, e o PID puxava o robô de volta para um
 *       ângulo que ele já tinha passado (o "tranco" no fim de cada giro).
 * </ul>
 *
 * <p>Para ajustar no treino: ACELERACAO maior = mais agressivo; menor = mais suave.
 */
public class PilotagemSwerve {
    /** Stick abaixo disso conta como zero (drift dos controles). */
    public static final double ZONA_MORTA = 0.08;
    /** m/s² ao ganhar velocidade. 5 m/s² = 0 a 3 m/s em ~0,6 s (EQUIPE 18/12: era 4; o +15% (5,75) foi desfeito). */
    public static final double ACELERACAO = 5.0;
    /** m/s² ao perder velocidade ou mudar de direção (EQUIPE 18/12: era 7; o +15% (9,8) foi desfeito). */
    public static final double DESACELERACAO = 8.5;
    /** rad/s² no giro. 18 rad/s² = parado até o giro máximo (1 volta/s) em ~0,35 s (EQUIPE 18/12: era 12; o +15% (20,7) foi desfeito). */
    public static final double ACELERACAO_GIRO = 18.0;
    /** Abaixo disso (rad/s) o robô é considerado parado de girar e a direção é travada. */
    public static final double GIRO_PARADO_RAD_S = 0.15;

    /** Altura do carro (m) até onde a aceleração é a normal. */
    public static final double ALTURA_LIVRE_M = 0.05;
    /** Altura do carro (m) a partir da qual a aceleração fica no mínimo (Mat3 ≈ 0,25 m). */
    public static final double ALTURA_CHEIA_M = 0.25;
    /** Fração da aceleração/frenagem com o elevador todo em cima (centro de massa alto). */
    public static final double FATOR_MINIMO = 0.4;

    // PROTEÇÃO DA BATERIA (EQUIPE 18/12) //
    // Nos logs de 18/12 a bateria caía abaixo de 6,8 V (brownout do roboRIO: 6,75 V) nas
    // arrancadas. Quando a tensão cai, a aceleração e o giro são reduzidos na hora; quando ela
    // volta, sobem aos poucos (senão o robô acelera de novo e derruba a bateria outra vez).
    /** Tensão (V) acima da qual não há limite. */
    public static final double TENSAO_LIVRE_V = 8.5;
    /** Tensão (V) em que a aceleração fica no mínimo. Acima do brownout (6,75 V). */
    public static final double TENSAO_CRITICA_V = 7.2;
    /** Fração da aceleração/giro com a bateria na tensão crítica. */
    public static final double FATOR_BATERIA_MINIMO = 0.3;
    /** Quanto o fator sobe por segundo depois que a tensão volta (0,3 → 1 em ~0,5 s). */
    public static final double RECUPERACAO_POR_S = 1.5;

    /** rad/s de giro por rad de erro na correção de direção. */
    public static final double KP_DIRECAO = 2.0;
    /** Erro (graus) a partir do qual a correção liga... */
    public static final double LIGA_CORRECAO_GRAUS = 3.0;
    /** ...e abaixo do qual ela desliga. A folga entre os dois evita liga-desliga (barulho). */
    public static final double DESLIGA_CORRECAO_GRAUS = 1.0;

    private static final double DT_PADRAO = 0.02;
    /** Se passou mais que isso desde a última chamada (robô desabilitado), recomeça do zero. */
    private static final double DT_MAXIMO = 0.1;

    private double vx, vy, w;
    private Rotation2d alvo;
    private boolean corrigindo;
    private double fatorElevador = 1.0;
    private double fatorBateria = 1.0;

    /** Stick (-1..1) para fração da velocidade (-1..1): zona morta reescalada + curva ao quadrado. */
    public static double curva(double stick) {
        double a = Math.min(1.0, Math.abs(stick));
        if (a < ZONA_MORTA) return 0.0;
        double x = (a - ZONA_MORTA) / (1.0 - ZONA_MORTA);
        return Math.copySign(x * x, stick);
    }

    /**
     * Quanto da aceleração usar com o carro do elevador nessa altura (m): 1 embaixo, caindo em
     * linha reta até {@link #FATOR_MINIMO} em cima. Com o elevador alto o centro de massa sobe e
     * arrancar ou frear forte pode tombar o robô.
     */
    public static double fatorAceleracao(double alturaM) {
        double t = (alturaM - ALTURA_LIVRE_M) / (ALTURA_CHEIA_M - ALTURA_LIVRE_M);
        t = Math.max(0.0, Math.min(1.0, t));
        return 1.0 - t * (1.0 - FATOR_MINIMO);
    }

    /** Informa a altura atual do carro (m). Vale para aceleração e frenagem, não para o giro. */
    public void setAlturaElevador(double alturaM) {
        fatorElevador = fatorAceleracao(alturaM);
    }

    /**
     * Quanto da aceleração usar com a bateria nessa tensão (V): 1 acima de {@link #TENSAO_LIVRE_V},
     * caindo em linha reta até {@link #FATOR_BATERIA_MINIMO} em {@link #TENSAO_CRITICA_V}.
     */
    public static double fatorTensao(double volts) {
        double t = (TENSAO_LIVRE_V - volts) / (TENSAO_LIVRE_V - TENSAO_CRITICA_V);
        t = Math.max(0.0, Math.min(1.0, t));
        return 1.0 - t * (1.0 - FATOR_BATERIA_MINIMO);
    }

    /**
     * Informa a tensão da bateria (V). Chamar uma vez por ciclo, antes de translacao/giro. Se a
     * tensão cai, o fator cai na hora; se sobe, o fator sobe no máximo
     * {@link #RECUPERACAO_POR_S} por segundo. Vale para aceleração, frenagem e giro.
     */
    public void setTensaoBateria(double volts, double dt) {
        double alvo = fatorTensao(volts);
        if (alvo <= fatorBateria) {
            fatorBateria = alvo;
        } else {
            fatorBateria = Math.min(alvo, fatorBateria + RECUPERACAO_POR_S * Math.min(dt, DT_MAXIMO));
        }
    }

    /** Fator atual da proteção da bateria (1 = sem limite). */
    public double getFatorBateria() {
        return fatorBateria;
    }

    /** Velocidade pedida (m/s) → velocidade com rampa. Chamar uma vez por ciclo. */
    public double[] translacao(double pedidoX, double pedidoY, double dt) {
        if (dt > DT_MAXIMO) { zerar(); dt = DT_PADRAO; }
        double dx = pedidoX - vx, dy = pedidoY - vy;
        double distancia = Math.hypot(dx, dy);
        boolean ganhando = Math.hypot(pedidoX, pedidoY) > Math.hypot(vx, vy);
        double maximo = (ganhando ? ACELERACAO : DESACELERACAO) * fatorElevador * fatorBateria * dt;
        if (distancia > maximo) {
            vx += dx / distancia * maximo;
            vy += dy / distancia * maximo;
        } else {
            vx = pedidoX;
            vy = pedidoY;
        }
        return new double[] {vx, vy};
    }

    /** Giro pedido (rad/s) → giro com rampa. Chamar uma vez por ciclo. */
    public double giro(double pedido, double dt) {
        if (dt > DT_MAXIMO) { zerar(); dt = DT_PADRAO; }
        double maximo = ACELERACAO_GIRO * fatorBateria * dt;
        w += Math.max(-maximo, Math.min(maximo, pedido - w));
        return w;
    }

    /**
     * @param girando true enquanto o piloto está mandando girar (stick ou rampa ainda ativa)
     * @param atual direção atual do robô
     * @param giroMedidoRadS velocidade de giro medida do robô
     * @return direção que o controle de heading deve segurar, ou null para não segurar ainda
     */
    public Rotation2d direcaoParaSegurar(boolean girando, Rotation2d atual, double giroMedidoRadS) {
        if (girando) {
            alvo = null;
        } else if (alvo == null && Math.abs(giroMedidoRadS) < GIRO_PARADO_RAD_S) {
            alvo = atual;
        }
        return alvo;
    }

    /**
     * Giro (rad/s) para voltar à direção travada. Só proporcional, sem derivativo (o D em cima da
     * leitura do giroscópio gerava ruído), e com tolerância: erros pequenos dão zero, para as
     * rodas não ficarem virando de um lado para o outro com o robô parado.
     */
    public double correcaoDirecao(Rotation2d alvo, Rotation2d atual, double maximo) {
        double erro = alvo.minus(atual).getRadians();   // já vem entre -pi e pi
        double erroGraus = Math.abs(Math.toDegrees(erro));
        if (corrigindo ? erroGraus < DESLIGA_CORRECAO_GRAUS : erroGraus < LIGA_CORRECAO_GRAUS) {
            corrigindo = false;
            return 0.0;
        }
        corrigindo = true;
        return Math.max(-maximo, Math.min(maximo, KP_DIRECAO * erro));
    }

    /** Esquece rampa e direção travada (ex.: ao trocar de modo). */
    public void zerar() {
        vx = 0; vy = 0; w = 0; alvo = null; corrigindo = false;
    }
}
