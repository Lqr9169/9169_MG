package frc.robot.subsystems.Elevator;

/**
 * Números do elevador. Cada valor diz de onde veio:
 * CAD (Onshape), EQUIPE (medido/informado), CÓDIGO ou ESTIMATIVA.
 *
 * Posição e objetivo ficam em rotações do motor (encoder interno do NEO líder, sem conversion
 * factor), com sinal: 0 = elevador embaixo, negativo = subindo. Subir = tensão negativa.
 */
public final class ElevatorConstants {
    private ElevatorConstants() {}

    // ---- CAN e DIO ----
    /** SparkMax líder (CÓDIGO, já estava no robô). */
    public static final int Elev_ME = 13;
    /** SparkMax seguidor, invertido (CÓDIGO, já estava no robô). */
    public static final int Elev_MD = 14;
    /** Fim de curso de baixo no DIO 1; apertado = elevador no zero (CÓDIGO, já estava no robô). */
    public static final int FIM_DE_CURSO_DIO = 1;

    // ---- limites (rotações do motor) ----
    /** Posição com o elevador embaixo, no fim de curso (CÓDIGO). */
    public static final double POSICAO_MIN_ROT = 0.0;
    /** Curso máximo para subir, negativo = sobe (EQUIPE, medido no robô). */
    public static final double POSICAO_MAX_SUBIDA_ROT = -22.0;

    // ---- centímetros ----
    /**
     * Quanto o carro sobe por rotação do motor, em cm: coroa 18T #25 (passo 0,635 cm) e caixa 9:1
     * → 18 × 0,635 / 9 = 1,27 cm (EQUIPE). Se medir no robô e não bater, corrija aqui: todos os
     * setpoints em cm passam por esta conta.
     */
    public static final double CM_POR_ROTACAO = 18 * 0.635 / 9.0;
    /** Curso máximo em cm (o mesmo POSICAO_MAX_SUBIDA_ROT): ≈ 27,9 cm. */
    public static final double CURSO_MAX_CM = cmDeRotacoes(POSICAO_MAX_SUBIDA_ROT);

    /** Altura em cm (positivo = subiu) → rotações do motor (negativo = subiu). */
    public static double rotacoesDeCm(double cm) {
        return -cm / CM_POR_ROTACAO;
    }

    /** Rotações do motor (negativo = subiu) → altura em cm (positivo = subiu). */
    public static double cmDeRotacoes(double rot) {
        return -rot * CM_POR_ROTACAO;
    }

    /**
     * Só vale o fim de curso quando o encoder está a menos disto do zero, em rotações (CÓDIGO).
     * Uma leitura falsa do fim de curso lá em cima zeraria o encoder e deixaria o corte do topo
     * cego (o carro bateria no limite físico); longe de baixo o sensor é ignorado e vira alerta.
     */
    public static final double FIM_DE_CURSO_JANELA_ROT = 1.5;
    /** Ciclos seguidos (20 ms) com o fim de curso apertado, dentro da janela, para zerar o encoder (CÓDIGO). */
    public static final int FIM_DE_CURSO_CICLOS = 3;

    // ---- controle (tensão em volts; posição em rotações do motor) ----
    /**
     * Proporcional em volts por rotação (EQUIPE + simulação, 11/12). Era 0,47 (o 0,039 antigo × 12 V):
     * fraco demais para corrigir o feedforward imperfeito — no robô o carro andava mais rápido que o
     * perfil subindo e passava 1,2–1,9 rot do alvo (log akit_26-12-11_17-22-14). Na simulação,
     * com um erro de feedforward parecido, 1,5 reduziu a passagem de 0,58 para 0,35 rot sem oscilar;
     * 2,5 seria melhor lá, mas sem folga e atrito na simulação preferimos um valor moderado.
     * Se o carro tremer em volta do alvo no robô, diminua.
     */
    public static final double KP = 1.5;
    /** Integral: não usado (ESTIMATIVA). */
    public static final double KI = 0.0;
    /** Derivativo: não usado (ESTIMATIVA). */
    public static final double KD = 0.0;
    /**
     * Volts para vencer o atrito estático. EQUIPE: caracterização no robô em 11/12 (torre em pé),
     * subir 0,75 V e descer 0,18 V → kS = 0,285. Na simulação a medida sai ~0,05 V acima do real.
     */
    public static final double KS = 0.285;
    /**
     * Volts para segurar o elevador parado, no módulo da gravidade. Conta: 7,2 kg de carga,
     * coroa 18T #25, redução 9:1, 2 NEO (CAD + EQUIPE). O log de 11/12 segurou com ~2% em −19,4
     * (EQUIPE). Valor inicial era 0,2 V pela conta; a caracterização no robô em 11/12 (torre em
     * pé, log akit_26-12-11_17-04-24) mediu 0,465 V (EQUIPE).
     */
    public static final double KG = 0.465;
    /** Volts por rot/s do motor: 12 V a 5676 rpm, a rotação livre do NEO (CÓDIGO). */
    public static final double KV = 12.0 / (5676.0 / 60.0);
    /**
     * Velocidade máxima do perfil, rot/s do motor (EQUIPE, ajustado no robô em 11/12). Era 60:
     * só o feedforward pedia ~8,3 V (kV·60 + kS + kG) com limite de 8,4 V, sem folga para o PID
     * frear — no log akit_26-12-11_17-13-42 o carro passou 1,8 rot da Matriz 3 (até −21,8, perto
     * do topo de −22) e 1,4 rot do fundo. Com 40 o feedforward fica em ~5,8 V.
     */
    public static final double VELOCIDADE_MAX = 40.0;
    /** Aceleração máxima do perfil, rot/s² do motor (EQUIPE, ajustado no robô em 11/12; era 200). */
    public static final double ACELERACAO_MAX = 120.0;
    /** Tensão máxima aplicada ao motor, 70% de 12 V (CÓDIGO). */
    public static final double TENSAO_MAX = 8.4;
    /** Erro aceito para considerar que chegou, em rotações do motor (ESTIMATIVA). */
    public static final double TOLERANCIA_ROT = 0.5;
    /** Perto do objetivo (dentro desta banda) o KS não é aplicado, para não vibrar (ESTIMATIVA). */
    public static final double BANDA_MORTA_KS_ROT = 0.15;

    /**
     * Tensão que compensa o peso. O elevador sobe com tensão negativa, então a compensação é
     * negativa; com a torre deitando, a gravidade ao longo do elevador diminui com o cosseno.
     *
     * @param inclinacaoFisicaGraus inclinação da torre a partir da vertical (0 = em pé)
     */
    public static double tensaoPeso(double inclinacaoFisicaGraus) {
        return -KG * Math.cos(Math.toRadians(inclinacaoFisicaGraus));
    }
}
