package frc.robot.subsystems.Incliner;

import edu.wpi.first.math.MathUtil;

/**
 * Números do inclinador. Cada valor diz de onde veio:
 * CAD (Onshape, "Elevador de corrente"), EQUIPE (medido/informado), CÓDIGO ou ESTIMATIVA.
 *
 * Ângulos estão em "graus do encoder" (o Through Bore no eixo sextavado, 1:1), já com sinal:
 * 0 = torre em pé, positivo = torre deitando para a frente. O encoder mostra 358 em pé; o código
 * transforma isso em −2 (ver {@link #anguloComSinal}).
 */
public final class InclinerConstants {
    private InclinerConstants() {}

    // ---- CAN e DIO ----
    public static final int Ang_ME = 15;   // líder
    public static final int Ang_MD = 16;   // seguidor, invertido
    public static final int ENCODER_DIO = 0;
    /** Deslocamento de zero do Through Bore (CÓDIGO, já estava no robô). */
    public static final double ENCODER_OFFSET = 0.729;

    // ---- mecânica ----
    /** 3 × MAXPlanetary 5:1 + MAX 90° (1:1) + corrente 18t → 60t ≈ 416,67:1 (CAD + EQUIPE). */
    public static final double REDUCAO = 125.0 * 60.0 / 18.0;
    /** Graus do eixo por rotação do motor (≈ 0,864°). Vai no positionConversionFactor do SparkMax. */
    public static final double GRAUS_POR_ROTACAO_MOTOR = 360.0 / REDUCAO;

    // ---- calibração (EQUIPE) ----
    /** Leitura com a torre totalmente em pé: 358 → −2 com sinal. */
    public static final double ENCODER_VERTICAL_GRAUS = -2.0;
    /** Leitura com a torre deitada na horizontal. */
    public static final double ENCODER_HORIZONTAL_GRAUS = 80.0;

    // ---- limites ----
    /**
     * Limites do código. Não há batente mecânico perto da vertical nem da horizontal (EQUIPE):
     * os limites são as duas posições medidas. Qualquer objetivo fora daqui é cortado.
     */
    public static final double ANGULO_MIN_GRAUS = ENCODER_VERTICAL_GRAUS;
    public static final double ANGULO_MAX_GRAUS = ENCODER_HORIZONTAL_GRAUS;
    /**
     * Soft limits gravados no SparkMax, um pouco além dos limites do código. É a segunda camada:
     * vale mesmo se o código do robô travar ou tiver um bug.
     */
    public static final double SOFT_LIMIT_TRAS_GRAUS = ANGULO_MIN_GRAUS - 4.0;
    public static final double SOFT_LIMIT_FRENTE_GRAUS = ANGULO_MAX_GRAUS + 4.0;

    // ---- controle ----
    /** Proporcional em volts por grau: 0,023 (o ganho antigo, em saída −1..1) × 12 V. */
    public static final double KP = 0.023 * 12.0;
    public static final double KI = 0.0;
    public static final double KD = 0.0;
    /** Volts para vencer o atrito antes de mexer. ESTIMATIVA: 0 até medir no robô. */
    public static final double KS = 0.0;
    /**
     * Volts por grau/s. Conta: NEO livre ≈ 5676 rpm ÷ 416,67 × 6 = 81,7 °/s em 12 V
     * → 12 / 81,7 ≈ 0,147. Faz o braço acompanhar o perfil sem esperar o erro crescer.
     */
    public static final double KV = 12.0 / (5676.0 / REDUCAO * 6.0);
    /** Velocidade e aceleração máximas do perfil (°/s e °/s²). ESTIMATIVA: ajuste no robô. */
    public static final double VELOCIDADE_MAX = 60.0;
    public static final double ACELERACAO_MAX = 120.0;
    /** Tensão máxima mandada aos motores (V). */
    public static final double TENSAO_MAX = 10.0;
    /** Erro (graus) para o comando considerar que chegou. */
    public static final double TOLERANCIA_GRAUS = 2.0;

    // ---- massas que o inclinador carrega (CAD, tools/modelo-3d/massas_cad.py) ----
    // Medidas no referencial da torre: x para a frente (lado da bateria), z ao longo da torre,
    // origem no eixo do inclinador, com o carro embaixo.
    /** Torre do elevador (não sobe). */
    public static final double TORRE_MASSA_KG = 4.098;
    public static final double TORRE_CG_X_M = -0.048;
    public static final double TORRE_CG_Z_M = 0.020;
    public static final double TORRE_INERCIA = 0.128;
    /** Carro + garra: sobem juntos ao longo da torre. */
    public static final double MOVEL_MASSA_KG = 4.633 + 2.544;
    public static final double MOVEL_CG_X_M = -0.093;
    public static final double MOVEL_CG_Z_M = 0.4350;
    public static final double MOVEL_INERCIA = 0.529 + 1.239;
    private static final double G = 9.81;

    /** Leitura do Through Bore (0..360) → graus com sinal (−180..180). 358 vira −2. */
    public static double anguloComSinal(double grausBrutos) {
        return MathUtil.inputModulus(grausBrutos, -180.0, 180.0);
    }

    /**
     * Graus físicos da torre a partir da vertical, por grau do encoder. O encoder anda 82° entre
     * em pé e deitada, mas a torre anda 90°. Enquanto não se descobre por quê (folga no sextavado?
     * medição?), a conversão estica a escala para bater nas duas medidas da equipe.
     */
    public static final double FISICO_POR_ENCODER = 90.0 / (ENCODER_HORIZONTAL_GRAUS - ENCODER_VERTICAL_GRAUS);

    /** Graus do encoder → graus físicos da torre a partir da vertical (0 = em pé, 90 = deitada). */
    public static double anguloFisico(double grausEncoder) {
        return (grausEncoder - ENCODER_VERTICAL_GRAUS) * FISICO_POR_ENCODER;
    }

    /** Graus físicos → graus do encoder (o inverso de {@link #anguloFisico}). */
    public static double anguloEncoder(double grausFisicos) {
        return ENCODER_VERTICAL_GRAUS + grausFisicos / FISICO_POR_ENCODER;
    }

    /**
     * Torque da gravidade no eixo do encoder (N·m). Positivo = puxa para a frente (aumenta o ângulo).
     * Perto da vertical o CG fica atrás do eixo e a gravidade puxa para trás; deitando, puxa para a frente.
     *
     * @param grausEncoder ângulo com sinal
     * @param alturaM      quanto o carro subiu na torre
     */
    public static double torqueGravidade(double grausEncoder, double alturaM) {
        double phi = Math.toRadians(anguloFisico(grausEncoder));
        double c = Math.cos(phi), s = Math.sin(phi);
        // distância horizontal de cada CG até o eixo, com a torre inclinada phi para a frente
        double xTorre = TORRE_CG_X_M * c + TORRE_CG_Z_M * s;
        double xMovel = MOVEL_CG_X_M * c + (MOVEL_CG_Z_M + Math.max(0.0, alturaM)) * s;
        double torqueTorre = G * (TORRE_MASSA_KG * xTorre + MOVEL_MASSA_KG * xMovel);
        // trabalho virtual: girar 1 grau do encoder gira FISICO_POR_ENCODER graus da torre
        return torqueTorre * FISICO_POR_ENCODER;
    }

    /** Momento de inércia visto pelo eixo do encoder (kg·m²), crescendo com a altura do carro. */
    public static double inercia(double alturaM) {
        double h = Math.max(0.0, alturaM);
        double z = MOVEL_CG_Z_M;
        double torre = TORRE_INERCIA + MOVEL_INERCIA + MOVEL_MASSA_KG * ((z + h) * (z + h) - z * z);
        return torre * FISICO_POR_ENCODER * FISICO_POR_ENCODER;
    }
}
