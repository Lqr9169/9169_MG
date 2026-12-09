package frc.robot.simulation;

/**
 * Números da simulação dos mecanismos. Cada valor diz de onde veio:
 * CAD (Onshape, "Montagem do Tetris"), EQUIPE (medido/informado), CÓDIGO, ou ESTIMATIVA.
 * Corrija as ESTIMATIVAS quando medir no robô.
 */
public final class SimConstants {
    private SimConstants() {}

    /** Período do loop do robô (s). */
    public static final double DT = 0.02;

    // ---- massas que o elevador carrega ----
    /** Inclinador completo (CAD). */
    public static final double INC_MASSA_KG = 4.19;
    /** Garra diferencial: pivô + intake (CAD, documento "Garra Diferencial"). */
    public static final double GARRA_MASSA_KG = 6.94;

    // ---- elevador (SparkMax 13 + seguidor 14) ----
    /** Passo da corrente #25 (m). */
    public static final double PASSO_CORRENTE_25_M = 0.00635;
    /** Caixa 9:1 (EQUIPE). */
    public static final double ELEV_REDUCAO = 9.0;
    /** Coroa de 18 dentes no eixo de saída (EQUIPE): raio primitivo. */
    public static final double ELEV_RAIO_COROA_M = 18 * PASSO_CORRENTE_25_M / (2 * Math.PI);
    /** Quanto o carro sobe por rotação do motor: 1,27 cm (EQUIPE). */
    public static final double ELEV_METROS_POR_ROTACAO = 18 * PASSO_CORRENTE_25_M / ELEV_REDUCAO;
    /** Carro do elevador sem o que vai nele. ESTIMATIVA. */
    public static final double ELEV_MASSA_CARRO_KG = 2.0;
    /** Massa que sobe: carro + inclinador + garra. */
    public static final double ELEV_MASSA_KG = ELEV_MASSA_CARRO_KG + INC_MASSA_KG + GARRA_MASSA_KG;
    /** Curso máximo. ESTIMATIVA ("Mat3" = −26,7 rot ≈ 0,34 m). */
    public static final double ELEV_ALTURA_MAX_M = 0.40;
    /** Abaixo desta altura o fim de curso (DIO 1) fica apertado. */
    public static final double ELEV_FIM_DE_CURSO_M = 0.005;
}
