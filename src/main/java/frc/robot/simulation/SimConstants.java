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

    // ---- inclinador (SparkMax 15 + seguidor 16, Through Bore no DIO 0) ----
    /** 3 × MAXPlanetary 5:1 + MAX 90° (1:1) + corrente 18t → 60t ≈ 416,67:1 (CAD + EQUIPE). */
    public static final double INC_REDUCAO = 125.0 * 60.0 / 18.0;
    /** Centro de massa do inclinador até o eixo (CAD, junta "Revolute 1"). */
    public static final double INC_CG_M = 0.176;
    /** Centro da garra até o eixo do inclinador (EQUIPE). */
    public static final double GARRA_DISTANCIA_M = 0.55148;
    /** Momento de inércia em torno do eixo: inclinador + garra na ponta (kg·m²). */
    public static final double INC_MOMENTO_INERCIA =
        INC_MASSA_KG * INC_CG_M * INC_CG_M + GARRA_MASSA_KG * GARRA_DISTANCIA_M * GARRA_DISTANCIA_M;
    /**
     * Comprimento "equivalente" para o SingleJointedArmSim, que supõe uma barra uniforme
     * (gravidade = 3g/(2L)·cos θ). Com este L, o torque de gravidade fica igual ao real:
     * g · (m_inc·r_inc + m_garra·r_garra).
     */
    public static final double INC_BRACO_EQUIVALENTE_M =
        3 * INC_MOMENTO_INERCIA / (2 * (INC_MASSA_KG * INC_CG_M + GARRA_MASSA_KG * GARRA_DISTANCIA_M));
    /**
     * Ângulo do encoder (graus do código) com o braço na horizontal. Coerente com o CAD: na pose
     * desenhada o braço está a 80,46° da horizontal, que é o Ang_Intake (80°) do código.
     */
    public static final double INC_OFFSET_HORIZONTAL_GRAUS = 0.0;
    /** Batentes do braço na simulação (graus do código). ESTIMATIVA (posições usadas: 23° a 80°). */
    public static final double INC_MIN_GRAUS = 15;
    public static final double INC_MAX_GRAUS = 90;
    /** Onde o braço começa na simulação (Constants.Ang_Default). */
    public static final double INC_INICIAL_GRAUS = 45;

    // ---- pivô diferencial (SparkMax 17 e 18) ----
    /** Rotações do motor por volta da saída (CÓDIGO, PivotConstants). */
    public static final double PIVO_REDUCAO_A = frc.robot.subsystems.Manipulator.Pivot.PivotConstants.PivotGearBoxA;
    public static final double PIVO_REDUCAO_B = frc.robot.subsystems.Manipulator.Pivot.PivotConstants.PivotGearBoxB;
    /** Inércia da garra vista por cada motor, na saída (kg·m²). ESTIMATIVA. */
    public static final double PIVO_INERCIA = 0.02;

    // ---- intake (SparkMax 19) ----
    /** Redução motor → roda. ESTIMATIVA. */
    public static final double INTAKE_REDUCAO = 1.0;
    /** Inércia da roda (kg·m²). ESTIMATIVA. */
    public static final double INTAKE_INERCIA = 0.0005;
    /** Acima desta saída o intake está coletando (o código usa 0,5 para coletar e 0,15 para segurar). */
    public static final double INTAKE_SAIDA_COLETANDO = 0.3;
    /** Tempo coletando até a peça entrar. ESTIMATIVA. */
    public static final double INTAKE_TEMPO_PEGAR_S = 0.25;

    // ---- visualização ----
    // posições das peças para o modelo 3D: ver frc.robot.ModeloRobo (medidas do CAD)
    /** Limites da tensão da bateria simulada (V). */
    public static final double BATERIA_MIN_V = 6.0;
    public static final double BATERIA_MAX_V = 12.5;
}
