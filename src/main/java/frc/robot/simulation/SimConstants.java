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

    // ---- elevador (SparkMax 13 + seguidor 14) ----
    /** Passo da corrente #25 (m). */
    public static final double PASSO_CORRENTE_25_M = 0.00635;
    /** Caixa 9:1 (EQUIPE). */
    public static final double ELEV_REDUCAO = 9.0;
    /** Coroa de 18 dentes no eixo de saída (EQUIPE): raio primitivo. */
    public static final double ELEV_RAIO_COROA_M = 18 * PASSO_CORRENTE_25_M / (2 * Math.PI);
    /** Quanto o carro sobe por rotação do motor: 1,27 cm (EQUIPE). */
    public static final double ELEV_METROS_POR_ROTACAO = 18 * PASSO_CORRENTE_25_M / ELEV_REDUCAO;
    /**
     * Massa que sobe: carro + garra (CAD, tools/modelo-3d/massas_cad.py). O inclinador NÃO sobe:
     * ele fica no chassi e gira a torre. A simulação trata o elevador como vertical; com a torre
     * inclinada o peso ao longo dela é menor (× cos), então o sim exagera um pouco a carga.
     */
    public static final double ELEV_MASSA_KG = frc.robot.subsystems.Incliner.InclinerConstants.MOVEL_MASSA_KG;
    /** Curso máximo. ESTIMATIVA ("Mat3" = −26,7 rot ≈ 0,34 m). */
    public static final double ELEV_ALTURA_MAX_M = 0.40;
    /** Abaixo desta altura o fim de curso (DIO 1) fica apertado. */
    public static final double ELEV_FIM_DE_CURSO_M = 0.005;

    // ---- inclinador (SparkMax 15 + seguidor 16, Through Bore no DIO 0) ----
    // Redução, massas, centros de massa e calibração ficam em InclinerConstants (o robô usa os mesmos).
    /**
     * Batentes da simulação (graus do encoder com sinal). Não há batente perto da vertical nem da
     * horizontal (EQUIPE): −30 e 100 são só para o sim não dar a volta. ESTIMATIVA.
     */
    public static final double INC_BATENTE_TRAS_GRAUS = -30;
    public static final double INC_BATENTE_FRENTE_GRAUS = 100;
    /**
     * Atrito da caixa visto no eixo (N·m). ESTIMATIVA: segura a torre perto da vertical (onde o
     * peso dá ~8 N·m) mas não deitada (~30 N·m ou mais).
     */
    public static final double INC_ATRITO_NM = 10.0;
    /** Onde a torre começa na simulação: em pé (Constants.Ang_Tower3). */
    public static final double INC_INICIAL_GRAUS = 0;

    // ---- pivô diferencial (SparkMax 17 e 18) ----
    /** Voltas do motor por volta da garra, por eixo (PivotConstants; medidas em 14/12). */
    public static final double PIVO_REDUCAO_ROT = frc.robot.subsystems.Manipulator.Pivot.PivotConstants.REDUCAO_ROT;
    public static final double PIVO_REDUCAO_INC = frc.robot.subsystems.Manipulator.Pivot.PivotConstants.REDUCAO_INC;
    /** Inércia da garra em cada eixo, na saída, por motor (kg·m²; o eixo tem o dobro). ESTIMATIVA. */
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
