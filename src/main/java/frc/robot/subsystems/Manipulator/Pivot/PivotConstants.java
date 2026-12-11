package frc.robot.subsystems.Manipulator.Pivot;

/**
 * Constantes do pivô diferencial da garra. Cada valor diz de onde veio:
 * CAD, EQUIPE (medido/decidido), CÓDIGO (calculado) ou ESTIMATIVA (a confirmar no robô).
 *
 * Eixos: inclinação (INC) = os dois motores no mesmo sentido; rotação (ROT) = em sentidos opostos.
 */
public class PivotConstants {

    // --- CAN ---
    public static final int Inc_Up = 17;     // EQUIPE: SparkMax A
    public static final int Inc_Down = 18;   // EQUIPE: SparkMax B

    // --- Redução do motor até o eixo ---
    public final static double PivotGearBoxA = 3.8095202445983887;   // EQUIPE: medida no robô
    public final static double PivotGearBoxB = 3.833329677581787;    // EQUIPE: medida no robô

    // --- Limites dos eixos (graus) ---
    public static final double INC_MIN_GRAUS = -52;   // EQUIPE: curso da inclinação, para baixo
    public static final double INC_MAX_GRAUS = 25;    // EQUIPE: curso da inclinação, para cima
    public static final double ROT_MIN_GRAUS = -10;   // EQUIPE: curso da rotação
    public static final double ROT_MAX_GRAUS = 190;   // EQUIPE: curso da rotação

    // --- Elétrica ---
    public static final double TENSAO_MAX = 10.0;   // EQUIPE: deixa folga de 2 V sobre a bateria
    public static final int LIMITE_CORRENTE = 40;   // EQUIPE: A por motor (igual aos outros NEO)

    // --- Ganhos (volts, graus, graus/s) ---
    // CÓDIGO: 0,4 V/° dá ~4 V com 10° de erro.
    public static final double KP_INC = 0.4;
    // CÓDIGO: o ganho antigo (0,0015 de saída) em volts.
    public static final double KP_ROT = 0.0015 * 12;

    // CÓDIGO: kV = 12 V / velocidade livre do NEO (5676 rpm) no eixo, em graus/s.
    private static final double REDUCAO_MEDIA = (PivotGearBoxA + PivotGearBoxB) / 2.0;
    public static final double KV_INC = 12.0 / (5676.0 / 60.0 / REDUCAO_MEDIA * 360.0);
    public static final double KV_ROT = KV_INC;   // mesmo motor e mesma redução

    public static final double KS_INC = 0.3;   // ESTIMATIVA: volts para vencer o atrito; ajustar no robô
    public static final double KS_ROT = 0.3;   // ESTIMATIVA: idem
    public static final double KG_INC = 0;     // EQUIPE: sem feedforward de gravidade por enquanto

    // --- Perfis de movimento (graus/s e graus/s²) ---
    public static final double VEL_MAX_INC = 90;     // ESTIMATIVA
    public static final double ACEL_MAX_INC = 180;   // ESTIMATIVA
    public static final double VEL_MAX_ROT = 180;    // ESTIMATIVA
    public static final double ACEL_MAX_ROT = 360;   // ESTIMATIVA

    // --- Tolerâncias ---
    public static final double TOLERANCIA_INC_GRAUS = 3;   // EQUIPE
    public static final double TOLERANCIA_ROT_GRAUS = 5;   // EQUIPE
    public static final double BANDA_MORTA_KS_GRAUS = 1;   // ESTIMATIVA: abaixo disto o kS não é aplicado

    /** Rotações do motor → graus do eixo, dada a redução. */
    public static double grausDoMotor(double rotacoesMotor, double reducao) {
        return rotacoesMotor / reducao * 360.0;
    }
}
