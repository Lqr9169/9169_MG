package frc.robot.subsystems.Manipulator.Intake_OutTake;


/**
 * Constantes do rolo da garra. Cada valor diz de onde veio: CÓDIGO (valor que já estava no
 * código e funcionava no robô) ou ESTIMATIVA (ponto de partida, a ajustar com o log).
 */
public class In_Out_Constants {
    
    public static final int Intake_Motor = 19;   // CÓDIGO: ID de CAN do SparkMax do rolo

    // Tensões do rolo, em volts. CÓDIGO: as frações de antes (Speed_*) × 12 V.
    public static final double Tensao_Intake = 6.0;     // CÓDIGO: 0,5 × 12 (puxar a peça)
    public static final double Tensao_Outtake = -3.6;   // EQUIPE 18/12: 30% (−0,3 × 12) na matriz; era −7,2 (60%)
    public static final double Tensao_OuttakeT = -3.6;  // EQUIPE 18/12: 30% (−0,3 × 12) na torre e no Start; era −2,4 (20%)
    /** EQUIPE 18/12: RB fora da sequência de pontuação (depois do B voltar com o cubo): 30% (0,3 × 12). */
    public static final double Tensao_Disparo_RB = -3.6;
    public static final double Tensao_Hold = 2.4;       // CÓDIGO: 0,2 × 12 (segurar a peça)

    // Detecção da peça: a peça trava o rolo e a corrente sobe.
    /** CÓDIGO: corrente que indica peça (o Intake_CMD já usava 26 A). */
    public static final double LIMITE_PECA_AMPS = 26;
    /** ESTIMATIVA: a corrente tem de ficar acima do limite por este tempo seguido. */
    public static final double TEMPO_PECA_S = 0.1;
    /** ESTIMATIVA: ao ligar o rolo há um pico de corrente; este começo não conta. */
    public static final double TEMPO_IGNORAR_PARTIDA_S = 0.25;

    /**
     * ESTIMATIVA: limite de corrente enquanto segura a peça. Segurando, o rolo fica travado pela
     * peça (motor parado) o resto da partida: com 2,4 V um NEO parado puxaria ~21 A sem parar e
     * esquentaria. 15 A ainda aperta a peça; nos outros estados volta o limite normal (40 A).
     */
    public static final int LIMITE_CORRENTE_SEGURAR_AMPS = 15;
}
