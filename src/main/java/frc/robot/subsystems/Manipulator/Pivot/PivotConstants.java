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
    // ATENÇÃO: o curso real da garra ainda NÃO foi medido. Antes do primeiro teste habilitado,
    // mover a garra à mão até cada batente, ler Robot/Pivot/InclinacaoAtual e RotacaoAtual e
    // trocar estes valores pelo curso medido (com uns graus de folga antes do batente).
    public static final double INC_MIN_GRAUS = -52;   // EQUIPE: curso da inclinação, para baixo (a medir)
    public static final double INC_MAX_GRAUS = 25;    // EQUIPE: curso da inclinação, para cima (a medir)
    public static final double ROT_MIN_GRAUS = -10;   // EQUIPE: curso da rotação (a medir)
    public static final double ROT_MAX_GRAUS = 190;   // EQUIPE: curso da rotação (a medir)

    // --- Elétrica ---
    public static final double TENSAO_MAX = 10.0;   // EQUIPE: deixa folga de 2 V sobre a bateria
    // ESTIMATIVA: A por motor. Mais baixo que os outros NEO (40 A) para limitar o aquecimento
    // se a garra bater no chassi ou se o curso real acabar antes dos limites do código (motor
    // travado). Só subir depois de conferir no robô que, com este valor, ela ainda segura a peça.
    public static final int LIMITE_CORRENTE = 30;

    // --- Ganhos (volts, graus, graus/s) ---
    // Inclinação: PID com perfil. ATENÇÃO: os valores abaixo saíram da SIMULAÇÃO, e a planta
    // simulada é uma ESTIMATIVA (PIVO_INERCIA 0,02 kg·m² por lado, redução ~3,8:1, sem atrito).
    // O robô real pode ser bem diferente: confirmar com cuidado, começando com o robô
    // seguro e subindo/baixando um ganho por vez, olhando Pivo/Inclinacao/* no log.
    // Resultado na sim (PivotMalhaFechadaTest, meta 15°): sem carga para em 15,00° sem oscilar;
    // com 3 V de carga (a peça empurrando) volta a 15,00° em menos de 2 s (pico de erro ~17°
    // com o limite de 30 A). Com 30 A a sim segura até ~3,25 V de carga; com 40 A, ~4,5 V.
    // Faixa estável achada na sim (os outros fixos): KP 0,2–0,35, KI 1,5–3, KD 0,01–0,025.
    // Com KD ≥ 0,03 ou KD ≤ 0,005 volta a oscilar; com KP 0,4 a carga de 3 V faz a integral
    // entrar e sair da IZone e oscilar.
    // ESTIMATIVA (sim): V por grau de erro. Era 0,4 (CÓDIGO), que sem D oscilava entre −40° e +60°.
    public static final double KP_INC = 0.3;
    // ESTIMATIVA (sim): V por grau/s de erro. Amortece: sem D a malha de 20 ms oscila.
    public static final double KD_INC = 0.015;
    // ESTIMATIVA (sim): V por grau·s de erro acumulado. Tira o erro que sobra com carga
    // constante (com só P+D, 3 V de carga deixavam ~3 V / KP = 10° de erro).
    public static final double KI_INC = 2.0;
    // ESTIMATIVA (sim): depois que o perfil chegou no objetivo, a integral soma enquanto o erro
    // for menor que isto (com erro maior, ela é zerada). Durante o movimento ela fica sempre
    // zerada (ver Pivot_Sub.periodic). Larga de propósito: uma peça mais pesada empurra a
    // garra para longe e, com zona estreita, zeraria a integral bem quando ela é necessária.
    public static final double IZONE_INC_GRAUS = 20;
    // ESTIMATIVA (sim): limite da parte integral, em volts (±). Cobre a carga de 3 V do teste
    // com folga, sem deixar a integral sozinha empurrar a garra com força.
    public static final double INTEGRAL_MAX_INC_VOLTS = 4;
    // CÓDIGO: o ganho antigo (0,0015 de saída) em volts.
    public static final double KP_ROT = 0.0015 * 12;

    // CÓDIGO: kV = 12 V / velocidade livre do NEO (5676 rpm) no eixo, em graus/s.
    private static final double REDUCAO_MEDIA = (PivotGearBoxA + PivotGearBoxB) / 2.0;
    public static final double KV_INC = 12.0 / (5676.0 / 60.0 / REDUCAO_MEDIA * 360.0);
    public static final double KV_ROT = KV_INC;   // mesmo motor e mesma redução

    // ESTIMATIVA (sim): volts para vencer o atrito. Começa em 0: na sim (sem atrito) o kS de 0,3 V
    // trocando de sinal em volta da banda morta fazia a inclinação oscilar (ciclo-limite).
    // No robô real, com atrito, pode ser preciso subir aos poucos (ex.: 0,1 V por vez).
    public static final double KS_INC = 0.0;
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
