package frc.robot.subsystems.Manipulator.Pivot;

/**
 * Constantes do pivô diferencial da garra. Cada valor diz de onde veio:
 * CAD, EQUIPE (medido/decidido), CÓDIGO (calculado) ou ESTIMATIVA (a confirmar no robô).
 *
 * Eixos (as mesmas contas do Pivot_Sub): rotação (ROT) = os dois motores no mesmo sentido,
 * (A + B) / 2; inclinação (INC) = em sentidos opostos, (B − A) / 2.
 */
public class PivotConstants {

    // --- CAN ---
    public static final int Inc_Up = 17;     // EQUIPE: SparkMax A
    public static final int Inc_Down = 18;   // EQUIPE: SparkMax B

    // --- Redução do motor até o eixo ---
    // ESTIMATIVA (11/12): medida antiga × 3,61 do estágio 4:1 adicionado; substituir pela medida
    // com a garra girada 90° à mão. Cada motor agora tem MAXPlanetary 5:1 + 4:1 (o cartucho "4:1"
    // é 3,61:1 de verdade; planetário, não inverte o sentido). Medidas antigas (EQUIPE, só com o
    // estágio 5:1): A = 3,8095202445983887 e B = 3,833329677581787.
    // Como medir: ver docs/simulacao.md, seção "Pivô e intake".
    public final static double PivotGearBoxA = 3.8095202445983887 * 3.61;   // ≈ 13,75
    public final static double PivotGearBoxB = 3.833329677581787 * 3.61;    // ≈ 13,84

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
    // simulada é uma ESTIMATIVA (PIVO_INERCIA 0,02 kg·m² por lado, redução ~13,8:1 também
    // estimada, sem atrito). O robô real pode ser bem diferente: confirmar com cuidado, começando
    // com o robô seguro e subindo/baixando um ganho por vez, olhando Pivo/Inclinacao/* no log.
    // Refeitos em 11/12 para a redução nova (5:1 + 4:1): com ~3,6× mais redução, cada volt dá
    // ~3,6× mais aceleração na garra, e o KD antigo (0,015) passou a fazer a malha oscilar.
    // Resultado na sim (PivotMalhaFechadaTest, meta 15°): sem carga para em 15,00° sem oscilar;
    // com 3 V e 3,25 V de carga (a peça empurrando) volta a 15,00° em menos de 2 s. O pico de
    // erro com carga é grande (~40° com 3 V, ~65° com 3,25 V) porque o limite de 30 A deixa o
    // SparkMax aplicar só ~3 V com a garra sendo empurrada; quem decide o pico é o limite de
    // corrente, não os ganhos. A sim segura até ~3,25 V de carga (3,5 V não segura), como antes;
    // mas, com a redução nova, os mesmos volts no motor são ~3,6× mais torque na garra.
    // Margem na sim (KI 1): todas as combinações de KP 0,21–0,39 e KD 0,0021–0,0039 (±30%)
    // passam nos três testes. KD 0,015 (o antigo) oscila; KI ≥ 4 oscila com carga.
    // ESTIMATIVA (sim): V por grau de erro. Não baixar muito: com a carga de 3,25 V o erro só
    // de P (3,25 V / KP) tem de ficar dentro da IZONE, senão a integral nunca entra.
    public static final double KP_INC = 0.3;
    // ESTIMATIVA (sim): V por grau/s de erro. Amortece. Era 0,015 com a redução antiga.
    public static final double KD_INC = 0.003;
    // ESTIMATIVA (sim): V por grau·s de erro acumulado. Tira o erro que sobra com carga
    // constante (com só P+D, 3 V de carga deixariam ~3 V / KP = 10° de erro). Era 2,0.
    public static final double KI_INC = 1.0;
    // ESTIMATIVA (sim): depois que o perfil chegou no objetivo, a integral soma enquanto o erro
    // for menor que isto (com erro maior, ela é zerada). Durante o movimento ela fica sempre
    // zerada (ver Pivot_Sub.periodic). Larga de propósito: uma peça mais pesada empurra a
    // garra para longe e, com zona estreita, zeraria a integral bem quando ela é necessária.
    public static final double IZONE_INC_GRAUS = 20;
    // ESTIMATIVA (sim): limite da parte integral, em volts (±). Cobre a carga de 3,25 V do teste
    // com folga, sem deixar a integral sozinha empurrar a garra com força.
    public static final double INTEGRAL_MAX_INC_VOLTS = 4;
    // CÓDIGO: o ganho antigo (0,0015 de saída, em volts) × 3,61 da redução nova. Com a redução
    // maior a garra anda ~3,6× mais devagar por volt; × 3,61 mantém a mesma resposta (graus/s
    // por grau de erro) de antes. Na sim: 180° em ~1,3 s, passa ~6° do alvo (efeito do kS numa
    // sim sem atrito; com 0,018 passava ~20°) e para no alvo. Estável de 0,045 a 0,1.
    public static final double KP_ROT = 0.0015 * 12 * 3.61;

    // CÓDIGO: kV = 12 V / velocidade livre do NEO (5676 rpm) no eixo, em graus/s. Já sai da
    // redução: com ~13,8:1 a velocidade livre da garra é ~2470 °/s e kV ≈ 0,0049 V por °/s.
    private static final double REDUCAO_MEDIA = (PivotGearBoxA + PivotGearBoxB) / 2.0;
    public static final double KV_INC = 12.0 / (5676.0 / 60.0 / REDUCAO_MEDIA * 360.0);
    public static final double KV_ROT = KV_INC;   // mesmo motor e mesma redução

    // ESTIMATIVA (sim): volts para vencer o atrito. Começa em 0: na sim (sem atrito) o kS
    // trocando de sinal em volta da banda morta faz a inclinação oscilar (ciclo-limite); com a
    // redução nova, 0,1 V ainda passa no centro mas oscila com KP/KD +30% e carga de 3,25 V.
    // No robô real, com atrito (agora com um estágio a mais), pode ser preciso subir aos poucos
    // (ex.: 0,1 V por vez).
    public static final double KS_INC = 0.0;
    // ESTIMATIVA: idem. Na sim sem atrito estes 0,3 V fazem a rotação passar do alvo (ver KP_ROT);
    // no robô o atrito da caixa deve consumir esta tensão.
    public static final double KS_ROT = 0.3;
    public static final double KG_INC = 0;     // EQUIPE: sem feedforward de gravidade por enquanto

    // --- Perfis de movimento (graus/s e graus/s²) ---
    // ESTIMATIVA. Com a redução nova a velocidade livre da garra é ~2470 °/s: 90 e 180 °/s são
    // ~4% e ~7% dela (bem abaixo dos 70%), então sobra tensão para o kV e para o PID.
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
