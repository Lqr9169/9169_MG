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

    // --- Redução do motor até a garra, por eixo ---
    // EQUIPE (medido em 14/12, garra movida à mão com o robô desabilitado, MAXPlanetary 5:1 + 4:1
    // nos dois motores). O diferencial dá reduções DIFERENTES para os dois eixos:
    //   inclinação: da vertical (0) até a horizontal (90°), A = 6,7 e B = −5,61 voltas do motor
    //               → (B − A) / 2 = −6,155 voltas para 90° → 24,62 voltas por volta da garra;
    //   rotação:    girada 180°, A = −7,3 e B = −7,07 → (A + B) / 2 = −7,185 voltas para 180°
    //               → 14,37 voltas por volta da garra.
    // Conferência: o outro lado da inclinação (A = −3,18, B = 4,35 → 3,77 voltas) foi lido como
    // 62° (28° do chão); com 24,62 daria 55°, dentro do erro de ler o ângulo com o celular.
    // Os dois motores têm a mesma redução: a "rotação junto" dos dois lados da inclinação deu
    // quase igual (+0,59 e +0,55), o que é um giro da garra e não diferença entre as caixas.
    public static final double REDUCAO_INC = 6.155 / 0.25;   // ≈ 24,62
    // Corrigida em 14/12 no robô: com 14,37 o POV direito (180° no código) girava a garra só ~175°
    // de verdade (o encoder chegava em 180,1). × 180/175 para os 180° do código serem 180° reais.
    public static final double REDUCAO_ROT = 7.185 / 0.5 * 180.0 / 175.0;   // ≈ 14,78

    // --- Limites dos eixos (graus reais da garra) ---
    // Inclinação: setpoints de Constants (−23,5 a +8,4) com 10° de folga. Curso físico medido:
    // −90° (horizontal) a ~+55°/62°, então os limites ficam bem antes dos batentes.
    public static final double INC_MIN_GRAUS = -34;   // EQUIPE: Inc_Tower1 (−23,5) − 10
    public static final double INC_MAX_GRAUS = 18;    // EQUIPE: Inc_Intake (8,4) + 10
    // Rotação: ATENÇÃO, o curso mínimo e máximo da rotação ainda NÃO foi medido.
    public static final double ROT_MIN_GRAUS = -10;   // EQUIPE: Rot0 − 10 (a medir)
    public static final double ROT_MAX_GRAUS = 190;   // EQUIPE: Rot180 + 10 (a medir)

    // --- Elétrica ---
    public static final double TENSAO_MAX = 10.0;   // EQUIPE: deixa folga de 2 V sobre a bateria
    // ESTIMATIVA: A por motor. Mais baixo que os outros NEO (40 A) para limitar o aquecimento
    // se a garra bater no chassi ou se o curso real acabar antes dos limites do código (motor
    // travado). Só subir depois de conferir no robô que, com este valor, ela ainda segura a peça.
    public static final int LIMITE_CORRENTE = 30;

    // --- Ganhos (volts, graus, graus/s) ---
    // Inclinação: PID com perfil. ATENÇÃO: os valores abaixo saíram da SIMULAÇÃO, e a planta
    // simulada é uma ESTIMATIVA (PIVO_INERCIA 0,02 kg·m² por lado, sem atrito; reduções
    // medidas em 14/12: 24,6:1 na inclinação e 14,4:1 na rotação). O robô real pode ser bem diferente: confirmar com cuidado, começando
    // com o robô seguro e subindo/baixando um ganho por vez, olhando Pivo/Inclinacao/* no log.
    // Refeitos em 11/12 para a redução nova (5:1 + 4:1): com ~3,6× mais redução, cada volt dá
    // ~3,6× mais aceleração na garra, e o KD antigo (0,015) passou a fazer a malha oscilar.
    // Resultado na sim (PivotMalhaFechadaTest, meta 15°): sem carga para em 15,00° sem oscilar;
    // com 3 V e 3,25 V de carga (a peça empurrando) volta a 15,00° em menos de 2 s. O pico de
    // erro com carga é grande (~40° com 3 V, ~65° com 3,25 V) porque o limite de 30 A deixa o
    // SparkMax aplicar só ~3 V com a garra sendo empurrada; quem decide o pico é o limite de
    // corrente, não os ganhos. A sim segura até ~3,25 V de carga (3,5 V não segura), como antes;
    // mas, com a redução nova, os mesmos volts no motor são ~3,6× mais torque na garra.
    // 14/12: conferidos de novo com as reduções medidas (inclinação 24,6:1, ~1,8× a estimativa
    // de 13,8): continuam passando nos três testes, inclusive com KP e KD ±30%.
    // Margem na sim (KI 1): todas as combinações de KP 0,21–0,39 e KD 0,0021–0,0039 (±30%)
    // passam nos três testes. KD 0,015 (o antigo) oscila; KI ≥ 4 oscila com carga.
    // ESTIMATIVA (sim): V por grau de erro. Não baixar muito: com a carga de 3,25 V o erro só
    // de P (3,25 V / KP) tem de ficar dentro da IZONE, senão a integral nunca entra.
    // EQUIPE (robô, 14/12): era 0,3. No log 15-53-58, depois de um tranco da torre, a garra
    // entrou numa oscilação que CRESCIA (±15°, ~5 Hz, 30 A nos picos) com o objetivo parado em 0.
    // A sim não tem folga nem atraso de CAN, que o robô tem; com menos ganho a malha fica mais
    // longe dessa oscilação. Se a garra ficar mole demais, subir aos poucos (0,05 por vez).
    public static final double KP_INC = 0.2;
    // ESTIMATIVA (sim): V por grau/s de erro. Amortece. Era 0,015 com a redução antiga.
    public static final double KD_INC = 0.003;
    // ESTIMATIVA (sim): V por grau·s de erro acumulado. Tira o erro que sobra com carga
    // constante (com só P+D, 3 V de carga deixariam ~3 V / KP = 10° de erro). Era 2,0.
    public static final double KI_INC = 1.0;
    // ESTIMATIVA (sim): depois que o perfil chegou no objetivo, a integral soma enquanto o erro
    // for menor que isto (com erro maior, ela é zerada). Durante o movimento ela fica sempre
    // zerada (ver Pivot_Sub.periodic). Larga de propósito: uma peça mais pesada empurra a
    // garra para longe e, com zona estreita, zeraria a integral bem quando ela é necessária.
    public static final double IZONE_INC_GRAUS = 25;   // era 20; com KP 0,2 a carga de 3,25 V deixa ~16° só com P
    // ESTIMATIVA (sim): limite da parte integral, em volts (±). Cobre a carga de 3,25 V do teste
    // com folga, sem deixar a integral sozinha empurrar a garra com força.
    public static final double INTEGRAL_MAX_INC_VOLTS = 4;
    // CÓDIGO: o ganho antigo (0,0015 de saída, em volts) × 3,61 da redução nova. Com a redução
    // maior a garra anda ~3,6× mais devagar por volt; × 3,61 mantém a mesma resposta (graus/s
    // por grau de erro) de antes. Na sim: 180° em ~1,3 s, passa ~6° do alvo (efeito do kS numa
    // sim sem atrito; com 0,018 passava ~20°) e para no alvo. Estável de 0,045 a 0,1.
    public static final double KP_ROT = 0.0015 * 12 * 3.61;

    // CÓDIGO: kV = 12 V / velocidade livre do NEO (5676 rpm) no eixo, em graus/s. Sai da
    // redução de cada eixo: inclinação ~1380 °/s livre (kV ≈ 0,0087), rotação ~2370 °/s (≈ 0,0051).
    public static final double KV_INC = 12.0 / (5676.0 / 60.0 / REDUCAO_INC * 360.0);
    public static final double KV_ROT = 12.0 / (5676.0 / 60.0 / REDUCAO_ROT * 360.0);

    // ESTIMATIVA (sim): volts para vencer o atrito. Começa em 0: na sim (sem atrito) o kS
    // trocando de sinal em volta da banda morta faz a inclinação oscilar (ciclo-limite); com a
    // redução nova, 0,1 V ainda passa no centro mas oscila com KP/KD +30% e carga de 3,25 V.
    // No robô real, com atrito (agora com um estágio a mais), pode ser preciso subir aos poucos
    // (ex.: 0,1 V por vez).
    public static final double KS_INC = 0.0;
    // EQUIPE (robô, 14/12): era 0,3 V e fez a garra TREMER parada (log 15-28-42): com o perfil
    // parado e o erro passando de BANDA_MORTA_KS_GRAUS, o kS troca de sinal a cada ciclo
    // (±0,3 V) e a rotação fica indo e voltando ±3° sem parar, levando a inclinação junto.
    // Zerado como na inclinação; se a rotação não chegar no alvo por atrito, subir aos poucos
    // (0,05 V por vez) olhando Pivo/Rotacao/TensaoAtrito.
    public static final double KS_ROT = 0.0;
    public static final double KG_INC = 0;     // EQUIPE: sem feedforward de gravidade por enquanto

    // --- Perfis de movimento (graus/s e graus/s²) ---
    // ESTIMATIVA. Com a redução nova a velocidade livre da garra é ~2470 °/s: 90 e 180 °/s são
    // ~4% e ~7% dela (bem abaixo dos 70%), então sobra tensão para o kV e para o PID.
    public static final double VEL_MAX_INC = 90;     // ESTIMATIVA
    public static final double ACEL_MAX_INC = 180;   // ESTIMATIVA
    // EQUIPE 14/12: com 180 °/s e 360 °/s² o giro de 180° levava ~1,5 s (lento, segundo a equipe),
    // usando só ~1 V. Com 540 e 1440 leva ~0,7 s e pede ~3 V (a velocidade livre é ~2300 °/s).
    public static final double VEL_MAX_ROT = 540;
    public static final double ACEL_MAX_ROT = 1440;

    // --- Tolerâncias ---
    public static final double TOLERANCIA_INC_GRAUS = 3;   // EQUIPE
    public static final double TOLERANCIA_ROT_GRAUS = 5;   // EQUIPE
    public static final double BANDA_MORTA_KS_GRAUS = 1;   // ESTIMATIVA: abaixo disto o kS não é aplicado

    /** Rotações do motor → graus do eixo, dada a redução. */
    public static double grausDoMotor(double rotacoesMotor, double reducao) {
        return rotacoesMotor / reducao * 360.0;
    }

    /** Rotação da garra (graus) a partir das voltas dos motores A e B. */
    public static double rotacaoGraus(double rotacoesA, double rotacoesB) {
        return grausDoMotor((rotacoesA + rotacoesB) / 2.0, REDUCAO_ROT);
    }

    /** Inclinação da garra (graus) a partir das voltas dos motores A e B. */
    public static double inclinacaoGraus(double rotacoesA, double rotacoesB) {
        return grausDoMotor((rotacoesB - rotacoesA) / 2.0, REDUCAO_INC);
    }

    /** O contrário das duas acima: {voltas de A, voltas de B} para uma rotação e inclinação (graus). */
    public static double[] rotacoesDosMotores(double rotacaoGraus, double inclinacaoGraus) {
        double comum = rotacaoGraus / 360.0 * REDUCAO_ROT;
        double diferenca = inclinacaoGraus / 360.0 * REDUCAO_INC;
        return new double[] {comum - diferenca, comum + diferenca};
    }
}
