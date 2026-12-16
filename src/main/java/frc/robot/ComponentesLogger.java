package frc.robot;

import edu.wpi.first.math.geometry.Pose3d;
import edu.wpi.first.math.geometry.Rotation3d;
import edu.wpi.first.math.geometry.Transform3d;
import edu.wpi.first.math.geometry.Translation3d;
import edu.wpi.first.networktables.NetworkTableInstance;
import edu.wpi.first.networktables.StructArrayPublisher;
import edu.wpi.first.wpilibj.RobotBase;
import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import org.littletonrobotics.junction.Logger;

/**
 * Publica as poses das partes móveis (Robot/Componentes) para o modelo 3D do AdvantageScope.
 * Lê os mesmos sensores no robô real e na simulação, então o modelo anda nos dois casos:
 * - ao vivo (NetworkTables, tópico /Robot/Componentes), igual a antes: os layouts que já
 *   apontam para ele continuam funcionando;
 * - no log do AdvantageKit (RealOutputs/Robot/Componentes), para ver depois da partida.
 *
 * Também publica os cubos (Robot/Cubos) para a game piece do campo. Quando a garra (pivô)
 * passa perto de um cubo com o rolo puxando, ele é coletado e fica preso na garra, acompanhando o robô, a torre,
 * o carro e o pivô. Quando o rolo solta, o cubo é disparado (ele voa em arco e cai no chão) e o botão
 * Cubo/Soltar do dashboard solta o cubo reto no chão.
 *
 * Na simulação, coletar o cubo liga o Sim/TemPeca (e disparar ou soltar desliga), para o intake
 * simulado achar que tem peça e a sequência de coleta (botão B) terminar e voltar ao transporte.
 *
 * Para ajustar a coleta, olhe no log: Cubo/PontoDePega (onde a garra "pega") e
 * Cubo/DistanciaMaisProxima (distância, em metros, até o cubo livre mais perto).
 */
public class ComponentesLogger {

    public static final String TOPICO = "Robot/Componentes";
    public static final String TOPICO_CUBOS = "Robot/Cubos";

    /** Mostra no dashboard se a garra está segurando um cubo (só leitura). */
    public static final String CHAVE_SEGURANDO = "Cubo/Segurando";
    /** Botão no dashboard: solta o cubo que está na garra. */
    public static final String CHAVE_SOLTAR = "Cubo/Soltar";
    /** Chave que o RobotSim lê para saber se o intake simulado tem peça. */
    public static final String CHAVE_TEM_PECA_SIM = "Sim/TemPeca";

    /** Altura do centro do cubo apoiado no chão (m). */
    private static final double Z = 0.11;

    /**
     * Onde o cubo fica em relação à garra, em metros (X frente, Y esquerda, Z cima, no
     * referencial da garra). É também o ponto que "pega" os cubos: quando ele chega perto de um
     * cubo, o cubo é coletado.
     */
    private static final Transform3d CUBO_NA_GARRA =
        new Transform3d(new Translation3d(0.0, -0.0755, 0.20),
            new Rotation3d(70.0, Math.toRadians(0), 0.0));

    /** Distância (m) entre o ponto de pega e o centro do cubo para coletar. Ajuste por tentativa. */
    private static final double RAIO_COLETA_M = 0.25;

    /** Tempo (s) depois de soltar ou disparar em que a garra não coleta de novo. */
    private static final double ESPERA_DEPOIS_DE_SOLTAR_S = 1.0;

    /**
     * Para que lado o cubo sai, no referencial do ROBÔ (X = frente). Não depende da garra:
     * com ela girada 180° o cubo continua saindo para a frente.
     */
    private static final Translation3d DIRECAO_DISPARO_NO_ROBO = new Translation3d(1.0, 0.0, 0.0);

    /** Velocidade de saída do cubo (m/s). Maior = voa mais longe. */
    private static final double VELOCIDADE_DISPARO_M_S = 3.0;

    private static final double GRAVIDADE_M_S2 = 9.81;

    private final RobotContainer container;

    private final StructArrayPublisher<Pose3d> aoVivo = NetworkTableInstance.getDefault()
        .getStructArrayTopic(TOPICO, Pose3d.struct).publish();
    private final StructArrayPublisher<Pose3d> aoVivoCubos = NetworkTableInstance.getDefault()
        .getStructArrayTopic(TOPICO_CUBOS, Pose3d.struct).publish();

    /** Posição de cada cubo no campo. Guardada entre os ciclos, para os cubos soltos ficarem onde caíram. */
    private final Pose3d[] cubos = posicoesIniciais();
    /** Índice do cubo preso na garra, ou -1 se a garra está vazia. Na simulação começa com o último. */
    private int cuboSegurado = RobotBase.isSimulation() ? cubos.length - 1 : -1;
    /** Índice do cubo voando depois de um disparo, ou -1 se nenhum está voando. */
    private int cuboVoando = -1;
    private Translation3d posicaoVoo = new Translation3d();
    private Translation3d velocidadeVoo = new Translation3d();
    private Rotation3d rotacaoVoo = new Rotation3d();

    private double instanteDoUltimoSolto = -100.0;
    private boolean soltandoAntes = false;
    private double ultimoCiclo = Timer.getFPGATimestamp();

    public ComponentesLogger(RobotContainer container) {
        this.container = container;
        SmartDashboard.setDefaultBoolean(CHAVE_SOLTAR, false);
        SmartDashboard.putBoolean(CHAVE_SEGURANDO, false);
    }

    private static Pose3d[] posicoesIniciais() {
        Pose3d[] campo = new Pose3d[] {
            new Pose3d(2.0, 1.95, Z, new Rotation3d()),
            new Pose3d(2.0, 3.9, Z, new Rotation3d()),
            new Pose3d(1.0, 2.9, Z, new Rotation3d()),
            new Pose3d(3.8, 2.9, Z, new Rotation3d()),
            new Pose3d(3.8, 0.9, Z, new Rotation3d()),
            new Pose3d(3.8, 4.9, Z, new Rotation3d()),
            new Pose3d(12.0, 1.95, Z, new Rotation3d()),
            new Pose3d(12.0, 3.9, Z, new Rotation3d()),
            new Pose3d(10.25, 2.9, Z, new Rotation3d()),
            new Pose3d(13.05, 2.9, Z, new Rotation3d()),
            new Pose3d(10.25, 0.9, Z, new Rotation3d()),
            new Pose3d(10.25, 4.9, Z, new Rotation3d()),
        };
        if (!RobotBase.isSimulation()) return campo;
        // um cubo a mais: o que já começa dentro do robô
        Pose3d[] comPreCarga = java.util.Arrays.copyOf(campo, campo.length + 1);
        comPreCarga[campo.length] = new Pose3d();
        return comPreCarga;
    }

    /** Na simulação, avisa o intake simulado se tem peça (o RobotSim lê essa chave). */
    private static void avisarPecaNaSimulacao(boolean temPeca) {
        if (RobotBase.isSimulation()) {
            SmartDashboard.putBoolean(CHAVE_TEM_PECA_SIM, temPeca);
        }
    }

    public void periodic() {
        Pose3d[] poses = ModeloRobo.componentes(
            ModeloRobo.alturaDoEncoder(container.ElevatorSub.getPosicao()),
            container.InclinerSub.getAnguloGraus(),
            container.PivotSub.getRotacao(),
            container.PivotSub.getInclinacao());
        aoVivo.set(poses);
        Logger.recordOutput(TOPICO, poses);

        // poses[2] é a garra, relativa ao robô; a pose do robô no campo vem do drivetrain.
        Pose3d robo = new Pose3d(container.drivetrain.getPose());
        Pose3d garraNoCampo = robo.transformBy(new Transform3d(Pose3d.kZero, poses[2]));
        Pose3d pontoDoCubo = garraNoCampo.transformBy(CUBO_NA_GARRA);

        double agora = Timer.getFPGATimestamp();
        double dt = Math.min(Math.max(agora - ultimoCiclo, 0.0), 0.1);
        ultimoCiclo = agora;

        // Soltar: o cubo cai reto para o chão, no lugar onde estava.
        if (SmartDashboard.getBoolean(CHAVE_SOLTAR, false)) {
            SmartDashboard.putBoolean(CHAVE_SOLTAR, false);
            if (cuboSegurado >= 0) {
                cubos[cuboSegurado] = new Pose3d(
                    pontoDoCubo.getX(), pontoDoCubo.getY(), Z,
                    new Rotation3d(0.0, 0.0, pontoDoCubo.getRotation().getZ()));
                cuboSegurado = -1;
                instanteDoUltimoSolto = agora;
                avisarPecaNaSimulacao(false);
            }
        }

        // Disparar: no instante em que o rolo começa a soltar (RB na sequência, Start ou autônomo).
        boolean soltando = container.In_Out_Sub.getEstado().equals("Soltando");
        boolean apertouAgora = soltando && !soltandoAntes;
        soltandoAntes = soltando;

        if (apertouAgora && cuboSegurado >= 0 && cuboVoando < 0) {
            cuboVoando = cuboSegurado;
            cuboSegurado = -1;
            posicaoVoo = pontoDoCubo.getTranslation();
            rotacaoVoo = pontoDoCubo.getRotation();
            velocidadeVoo = DIRECAO_DISPARO_NO_ROBO
                .times(VELOCIDADE_DISPARO_M_S)
                .rotateBy(robo.getRotation());
            instanteDoUltimoSolto = agora;
            avisarPecaNaSimulacao(false);
        }

        // Voo: gravidade puxa o cubo para baixo até ele cair no chão.
        if (cuboVoando >= 0) {
            velocidadeVoo = new Translation3d(
                velocidadeVoo.getX(),
                velocidadeVoo.getY(),
                velocidadeVoo.getZ() - GRAVIDADE_M_S2 * dt);
            posicaoVoo = posicaoVoo.plus(velocidadeVoo.times(dt));

            if (posicaoVoo.getZ() <= Z && velocidadeVoo.getZ() < 0) {
                cubos[cuboVoando] = new Pose3d(
                    posicaoVoo.getX(), posicaoVoo.getY(), Z,
                    new Rotation3d(0.0, 0.0, rotacaoVoo.getZ()));
                cuboVoando = -1;
            } else {
                cubos[cuboVoando] = new Pose3d(posicaoVoo, rotacaoVoo);
            }
        }

        // Cubo livre mais próximo do ponto de pega (sempre calculado, para aparecer no log).
        double menorDistancia = Double.MAX_VALUE;
        int maisProximo = -1;
        for (int i = 0; i < cubos.length; i++) {
            if (i == cuboVoando || i == cuboSegurado) {
                continue;
            }
            double distancia = pontoDoCubo.getTranslation().getDistance(cubos[i].getTranslation());
            if (distancia < menorDistancia) {
                menorDistancia = distancia;
                maisProximo = i;
            }
        }

        // Coletar: se a garra está vazia e o cubo mais próximo está dentro do raio, pega.
        boolean puxando = container.In_Out_Sub.getEstado().equals("Puxando");
        if (puxando && cuboSegurado < 0 && maisProximo >= 0 && menorDistancia < RAIO_COLETA_M
                && agora - instanteDoUltimoSolto > ESPERA_DEPOIS_DE_SOLTAR_S) {
            cuboSegurado = maisProximo;
            // Coletou: o intake simulado passa a ter peça (a sequência do botão B termina e volta).
            avisarPecaNaSimulacao(true);
        }

        // O cubo preso acompanha a garra.
        if (cuboSegurado >= 0) {
            cubos[cuboSegurado] = pontoDoCubo;
        }

        SmartDashboard.putBoolean(CHAVE_SEGURANDO, cuboSegurado >= 0);
        Logger.recordOutput("Cubo/Segurando", cuboSegurado >= 0);
        Logger.recordOutput("Cubo/Voando", cuboVoando >= 0);
        Logger.recordOutput("Cubo/Indice", cuboSegurado);
        Logger.recordOutput("Cubo/PontoDePega", pontoDoCubo);
        Logger.recordOutput("Cubo/DistanciaMaisProxima", maisProximo >= 0 ? menorDistancia : -1.0);
        Logger.recordOutput("Cubo/IndiceMaisProximo", maisProximo);

        aoVivoCubos.set(cubos);
        Logger.recordOutput(TOPICO_CUBOS, cubos);
    }
}