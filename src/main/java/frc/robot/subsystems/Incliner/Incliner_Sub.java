package frc.robot.subsystems.Incliner;

import static frc.robot.subsystems.Incliner.InclinerConstants.*;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.controller.ProfiledPIDController;
import edu.wpi.first.math.system.plant.DCMotor;
import edu.wpi.first.math.trajectory.TrapezoidProfile;
import edu.wpi.first.wpilibj.Alert;
import edu.wpi.first.wpilibj.Alert.AlertType;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.Constants;
import java.util.function.DoubleSupplier;
import org.littletonrobotics.junction.Logger;

/**
 * Inclinador: gira a torre inteira do elevador.
 *
 * Controle, a cada 20 ms:
 * 1. um perfil trapezoidal (ProfiledPIDController) leva o objetivo devagar até o pedido,
 *    respeitando velocidade e aceleração máximas — nada de pancada no começo do movimento;
 * 2. o PID corrige o erro em relação a esse perfil, em volts;
 * 3. o feedforward soma o que já se sabe que vai precisar: a velocidade do perfil (kV) e o
 *    peso da torre + carro + garra (do CAD), que muda com o ângulo e com a altura do carro.
 *
 * Proteções:
 * - Through Bore desconectado → passa a usar o encoder interno do NEO (que o Through Bore vinha
 *   acertando) e continua segurando a torre; se esse também não for confiável, motores parados.
 *   Importante porque não há batente nem em pé nem deitada;
 * - robô desabilitado → o objetivo vira o ângulo atual (ao habilitar, ele fica parado em vez de
 *   pular para o último objetivo) e o encoder interno do NEO é acertado pelo Through Bore;
 * - objetivo sempre dentro de [ANGULO_MIN, ANGULO_MAX];
 * - passando de um limite, a tensão que empurra para fora é cortada (a que volta passa);
 * - soft limits no SparkMax, alguns graus além (ver InclinerIOSpark).
 */
public class Incliner_Sub extends SubsystemBase {

    private final InclinerIO io;                     // hardware (SparkMax + Through Bore) ou nada no replay
    private final InclinerIOInputsAutoLogged inputs = new InclinerIOInputsAutoLogged();   // leituras do ciclo, gravadas no log
    private final DoubleSupplier alturaElevadorM;    // altura do carro: quanto mais alto, mais peso a segurar

    /** PID com perfil trapezoidal: leva o objetivo aos poucos, sem pancada (ver o topo da classe). */
    private final ProfiledPIDController pid = new ProfiledPIDController(KP, KI, KD,
        new TrapezoidProfile.Constraints(VELOCIDADE_MAX, ACELERACAO_MAX));
    /** Modelo dos 2 NEO juntos: converte o torque da gravidade na tensão que o segura. */
    private static final DCMotor MOTORES = DCMotor.getNEO(2);

    /** Aviso no Driver Station/Elastic quando o Through Bore não está valendo. */
    private final Alert alertaEncoder = new Alert("", AlertType.kError);

    /**
     * De onde vem o ângulo neste ciclo:
     * THROUGH_BORE = normal (sensor no eixo da torre, o mais preciso);
     * ENCODER_MOTOR = reserva (Through Bore desconectado ou lendo errado);
     * NENHUMA = nenhum sensor confiável, motores parados.
     */
    public enum FonteAngulo { THROUGH_BORE, ENCODER_MOTOR, NENHUMA }
    private FonteAngulo fonte = FonteAngulo.NENHUMA;
    /**
     * O encoder interno já foi conferido com o Through Bore desde que o robô ligou. Só então ele
     * serve de reserva: antes disso pode estar em 0 com a torre em qualquer lugar.
     */
    private boolean encoderMotorConfiavel = false;
    /** O Through Bore está conectado mas discorda do NEO depois de um salto: não confiar nele. */
    private boolean throughBoreSuspeito = false;
    /** Fonte do ciclo anterior: para saber se o Through Bore "acabou de voltar". */
    private FonteAngulo fonteAnterior = FonteAngulo.NENHUMA;
    /** Leituras do ciclo anterior: para detectar saltos impossíveis de um ciclo para o outro. */
    private double ultimoThroughBore = Double.NaN;
    private double ultimoMotor = Double.NaN;
    /**
     * Mudança de leitura, em um ciclo de 20 ms, que a torre não consegue fazer de verdade
     * (no máximo ~82 °/s ≈ 1,6° por ciclo): é falha do sensor.
     */
    static final double SALTO_MAX_GRAUS = 5.0;

    /** Ângulo usado pelo controle neste ciclo (vem da fonte escolhida). */
    private double angulo = Constants.Ang_Default;
    /** Para onde o comando pediu para ir (já dentro dos limites). */
    private double objetivo = Constants.Ang_Default;
    /** Verdadeiro enquanto o controle está parado (desabilitado ou sem encoder). */
    private boolean controleParado = true;

    /**
     * @param io              hardware (ou nada, no replay)
     * @param alturaElevadorM quanto o carro subiu na torre, em metros (para o feedforward)
     */
    public Incliner_Sub(InclinerIO io, DoubleSupplier alturaElevadorM) {
        this.io = io;
        this.alturaElevadorM = alturaElevadorM;
    }

    /** Pede um ângulo (graus do encoder, com sinal). Fora dos limites, fica no limite. */
    public void setObjetivo(double graus) {
        objetivo = MathUtil.clamp(graus, ANGULO_MIN_GRAUS, ANGULO_MAX_GRAUS);
    }

    public double getObjetivoGraus() { return objetivo; }

    /** Ângulo atual com sinal: 0 = em pé, 80 = deitada (358 do sensor aparece como −2). */
    public double getAnguloGraus() { return angulo; }

    public boolean isEncoderConectado() { return inputs.encoderConectado; }

    public FonteAngulo getFonteAngulo() { return fonte; }

    /** Onde o perfil está agora (o "objetivo do momento"), em graus. */
    public double getPerfilGraus() { return pid.getSetpoint().position; }

    /** Chegou no objetivo (dentro da tolerância) e com algum sensor funcionando. */
    public boolean noObjetivo() {
        return fonte != FonteAngulo.NENHUMA && Math.abs(objetivo - angulo) < TOLERANCIA_GRAUS;
    }

    /** Tensão que segura o peso parado neste ângulo (positivo = empurra para a frente). */
    public static double tensaoGravidade(double grausEncoder, double alturaM) {
        double torqueMotor = torqueGravidade(grausEncoder, alturaM) / REDUCAO;
        return -MOTORES.getVoltage(torqueMotor, 0.0);
    }

    @Override
    public void periodic() {
        // Lê o hardware e grava no log (no replay, as leituras vêm do log em vez do hardware).
        io.updateInputs(inputs);
        Logger.processInputs("Incliner", inputs);

        double altura = alturaElevadorM.getAsDouble();
        boolean desabilitado = DriverStation.isDisabled();

        // ---- de onde vem o ângulo ----
        // O encoder interno do NEO é a referência dos soft limits do SparkMax e a reserva do
        // Through Bore. Desabilitado (parado) acerta qualquer diferença; habilitado só uma grande,
        // porque andando os dois sensores diferem um pouco pelo atraso das leituras.
        // Habilitado e com os dois discordando, é preciso saber QUAL falhou:
        // - o Through Bore saltou (cabo saindo/mal encaixado: lê lixo antes de "desconectar")
        //   → ele é o suspeito, segue com o NEO e NÃO copia o lixo para o NEO;
        // - o NEO saltou (SparkMax reiniciou numa queda de bateria e voltou a 0) → acerta o NEO.
        double throughBore = anguloComSinal(inputs.anguloBrutoGraus);   // 0..360 → com sinal (358 vira −2)
        double motor = inputs.anguloMotorGraus;
        // Salto do Through Bore: a leitura pulou mais do que a torre consegue andar em 20 ms,
        // ou ele acabou de voltar (o ciclo anterior não usava ele). Nos dois casos, não confiar ainda.
        boolean saltoThroughBore = inputs.encoderConectado
            && (fonteAnterior != FonteAngulo.THROUGH_BORE || Math.abs(throughBore - ultimoThroughBore) > SALTO_MAX_GRAUS);
        // Salto do NEO: o SparkMax reiniciou (queda de bateria) e o encoder voltou a 0.
        boolean saltoMotor = !Double.isNaN(ultimoMotor) && Math.abs(motor - ultimoMotor) > SALTO_MAX_GRAUS;
        ultimoThroughBore = throughBore;
        ultimoMotor = motor;
        // Quanto os dois sensores podem discordar e ainda "concordar": parado, quase nada;
        // habilitado, 3° (a folga entre o motor e a torre + o atraso entre as leituras).
        double tolerancia = desabilitado ? 0.5 : 3.0;
        boolean concordam = Math.abs(motor - throughBore) <= tolerancia;

        if (inputs.encoderConectado && concordam) {
            // Caso normal: Through Bore funcionando e o NEO de acordo com ele.
            fonte = FonteAngulo.THROUGH_BORE;
            throughBoreSuspeito = false;
            encoderMotorConfiavel = true;       // os dois sensores concordam
        } else if (inputs.encoderConectado && !desabilitado && encoderMotorConfiavel && !saltoMotor
                   && (throughBoreSuspeito || saltoThroughBore)) {
            // Habilitado, discordando, e quem saltou foi o Through Bore (cabo saindo): ele está
            // lendo lixo. Segura pelo NEO e NÃO copia o lixo para o NEO (era o que fazia a torre cair).
            fonte = FonteAngulo.ENCODER_MOTOR;
            throughBoreSuspeito = true;         // continua suspeito até os dois voltarem a concordar
        } else if (inputs.encoderConectado) {
            // Discordam, mas o Through Bore é o confiável (robô parado, ou o NEO é que saltou):
            // acerta o NEO pelo Through Bore.
            fonte = FonteAngulo.THROUGH_BORE;
            throughBoreSuspeito = false;
            io.sincronizarEncoderMotor(throughBore);
            encoderMotorConfiavel = false;      // só volta a valer quando os dois concordarem
        } else if (encoderMotorConfiavel) {
            // Through Bore desconectado de vez: segue pelo NEO, que já foi conferido antes.
            fonte = FonteAngulo.ENCODER_MOTOR;
        } else {
            // Sem Through Bore e com o NEO nunca conferido: não há como saber o ângulo.
            fonte = FonteAngulo.NENHUMA;
        }
        // Com NENHUMA, "angulo" fica com o último valor conhecido (só para mostrar; o controle para).
        if (fonte == FonteAngulo.THROUGH_BORE) angulo = throughBore;
        else if (fonte == FonteAngulo.ENCODER_MOTOR) angulo = motor;
        fonteAnterior = fonte;

        alertaEncoder.setText(fonte == FonteAngulo.NENHUMA
            ? "Inclinador: sem sensor de ângulo — motores parados"
            : throughBoreSuspeito
                ? "Inclinador: Through Bore (DIO 0) lendo errado — usando o encoder do NEO"
                : "Inclinador: Through Bore (DIO 0) desconectado — usando o encoder do NEO");
        alertaEncoder.set(fonte != FonteAngulo.THROUGH_BORE);   // só aparece fora do caso normal

        // ---- controle ----
        // pidVolts = correção do erro; ffVolts = o que já se sabe que precisa (velocidade + peso);
        // volts = a soma, limitada, que vai para os motores. Ficam 0 quando o controle está parado.
        double pidVolts = 0, ffVolts = 0, volts = 0;
        String estado;

        if (fonte == FonteAngulo.NENHUMA) {
            // Sem nenhum sensor o ângulo é desconhecido: melhor parado (freio) do que no escuro.
            estado = "SemSensor";
            controleParado = true;
        } else {
            if (desabilitado) {
                estado = "Desabilitado";
                objetivo = MathUtil.clamp(angulo, ANGULO_MIN_GRAUS, ANGULO_MAX_GRAUS);
                controleParado = true;
            } else {
                estado = "Controlando";
                if (controleParado) {
                    // Recomeça o perfil de onde o braço está, parado: sem tranco ao habilitar.
                    pid.reset(angulo, 0.0);
                    controleParado = false;
                }
                pid.setGoal(objetivo);              // para onde o perfil vai
                pidVolts = pid.calculate(angulo);   // avança o perfil 20 ms e corrige o erro até ele
                double velocidadePerfil = pid.getSetpoint().velocity;
                ffVolts = KS * Math.signum(velocidadePerfil)   // vencer o atrito (0 por enquanto)
                    + KV * velocidadePerfil                    // andar na velocidade do perfil
                    + tensaoGravidade(angulo, altura);         // segurar o peso neste ângulo
                volts = MathUtil.clamp(pidVolts + ffVolts, -TENSAO_MAX, TENSAO_MAX);

                // Passou de um limite: corta só o que empurra para mais longe.
                if (angulo <= ANGULO_MIN_GRAUS && volts < 0) { volts = 0; estado = "NoLimiteTras"; }
                if (angulo >= ANGULO_MAX_GRAUS && volts > 0) { volts = 0; estado = "NoLimiteFrente"; }
            }
        }

        io.setTensao(volts);

        // Elastic lê o SmartDashboard; o Logger grava o mesmo valor no log da partida.
        SmartDashboard.putNumber("Robot/Incliner/Angle", angulo);
        Logger.recordOutput("Robot/Incliner/Angle", angulo);
        Logger.recordOutput("Incliner/Objetivo", objetivo);
        Logger.recordOutput("Incliner/Perfil", pid.getSetpoint().position);
        Logger.recordOutput("Incliner/AlturaCarro", altura);
        Logger.recordOutput("Incliner/TensaoPID", pidVolts);
        Logger.recordOutput("Incliner/TensaoFF", ffVolts);
        Logger.recordOutput("Incliner/TensaoPedida", volts);
        Logger.recordOutput("Incliner/Estado", estado);
        Logger.recordOutput("Incliner/FonteAngulo", fonte.name());
        // Diagnóstico dos sensores (para achar problemas de cabo/folga no AdvantageScope):
        Logger.recordOutput("Incliner/EncoderMotorConfiavel", encoderMotorConfiavel);
        Logger.recordOutput("Incliner/ThroughBoreSuspeito", throughBoreSuspeito);
        Logger.recordOutput("Incliner/AnguloThroughBore", throughBore);
        Logger.recordOutput("Incliner/AnguloMotor", motor);
    }
}
