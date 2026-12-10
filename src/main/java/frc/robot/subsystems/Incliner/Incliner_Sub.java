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

    private final InclinerIO io;
    private final InclinerIOInputsAutoLogged inputs = new InclinerIOInputsAutoLogged();
    private final DoubleSupplier alturaElevadorM;

    private final ProfiledPIDController pid = new ProfiledPIDController(KP, KI, KD,
        new TrapezoidProfile.Constraints(VELOCIDADE_MAX, ACELERACAO_MAX));
    private static final DCMotor MOTORES = DCMotor.getNEO(2);

    private final Alert alertaEncoder = new Alert("", AlertType.kError);

    /** De onde vem o ângulo neste ciclo. */
    public enum FonteAngulo { THROUGH_BORE, ENCODER_MOTOR, NENHUMA }
    private FonteAngulo fonte = FonteAngulo.NENHUMA;
    /**
     * O encoder interno já foi conferido com o Through Bore desde que o robô ligou. Só então ele
     * serve de reserva: antes disso pode estar em 0 com a torre em qualquer lugar.
     */
    private boolean encoderMotorConfiavel = false;

    private double angulo = Constants.Ang_Default;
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
        io.updateInputs(inputs);
        Logger.processInputs("Incliner", inputs);

        double altura = alturaElevadorM.getAsDouble();
        boolean desabilitado = DriverStation.isDisabled();

        // ---- de onde vem o ângulo ----
        if (inputs.encoderConectado) {
            fonte = FonteAngulo.THROUGH_BORE;
            angulo = anguloComSinal(inputs.anguloBrutoGraus);
            // O encoder interno do NEO é a referência dos soft limits do SparkMax e a reserva do
            // Through Bore. Desabilitado (parado) acerta qualquer diferença; habilitado só uma grande
            // (ex.: o roboRIO reiniciou e voltou já habilitado), porque andando os dois sensores
            // diferem um pouco pelo atraso das leituras.
            double tolerancia = desabilitado ? 0.5 : 3.0;
            if (Math.abs(inputs.anguloMotorGraus - angulo) > tolerancia) {
                io.sincronizarEncoderMotor(angulo);
                encoderMotorConfiavel = false;  // só volta a valer quando os dois concordarem
            } else {
                encoderMotorConfiavel = true;   // os dois sensores concordam
            }
        } else if (encoderMotorConfiavel) {
            fonte = FonteAngulo.ENCODER_MOTOR;
            angulo = inputs.anguloMotorGraus;
        } else {
            fonte = FonteAngulo.NENHUMA;
        }
        alertaEncoder.setText(fonte == FonteAngulo.ENCODER_MOTOR
            ? "Inclinador: Through Bore (DIO 0) desconectado — usando o encoder do NEO"
            : "Inclinador: sem sensor de ângulo — motores parados");
        alertaEncoder.set(fonte != FonteAngulo.THROUGH_BORE);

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
                pid.setGoal(objetivo);
                pidVolts = pid.calculate(angulo);
                double velocidadePerfil = pid.getSetpoint().velocity;
                ffVolts = KS * Math.signum(velocidadePerfil) + KV * velocidadePerfil
                    + tensaoGravidade(angulo, altura);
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
        Logger.recordOutput("Incliner/EncoderMotorConfiavel", encoderMotorConfiavel);
    }
}
