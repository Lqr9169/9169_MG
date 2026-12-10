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
 * - Through Bore desconectado → motores parados (sem sensor não há como saber onde está);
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

    private final Alert alertaEncoder =
        new Alert("Inclinador: Through Bore (DIO 0) desconectado — motores parados", AlertType.kError);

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

    /** Onde o perfil está agora (o "objetivo do momento"), em graus. */
    public double getPerfilGraus() { return pid.getSetpoint().position; }

    /** Chegou no objetivo (dentro da tolerância) e com o sensor funcionando. */
    public boolean noObjetivo() {
        return inputs.encoderConectado && Math.abs(objetivo - angulo) < TOLERANCIA_GRAUS;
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
        alertaEncoder.set(!inputs.encoderConectado);

        double pidVolts = 0, ffVolts = 0, volts = 0;
        String estado;

        if (!inputs.encoderConectado) {
            // Sem o Through Bore o ângulo é desconhecido: melhor parado (freio) do que no escuro.
            estado = "SemEncoder";
            controleParado = true;
        } else {
            angulo = anguloComSinal(inputs.anguloBrutoGraus);

            // O encoder interno do NEO é a referência dos soft limits do SparkMax. Se ele estiver
            // errado, o soft limit trava o braço no lugar errado. Desabilitado (parado) acerta qualquer
            // diferença; habilitado só uma grande (ex.: o roboRIO reiniciou e voltou já habilitado),
            // porque andando os dois sensores diferem um pouco pelo atraso das leituras.
            double tolerancia = DriverStation.isDisabled() ? 0.5 : 3.0;
            if (Math.abs(inputs.anguloMotorGraus - angulo) > tolerancia) io.sincronizarEncoderMotor(angulo);

            if (DriverStation.isDisabled()) {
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
    }
}
