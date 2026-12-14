package frc.robot.subsystems.Manipulator.Pivot;

import static frc.robot.subsystems.Manipulator.Pivot.PivotConstants.*;

import com.revrobotics.PersistMode;
import com.revrobotics.RelativeEncoder;
import com.revrobotics.ResetMode;
import com.revrobotics.sim.SparkRelativeEncoderSim;
import com.revrobotics.spark.SparkLowLevel.MotorType;
import com.revrobotics.spark.SparkMax;
import com.revrobotics.spark.config.SparkBaseConfig.IdleMode;
import com.revrobotics.spark.config.SparkMaxConfig;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.RobotBase;

/**
 * Hardware do pivô: 2 NEO em SparkMax (17 = A, 18 = B). Usado no robô e na simulação.
 *
 * A configuração dos SparkMax mora aqui (antes ficava no Robot.robotInit). Sem soft limits:
 * o pivô é diferencial, então o limite de cada motor depende do outro; quem limita os eixos
 * (inclinação e rotação) é o subsistema.
 */
public class PivotIOSpark implements PivotIO {
    private final SparkMax motorA;
    private final SparkMax motorB;
    private final RelativeEncoder encoderA;
    private final RelativeEncoder encoderB;
    private final SparkRelativeEncoderSim encoderASim;   // só na simulação
    private final SparkRelativeEncoderSim encoderBSim;   // só na simulação

    public PivotIOSpark() {
        this(Inc_Up, Inc_Down);
    }

    /** Portas escolhidas: só para os testes, que não podem repetir IDs de CAN. */
    public PivotIOSpark(int idA, int idB) {
        motorA = new SparkMax(idA, MotorType.kBrushless);
        motorB = new SparkMax(idB, MotorType.kBrushless);
        encoderA = motorA.getEncoder();
        encoderB = motorB.getEncoder();
        encoderASim = RobotBase.isSimulation() ? new SparkRelativeEncoderSim(motorA) : null;
        encoderBSim = RobotBase.isSimulation() ? new SparkRelativeEncoderSim(motorB) : null;

        configurar(motorA, "A");
        configurar(motorB, "B");
    }

    /**
     * Configura sem derrubar o robô: se o SparkMax recusar algo, avisa no Driver Station e segue.
     * kResetSafeParameters apaga o que estava gravado antes; kPersistParameters grava a
     * configuração nova, para valer mesmo depois de desligar.
     */
    private static void configurar(SparkMax spark, String nome) {
        SparkMaxConfig config = new SparkMaxConfig();
        config
            .smartCurrentLimit(LIMITE_CORRENTE)   // protege motor e disjuntor
            .idleMode(IdleMode.kBrake);           // sem comando, o motor freia: a garra não cai sozinha
        try {
            spark.configure(config, ResetMode.kResetSafeParameters, PersistMode.kPersistParameters);
        } catch (RuntimeException e) {
            DriverStation.reportError("Pivô: SparkMax " + spark.getDeviceId() + " (" + nome
                + ") recusou a configuração: " + e.getMessage(), false);
        }
    }

    @Override
    public void updateInputs(PivotIOInputs inputs) {
        inputs.posicaoRotacoes = new double[] {encoderA.getPosition(), encoderB.getPosition()};
        inputs.velocidadeRotacoesPorSeg = new double[] {encoderA.getVelocity() / 60.0, encoderB.getVelocity() / 60.0};   // rpm → rot/s
        inputs.tensaoAplicadaVolts = new double[] {
            motorA.getAppliedOutput() * motorA.getBusVoltage(),
            motorB.getAppliedOutput() * motorB.getBusVoltage()};
        inputs.correnteAmps = new double[] {motorA.getOutputCurrent(), motorB.getOutputCurrent()};
        inputs.temperaturaC = new double[] {motorA.getMotorTemperature(), motorB.getMotorTemperature()};
    }

    @Override
    public void setTensoes(double voltsA, double voltsB) {
        // Em volts (e não em −1..1): a força fica igual com a bateria cheia ou fraca.
        motorA.setVoltage(voltsA);
        motorB.setVoltage(voltsB);
    }

    @Override
    public void zerarEncoders() {
        encoderA.setPosition(0);
        encoderB.setPosition(0);
        // Na simulação zera também o objeto de sim (garantia; o setPosition acima já basta nos testes).
        if (RobotBase.isSimulation()) {
            encoderASim.setPosition(0);
            encoderBSim.setPosition(0);
        }
    }

    // Acesso ao hardware só para o EnergyLogger e a simulação. O subsistema não usa.
    public SparkMax motorA() { return motorA; }
    public SparkMax motorB() { return motorB; }

    public void close() {
        motorA.close();
        motorB.close();
    }
}
