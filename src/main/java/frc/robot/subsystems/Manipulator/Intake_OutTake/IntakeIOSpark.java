package frc.robot.subsystems.Manipulator.Intake_OutTake;

import com.revrobotics.PersistMode;
import com.revrobotics.RelativeEncoder;
import com.revrobotics.ResetMode;
import com.revrobotics.spark.SparkLowLevel.MotorType;
import com.revrobotics.spark.SparkMax;
import com.revrobotics.spark.config.SparkBaseConfig.IdleMode;
import com.revrobotics.spark.config.SparkMaxConfig;
import edu.wpi.first.wpilibj.DriverStation;
import frc.robot.Constants;

/**
 * Hardware do rolo da garra: 1 NEO no SparkMax 19. Usado no robô e na simulação.
 *
 * A configuração do SparkMax mora aqui (antes ficava no Robot.robotInit, "IN_OUT CONFIG"),
 * com os mesmos valores: limite de corrente {@link Constants#LIMITE_CORRENTE_SPARK} e freio.
 */
public class IntakeIOSpark implements IntakeIO {
    private final SparkMax motor;
    private final RelativeEncoder encoder;

    public IntakeIOSpark() {
        this(In_Out_Constants.Intake_Motor);
    }

    /** Porta escolhida: só para os testes, que não podem repetir IDs de CAN. */
    public IntakeIOSpark(int id) {
        motor = new SparkMax(id, MotorType.kBrushless);
        encoder = motor.getEncoder();
        configurar(motor);
    }

    /**
     * Configura sem derrubar o robô: se o SparkMax recusar algo, avisa no Driver Station e segue.
     * kResetSafeParameters apaga o que estava gravado antes; kPersistParameters grava a
     * configuração nova, para valer mesmo depois de desligar.
     */
    private static void configurar(SparkMax spark) {
        SparkMaxConfig config = new SparkMaxConfig();
        config
            .smartCurrentLimit(Constants.LIMITE_CORRENTE_SPARK)   // protege motor e disjuntor
            .idleMode(IdleMode.kBrake);                           // sem comando, o rolo freia
        try {
            spark.configure(config, ResetMode.kResetSafeParameters, PersistMode.kPersistParameters);
        } catch (RuntimeException e) {
            DriverStation.reportError("Intake: SparkMax " + spark.getDeviceId()
                + " recusou a configuração: " + e.getMessage(), false);
        }
    }

    @Override
    public void updateInputs(IntakeIOInputs inputs) {
        inputs.posicaoRotacoes = encoder.getPosition();
        inputs.velocidadeRotacoesPorSeg = encoder.getVelocity() / 60.0;   // rpm → rot/s
        inputs.tensaoAplicadaVolts = motor.getAppliedOutput() * motor.getBusVoltage();
        inputs.correnteAmps = motor.getOutputCurrent();
        inputs.temperaturaC = motor.getMotorTemperature();
    }

    @Override
    public void setTensao(double volts) {
        // Em volts (e não em −1..1): o rolo puxa igual com a bateria cheia ou fraca.
        motor.setVoltage(volts);
    }

    @Override
    public void setLimiteCorrente(int amps) {
        // Só o limite: kNoResetSafeParameters mantém o resto da configuração, e
        // kNoPersistParameters não grava na memória (ao ligar, volta o limite normal).
        // configureAsync: roda no fundo, sem travar o ciclo de 20 ms esperando o SparkMax
        // responder (é chamado no periodic). Se der erro, o REVLib avisa no Driver Station.
        SparkMaxConfig config = new SparkMaxConfig();
        config.smartCurrentLimit(amps);
        try {
            motor.configureAsync(config, ResetMode.kNoResetSafeParameters, PersistMode.kNoPersistParameters);
        } catch (RuntimeException e) {
            DriverStation.reportError("Intake: SparkMax " + motor.getDeviceId()
                + " recusou o limite de corrente " + amps + " A: " + e.getMessage(), false);
        }
    }

    // Acesso ao hardware só para o EnergyLogger e a simulação. O subsistema não usa.
    public SparkMax motor() { return motor; }

    public void close() {
        motor.close();
    }
}
