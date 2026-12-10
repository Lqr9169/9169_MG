package frc.robot.subsystems.Incliner;

import static frc.robot.subsystems.Incliner.InclinerConstants.*;

import com.revrobotics.PersistMode;
import com.revrobotics.RelativeEncoder;
import com.revrobotics.ResetMode;
import com.revrobotics.sim.SparkRelativeEncoderSim;
import com.revrobotics.spark.SparkLowLevel.MotorType;
import com.revrobotics.spark.SparkMax;
import com.revrobotics.spark.config.SparkBaseConfig.IdleMode;
import com.revrobotics.spark.config.SparkMaxConfig;
import edu.wpi.first.wpilibj.DutyCycleEncoder;
import edu.wpi.first.wpilibj.RobotBase;
import frc.robot.Constants;

/**
 * Hardware do inclinador: 2 NEO em SparkMax (15 líder, 16 seguidor invertido) e o Through Bore
 * no DIO 0, coaxial com o eixo sextavado. Usado no robô e na simulação (a simulação da REV e da
 * WPILib fica por baixo destes mesmos objetos).
 *
 * A configuração dos SparkMax mora aqui (antes ficava no Robot.robotInit): quem mexe no
 * inclinador encontra tudo num lugar só.
 */
public class InclinerIOSpark implements InclinerIO {
    private final SparkMax lider;
    private final SparkMax seguidor;
    private final RelativeEncoder encoderMotor;
    private final SparkRelativeEncoderSim encoderMotorSim;   // só na simulação
    private final DutyCycleEncoder encoder;

    public InclinerIOSpark() {
        this(Ang_ME, Ang_MD, ENCODER_DIO);
    }

    /** Portas escolhidas: só para os testes, que não podem repetir IDs de CAN. */
    public InclinerIOSpark(int idLider, int idSeguidor, int dioEncoder) {
        lider = new SparkMax(idLider, MotorType.kBrushless);
        seguidor = new SparkMax(idSeguidor, MotorType.kBrushless);
        encoderMotor = lider.getEncoder();
        encoderMotorSim = RobotBase.isSimulation() ? new SparkRelativeEncoderSim(lider) : null;
        encoder = new DutyCycleEncoder(dioEncoder, 1.0, ENCODER_OFFSET);
        encoder.setInverted(true);

        SparkMaxConfig configLider = new SparkMaxConfig();
        configLider
            .smartCurrentLimit(Constants.LIMITE_CORRENTE_SPARK)
            .idleMode(IdleMode.kBrake);
        configLider.encoder
            .positionConversionFactor(GRAUS_POR_ROTACAO_MOTOR)          // rotações do motor → graus do eixo
            .velocityConversionFactor(GRAUS_POR_ROTACAO_MOTOR / 60.0);  // rpm → graus/s
        // Segunda camada de proteção, dentro do SparkMax: vale mesmo se o código travar.
        // Só faz sentido depois que o encoder interno for acertado pelo Through Bore
        // (sincronizarEncoderMotor); até lá ele começa em 0, que fica dentro da faixa.
        configLider.softLimit
            .forwardSoftLimit(SOFT_LIMIT_FRENTE_GRAUS)
            .forwardSoftLimitEnabled(true)
            .reverseSoftLimit(SOFT_LIMIT_TRAS_GRAUS)
            .reverseSoftLimitEnabled(true);
        lider.configure(configLider, ResetMode.kResetSafeParameters, PersistMode.kPersistParameters);

        SparkMaxConfig configSeguidor = new SparkMaxConfig();
        configSeguidor
            .smartCurrentLimit(Constants.LIMITE_CORRENTE_SPARK)
            .idleMode(IdleMode.kBrake)
            .follow(idLider, true);   // invertido: os motores 15 e 16 ficam espelhados no mecanismo
        seguidor.configure(configSeguidor, ResetMode.kResetSafeParameters, PersistMode.kPersistParameters);
    }

    @Override
    public void updateInputs(InclinerIOInputs inputs) {
        inputs.encoderConectado = encoder.isConnected();
        inputs.anguloBrutoGraus = encoder.get() * 360.0;
        inputs.anguloMotorGraus = encoderMotor.getPosition();
        inputs.velocidadeGrausPorSeg = encoderMotor.getVelocity();
        inputs.tensaoAplicadaVolts = lider.getAppliedOutput() * lider.getBusVoltage();
        inputs.correnteAmps = new double[] {lider.getOutputCurrent(), seguidor.getOutputCurrent()};
        inputs.temperaturaC = new double[] {lider.getMotorTemperature(), seguidor.getMotorTemperature()};
    }

    @Override
    public void setTensao(double volts) {
        lider.setVoltage(volts);
    }

    @Override
    public void sincronizarEncoderMotor(double grausComSinal) {
        encoderMotor.setPosition(grausComSinal);
        // A simulação da REV ignora o setPosition acima (no robô ele funciona): acerta o sim também.
        if (RobotBase.isSimulation()) encoderMotorSim.setPosition(grausComSinal);
    }

    // Acesso ao hardware só para o EnergyLogger e a simulação. O subsistema não usa.
    public SparkMax lider() { return lider; }
    public SparkMax seguidor() { return seguidor; }
    public DutyCycleEncoder encoder() { return encoder; }

    public void close() {
        lider.close();
        seguidor.close();
        encoder.close();
    }
}
