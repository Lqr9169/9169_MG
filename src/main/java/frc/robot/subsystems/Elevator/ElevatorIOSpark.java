package frc.robot.subsystems.Elevator;

import static frc.robot.subsystems.Elevator.ElevatorConstants.*;

import com.revrobotics.PersistMode;
import com.revrobotics.RelativeEncoder;
import com.revrobotics.ResetMode;
import com.revrobotics.sim.SparkRelativeEncoderSim;
import com.revrobotics.spark.SparkLowLevel.MotorType;
import com.revrobotics.spark.SparkMax;
import com.revrobotics.spark.config.SparkBaseConfig.IdleMode;
import com.revrobotics.spark.config.SparkMaxConfig;
import edu.wpi.first.wpilibj.DigitalInput;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.RobotBase;
import frc.robot.Constants;

/**
 * Hardware do elevador: 2 NEO em SparkMax (13 líder, 14 seguidor invertido) e o fim de curso
 * de baixo no DIO 1. Usado no robô e na simulação.
 *
 * A configuração dos SparkMax mora aqui, junto do hardware, como no inclinador.
 */
public class ElevatorIOSpark implements ElevatorIO {
    private final SparkMax lider;                            // SparkMax 13: recebe o comando
    private final SparkMax seguidor;                         // SparkMax 14: copia o líder, invertido
    private final RelativeEncoder encoderMotor;              // encoder interno do NEO líder (rotações do motor)
    private final SparkRelativeEncoderSim encoderMotorSim;   // só na simulação
    private final DigitalInput fimDeCurso;                   // DIO 1: false = apertado

    public ElevatorIOSpark() {
        this(Elev_ME, Elev_MD, FIM_DE_CURSO_DIO);
    }

    /** Portas escolhidas: só para os testes, que não podem repetir IDs de CAN. */
    public ElevatorIOSpark(int idLider, int idSeguidor, int dioFimDeCurso) {
        lider = new SparkMax(idLider, MotorType.kBrushless);
        seguidor = new SparkMax(idSeguidor, MotorType.kBrushless);
        encoderMotor = lider.getEncoder();
        encoderMotorSim = RobotBase.isSimulation() ? new SparkRelativeEncoderSim(lider) : null;
        fimDeCurso = new DigitalInput(dioFimDeCurso);

        SparkMaxConfig configLider = new SparkMaxConfig();
        configLider
            .smartCurrentLimit(Constants.LIMITE_CORRENTE_SPARK)   // protege motor e disjuntor
            .idleMode(IdleMode.kBrake);   // sem comando, o motor freia: o elevador não cai sozinho
        configurar(lider, configLider, "líder");

        SparkMaxConfig configSeguidor = new SparkMaxConfig();
        configSeguidor
            .smartCurrentLimit(Constants.LIMITE_CORRENTE_SPARK)
            .idleMode(IdleMode.kBrake)
            .follow(idLider, true);   // invertido: os motores 13 e 14 ficam espelhados no mecanismo
        configurar(seguidor, configSeguidor, "seguidor");
    }

    /**
     * Configura sem derrubar o robô: se o SparkMax recusar algo, avisa no Driver Station e segue.
     * kResetSafeParameters apaga o que estava gravado antes; kPersistParameters grava a
     * configuração nova, para valer mesmo depois de desligar.
     */
    protected static void configurar(SparkMax spark, SparkMaxConfig config, String nome) {
        try {
            spark.configure(config, ResetMode.kResetSafeParameters, PersistMode.kPersistParameters);
        } catch (RuntimeException e) {
            DriverStation.reportError("Elevador: SparkMax " + spark.getDeviceId() + " (" + nome
                + ") recusou a configuração: " + e.getMessage(), false);
        }
    }

    @Override
    public void updateInputs(ElevatorIOInputs inputs) {
        inputs.fimDeCursoApertado = !fimDeCurso.get();   // o sensor puxa o DIO para false ao apertar
        inputs.posicaoRotacoes = encoderMotor.getPosition();
        inputs.velocidadeRotacoesPorSeg = encoderMotor.getVelocity() / 60.0;   // rpm → rot/s
        inputs.tensaoAplicadaVolts = lider.getAppliedOutput() * lider.getBusVoltage();
        inputs.correnteAmps = new double[] {lider.getOutputCurrent(), seguidor.getOutputCurrent()};
        inputs.temperaturaC = new double[] {lider.getMotorTemperature(), seguidor.getMotorTemperature()};
    }

    @Override
    public void setTensao(double volts) {
        // Em volts (e não em −1..1): a força fica igual com a bateria cheia ou fraca.
        // Só o líder recebe; o seguidor copia sozinho (configurado com follow).
        lider.setVoltage(volts);
    }

    @Override
    public void zerarEncoder() {
        encoderMotor.setPosition(0.0);
        // A simulação da REV ignora o setPosition acima (no robô ele funciona): zera o sim também.
        if (RobotBase.isSimulation()) encoderMotorSim.setPosition(0.0);
    }

    // Acesso ao hardware só para o EnergyLogger e a simulação. O subsistema não usa.
    public SparkMax lider() { return lider; }
    public SparkMax seguidor() { return seguidor; }
    public DigitalInput fimDeCurso() { return fimDeCurso; }

    public void close() {
        lider.close();
        seguidor.close();
        fimDeCurso.close();
    }
}
