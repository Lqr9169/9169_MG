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
import edu.wpi.first.wpilibj.DriverStation;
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
    private final SparkMax lider;                            // SparkMax 15: recebe o comando
    private final SparkMax seguidor;                         // SparkMax 16: copia o líder, invertido
    private final RelativeEncoder encoderMotor;              // encoder interno do NEO líder (rotações do motor)
    private final SparkRelativeEncoderSim encoderMotorSim;   // só na simulação
    private final DutyCycleEncoder encoder;                  // Through Bore no DIO 0 (absoluto, no eixo da torre)

    public InclinerIOSpark() {
        this(Ang_ME, Ang_MD, ENCODER_DIO);
    }

    /** Portas escolhidas: só para os testes, que não podem repetir IDs de CAN. */
    public InclinerIOSpark(int idLider, int idSeguidor, int dioEncoder) {
        lider = new SparkMax(idLider, MotorType.kBrushless);
        seguidor = new SparkMax(idSeguidor, MotorType.kBrushless);
        encoderMotor = lider.getEncoder();
        encoderMotorSim = RobotBase.isSimulation() ? new SparkRelativeEncoderSim(lider) : null;
        // 1.0 = uma volta inteira vale 1; o offset põe o zero perto da torre em pé.
        // Atenção: o código do Rubem usa outro offset (0.7654), que soma +13° em todas as leituras.
        // Aqui o ENCODER_OFFSET põe a torre em pé em −8, a escala em que a calibração e os setpoints foram medidos.
        encoder = new DutyCycleEncoder(dioEncoder, 1.0, ENCODER_OFFSET);
        encoder.setInverted(true);   // sem isto o ângulo diminuiria ao deitar a torre

        // O encoder interno fica em rotações do motor (sem conversion factor no SparkMax): no robô o
        // SparkMax 15 recusou o parâmetro 113 (Velocity Conversion Factor) e o configure derrubava
        // o programa no boot. A conta para graus é feita aqui no código.
        SparkMaxConfig configLider = new SparkMaxConfig();
        configLider
            .smartCurrentLimit(Constants.LIMITE_CORRENTE_SPARK)   // protege motor e disjuntor
            .idleMode(IdleMode.kBrake);   // sem comando, o motor freia: a torre não cai sozinha
        // Segunda camada de proteção, dentro do SparkMax: vale mesmo se o código travar.
        // Só faz sentido depois que o encoder interno for acertado pelo Through Bore
        // (sincronizarEncoderMotor); até lá ele começa em 0, que fica dentro da faixa.
        // Em rotações do motor, porque o SparkMax não converte.
        configLider.softLimit
            .forwardSoftLimit(SOFT_LIMIT_FRENTE_GRAUS / GRAUS_POR_ROTACAO_MOTOR)
            .forwardSoftLimitEnabled(true)
            .reverseSoftLimit(SOFT_LIMIT_TRAS_GRAUS / GRAUS_POR_ROTACAO_MOTOR)
            .reverseSoftLimitEnabled(true);
        configurar(lider, configLider, "líder");

        SparkMaxConfig configSeguidor = new SparkMaxConfig();
        configSeguidor
            .smartCurrentLimit(Constants.LIMITE_CORRENTE_SPARK)
            .idleMode(IdleMode.kBrake)
            .follow(idLider, true);   // invertido: os motores 15 e 16 ficam espelhados no mecanismo
        configurar(seguidor, configSeguidor, "seguidor");
    }

    /**
     * Configura sem derrubar o robô: se o SparkMax recusar algo, avisa no Driver Station e segue.
     * kResetSafeParameters apaga o que estava gravado antes (ex.: um conversion factor antigo);
     * kPersistParameters grava a configuração nova, para valer mesmo depois de desligar.
     */
    private static void configurar(SparkMax spark, SparkMaxConfig config, String nome) {
        try {
            spark.configure(config, ResetMode.kResetSafeParameters, PersistMode.kPersistParameters);
        } catch (RuntimeException e) {
            DriverStation.reportError("Inclinador: SparkMax " + spark.getDeviceId() + " (" + nome
                + ") recusou a configuração: " + e.getMessage(), false);
        }
    }

    @Override
    public void updateInputs(InclinerIOInputs inputs) {
        // Cuidado: ao soltar o cabo, o Through Bore ainda aparece "conectado" por alguns ciclos
        // lendo lixo. Quem trata isso é o Incliner_Sub (Through Bore "suspeito").
        inputs.encoderConectado = encoder.isConnected();
        inputs.anguloBrutoGraus = encoder.get() * 360.0;                                             // voltas → graus (0..360)
        inputs.anguloMotorGraus = encoderMotor.getPosition() * GRAUS_POR_ROTACAO_MOTOR;           // rotações → graus
        inputs.velocidadeGrausPorSeg = encoderMotor.getVelocity() * GRAUS_POR_ROTACAO_MOTOR / 60.0; // rpm → graus/s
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
    public void sincronizarEncoderMotor(double grausComSinal) {
        // Faz o encoder do NEO passar a marcar o mesmo ângulo do Through Bore. É isso que deixa
        // os soft limits do SparkMax no lugar certo e o NEO pronto para servir de reserva.
        double rotacoes = grausComSinal / GRAUS_POR_ROTACAO_MOTOR;   // graus → rotações do motor
        encoderMotor.setPosition(rotacoes);
        // A simulação da REV ignora o setPosition acima (no robô ele funciona): acerta o sim também.
        if (RobotBase.isSimulation()) encoderMotorSim.setPosition(rotacoes);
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
