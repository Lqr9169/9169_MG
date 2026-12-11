package frc.robot.simulation;

import static frc.robot.simulation.SimConstants.*;

import com.revrobotics.sim.SparkMaxSim;
import com.revrobotics.sim.SparkRelativeEncoderSim;
import com.revrobotics.spark.SparkMax;
import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.system.plant.DCMotor;
import edu.wpi.first.wpilibj.simulation.DutyCycleEncoderSim;
import frc.robot.subsystems.Incliner.InclinerConstants;

/**
 * Inclinador simulado: a torre inteira do elevador girando no eixo, movida pelos 2 NEO (15 e 16).
 *
 * Por que não o SingleJointedArmSim da WPILib: ele supõe uma barra com o peso no ângulo 0 =
 * horizontal e massa fixa. Aqui o centro de massa fica atrás do eixo com a torre em pé, e o
 * carro + garra sobem pela torre, mudando o peso e a inércia. Então a conta é feita à mão, com
 * os mesmos números do CAD que o feedforward usa (InclinerConstants.torqueGravidade/inercia).
 *
 * Tudo em graus do encoder (com sinal): 0 = em pé, 80 = deitada. Saída positiva aumenta o ângulo.
 */
public class InclinerSimulation {
    private static final DCMotor MOTORES = DCMotor.getNEO(2);
    private static final double N = InclinerConstants.REDUCAO;
    /** Passos internos por ciclo: o freio elétrico do motor (416:1) é forte e pede passo pequeno. */
    private static final int SUBPASSOS = 20;

    private final SparkMax lider;
    private final SparkMaxSim sparkSim;
    private final SparkRelativeEncoderSim encoderMotorSim;
    private final DutyCycleEncoderSim encoder;

    private double anguloRad = Math.toRadians(INC_INICIAL_GRAUS);   // eixo do encoder
    private double velocidadeRadS = 0.0;
    private double correnteAmps = 0.0;

    public InclinerSimulation(SparkMax lider, DutyCycleEncoderSim encoder) {
        this.lider = lider;
        this.sparkSim = new SparkMaxSim(lider, MOTORES);
        this.encoderMotorSim = sparkSim.getRelativeEncoderSim();
        this.encoder = encoder;
        escreverSensores();
    }

    public void update(double dtSegundos, double tensaoBateria, double alturaCarroM) {
        // Posição do encoder interno antes do passo: inclui um acerto que o código tenha feito
        // (InclinerIOSpark.sincronizarEncoderMotor). O iterate da REV sobrescreve com a conta dele,
        // então depois a posição é reescrita: valor de antes + o quanto o motor girou.
        double posicaoAntes = encoderMotorSim.getPosition();
        double rpmMotor = Math.toDegrees(velocidadeRadS) / 6.0 * N;
        // a REV espera a velocidade nas unidades do velocityConversionFactor configurado
        sparkSim.iterate(rpmMotor * lider.configAccessor.encoder.getVelocityConversionFactor(), tensaoBateria, dtSegundos);
        double volts = sparkSim.getAppliedOutput() * tensaoBateria;

        double anguloAntes = anguloRad;
        double inercia = InclinerConstants.inercia(alturaCarroM);
        // freio elétrico: torque no eixo = a − b·ω (b vem da força contraeletromotriz)
        double b = N * N * MOTORES.KtNMPerAmp / (MOTORES.KvRadPerSecPerVolt * MOTORES.rOhms);
        double dt = dtSegundos / SUBPASSOS;
        for (int i = 0; i < SUBPASSOS; i++) {
            double a = N * MOTORES.KtNMPerAmp * volts / MOTORES.rOhms
                + InclinerConstants.torqueGravidade(Math.toDegrees(anguloRad), alturaCarroM);
            // atrito da caixa: parado, só sai do lugar se o torque vencer o atrito
            if (velocidadeRadS == 0.0 && Math.abs(a) <= INC_ATRITO_NM) continue;
            double sentido = velocidadeRadS != 0.0 ? Math.signum(velocidadeRadS) : Math.signum(a);
            a -= INC_ATRITO_NM * sentido;
            // integração semi-implícita no amortecimento: estável mesmo com b grande
            double nova = (velocidadeRadS + dt * a / inercia) / (1.0 + dt * b / inercia);
            if (Math.signum(nova) == -sentido) nova = 0.0;   // o atrito para, não inverte
            velocidadeRadS = nova;
            anguloRad += velocidadeRadS * dt;
            bater();
        }
        correnteAmps = MOTORES.getCurrent(velocidadeRadS * N, volts);
        double rotacoesMotor = (anguloRad - anguloAntes) / (2 * Math.PI) * N;
        double posicao = posicaoAntes + rotacoesMotor * lider.configAccessor.encoder.getPositionConversionFactor();
        sparkSim.setPosition(posicao);         // é esta que os soft limits simulados olham
        encoderMotorSim.setPosition(posicao);  // e esta que o código lê
        encoderMotorSim.setVelocity(Math.toDegrees(velocidadeRadS) / 6.0 * N * lider.configAccessor.encoder.getVelocityConversionFactor());
        escreverSensores();
    }

    /** Batentes da simulação: a torre para e perde a velocidade. */
    private void bater() {
        double min = Math.toRadians(INC_BATENTE_TRAS_GRAUS), max = Math.toRadians(INC_BATENTE_FRENTE_GRAUS);
        if (anguloRad < min || anguloRad > max) {
            anguloRad = MathUtil.clamp(anguloRad, min, max);
            velocidadeRadS = 0.0;
        }
    }

    private void escreverSensores() {
        // Na simulação, DutyCycleEncoder.get() devolve exatamente o valor do sim (sem aplicar o
        // deslocamento 0,729 nem a inversão). O sensor de verdade dá voltas de 0 a 360: −2 vira 358.
        encoder.set(MathUtil.inputModulus(getAnguloGraus(), 0.0, 360.0) / 360.0);
    }

    /** Ângulo com sinal, igual ao Incliner_Sub.getAnguloGraus(). */
    public double getAnguloGraus() {
        return Math.toDegrees(anguloRad);
    }

    public double getVelocidadeGrausPorSeg() {
        return Math.toDegrees(velocidadeRadS);
    }

    public double getCorrenteAmps() {
        return Math.abs(correnteAmps);
    }

    public void setAnguloGraus(double graus) {
        anguloRad = Math.toRadians(graus);
        velocidadeRadS = 0.0;
        escreverSensores();
    }
}
