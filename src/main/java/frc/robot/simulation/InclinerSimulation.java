package frc.robot.simulation;

import static frc.robot.simulation.SimConstants.*;

import com.revrobotics.sim.SparkMaxSim;
import com.revrobotics.spark.SparkMax;
import edu.wpi.first.math.system.plant.DCMotor;
import edu.wpi.first.math.util.Units;
import edu.wpi.first.wpilibj.simulation.DutyCycleEncoderSim;
import edu.wpi.first.wpilibj.simulation.SingleJointedArmSim;

/**
 * Inclinador simulado: braço com gravidade e a garra na ponta, movido pelos 2 NEO (15 e 16).
 * Escreve o ângulo no Through Bore simulado no mesmo padrão do código: encoder.get() * 360.
 * Saída positiva aumenta o ângulo.
 */
public class InclinerSimulation {
    private final SparkMaxSim sparkSim;
    private final DutyCycleEncoderSim encoder;
    private final SingleJointedArmSim braco = new SingleJointedArmSim(
        DCMotor.getNEO(2), INC_REDUCAO, INC_MOMENTO_INERCIA, INC_BRACO_EQUIVALENTE_M,
        paraFisica(INC_MIN_GRAUS), paraFisica(INC_MAX_GRAUS), true, paraFisica(INC_INICIAL_GRAUS));

    public InclinerSimulation(SparkMax lider, DutyCycleEncoderSim encoder) {
        this.sparkSim = new SparkMaxSim(lider, DCMotor.getNEO(2));
        this.encoder = encoder;
        escreverSensores();
    }

    /** Graus do código → radianos da física (0 = horizontal). */
    private static double paraFisica(double grausCodigo) {
        return Units.degreesToRadians(grausCodigo - INC_OFFSET_HORIZONTAL_GRAUS);
    }

    public void update(double dtSegundos, double tensaoBateria) {
        double rpmMotor = braco.getVelocityRadPerSec() * INC_REDUCAO * 60 / (2 * Math.PI);
        sparkSim.iterate(rpmMotor, tensaoBateria, dtSegundos);
        braco.setInputVoltage(sparkSim.getAppliedOutput() * tensaoBateria);
        braco.update(dtSegundos);
        escreverSensores();
    }

    private void escreverSensores() {
        // Na simulação, DutyCycleEncoder.get() devolve exatamente o valor do sim
        // (sem aplicar o deslocamento 0,729 nem a inversão do código).
        encoder.set(getAnguloGraus() / 360.0);
    }

    /** Ângulo no padrão do código (Incliner_Sub: encoder.get() * 360). */
    public double getAnguloGraus() {
        return Units.radiansToDegrees(braco.getAngleRads()) + INC_OFFSET_HORIZONTAL_GRAUS;
    }

    public double getCorrenteAmps() {
        return Math.abs(braco.getCurrentDrawAmps());
    }

    public void setAnguloGraus(double graus) {
        braco.setState(paraFisica(graus), 0);
        escreverSensores();
    }
}
