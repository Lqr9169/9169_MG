package frc.robot.simulation;

import static frc.robot.simulation.SimConstants.*;

import com.revrobotics.sim.SparkMaxSim;
import com.revrobotics.spark.SparkMax;
import edu.wpi.first.math.system.plant.DCMotor;
import edu.wpi.first.math.system.plant.LinearSystemId;
import edu.wpi.first.wpilibj.simulation.DCMotorSim;

/**
 * Pivô diferencial simulado (SparkMax 17 = A, 18 = B), por eixo: o diferencial tem reduções
 * diferentes para girar e para inclinar, então cada eixo é um sistema com os dois NEO.
 * - rotação: os dois motores no mesmo sentido, tensão (A + B) / 2, redução PIVO_REDUCAO_ROT;
 * - inclinação: em sentidos opostos, tensão (B − A) / 2, redução PIVO_REDUCAO_INC.
 * Volta de cada motor = parte da rotação ∓ parte da inclinação (as mesmas contas do Pivot_Sub).
 */
public class PivotSimulation {
    private static final DCMotor DOIS_NEO = DCMotor.getNEO(2);

    private final SparkMaxSim sparkA, sparkB;
    private final DCMotorSim eixoRot, eixoInc;
    private double cargaIncVolts = 0.0;

    public PivotSimulation(SparkMax motorA, SparkMax motorB) {
        motorA.getEncoder();   // cria os encoders simulados da REV
        motorB.getEncoder();
        sparkA = new SparkMaxSim(motorA, DCMotor.getNEO(1));
        sparkB = new SparkMaxSim(motorB, DCMotor.getNEO(1));
        // Cada eixo: dois NEO e a inércia dos dois lados.
        eixoRot = new DCMotorSim(
            LinearSystemId.createDCMotorSystem(DOIS_NEO, 2 * PIVO_INERCIA, PIVO_REDUCAO_ROT), DOIS_NEO);
        eixoInc = new DCMotorSim(
            LinearSystemId.createDCMotorSystem(DOIS_NEO, 2 * PIVO_INERCIA, PIVO_REDUCAO_INC), DOIS_NEO);
    }

    /**
     * Carga externa equivalente empurrando a inclinação (como a peça), em volts por motor: volts
     * positivos empurram a inclinação para cima. Fica ligada até ser trocada; 0 desliga.
     */
    public void setCargaInclinacaoVolts(double volts) {
        cargaIncVolts = volts;
    }

    public void update(double dt, double vbus) {
        double rotRpm = eixoRot.getAngularVelocityRPM() * PIVO_REDUCAO_ROT;   // no motor
        double incRpm = eixoInc.getAngularVelocityRPM() * PIVO_REDUCAO_INC;
        sparkA.iterate(rotRpm - incRpm, vbus, dt);
        sparkB.iterate(rotRpm + incRpm, vbus, dt);
        double voltsA = sparkA.getAppliedOutput() * vbus;
        double voltsB = sparkB.getAppliedOutput() * vbus;

        eixoRot.setInputVoltage((voltsA + voltsB) / 2.0);
        eixoInc.setInputVoltage((voltsB - voltsA) / 2.0 + cargaIncVolts);
        eixoRot.update(dt);
        eixoInc.update(dt);

        double rot = eixoRot.getAngularPositionRotations() * PIVO_REDUCAO_ROT;
        double inc = eixoInc.getAngularPositionRotations() * PIVO_REDUCAO_INC;
        sparkA.getRelativeEncoderSim().setPosition(rot - inc);
        sparkB.getRelativeEncoderSim().setPosition(rot + inc);
        double velRot = eixoRot.getAngularVelocityRPM() * PIVO_REDUCAO_ROT;
        double velInc = eixoInc.getAngularVelocityRPM() * PIVO_REDUCAO_INC;
        sparkA.getRelativeEncoderSim().setVelocity(velRot - velInc);
        sparkB.getRelativeEncoderSim().setVelocity(velRot + velInc);
    }

    public double getRotacaoGraus() { return eixoRot.getAngularPositionRotations() * 360.0; }
    public double getInclinacaoGraus() { return eixoInc.getAngularPositionRotations() * 360.0; }

    /** Corrente somada dos dois motores (cada eixo já soma os dois NEO). */
    public double getCorrenteAmps() {
        return Math.abs(eixoRot.getCurrentDrawAmps()) + Math.abs(eixoInc.getCurrentDrawAmps());
    }
}
