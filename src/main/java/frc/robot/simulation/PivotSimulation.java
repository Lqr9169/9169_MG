package frc.robot.simulation;

import static frc.robot.simulation.SimConstants.*;

import com.revrobotics.sim.SparkMaxSim;
import com.revrobotics.spark.SparkMax;
import edu.wpi.first.math.system.plant.DCMotor;
import edu.wpi.first.math.system.plant.LinearSystemId;
import edu.wpi.first.wpilibj.simulation.DCMotorSim;

/**
 * Pivô diferencial simulado: um motor simulado por SparkMax (17 = A, 18 = B), cada um com
 * metade da garra como carga. Rotação e inclinação saem das mesmas contas do Pivot_Sub:
 * rotação = (A + B) / 2 e inclinação = (B − A) / 2.
 */
public class PivotSimulation {
    private final Lado a, b;

    public PivotSimulation(SparkMax motorA, SparkMax motorB) {
        a = new Lado(motorA, PIVO_REDUCAO_A);
        b = new Lado(motorB, PIVO_REDUCAO_B);
    }

    /**
     * Carga externa equivalente empurrando a inclinação (como a peça): soma −volts ao lado A e
     * +volts ao lado B, então volts positivos empurram a inclinação para cima. Fica ligada até
     * ser trocada; 0 desliga.
     */
    public void setCargaInclinacaoVolts(double volts) {
        a.cargaVolts = -volts;
        b.cargaVolts = volts;
    }

    public void update(double dtSegundos, double tensaoBateria) {
        a.update(dtSegundos, tensaoBateria);
        b.update(dtSegundos, tensaoBateria);
    }

    /** Mesma conta do Pivot_Sub: posição do encoder / redução × 360. */
    public double getAnguloAGraus() { return a.anguloSaidaGraus(); }
    public double getAnguloBGraus() { return b.anguloSaidaGraus(); }
    public double getRotacaoGraus() { return (getAnguloAGraus() + getAnguloBGraus()) / 2.0; }
    public double getInclinacaoGraus() { return (getAnguloBGraus() - getAnguloAGraus()) / 2.0; }
    public double getCorrenteAmps() { return a.corrente() + b.corrente(); }

    private static final class Lado {
        private final SparkMaxSim sparkSim;
        private final double reducao;
        private final DCMotorSim motor;
        double cargaVolts = 0.0;   // tensão equivalente da carga externa neste lado

        Lado(SparkMax spark, double reducao) {
            spark.getEncoder();   // cria o encoder simulado da REV
            this.sparkSim = new SparkMaxSim(spark, DCMotor.getNEO(1));
            this.reducao = reducao;
            this.motor = new DCMotorSim(
                LinearSystemId.createDCMotorSystem(DCMotor.getNEO(1), PIVO_INERCIA, reducao), DCMotor.getNEO(1));
        }

        void update(double dt, double vbus) {
            double rpmMotor = motor.getAngularVelocityRPM() * reducao;
            sparkSim.iterate(rpmMotor, vbus, dt);
            motor.setInputVoltage(sparkSim.getAppliedOutput() * vbus + cargaVolts);
            motor.update(dt);
            double rotacoesMotor = motor.getAngularPositionRotations() * reducao;
            sparkSim.getRelativeEncoderSim().setPosition(rotacoesMotor);
            sparkSim.getRelativeEncoderSim().setVelocity(motor.getAngularVelocityRPM() * reducao);
        }

        double anguloSaidaGraus() { return motor.getAngularPositionRotations() * 360.0; }
        double corrente() { return Math.abs(motor.getCurrentDrawAmps()); }
    }
}
