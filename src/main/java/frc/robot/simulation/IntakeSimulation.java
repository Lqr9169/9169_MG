package frc.robot.simulation;

import static frc.robot.simulation.SimConstants.*;

import com.revrobotics.sim.SparkMaxSim;
import com.revrobotics.spark.SparkMax;
import edu.wpi.first.math.system.plant.DCMotor;
import edu.wpi.first.math.system.plant.LinearSystemId;
import edu.wpi.first.wpilibj.simulation.DCMotorSim;
import frc.robot.Constants;

/**
 * Intake simulado com uma peça. Coletando (saída > INTAKE_SAIDA_COLETANDO) por
 * INTAKE_TEMPO_PEGAR_S, a peça entra e trava a roda; parada, a corrente sobe até o limite de
 * 40 A — e o In_Out_Sub detecta a peça pelo mesmo critério do robô (≥ 26 A por 0,1 s, depois de
 * 0,25 s de rolo ligado). Com o rolo em volts, a saída é volts / bateria: 6 V em 12 V = 0,5.
 * Saída negativa solta a peça.
 */
public class IntakeSimulation {
    private static final DCMotor NEO = DCMotor.getNEO(1);
    private final SparkMaxSim sparkSim;
    private final DCMotorSim roda = new DCMotorSim(
        LinearSystemId.createDCMotorSystem(NEO, INTAKE_INERCIA, INTAKE_REDUCAO), NEO);
    private boolean temPeca = false;
    /** false = a peça só entra quando o cubo do campo é coletado (setTemPeca). */
    private boolean coletaPorTempo = true;
    private double tempoColetando = 0;
    private double corrente = 0;

    public IntakeSimulation(SparkMax motor) {
        motor.getEncoder();   // cria o encoder simulado da REV
        this.sparkSim = new SparkMaxSim(motor, NEO);
    }

    public void update(double dtSegundos, double tensaoBateria) {
        double rpmMotor = roda.getAngularVelocityRPM() * INTAKE_REDUCAO;
        sparkSim.iterate(rpmMotor, tensaoBateria, dtSegundos);
        double saida = sparkSim.getAppliedOutput();
        double tensao = saida * tensaoBateria;

        if (saida < 0) temPeca = false;
        tempoColetando = saida > INTAKE_SAIDA_COLETANDO ? tempoColetando + dtSegundos : 0;
        if (coletaPorTempo && tempoColetando >= INTAKE_TEMPO_PEGAR_S) temPeca = true;

        if (temPeca) {
            roda.setState(roda.getAngularPositionRad(), 0);   // peça travando a roda
            corrente = NEO.getCurrent(0, tensao);
        } else {
            roda.setInputVoltage(tensao);
            roda.update(dtSegundos);
            corrente = roda.getCurrentDrawAmps();
        }
        corrente = Math.min(Math.abs(corrente), Constants.LIMITE_CORRENTE_SPARK);
        sparkSim.setMotorCurrent(corrente);   // é o que IntakeIOSpark lê com getOutputCurrent()
        sparkSim.getRelativeEncoderSim().setPosition(roda.getAngularPositionRotations() * INTAKE_REDUCAO);
        sparkSim.getRelativeEncoderSim().setVelocity(roda.getAngularVelocityRPM() * INTAKE_REDUCAO);
    }

    public boolean temPeca() { return temPeca; }

    public void setTemPeca(boolean tem) {
        temPeca = tem;
        tempoColetando = 0;
    }

    public void setColetaPorTempo(boolean porTempo) { coletaPorTempo = porTempo; }

    public double getCorrenteAmps() { return corrente; }
}