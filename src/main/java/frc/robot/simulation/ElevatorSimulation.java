package frc.robot.simulation;

import static frc.robot.simulation.SimConstants.*;

import com.revrobotics.sim.SparkMaxSim;
import com.revrobotics.spark.SparkMax;
import edu.wpi.first.math.system.plant.DCMotor;
import edu.wpi.first.math.util.Units;
import edu.wpi.first.wpilibj.simulation.DIOSim;
import edu.wpi.first.wpilibj.simulation.ElevatorSim;

/**
 * Elevador simulado. Lê a saída do SparkMax líder (13), roda a física (2 NEO; o peso entra como tensão equivalente, conforme a inclinação da torre)
 * e escreve a posição no encoder do SparkMax e o estado do fim de curso.
 * Convenção do código: saída negativa sobe e o encoder fica negativo para cima.
 */
public class ElevatorSimulation {
    private final SparkMaxSim sparkSim;
    private final DIOSim fimDeCurso;
    private double tensaoMotor = 0;
    private final ElevatorSim elevador = new ElevatorSim(
        DCMotor.getNEO(2), ELEV_REDUCAO, ELEV_MASSA_KG, ELEV_RAIO_COROA_M,
        0, ELEV_ALTURA_MAX_M, false, 0);

    public ElevatorSimulation(SparkMax lider, DIOSim fimDeCurso) {
        lider.getEncoder();   // cria o encoder simulado da REV; sem isto as escritas abaixo se perdem
        this.sparkSim = new SparkMaxSim(lider, DCMotor.getNEO(2));
        this.fimDeCurso = fimDeCurso;
        escreverSensores();
    }

    public void update(double dtSegundos, double tensaoBateria, double inclinacaoFisicaGraus) {
        // RPM do motor no sentido do código (subir = negativo)
        double rpm = -elevador.getVelocityMetersPerSecond() / ELEV_METROS_POR_ROTACAO * 60;
        sparkSim.iterate(rpm, tensaoBateria, dtSegundos);   // aplica a saída (0 se desabilitado)
        // peso ao longo do trilho = m g cos(inclinação): em pé pesa tudo, deitada (90°) não puxa
        double pesoVolts = DCMotor.getNEO(2).getVoltage(
            ELEV_MASSA_KG * 9.81 * Math.cos(Math.toRadians(inclinacaoFisicaGraus)) * ELEV_RAIO_COROA_M / ELEV_REDUCAO, 0);
        tensaoMotor = -sparkSim.getAppliedOutput() * tensaoBateria;
        elevador.setInputVoltage(tensaoMotor - pesoVolts);
        elevador.update(dtSegundos);
        escreverSensores();
    }

    private void escreverSensores() {
        double altura = getAlturaMetros();
        double rpm = -elevador.getVelocityMetersPerSecond() / ELEV_METROS_POR_ROTACAO * 60;
        // o código lê getEncoder(): é o encoder relativo que precisa receber a posição
        sparkSim.getRelativeEncoderSim().setPosition(-altura / ELEV_METROS_POR_ROTACAO);
        sparkSim.getRelativeEncoderSim().setVelocity(rpm);
        fimDeCurso.setValue(altura > ELEV_FIM_DE_CURSO_M);   // false = apertado
    }

    public double getAlturaMetros() {
        return Math.max(0, elevador.getPositionMeters());
    }

    public double getCorrenteAmps() {
        // só a tensão do motor conta (o "peso em volts" é artifício da física, não consome corrente)
        double rpmMotor = -elevador.getVelocityMetersPerSecond() / ELEV_METROS_POR_ROTACAO * 60;
        return Math.abs(DCMotor.getNEO(2).getCurrent(Units.rotationsPerMinuteToRadiansPerSecond(rpmMotor), tensaoMotor));
    }

    /** Coloca o carro numa altura (parado). Para testes e para começar a simulação. */
    public void setAlturaMetros(double altura) {
        elevador.setState(altura, 0);
        escreverSensores();
    }
}
