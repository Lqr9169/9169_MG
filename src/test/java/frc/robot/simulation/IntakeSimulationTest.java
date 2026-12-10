package frc.robot.simulation;

import static frc.robot.simulation.SimConstants.*;
import static org.junit.jupiter.api.Assertions.*;

import com.revrobotics.spark.SparkLowLevel.MotorType;
import com.revrobotics.spark.SparkMax;
import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;

class IntakeSimulationTest {
    private SparkMax motor;
    private IntakeSimulation sim;

    @BeforeEach
    void setUp() {
        SimTestUtil.iniciarHal();
        motor = new SparkMax(SimTestUtil.novoIdCan(), MotorType.kBrushless);
        sim = new IntakeSimulation(motor);
    }

    @AfterEach
    void tearDown() { motor.close(); }

    private void passo() { sim.update(DT, 12.0); }

    @Test
    void coletarPegaPecaECorrenteSobe() {
        motor.set(0.5);
        SimTestUtil.rodar(this::passo, 0.5);
        assertTrue(sim.temPeca());
        // critério do Intake_CMD: corrente >= 39 A
        assertTrue(motor.getOutputCurrent() >= 39 && motor.getOutputCurrent() <= 40,
            "corrente " + motor.getOutputCurrent());
    }

    @Test
    void semPecaCorrenteBaixa() {
        motor.set(0.5);
        SimTestUtil.rodar(this::passo, 0.1);
        assertFalse(sim.temPeca());
        assertTrue(motor.getOutputCurrent() < 39, "corrente " + motor.getOutputCurrent());
    }

    @Test
    void soltarTiraPeca() {
        sim.setTemPeca(true);
        motor.set(-0.6);
        SimTestUtil.rodar(this::passo, 0.1);
        assertFalse(sim.temPeca());
    }

    @Test
    void segurarComPoucaSaidaNaoSolta() {
        sim.setTemPeca(true);
        motor.set(0.15);   // Metodoverica
        SimTestUtil.rodar(this::passo, 1.0);
        assertTrue(sim.temPeca());
    }
}
