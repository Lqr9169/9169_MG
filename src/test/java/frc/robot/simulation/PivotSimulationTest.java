package frc.robot.simulation;

import static frc.robot.simulation.SimConstants.*;
import static org.junit.jupiter.api.Assertions.*;

import com.revrobotics.spark.SparkLowLevel.MotorType;
import com.revrobotics.spark.SparkMax;
import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;

class PivotSimulationTest {
    private SparkMax a, b;
    private PivotSimulation sim;

    @BeforeEach
    void setUp() {
        SimTestUtil.iniciarHal();
        a = new SparkMax(SimTestUtil.novoIdCan(), MotorType.kBrushless);
        b = new SparkMax(SimTestUtil.novoIdCan(), MotorType.kBrushless);
        sim = new PivotSimulation(a, b);
    }

    @AfterEach
    void tearDown() {
        a.close();
        b.close();
    }

    private void passo() { sim.update(DT, 12.0); }

    @Test
    void mesmoSentidoGira() {
        a.set(0.3);
        b.set(0.3);
        SimTestUtil.rodar(this::passo, 1.0);
        assertTrue(sim.getRotacaoGraus() > 10, "rotação " + sim.getRotacaoGraus());
        assertTrue(Math.abs(sim.getInclinacaoGraus()) < 1, "inclinação " + sim.getInclinacaoGraus());
    }

    @Test
    void sentidosOpostosInclina() {
        a.set(-0.3);
        b.set(0.3);
        SimTestUtil.rodar(this::passo, 1.0);
        assertTrue(sim.getInclinacaoGraus() > 10, "inclinação " + sim.getInclinacaoGraus());
        assertTrue(Math.abs(sim.getRotacaoGraus()) < 1, "rotação " + sim.getRotacaoGraus());
    }

    @Test
    void encoderIgualAoCodigo() {
        a.set(0.3);
        b.set(-0.2);
        SimTestUtil.rodar(this::passo, 1.0);
        assertEquals(a.getEncoder().getPosition() / PIVO_REDUCAO_A * 360, sim.getAnguloAGraus(), 1e-3);
        assertEquals(b.getEncoder().getPosition() / PIVO_REDUCAO_B * 360, sim.getAnguloBGraus(), 1e-3);
    }
}
