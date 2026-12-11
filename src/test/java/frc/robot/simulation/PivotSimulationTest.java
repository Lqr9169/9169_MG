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

    /**
     * Quanto do movimento "vaza" para o outro eixo em malha aberta: as reduções de A e B não são
     * iguais (~0,6% de diferença), então com a mesma tensão um lado anda um pouco mais. Com a
     * redução de ~13,8:1 a garra chega logo à velocidade final (que é ∝ 1 / redução), e o vazamento
     * fica perto de (B − A) / (A + B) ≈ 0,3% do eixo principal. Folga de 2%.
     */
    private static final double VAZAMENTO_MAX = 0.02;

    @Test
    void mesmoSentidoGira() {
        a.set(0.3);
        b.set(0.3);
        SimTestUtil.rodar(this::passo, 1.0);
        assertTrue(sim.getRotacaoGraus() > 10, "rotação " + sim.getRotacaoGraus());
        assertTrue(Math.abs(sim.getInclinacaoGraus()) < VAZAMENTO_MAX * sim.getRotacaoGraus(),
            "inclinação " + sim.getInclinacaoGraus() + " com rotação " + sim.getRotacaoGraus());
    }

    @Test
    void sentidosOpostosInclina() {
        a.set(-0.3);
        b.set(0.3);
        SimTestUtil.rodar(this::passo, 1.0);
        assertTrue(sim.getInclinacaoGraus() > 10, "inclinação " + sim.getInclinacaoGraus());
        assertTrue(Math.abs(sim.getRotacaoGraus()) < VAZAMENTO_MAX * sim.getInclinacaoGraus(),
            "rotação " + sim.getRotacaoGraus() + " com inclinação " + sim.getInclinacaoGraus());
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
