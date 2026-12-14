package frc.robot.simulation;

import static frc.robot.simulation.SimConstants.*;
import static org.junit.jupiter.api.Assertions.*;

import com.revrobotics.spark.SparkLowLevel.MotorType;
import com.revrobotics.spark.SparkMax;
import frc.robot.subsystems.Manipulator.Pivot.PivotConstants;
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
     * Quanto do movimento "vaza" para o outro eixo em malha aberta. Os dois motores têm a mesma
     * redução, então com tensões iguais (ou opostas) o outro eixo fica parado. Folga de 2%.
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
        double voltasA = a.getEncoder().getPosition();
        double voltasB = b.getEncoder().getPosition();
        assertEquals(PivotConstants.rotacaoGraus(voltasA, voltasB), sim.getRotacaoGraus(), 1e-3);
        assertEquals(PivotConstants.inclinacaoGraus(voltasA, voltasB), sim.getInclinacaoGraus(), 1e-3);
    }

    @Test
    void reducoesMedidas() {
        // Medidas da equipe em 14/12: 90° de inclinação = −6,155 voltas em (B − A) / 2. A rotação
        // medida à mão (−7,185 voltas como 180°) era na verdade ~175°: no robô, 180° do código
        // giravam só ~175°.
        assertEquals(-90, PivotConstants.inclinacaoGraus(6.7, -5.61), 0.5);
        assertEquals(-175, PivotConstants.rotacaoGraus(-7.3, -7.07), 0.5);
    }
}
