package frc.robot.simulation;

import static frc.robot.simulation.SimConstants.*;
import static org.junit.jupiter.api.Assertions.*;

import com.revrobotics.spark.SparkLowLevel.MotorType;
import com.revrobotics.spark.SparkMax;
import edu.wpi.first.math.geometry.Pose3d;
import edu.wpi.first.wpilibj.DigitalInput;
import edu.wpi.first.wpilibj.DutyCycleEncoder;
import edu.wpi.first.wpilibj.simulation.DIOSim;
import edu.wpi.first.wpilibj.simulation.DutyCycleEncoderSim;
import java.util.List;
import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;

class RobotSimTest {
    private SparkMax elev, inc, pivoA, pivoB, intake;
    private DigitalInput fimDeCurso;
    private DutyCycleEncoder encoder;
    private RobotSim sim;

    @BeforeEach
    void setUp() {
        SimTestUtil.iniciarHal();
        elev = novo(); inc = novo(); pivoA = novo(); pivoB = novo(); intake = novo();
        fimDeCurso = new DigitalInput(7);
        encoder = new DutyCycleEncoder(6, 1.0, 0.729);
        sim = new RobotSim(elev, new DIOSim(fimDeCurso), inc, new DutyCycleEncoderSim(encoder), pivoA, pivoB, intake);
    }

    private static SparkMax novo() { return new SparkMax(SimTestUtil.novoIdCan(), MotorType.kBrushless); }

    @AfterEach
    void tearDown() {
        for (SparkMax s : List.of(elev, inc, pivoA, pivoB, intake)) s.close();
        fimDeCurso.close();
        encoder.close();
    }

    private void passo() { sim.update(DT); }

    @Test
    void bateriaNaFaixa() {
        SimTestUtil.rodar(this::passo, 0.2);
        assertTrue(sim.getTensaoBateria() >= 11.99, "parado " + sim.getTensaoBateria());
        for (SparkMax s : List.of(elev, inc, pivoA, pivoB, intake)) s.set(1);
        SimTestUtil.rodar(this::passo, 1.0);
        double v = sim.getTensaoBateria();
        assertTrue(v >= 6 && v <= 12.5, "com carga " + v);
        assertTrue(v < 11.99, "a carga tem que derrubar a tensão: " + v);
    }

    @Test
    void componentesSeguemAFisica() {
        sim.elevador().setAlturaMetros(0.2);
        passo();
        Pose3d[] c = sim.getComponentes();
        assertEquals(3, c.length);
        assertEquals(sim.elevador().getAlturaMetros(), c[0].getZ(), 1e-9);
        assertEquals(0.2, c[0].getZ(), 0.01);
    }

    @Test
    void elevadorLevaOInclinador() {
        sim.elevador().setAlturaMetros(0.1);
        passo();
        double z1 = sim.getComponentes()[1].getZ();
        sim.elevador().setAlturaMetros(0.3);
        passo();
        double z2 = sim.getComponentes()[1].getZ();
        assertEquals(sim.elevador().getAlturaMetros() + INC_EIXO_ALTURA_M, z2, 1e-9);
        assertTrue(z2 - z1 > 0.15, "o inclinador sobe junto: " + z1 + " → " + z2);
    }
}
