package frc.robot.simulation;

import static frc.robot.simulation.SimConstants.*;
import static org.junit.jupiter.api.Assertions.*;

import com.revrobotics.spark.SparkLowLevel.MotorType;
import com.revrobotics.spark.SparkMax;
import edu.wpi.first.wpilibj.DutyCycleEncoder;
import edu.wpi.first.wpilibj.simulation.DutyCycleEncoderSim;
import frc.robot.Constants;
import frc.robot.subsystems.Incliner.InclinerConstants;
import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;

class InclinerSimulationTest {
    private SparkMax spark;
    private DutyCycleEncoder encoder;
    private InclinerSimulation sim;

    @BeforeEach
    void setUp() {
        SimTestUtil.iniciarHal();
        spark = new SparkMax(SimTestUtil.novoIdCan(), MotorType.kBrushless);
        encoder = new DutyCycleEncoder(8, 1.0, frc.robot.subsystems.Incliner.InclinerConstants.ENCODER_OFFSET);   // igual ao Incliner_Sub
        encoder.setInverted(true);
        sim = new InclinerSimulation(spark, new DutyCycleEncoderSim(encoder));
    }

    @AfterEach
    void tearDown() {
        spark.close();
        encoder.close();
    }

    private void passo() { sim.update(DT, 12.0, 0.0); }

    @Test
    void encoderMostraOAngulo() {
        sim.setAnguloGraus(60);
        passo();
        assertEquals(60, encoder.get() * 360, 0.5);
        assertEquals(sim.getAnguloGraus(), encoder.get() * 360, 1e-6);
    }

    @Test
    void emPeOSensorDa358ComoNoRobo() {
        sim.setAnguloGraus(-2);
        assertEquals(358, encoder.get() * 360, 1e-6);
        assertEquals(-2, InclinerConstants.anguloComSinal(encoder.get() * 360), 1e-6);
    }

    @Test
    void saidaPositivaAumentaAngulo() {
        sim.setAnguloGraus(30);
        spark.set(0.6);
        SimTestUtil.rodar(this::passo, 1.0);
        assertTrue(sim.getAnguloGraus() > 30, "ângulo " + sim.getAnguloGraus());
    }

    @Test
    void velocidadeMaximaBateComAConta() {
        // 12 V, braço deitando: perto de 81,7 °/s (NEO livre ÷ 416,67), um pouco menos com o peso
        sim.setAnguloGraus(0);
        spark.set(1.0);
        SimTestUtil.rodar(this::passo, 0.5);
        double v = sim.getVelocidadeGrausPorSeg();
        assertTrue(v > 60 && v < 90, "velocidade " + v);
    }

    @Test
    void deitadaAGravidadePuxaParaAFrenteSemTorque() {
        sim.setAnguloGraus(60);
        SimTestUtil.desabilitar();
        SimTestUtil.rodar(this::passo, 2.0);
        assertTrue(sim.getAnguloGraus() > 60, "ângulo " + sim.getAnguloGraus());
        assertTrue(sim.getAnguloGraus() <= INC_BATENTE_FRENTE_GRAUS + 1e-6);
    }

    @Test
    void emPeOAtritoSeguraATorre() {
        sim.setAnguloGraus(0);
        SimTestUtil.desabilitar();
        SimTestUtil.rodar(this::passo, 2.0);
        assertEquals(0, sim.getAnguloGraus(), 1e-9);
    }

    @Test
    void correnteNaFaixaSegurando() {
        sim.setAnguloGraus(45);
        spark.set(0.05);
        SimTestUtil.rodar(this::passo, 1.0);
        assertTrue(sim.getCorrenteAmps() >= 0 && sim.getCorrenteAmps() <= Constants.LIMITE_CORRENTE_SPARK,
            "corrente " + sim.getCorrenteAmps());
    }
}
