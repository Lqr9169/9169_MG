package frc.robot.simulation;

import static frc.robot.simulation.SimConstants.*;
import static org.junit.jupiter.api.Assertions.*;

import com.revrobotics.spark.SparkLowLevel.MotorType;
import com.revrobotics.spark.SparkMax;
import edu.wpi.first.wpilibj.DigitalInput;
import edu.wpi.first.wpilibj.simulation.DIOSim;
import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;

class ElevatorSimulationTest {
    private SparkMax spark;
    private DigitalInput fimDeCurso;
    private ElevatorSimulation sim;

    @BeforeEach
    void setUp() {
        SimTestUtil.iniciarHal();
        spark = new SparkMax(SimTestUtil.novoIdCan(), MotorType.kBrushless);
        fimDeCurso = new DigitalInput(9);
        sim = new ElevatorSimulation(spark, new DIOSim(fimDeCurso));
    }

    @AfterEach
    void tearDown() {
        spark.close();
        fimDeCurso.close();
    }

    private void passo() { sim.update(DT, 12.0, 0.0); }

    @Test
    void subirComSaidaNegativa() {
        spark.set(-0.5);
        SimTestUtil.rodar(this::passo, 1.0);
        assertTrue(sim.getAlturaMetros() > 0.05, "altura " + sim.getAlturaMetros());
        assertEquals(-sim.getAlturaMetros() / ELEV_METROS_POR_ROTACAO, spark.getEncoder().getPosition(), 1e-3);
    }

    @Test
    void desceSozinhoDesabilitado() {
        // desabilitado = motores em curto (modo brake): desce devagar, não cai livre
        sim.setAlturaMetros(0.3);
        SimTestUtil.desabilitar();
        SimTestUtil.rodar(this::passo, 10.0);
        assertTrue(sim.getAlturaMetros() < 0.01, "altura " + sim.getAlturaMetros());
        assertTrue(sim.getAlturaMetros() >= 0);
        assertTrue(spark.getEncoder().getPosition() <= 0);
    }

    @Test
    void fimDeCursoApertadoSoNoFundo() {
        sim.setAlturaMetros(0);
        passo();
        assertFalse(fimDeCurso.get());
        SimTestUtil.desabilitar();
        sim.setAlturaMetros(0.10);
        sim.update(1e-4, 12.0, 0.0);
        assertTrue(fimDeCurso.get());
    }

    @Test
    void deitadoOPesoNaoPuxa() {
        sim.setAlturaMetros(0.2);
        SimTestUtil.habilitar(true);
        SimTestUtil.rodar(() -> sim.update(DT, 12.0, 90.0), 1.0);
        assertEquals(0.2, sim.getAlturaMetros(), 0.005);
    }

    @Test
    void emMovimentoPuxaMenosCorrenteQueParado() {
        sim.setAlturaMetros(0.1);
        SimTestUtil.habilitar(true);
        spark.set(-0.3);
        sim.update(DT, 12.0, 90.0);
        double parado = sim.getCorrenteAmps();
        for (int i = 0; i < 20; i++) sim.update(DT, 12.0, 90.0);
        assertTrue(sim.getAlturaMetros() > 0.1 && sim.getAlturaMetros() < ELEV_ALTURA_MAX_M - 0.01, "altura " + sim.getAlturaMetros());
        assertTrue(sim.getCorrenteAmps() < parado * 0.9, "parado " + parado + " movendo " + sim.getCorrenteAmps());
    }

    @Test
    void naoPassaDoTopo() {
        spark.set(-1);
        SimTestUtil.rodar(this::passo, 5.0);
        assertTrue(sim.getAlturaMetros() <= ELEV_ALTURA_MAX_M + 1e-6, "altura " + sim.getAlturaMetros());
    }
}
