package frc.robot.simulation;

import static org.junit.jupiter.api.Assertions.*;

import com.revrobotics.sim.SparkMaxSim;
import com.revrobotics.sim.SparkRelativeEncoderSim;
import edu.wpi.first.math.system.plant.DCMotor;
import frc.robot.subsystems.Manipulator.Pivot.PivotIO.PivotIOInputs;
import frc.robot.subsystems.Manipulator.Pivot.PivotIOSpark;
import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;

class PivotIOSparkTest {
    private PivotIOSpark io;

    @BeforeEach
    void setUp() {
        SimTestUtil.iniciarHal();
        io = new PivotIOSpark(SimTestUtil.novoIdCan(), SimTestUtil.novoIdCan());
    }

    @AfterEach
    void tearDown() {
        io.close();
    }

    @Test
    void setTensoesAplicaCadaLado() {
        // A REV só publica a saída aplicada quando o SparkMaxSim itera, com a bateria em 12 V.
        SparkMaxSim simA = new SparkMaxSim(io.motorA(), DCMotor.getNEO(1));
        SparkMaxSim simB = new SparkMaxSim(io.motorB(), DCMotor.getNEO(1));
        SimTestUtil.rodar(() -> {
            io.setTensoes(3, -3);
            simA.iterate(0, 12.0, SimConstants.DT);
            simB.iterate(0, 12.0, SimConstants.DT);
        }, 0.3);
        PivotIOInputs in = new PivotIOInputs();
        io.updateInputs(in);
        assertEquals(3, in.tensaoAplicadaVolts[0], 0.3);
        assertEquals(-3, in.tensaoAplicadaVolts[1], 0.3);
    }

    @Test
    void zerarEncodersZeraOsDois() {
        // Põe os dois encoders longe de zero pela simulação, para o teste poder falhar.
        new SparkRelativeEncoderSim(io.motorA()).setPosition(5);
        new SparkRelativeEncoderSim(io.motorB()).setPosition(5);
        PivotIOInputs in = new PivotIOInputs();
        SimTestUtil.rodar(() -> io.updateInputs(in), 0.1);
        assertEquals(5, in.posicaoRotacoes[0], 0.01);
        assertEquals(5, in.posicaoRotacoes[1], 0.01);

        io.zerarEncoders();
        SimTestUtil.rodar(() -> io.updateInputs(in), 0.1);
        assertEquals(0, in.posicaoRotacoes[0], 1e-6);
        assertEquals(0, in.posicaoRotacoes[1], 1e-6);
    }
}
