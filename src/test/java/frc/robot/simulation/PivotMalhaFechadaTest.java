package frc.robot.simulation;

import static org.junit.jupiter.api.Assertions.*;

import edu.wpi.first.wpilibj2.command.CommandScheduler;
import frc.robot.commands.Rotation_CMD;
import frc.robot.subsystems.Manipulator.Pivot.PivotIOSpark;
import frc.robot.subsystems.Manipulator.Pivot.Pivot_Sub;
import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;

/** O pivô inteiro na simulação: subsistema + SparkMax configurados + física dos dois lados, com carga da peça. */
class PivotMalhaFechadaTest {
    private PivotIOSpark io;
    private PivotSimulation fisica;
    private Pivot_Sub sub;

    @BeforeEach
    void setUp() {
        SimTestUtil.iniciarHal();
        SimTestUtil.desabilitar();
        io = new PivotIOSpark(SimTestUtil.novoIdCan(), SimTestUtil.novoIdCan());
        fisica = new PivotSimulation(io.motorA(), io.motorB());
        sub = new Pivot_Sub(io, () -> 0.0);
    }

    @AfterEach
    void tearDown() {
        CommandScheduler.getInstance().cancelAll();
        CommandScheduler.getInstance().unregisterAllSubsystems();
        io.close();
    }

    private void passo() {
        sub.periodic();
        fisica.update(SimConstants.DT, 12.0);
    }

    @Test
    void rotacaoVaiEVolta() {
        SimTestUtil.rodar(this::passo, 0.2);
        SimTestUtil.habilitar(true);
        Rotation_CMD ida = new Rotation_CMD(sub, 180);
        CommandScheduler.getInstance().schedule(ida);
        SimTestUtil.rodar(() -> { CommandScheduler.getInstance().run(); fisica.update(SimConstants.DT, 12.0); }, 3.0);
        assertFalse(CommandScheduler.getInstance().isScheduled(ida), "ida não terminou, rotação " + sub.getRotacao());

        Rotation_CMD volta = new Rotation_CMD(sub, 0);
        CommandScheduler.getInstance().schedule(volta);
        SimTestUtil.rodar(() -> { CommandScheduler.getInstance().run(); fisica.update(SimConstants.DT, 12.0); }, 3.0);
        assertFalse(CommandScheduler.getInstance().isScheduled(volta), "volta não terminou, rotação " + sub.getRotacao());
    }

    @Test
    void seguraQuinzeSemOscilar() {
        SimTestUtil.rodar(this::passo, 0.2);
        SimTestUtil.habilitar(true);
        sub.setInclinacao(15);
        SimTestUtil.rodar(this::passo, 2.0);
        // no último 1 s: parada em 15, sem oscilação sustentada
        double min = Double.MAX_VALUE, max = -Double.MAX_VALUE;
        for (int i = 0; i < (int) Math.round(1.0 / SimConstants.DT); i++) {
            SimTestUtil.rodar(this::passo, SimConstants.DT);
            double inc = fisica.getInclinacaoGraus();
            min = Math.min(min, inc);
            max = Math.max(max, inc);
        }
        assertTrue(max - min <= 1.0, "oscila entre " + min + " e " + max);
        assertEquals(15, fisica.getInclinacaoGraus(), 1.0);
    }

    @Test
    void seguraQuinzeComAPecaEmpurrando() {
        SimTestUtil.rodar(this::passo, 0.2);
        SimTestUtil.habilitar(true);
        sub.setInclinacao(15);
        SimTestUtil.rodar(this::passo, 1.5);
        fisica.setCargaInclinacaoVolts(3);
        SimTestUtil.rodar(this::passo, 2.0);
        assertEquals(15, fisica.getInclinacaoGraus(), 3.0);
    }

    @Test
    void seguraQuinzeComPecaMaisPesada() {
        // Carga maior que a do teste acima. Com a peça parada, a integral não pode ficar fora
        // da IZONE: só com P, o erro é 3,25 V / KP_INC ≈ 11° (com IZONE de 10° este teste
        // falha: para em ~25,8°). O tranco logo que a carga entra passa disso (~65° na sim com a
        // redução de ~13,8:1, porque o limite de 30 A segura a tensão aplicada em ~3 V), mas a
        // garra volta e a integral entra. 3,25 V é quase o máximo da sim: com 30 A, a partir de
        // ~3,5 V a corrente não basta para segurar (cada 1 V de carga parada pede ~9 A no NEO).
        // Os volts são no motor: com a redução nova, 3,25 V são ~3,6× mais torque na garra.
        SimTestUtil.rodar(this::passo, 0.2);
        SimTestUtil.habilitar(true);
        sub.setInclinacao(15);
        SimTestUtil.rodar(this::passo, 1.5);
        fisica.setCargaInclinacaoVolts(3.25);
        SimTestUtil.rodar(this::passo, 2.0);
        assertEquals(15, fisica.getInclinacaoGraus(), 3.0);
    }
}
