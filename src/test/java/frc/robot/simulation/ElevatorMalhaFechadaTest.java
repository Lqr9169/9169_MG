package frc.robot.simulation;

import static org.junit.jupiter.api.Assertions.*;

import edu.wpi.first.wpilibj.simulation.DIOSim;
import edu.wpi.first.wpilibj2.command.CommandScheduler;
import frc.robot.commands.Elevator_CMD;
import frc.robot.subsystems.Elevator.ElevatorIOSpark;
import frc.robot.subsystems.Elevator.Elevator_Sub;
import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;

/** O elevador inteiro na simulação: subsistema + SparkMax configurado + física com o peso pela inclinação. */
class ElevatorMalhaFechadaTest {
    private ElevatorIOSpark io;
    private ElevatorSimulation fisica;
    private Elevator_Sub sub;
    private double inclinacao = 0;

    @BeforeEach
    void setUp() {
        SimTestUtil.iniciarHal();
        SimTestUtil.desabilitar();
        io = new ElevatorIOSpark(SimTestUtil.novoIdCan(), SimTestUtil.novoIdCan(), 6);
        fisica = new ElevatorSimulation(io.lider(), new DIOSim(io.fimDeCurso()));
        sub = new Elevator_Sub(io, () -> inclinacao);
    }

    @AfterEach
    void tearDown() {
        CommandScheduler.getInstance().cancelAll();
        CommandScheduler.getInstance().unregisterAllSubsystems();
        io.close();
    }

    private void passo() {
        sub.periodic();
        fisica.update(SimConstants.DT, 12.0, inclinacao);
    }

    @Test
    void casoDoBotaoB() {
        fisica.setAlturaMetros(0.24 * SimConstants.ELEV_METROS_POR_ROTACAO);
        SimTestUtil.rodar(this::passo, 0.2);
        SimTestUtil.habilitar(true);
        sub.setObjetivo(-1);
        SimTestUtil.rodar(this::passo, 2.0);
        assertTrue(sub.noObjetivo());
        assertTrue(Math.abs(sub.getPosicao() + 1) < 0.5, "posição " + sub.getPosicao());
    }

    @Test
    void casoDaMatriz3EmPeEDeitada() {
        SimTestUtil.rodar(this::passo, 0.2);
        SimTestUtil.habilitar(true);
        sub.setObjetivo(-20.025);
        SimTestUtil.rodar(this::passo, 3.0);
        assertTrue(sub.noObjetivo(), "em pé: posição " + sub.getPosicao());

        sub.setObjetivo(0);
        SimTestUtil.rodar(this::passo, 4.0);
        inclinacao = 90;
        sub.setObjetivo(-20.025);
        SimTestUtil.rodar(this::passo, 3.0);
        assertTrue(sub.noObjetivo(), "deitada: posição " + sub.getPosicao());
    }

    @Test
    void deitadaNaoSobeSozinho() {
        fisica.setAlturaMetros(10 * SimConstants.ELEV_METROS_POR_ROTACAO);
        inclinacao = 90;
        SimTestUtil.rodar(this::passo, 0.2);
        SimTestUtil.habilitar(true);
        double antes = sub.getPosicao();
        SimTestUtil.rodar(this::passo, 2.0);
        assertTrue(Math.abs(sub.getPosicao() - antes) < 0.3, "variou " + (sub.getPosicao() - antes));
    }

    @Test
    void elevatorCmdTermina() {
        SimTestUtil.rodar(this::passo, 0.2);
        SimTestUtil.habilitar(true);
        Elevator_CMD cmd = new Elevator_CMD(sub, 25.4);   // cm (≈ −20 rot)
        CommandScheduler.getInstance().schedule(cmd);
        SimTestUtil.rodar(() -> { CommandScheduler.getInstance().run(); fisica.update(SimConstants.DT, 12.0, inclinacao); }, 3.0);
        assertFalse(CommandScheduler.getInstance().isScheduled(cmd), "comando ainda rodando, posição " + sub.getPosicao());
    }
}
