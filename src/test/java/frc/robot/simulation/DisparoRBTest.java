package frc.robot.simulation;

import static org.junit.jupiter.api.Assertions.*;

import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.CommandScheduler;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.button.Trigger;
import frc.robot.commands.sequential_OutTake;
import frc.robot.subsystems.Manipulator.Intake_OutTake.In_Out_Constants;
import frc.robot.subsystems.Manipulator.Intake_OutTake.In_Out_Sub;
import frc.robot.subsystems.Manipulator.Intake_OutTake.IntakeIOSpark;
import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;

/**
 * RB fora da sequência de pontuação (EQUIPE 18/12): depois do B voltar com o cubo, o RB tem de
 * disparar sem precisar escolher uma posição antes. Dentro da sequência o RB continua sendo da
 * sequência (1º aperto solta, 2º fecha), sem ser atrapalhado pelo disparo avulso.
 */
class DisparoRBTest {
    private IntakeIOSpark intakeIO;
    private In_Out_Sub intake;
    private boolean rbApertado = false;

    @BeforeEach
    void setUp() {
        SimTestUtil.iniciarHal();
        CommandScheduler.getInstance().cancelAll();
        CommandScheduler.getInstance().unregisterAllSubsystems();
        CommandScheduler.getInstance().getDefaultButtonLoop().clear();

        intakeIO = new IntakeIOSpark(SimTestUtil.novoIdCan());
        intake = new In_Out_Sub(intakeIO);
        intake.setDefaultCommand(intake.comandoSegurar());
        sequential_OutTake.ligarDisparoAvulso(new Trigger(() -> rbApertado), intake, In_Out_Constants.Tensao_Disparo_RB);
        SimTestUtil.habilitar(true);
        SimTestUtil.rodar(this::passo, 0.1);
    }

    @AfterEach
    void tearDown() {
        CommandScheduler.getInstance().cancelAll();
        CommandScheduler.getInstance().unregisterAllSubsystems();
        CommandScheduler.getInstance().getDefaultButtonLoop().clear();
        CommandScheduler.getInstance().clearComposedCommands();
        intakeIO.close();
    }

    private void passo() {
        CommandScheduler.getInstance().run();
    }

    @Test
    void forcaDoDisparoE30PorCento() {
        assertEquals(-0.3 * 12.0, In_Out_Constants.Tensao_Disparo_RB, 1e-9);
    }

    @Test
    void rbSemSequenciaDisparaEnquantoApertado() {
        intake.preCarregar();   // voltou do B com o cubo
        rbApertado = true;
        SimTestUtil.rodar(this::passo, 0.1);
        assertEquals("Soltando", intake.getEstado());
        SimTestUtil.rodar(this::passo, 0.5);   // segurando: continua soltando
        assertEquals("Soltando", intake.getEstado());

        rbApertado = false;
        SimTestUtil.rodar(this::passo, 0.1);
        assertEquals("Parado", intake.getEstado());
        assertFalse(intake.temPeca());
    }

    @Test
    void toqueRapidoSoltaNoMinimo02s() {
        rbApertado = true;
        SimTestUtil.rodar(this::passo, 0.04);
        rbApertado = false;
        SimTestUtil.rodar(this::passo, 0.08);
        assertEquals("Soltando", intake.getEstado());
        SimTestUtil.rodar(this::passo, 0.2);
        assertEquals("Parado", intake.getEstado());
    }

    @Test
    void dentroDaSequenciaORBNaoDisparaAvulsoNemCancelaASequencia() {
        // Faz o papel da sequência de pontuação: segura o intake esperando o RB.
        Command sequencia = Commands.idle(intake).withName("SequenciaDePontuacao");
        CommandScheduler.getInstance().schedule(sequencia);
        SimTestUtil.rodar(this::passo, 0.1);

        rbApertado = true;
        SimTestUtil.rodar(this::passo, 0.2);
        assertTrue(sequencia.isScheduled(), "o RB avulso cancelou a sequência");
        assertNotEquals("Soltando", intake.getEstado());
    }
}
