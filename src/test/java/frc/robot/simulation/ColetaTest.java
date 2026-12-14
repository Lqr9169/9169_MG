package frc.robot.simulation;

import static org.junit.jupiter.api.Assertions.*;

import edu.wpi.first.wpilibj.simulation.DIOSim;
import edu.wpi.first.wpilibj.simulation.DutyCycleEncoderSim;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.CommandScheduler;
import edu.wpi.first.wpilibj2.command.button.Trigger;
import frc.robot.Constants;
import frc.robot.commands.sequential_Intake;
import frc.robot.subsystems.Elevator.ElevatorIOSpark;
import frc.robot.subsystems.Elevator.Elevator_Sub;
import frc.robot.subsystems.Incliner.InclinerConstants;
import frc.robot.subsystems.Incliner.InclinerIOSpark;
import frc.robot.subsystems.Incliner.Incliner_Sub;
import frc.robot.subsystems.Manipulator.Intake_OutTake.In_Out_Constants;
import frc.robot.subsystems.Manipulator.Intake_OutTake.In_Out_Sub;
import frc.robot.subsystems.Manipulator.Intake_OutTake.IntakeIOSpark;
import frc.robot.subsystems.Manipulator.Pivot.PivotIOSpark;
import frc.robot.subsystems.Manipulator.Pivot.Pivot_Sub;
import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;

/**
 * Botão B e autônomo "coleta" com o robô inteiro na simulação: os quatro subsistemas com os
 * SparkMax simulados, a física (RobotSim) e o CommandScheduler rodando a cada 20 ms.
 *
 * O B é um Trigger de mentira ligado a {@link #bApertado}, com o mesmo whileTrue do RobotContainer:
 * soltar o B passa pelo mesmo caminho do robô (o scheduler cancela o comando ao ler o botão).
 */
class ColetaTest {
    private ElevatorIOSpark elevadorIO;
    private InclinerIOSpark inclinadorIO;
    private PivotIOSpark pivoIO;
    private IntakeIOSpark intakeIO;
    private RobotSim sim;

    private Elevator_Sub elevador;
    private Incliner_Sub inclinador;
    private Pivot_Sub pivo;
    private In_Out_Sub intake;

    /** Botão B do teste. */
    private boolean bApertado = false;
    /** Sem peça na frente do rolo: a simulação nunca deixa a peça entrar. */
    private boolean semPeca = false;
    /** Quantas vezes a volta ao transporte começou. */
    private int voltasIniciadas = 0;

    @BeforeEach
    void setUp() {
        SimTestUtil.iniciarHal();
        SimTestUtil.desabilitar();
        CommandScheduler.getInstance().cancelAll();
        CommandScheduler.getInstance().unregisterAllSubsystems();
        CommandScheduler.getInstance().getDefaultButtonLoop().clear();

        elevadorIO = new ElevatorIOSpark(SimTestUtil.novoIdCan(), SimTestUtil.novoIdCan(), 6);
        inclinadorIO = new InclinerIOSpark(SimTestUtil.novoIdCan(), SimTestUtil.novoIdCan(), 5);
        pivoIO = new PivotIOSpark(SimTestUtil.novoIdCan(), SimTestUtil.novoIdCan());
        intakeIO = new IntakeIOSpark(SimTestUtil.novoIdCan());
        sim = new RobotSim(
            elevadorIO.lider(), new DIOSim(elevadorIO.fimDeCurso()),
            inclinadorIO.lider(), new DutyCycleEncoderSim(inclinadorIO.encoder()),
            pivoIO.motorA(), pivoIO.motorB(), intakeIO.motor());

        // Como no RobotContainer (os subsistemas se registram sozinhos no scheduler).
        pivo = new Pivot_Sub(pivoIO, this::inclinacaoFisicaGraus);
        intake = new In_Out_Sub(intakeIO);
        intake.setDefaultCommand(intake.comandoSegurar());
        elevador = new Elevator_Sub(elevadorIO, this::inclinacaoFisicaGraus);
        inclinador = new Incliner_Sub(inclinadorIO, () -> sim.elevador().getAlturaMetros());

        CommandScheduler.getInstance().onCommandInitialize(c -> {
            if (c.getName().equals(sequential_Intake.NOME_VOLTA)) voltasIniciadas++;
        });

        SimTestUtil.rodar(this::passo, 0.2);   // desabilitado: o inclinador acerta o encoder interno
        SimTestUtil.habilitar(true);
    }

    @AfterEach
    void tearDown() {
        CommandScheduler.getInstance().cancelAll();
        CommandScheduler.getInstance().unregisterAllSubsystems();
        CommandScheduler.getInstance().getDefaultButtonLoop().clear();
        CommandScheduler.getInstance().clearComposedCommands();
        elevadorIO.close();
        inclinadorIO.close();
        pivoIO.close();
        intakeIO.close();
    }

    private double inclinacaoFisicaGraus() {
        return InclinerConstants.anguloFisico(inclinador.getAnguloGraus());
    }

    private void passo() {
        CommandScheduler.getInstance().run();
        if (semPeca) sim.intake().setTemPeca(false);   // zera também o tempo coletando da simulação
        sim.update(SimConstants.DT);
    }

    /** B do teleop, ligado como no RobotContainer (rotação 180 para a volta ter o que desfazer). */
    private void ligarBotaoB() {
        new Trigger(() -> bApertado).whileTrue(sequential_Intake.coletaTeleop(
            pivo, Constants.Inc_Intake, Constants.Rot180,
            intake, In_Out_Constants.Tensao_Intake,
            inclinador, Constants.Ang_Intake,
            elevador, Constants.Elev_Default));
    }

    private void assertTransporte() {
        assertEquals(Constants.Inc_Default, pivo.getObjetivoInclinacao(), 1e-9, "objetivo da inclinação");
        assertEquals(Constants.Rot0, pivo.getObjetivoRotacao(), 1e-9, "objetivo da rotação");
        assertEquals(Constants.Ang_Default, inclinador.getObjetivoGraus(), 1e-9, "objetivo do inclinador");
    }

    private boolean garraOuInclinadorOcupados() {
        return CommandScheduler.getInstance().requiring(pivo) != null
            || CommandScheduler.getInstance().requiring(inclinador) != null;
    }

    @Test
    void toqueNoBComElevadorNoAltoEsperaOElevadorDescer() {
        // Robô em 14/12: da Matriz 3 (elevador no alto), um toque rápido no B fazia a torre ir
        // para 45 junto com o elevador descendo, e ela balançava.
        elevador.setAlturaCm(Constants.Elev_Mat3);
        SimTestUtil.rodar(this::passo, 2.5);
        assertTrue(elevador.getPosicao() < -15, "elevador devia estar no alto: " + elevador.getPosicao());
        double objetivoAntes = inclinador.getObjetivoGraus();

        ligarBotaoB();
        bApertado = true;
        SimTestUtil.rodar(this::passo, 0.08);   // toque
        bApertado = false;
        for (int i = 0; i < 200 && elevador.getAlturaCm() >= sequential_Intake.ELEVADOR_BAIXO_CM; i++) {
            assertEquals(objetivoAntes, inclinador.getObjetivoGraus(), 1e-9,
                "a torre mexeu com o elevador em " + elevador.getPosicao());
            SimTestUtil.rodar(this::passo, SimConstants.DT);
        }
        assertTrue(elevador.getAlturaCm() < sequential_Intake.ELEVADOR_BAIXO_CM, "o elevador não desceu");
        SimTestUtil.rodar(this::passo, 3.0);
        assertTransporte();
        assertEquals(1, voltasIniciadas);
    }

    @Test
    void soltarBSemPecaParaORolo() {
        semPeca = true;
        ligarBotaoB();
        bApertado = true;
        SimTestUtil.rodar(this::passo, 1.0);
        assertEquals(Constants.Rot180, pivo.getObjetivoRotacao(), 1e-9, "em 1 s a garra já devia estar girando");

        bApertado = false;   // soltou o B antes da peça
        SimTestUtil.rodar(this::passo, 0.1);
        assertEquals("Parado", intake.getEstado());
        assertEquals(0, intakeIO.motor().getAppliedOutput(), 1e-9, "rolo devia estar sem tensão");
        assertFalse(intake.temPeca());
        // A volta é dona da garra e do inclinador (o scheduler sabe disso, para outro comando poder interrompê-la).
        Command dono = CommandScheduler.getInstance().requiring(pivo);
        assertNotNull(dono, "a volta tem que estar com a garra");
        assertEquals(sequential_Intake.NOME_VOLTA, dono.getName());
        assertEquals(dono, CommandScheduler.getInstance().requiring(inclinador));

        SimTestUtil.rodar(this::passo, 1.9);   // até 2 s depois de soltar
        assertTransporte();
        assertEquals("Parado", intake.getEstado());

        SimTestUtil.rodar(this::passo, 2.0);
        assertFalse(garraOuInclinadorOcupados(), "a volta devia ter terminado");
        assertEquals(1, voltasIniciadas, "a volta começa uma vez só");
    }

    @Test
    void comPecaTerminaESegura() {
        ligarBotaoB();
        bApertado = true;   // continua apertado: o comando termina sozinho com a peça
        boolean terminouSozinho = false;
        for (int i = 0; i < 250 && !terminouSozinho; i++) {
            SimTestUtil.rodar(this::passo, SimConstants.DT);
            terminouSozinho = intake.temPeca();
        }
        assertTrue(terminouSozinho, "a peça não entrou em 5 s");
        assertTrue(intake.temPeca());

        SimTestUtil.rodar(this::passo, 0.5);
        bApertado = false;   // soltar agora não interrompe a volta
        SimTestUtil.rodar(this::passo, 0.1);
        assertNotNull(CommandScheduler.getInstance().requiring(pivo), "a volta tem que continuar sem o B");

        SimTestUtil.rodar(this::passo, 4.0);
        assertFalse(garraOuInclinadorOcupados(), "a volta devia ter terminado");
        assertTransporte();
        assertTrue(intake.temPeca());
        assertEquals("ComPeca", intake.getEstado());
        assertEquals(1, voltasIniciadas, "a volta começa uma vez só");
    }

    @Test
    void outroComandoNaGarraNaoEAtropeladoPelaVolta() {
        semPeca = true;
        ligarBotaoB();
        bApertado = true;
        SimTestUtil.rodar(this::passo, 1.0);

        // Outra sequência pega a garra no meio da coleta (o B continua apertado).
        Command outro = new frc.robot.commands.Rotation_CMD(pivo, 90);
        CommandScheduler.getInstance().schedule(outro);
        SimTestUtil.rodar(this::passo, 0.2);
        assertEquals(90, pivo.getObjetivoRotacao(), 1e-9, "a volta não pode desfazer o comando novo");
        assertEquals(0, voltasIniciadas, "com a garra em outro comando, não volta");
        assertEquals("Parado", intake.getEstado());
    }

    @Test
    void autonomoDesisteEm3s() {
        semPeca = true;
        Command coleta = sequential_Intake.coletaAutonomo(
            pivo, Constants.Inc_Intake, Constants.Rot180,
            intake, In_Out_Constants.Tensao_Intake,
            inclinador, Constants.Ang_Intake,
            elevador, Constants.Elev_Default);
        CommandScheduler.getInstance().schedule(coleta);

        // Em 3,5 s já desistiu da peça: o rolo parou e a volta começou.
        SimTestUtil.rodar(this::passo, 3.5);
        assertFalse(intake.temPeca());
        assertEquals("Parado", intake.getEstado());
        assertEquals(0, intakeIO.motor().getAppliedOutput(), 1e-9, "rolo devia estar sem tensão");
        assertEquals(Constants.Ang_Default, inclinador.getObjetivoGraus(), 1e-9, "a volta devia ter começado");
        assertEquals(Constants.Inc_Default, pivo.getObjetivoInclinacao(), 1e-9, "a volta devia ter começado");

        // A volta (inclinador de 80 a 45, depois a rotação) termina o comando do autônomo.
        double tempo = 3.5;
        while (CommandScheduler.getInstance().isScheduled(coleta) && tempo < 10) {
            SimTestUtil.rodar(this::passo, SimConstants.DT);
            tempo += SimConstants.DT;
        }
        assertFalse(CommandScheduler.getInstance().isScheduled(coleta), "o autônomo não terminou em 10 s");
        System.out.println("autônomo sem peça terminou em " + tempo + " s");
        assertTrue(tempo <= 5.0 + 1e-9, "o autônomo levou " + tempo + " s");
        assertTransporte();
        assertEquals("Parado", intake.getEstado());
    }
}
