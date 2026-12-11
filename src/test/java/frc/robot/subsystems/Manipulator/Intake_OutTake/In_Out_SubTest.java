package frc.robot.subsystems.Manipulator.Intake_OutTake;

import static frc.robot.subsystems.Manipulator.Intake_OutTake.In_Out_Constants.*;
import static org.junit.jupiter.api.Assertions.*;

import edu.wpi.first.hal.HAL;
import edu.wpi.first.wpilibj.simulation.DriverStationSim;
import edu.wpi.first.wpilibj2.command.CommandScheduler;
import frc.robot.commands.Intake_CMD;
import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;

/**
 * Testa a lógica do intake sem hardware: uma IO de mentira com corrente escolhida pelo teste.
 * Cada chamada de periodic() é um ciclo de 0,02 s.
 */
class In_Out_SubTest {

    /** Finge ser o SparkMax 19: o teste escolhe a corrente e vê a tensão pedida. */
    static class IOFalsa implements IntakeIO {
        double corrente = 0;
        double volts = Double.NaN;

        @Override public void updateInputs(IntakeIOInputs in) {
            in.correnteAmps = corrente;
            in.tensaoAplicadaVolts = Double.isNaN(volts) ? 0 : volts;
        }
        @Override public void setTensao(double v) { volts = v; }
    }

    private IOFalsa io;
    private In_Out_Sub sub;

    private static void habilitar(boolean sim) {
        DriverStationSim.setEnabled(sim);
        DriverStationSim.notifyNewData();
    }

    /** Roda n ciclos com a corrente dada; devolve true se pegouPeca() ficou true em algum deles. */
    private boolean ciclos(int n, double amps) {
        boolean pegou = false;
        io.corrente = amps;
        for (int i = 0; i < n; i++) {
            sub.periodic();
            pegou |= sub.pegouPeca();
        }
        return pegou;
    }

    @BeforeEach
    void setUp() {
        HAL.initialize(500, 0);
        CommandScheduler.getInstance().cancelAll();
        CommandScheduler.getInstance().unregisterAllSubsystems();
        habilitar(true);
        io = new IOFalsa();
        sub = new In_Out_Sub(io);
    }

    @AfterEach
    void tearDown() {
        CommandScheduler.getInstance().cancelAll();
        CommandScheduler.getInstance().unregisterAllSubsystems();
        habilitar(false);
    }

    @Test
    void picoNaPartidaNaoConta() {
        sub.puxar(Tensao_Intake);
        assertFalse(ciclos(5, 40), "pico de partida (0,1 s a 40 A) contou como peça");
        assertFalse(ciclos(100, 13));
        assertFalse(sub.temPeca());
    }

    @Test
    void correnteAltaSeguidaConta() {
        sub.puxar(Tensao_Intake);
        assertFalse(ciclos(15, 13));   // até 0,3 s
        assertFalse(ciclos(4, 30), "pegou antes de 0,1 s seguidos");   // 0,08 s
        assertFalse(sub.temPeca());
        assertTrue(ciclos(1, 30), "não pegou com 0,1 s seguidos");      // 0,1 s
        assertTrue(sub.temPeca());
        assertTrue(sub.pegouPeca());   // continua true nos ciclos seguintes
    }

    @Test
    void correnteAltaInterrompidaNaoConta() {
        sub.puxar(Tensao_Intake);
        assertFalse(ciclos(15, 13));
        assertFalse(ciclos(3, 30));   // 0,06 s
        assertFalse(ciclos(1, 13));
        assertFalse(ciclos(3, 30));   // 0,06 s
        assertFalse(ciclos(50, 13));
        assertFalse(sub.temPeca());
    }

    @Test
    void depoisDePegarSegura() {
        CommandScheduler cs = CommandScheduler.getInstance();
        sub.setDefaultCommand(sub.comandoSegurar());
        var coleta = new Intake_CMD(sub, Tensao_Intake);
        cs.schedule(coleta);

        io.corrente = 13;
        for (int i = 0; i < 15; i++) cs.run();
        assertEquals(Tensao_Intake, io.volts, 1e-9, "puxando, o rolo recebe a tensão de coleta");

        io.corrente = 30;
        for (int i = 0; i < 10; i++) cs.run();
        assertFalse(cs.isScheduled(coleta), "Intake_CMD não terminou com a peça");
        assertTrue(sub.temPeca());
        assertEquals(Tensao_Hold, io.volts, 1e-9);

        // Alguém para o rolo: o comando padrão volta a segurar a peça.
        sub.parar();
        for (int i = 0; i < 3; i++) cs.run();
        assertEquals(Tensao_Hold, io.volts, 1e-9);
    }

    @Test
    void semPecaComandoPadraoDeixaParado() {
        CommandScheduler cs = CommandScheduler.getInstance();
        sub.setDefaultCommand(sub.comandoSegurar());
        for (int i = 0; i < 3; i++) cs.run();
        assertEquals(0, io.volts, 1e-9);
    }

    @Test
    void soltarLimpaAPeca() {
        sub.puxar(Tensao_Intake);
        ciclos(15, 13);
        assertTrue(ciclos(5, 30));
        assertTrue(sub.temPeca());

        sub.soltar(-7.2);
        ciclos(1, 13);
        assertFalse(sub.temPeca());
        assertFalse(sub.pegouPeca());
        assertEquals(-7.2, io.volts, 1e-9);
    }

    @Test
    void limparPecaTiraAPeca() {
        sub.puxar(Tensao_Intake);
        ciclos(15, 13);
        assertTrue(ciclos(5, 30));
        sub.limparPeca();
        ciclos(1, 0);
        assertFalse(sub.temPeca());
        assertEquals(0, io.volts, 1e-9);
    }

    @Test
    void desabilitadoSemTensao() {
        sub.puxar(Tensao_Intake);
        ciclos(15, 13);
        assertTrue(ciclos(5, 30));

        habilitar(false);
        ciclos(3, 0);
        assertEquals(0, io.volts, 1e-9, "desabilitado, o motor não pode receber tensão");
        assertTrue(sub.temPeca(), "a peça continua lá depois de desabilitar");

        // Habilitou de novo: o comando padrão volta a segurar.
        habilitar(true);
        CommandScheduler cs = CommandScheduler.getInstance();
        sub.setDefaultCommand(sub.comandoSegurar());
        for (int i = 0; i < 3; i++) cs.run();
        assertEquals(Tensao_Hold, io.volts, 1e-9);
    }

    @Test
    void constantesEmVolts() {
        assertEquals(6.0, Tensao_Intake, 1e-9);
        assertEquals(-7.2, Tensao_Outtake, 1e-9);
        assertEquals(-2.4, Tensao_OuttakeT, 1e-9);
        assertEquals(2.4, Tensao_Hold, 1e-9);
        assertEquals(26, LIMITE_PECA_AMPS, 1e-9);
        assertEquals(0.1, TEMPO_PECA_S, 1e-9);
        assertEquals(0.25, TEMPO_IGNORAR_PARTIDA_S, 1e-9);
    }
}
