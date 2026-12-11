package frc.robot.simulation;

import static org.junit.jupiter.api.Assertions.*;

import edu.wpi.first.math.system.plant.DCMotor;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.simulation.DIOSim;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.CommandScheduler;
import frc.robot.commands.ElevatorCaracterizacao_CMD;
import frc.robot.subsystems.Elevator.ElevatorIO;
import frc.robot.subsystems.Elevator.ElevatorIOSpark;
import frc.robot.subsystems.Elevator.Elevator_Sub;
import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;

/**
 * Caracterização de kS e kG. Fica no pacote da simulação para usar os ajudantes de teste dela
 * (SimTestUtil é restrito ao pacote).
 */
class ElevatorCaracterizacao_CMDTest {

    @BeforeEach
    void setUp() {
        SimTestUtil.iniciarHal();
        SimTestUtil.desabilitar();
    }

    @AfterEach
    void tearDown() {
        CommandScheduler.getInstance().cancelAll();
        CommandScheduler.getInstance().unregisterAllSubsystems();
    }

    @Test
    void contaDoKsEKg() {
        double[] r = ElevatorCaracterizacao_CMD.calcular(0.5, -0.1);
        assertEquals(0.3, r[0], 1e-9);
        assertEquals(0.2, r[1], 1e-9);
    }

    @Test
    void caracterizacaoRecusaTorreInclinada() {
        double[] ultimaTensao = {0.0};
        ElevatorIO io = new ElevatorIO() {
            @Override public void setTensao(double volts) { ultimaTensao[0] = volts; }
        };
        Elevator_Sub sub = new Elevator_Sub(io, () -> 30.0);
        SimTestUtil.habilitar(true);
        ElevatorCaracterizacao_CMD cmd = new ElevatorCaracterizacao_CMD(sub, () -> 30.0);
        cmd.initialize();
        cmd.execute();
        sub.periodic();
        assertTrue(cmd.isFinished());
        // só o feedforward do peso do controle normal; nada de tensão manual de rampa
        assertEquals(frc.robot.subsystems.Elevator.ElevatorConstants.tensaoPeso(30.0), ultimaTensao[0], 1e-9, "não pode aplicar tensão manual");
        assertEquals("Recusado: torre inclinada", SmartDashboard.getString("Elevator/Caracterizacao/Estado", ""));
        cmd.end(false);
    }

    @Test
    void naSimulacaoAchaOPesoDoModelo() {
        ElevatorIOSpark io = new ElevatorIOSpark(SimTestUtil.novoIdCan(), SimTestUtil.novoIdCan(), 6);
        try {
            ElevatorSimulation fisica = new ElevatorSimulation(io.lider(), new DIOSim(io.fimDeCurso()));
            Elevator_Sub sub = new Elevator_Sub(io, () -> 0.0);
            SimTestUtil.rodar(() -> { sub.periodic(); fisica.update(SimConstants.DT, 12.0, 0.0); }, 0.2);
            SimTestUtil.habilitar(true);

            ElevatorCaracterizacao_CMD cmd = new ElevatorCaracterizacao_CMD(sub, () -> 0.0);
            cmd.initialize();
            int max = (int) Math.round(60.0 / SimConstants.DT);
            for (int i = 0; i < max && !cmd.isFinished(); i++) {
                sub.periodic();
                cmd.execute();
                fisica.update(SimConstants.DT, 12.0, 0.0);
                SimTestUtil.rodar(() -> {}, SimConstants.DT);
            }
            cmd.end(false);
            assertTrue(cmd.isFinished(), "não terminou em 60 s");

            double pesoModelo = DCMotor.getNEO(2).getVoltage(
                SimConstants.ELEV_MASSA_KG * 9.81 * SimConstants.ELEV_RAIO_COROA_M / SimConstants.ELEV_REDUCAO, 0);
            double kG = SmartDashboard.getNumber("Elevator/Caracterizacao/KG", Double.NaN);
            double kS = SmartDashboard.getNumber("Elevator/Caracterizacao/KS", Double.NaN);
            assertEquals(pesoModelo, kG, 0.05, "kG medido " + kG + " modelo " + pesoModelo);
            assertTrue(Math.abs(kS) < 0.05, "kS medido " + kS + " kG " + kG + " modelo " + pesoModelo);
        } finally {
            io.close();
        }
    }

    /** Elevador com IO falsa: posição e velocidade escolhidas pelo teste; guarda a última tensão. */
    private static class IOFalsa implements ElevatorIO {
        double posicao = 0;
        double velocidade = 0;
        double volts = Double.NaN;
        @Override public void updateInputs(ElevatorIOInputs in) {
            in.posicaoRotacoes = posicao;
            in.velocidadeRotacoesPorSeg = velocidade;
        }
        @Override public void setTensao(double v) { volts = v; }
    }

    private static final String ESTADO = "Elevator/Caracterizacao/Estado";

    @Test
    void abortaPorPosicaoPertoDoTopo() {
        IOFalsa io = new IOFalsa();
        Elevator_Sub sub = new Elevator_Sub(io, () -> 0.0);
        SimTestUtil.habilitar(true);
        ElevatorCaracterizacao_CMD cmd = new ElevatorCaracterizacao_CMD(sub, () -> 0.0);
        cmd.initialize();
        io.posicao = -20.5;
        sub.periodic();
        cmd.execute();
        assertTrue(cmd.isFinished());
        assertEquals("Abortado: limite de tensão ou de curso", SmartDashboard.getString(ESTADO, ""));
        cmd.end(false);
        sub.periodic();
        assertEquals(-20.5, sub.getObjetivo(), 1e-9);
        assertTrue(Math.abs(io.volts) < 1.0, "sem tensão manual, volts = " + io.volts);
    }

    @Test
    void abortaPorTensaoMaiorQueOLimite() {
        IOFalsa io = new IOFalsa();   // carro emperrado: nunca anda
        Elevator_Sub sub = new Elevator_Sub(io, () -> 0.0);
        SimTestUtil.habilitar(true);
        ElevatorCaracterizacao_CMD cmd = new ElevatorCaracterizacao_CMD(sub, () -> 0.0);
        cmd.initialize();
        int max = (int) Math.round(30.0 / 0.02);
        for (int i = 0; i < max && !cmd.isFinished(); i++) {
            sub.periodic();
            cmd.execute();
        }
        assertTrue(cmd.isFinished(), "não abortou");
        assertEquals("Abortado: limite de tensão ou de curso", SmartDashboard.getString(ESTADO, ""));
        assertTrue(Math.abs(io.volts) <= 6.1, "volts = " + io.volts);
        cmd.end(false);
        // modo manual solto: o controle volta (tensão deixa de ser a da rampa) e o carro fica onde está
        sub.periodic();
        assertEquals(sub.getPosicao(), sub.getObjetivo(), 1e-9);
        assertTrue(Math.abs(io.volts) < 1.0, "volts = " + io.volts);
    }

    @Test
    void fimDaCaracterizacaoDeixaOCarroOndeEsta() {
        IOFalsa io = new IOFalsa();
        io.posicao = -5;
        Elevator_Sub sub = new Elevator_Sub(io, () -> 0.0);
        SimTestUtil.habilitar(true);
        sub.periodic();
        sub.setObjetivo(-18);   // objetivo antigo, longe
        ElevatorCaracterizacao_CMD cmd = new ElevatorCaracterizacao_CMD(sub, () -> 0.0);
        cmd.initialize();
        for (int i = 0; i < 10; i++) { sub.periodic(); cmd.execute(); }
        io.posicao = -5.3;
        sub.periodic();
        cmd.end(true);   // interrompido
        assertEquals(-5.3, sub.getObjetivo(), 1e-9);
        sub.periodic();
        assertTrue(Math.abs(io.volts) < 1.0, "o controle não pode ir ao objetivo antigo, volts = " + io.volts);
    }

    @Test
    void resultadosVelhosSomemNaProximaRodada() {
        SmartDashboard.putNumber("Elevator/Caracterizacao/KS", 0.42);
        SmartDashboard.putNumber("Elevator/Caracterizacao/KG", 0.31);
        SmartDashboard.putNumber("Elevator/Caracterizacao/SubirV", 0.7);
        SmartDashboard.putNumber("Elevator/Caracterizacao/DescerV", -0.1);
        Elevator_Sub sub = new Elevator_Sub(new IOFalsa(), () -> 45.0);
        SimTestUtil.habilitar(true);
        ElevatorCaracterizacao_CMD cmd = new ElevatorCaracterizacao_CMD(sub, () -> 45.0);
        cmd.initialize();
        assertEquals("Recusado: torre inclinada", SmartDashboard.getString(ESTADO, ""));
        for (String k : new String[] {"KS", "KG", "SubirV", "DescerV"}) {
            assertTrue(Double.isNaN(SmartDashboard.getNumber("Elevator/Caracterizacao/" + k, 0.0)), k);
        }
        cmd.end(false);
    }

    @Test
    void recusaTorreInclinadaParaOsDoisLados() {
        Elevator_Sub sub = new Elevator_Sub(new IOFalsa(), () -> -30.0);
        SimTestUtil.habilitar(true);
        ElevatorCaracterizacao_CMD cmd = new ElevatorCaracterizacao_CMD(sub, () -> -30.0);
        cmd.initialize();
        assertTrue(cmd.isFinished());
        assertEquals("Recusado: torre inclinada", SmartDashboard.getString(ESTADO, ""));
        cmd.end(false);
    }
}
