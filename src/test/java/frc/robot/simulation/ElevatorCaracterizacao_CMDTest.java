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
}
