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
            String estado = SmartDashboard.getString(ESTADO, "");
            assertEquals("Concluído", estado);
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
        boolean fimDeCurso = false;
        @Override public void updateInputs(ElevatorIOInputs in) {
            in.posicaoRotacoes = posicao;
            in.velocidadeRotacoesPorSeg = velocidade;
            in.fimDeCursoApertado = fimDeCurso;
        }
        @Override public void zerarEncoder() { posicao = 0; }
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

    /** Roda a caracterização com a IO falsa parada em −5 até o fim do posicionamento. */
    private static void posicionar(Elevator_Sub sub, ElevatorCaracterizacao_CMD cmd) {
        for (int i = 0; i < 100 && !"Subindo".equals(SmartDashboard.getString(ESTADO, "")); i++) {
            sub.periodic();
            cmd.execute();
        }
        assertEquals("Subindo", SmartDashboard.getString(ESTADO, ""), "não terminou o posicionamento");
    }

    @Test
    void comecaLevandoOCarroParaLongeDoFundo() {
        // visto no robô em 11/12: começando apoiado no fim de curso, a fase de descer nunca acontecia
        IOFalsa io = new IOFalsa();   // carro no fundo
        io.fimDeCurso = true;
        Elevator_Sub sub = new Elevator_Sub(io, () -> 0.0);
        SimTestUtil.habilitar(true);
        ElevatorCaracterizacao_CMD cmd = new ElevatorCaracterizacao_CMD(sub, () -> 0.0);
        cmd.initialize();
        sub.periodic();
        cmd.execute();
        assertEquals("Posicionando", SmartDashboard.getString(ESTADO, ""));
        assertEquals(ElevatorCaracterizacao_CMD.POSICAO_INICIO, sub.getObjetivo(), 1e-9);
        sub.periodic();
        assertTrue(io.volts < 0, "o controle normal sobe o carro, volts = " + io.volts);
        cmd.end(true);
    }

    @Test
    void naoChegarNaPosicaoInicialAborta() {
        IOFalsa io = new IOFalsa();   // carro emperrado no fundo: nunca chega em −5
        Elevator_Sub sub = new Elevator_Sub(io, () -> 0.0);
        SimTestUtil.habilitar(true);
        ElevatorCaracterizacao_CMD cmd = new ElevatorCaracterizacao_CMD(sub, () -> 0.0);
        cmd.initialize();
        for (int i = 0; i < 1000 && !cmd.isFinished(); i++) { sub.periodic(); cmd.execute(); }
        assertTrue(cmd.isFinished());
        assertEquals("Abortado: não chegou na posição inicial", SmartDashboard.getString(ESTADO, ""));
        cmd.end(false);
    }

    @Test
    void umPassoDoEncoderNaoContaComoComecarAAndar() {
        // visto no robô em 11/12: o encoder do NEO anda em passos de ~0,024 rot; um passo em 20 ms
        // aparece como ~1,2 rot/s e enganava a detecção por velocidade
        IOFalsa io = new IOFalsa();
        io.posicao = ElevatorCaracterizacao_CMD.POSICAO_INICIO;
        Elevator_Sub sub = new Elevator_Sub(io, () -> 0.0);
        SimTestUtil.habilitar(true);
        ElevatorCaracterizacao_CMD cmd = new ElevatorCaracterizacao_CMD(sub, () -> 0.0);
        cmd.initialize();
        posicionar(sub, cmd);
        for (int i = 0; i < 20; i++) { sub.periodic(); cmd.execute(); }
        io.posicao -= 0.024;   // um passo para cima, com pico de velocidade
        io.velocidade = -1.2;
        sub.periodic(); cmd.execute();
        io.velocidade = 0;
        for (int i = 0; i < 5; i++) { sub.periodic(); cmd.execute(); }
        assertEquals("Subindo", SmartDashboard.getString(ESTADO, ""), "um passo do encoder não é movimento");
        // agora anda de verdade: 0,3 rot para cima
        double tensaoAntes = -io.volts;
        io.posicao -= 0.3;
        sub.periodic(); cmd.execute();
        assertEquals("Descendo", SmartDashboard.getString(ESTADO, ""));
        assertEquals(tensaoAntes, SmartDashboard.getNumber("Elevator/Caracterizacao/SubirV", Double.NaN), 0.02);
        cmd.end(true);
    }

    @Test
    void folgaNaoViraMedida() {
        // visto no robô em 11/12: o carro "andou" ~0,05 rot com 0,33 V e parou — folga da corrente
        IOFalsa io = new IOFalsa();
        io.posicao = ElevatorCaracterizacao_CMD.POSICAO_INICIO;
        Elevator_Sub sub = new Elevator_Sub(io, () -> 0.0);
        SimTestUtil.habilitar(true);
        ElevatorCaracterizacao_CMD cmd = new ElevatorCaracterizacao_CMD(sub, () -> 0.0);
        cmd.initialize();
        posicionar(sub, cmd);
        for (int i = 0; i < 20; i++) { sub.periodic(); cmd.execute(); }
        io.posicao -= 0.07;                       // folga: anda um pouco e para
        for (int i = 0; i < 50; i++) { sub.periodic(); cmd.execute(); }   // 1 s parado
        for (int i = 0; i < 20; i++) { sub.periodic(); cmd.execute(); }
        double tensaoDoMovimento = -io.volts;     // agora sim começa a andar
        for (int i = 0; i < 4; i++) { io.posicao -= 0.1; sub.periodic(); cmd.execute(); }
        assertEquals("Descendo", SmartDashboard.getString(ESTADO, ""));
        double subirV = SmartDashboard.getNumber("Elevator/Caracterizacao/SubirV", Double.NaN);
        assertEquals(tensaoDoMovimento, subirV, 0.02, "mediu a folga em vez do movimento");
        cmd.end(true);
    }

    @Test
    void descerContaAPartirDoPontoMaisAlto() {
        // ao trocar de fase o carro ainda sobe um pouco antes de parar e descer
        IOFalsa io = new IOFalsa();
        io.posicao = ElevatorCaracterizacao_CMD.POSICAO_INICIO;
        Elevator_Sub sub = new Elevator_Sub(io, () -> 0.0);
        SimTestUtil.habilitar(true);
        ElevatorCaracterizacao_CMD cmd = new ElevatorCaracterizacao_CMD(sub, () -> 0.0);
        cmd.initialize();
        posicionar(sub, cmd);
        for (int i = 0; i < 30; i++) { sub.periodic(); cmd.execute(); }
        io.posicao -= 0.35;                       // subiu: passa para "Descendo"
        sub.periodic(); cmd.execute();
        assertEquals("Descendo", SmartDashboard.getString(ESTADO, ""));
        io.posicao -= 0.4;                        // embalado, sobe mais um pouco
        sub.periodic(); cmd.execute();
        io.posicao += 0.35;                       // volta 0,35 do ponto mais alto, mas fica acima do início da fase
        sub.periodic(); cmd.execute();
        assertEquals("Concluído", SmartDashboard.getString(ESTADO, ""));
        cmd.end(false);
    }

    @Test
    void abortaPorTensaoMaiorQueOLimite() {
        IOFalsa io = new IOFalsa();   // carro emperrado: nunca anda
        io.posicao = ElevatorCaracterizacao_CMD.POSICAO_INICIO;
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
