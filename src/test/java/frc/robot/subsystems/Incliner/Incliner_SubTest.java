package frc.robot.subsystems.Incliner;

import static frc.robot.subsystems.Incliner.InclinerConstants.*;
import static org.junit.jupiter.api.Assertions.*;

import edu.wpi.first.hal.HAL;
import edu.wpi.first.wpilibj.simulation.DriverStationSim;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;

/** Testa a lógica do inclinador sem hardware nenhum: uma IO de mentira no lugar dos SparkMax. */
class Incliner_SubTest {

    /** Finge ser o hardware: o teste escolhe o que o sensor lê e vê a tensão pedida. */
    static class IOFalsa implements InclinerIO {
        boolean conectado = true;
        double bruto = 0;     // leitura do Through Bore × 360
        double motor = 0;     // encoder interno do NEO
        double volts = Double.NaN;
        Double sincronizado = null;
        boolean sincronizacaoFunciona = true;   // falso = SparkMax fora do CAN

        @Override public void updateInputs(InclinerIOInputs in) {
            in.encoderConectado = conectado;
            in.anguloBrutoGraus = bruto;
            in.anguloMotorGraus = motor;
        }
        @Override public void setTensao(double v) { volts = v; }
        @Override public void sincronizarEncoderMotor(double graus) {
            sincronizado = graus;
            if (sincronizacaoFunciona) motor = graus;
        }
    }

    private IOFalsa io;
    private Incliner_Sub sub;
    private double alturaCarro = 0;

    private static void habilitar(boolean sim) {
        DriverStationSim.setEnabled(sim);
        DriverStationSim.notifyNewData();
    }

    @BeforeEach
    void setUp() {
        HAL.initialize(500, 0);
        habilitar(false);
        io = new IOFalsa();
        sub = new Incliner_Sub(io, () -> alturaCarro);
    }

    @Test
    void sensorEmPe358ViraMenos2() {
        io.bruto = 358;
        sub.periodic();
        assertEquals(-2, sub.getAnguloGraus(), 1e-9);
    }

    @Test
    void objetivoForaDosLimitesFicaNoLimite() {
        sub.setObjetivo(100);
        assertEquals(ANGULO_MAX_GRAUS, sub.getObjetivoGraus(), 1e-9);
        sub.setObjetivo(-20);
        assertEquals(ANGULO_MIN_GRAUS, sub.getObjetivoGraus(), 1e-9);
    }

    @Test
    void desabilitadoOObjetivoViraOAnguloAtualEOEncoderDoMotorEhAcertado() {
        io.bruto = 30; io.motor = 0;
        sub.setObjetivo(70);
        sub.periodic();
        assertEquals(30, sub.getObjetivoGraus(), 1e-9);
        assertEquals(30, io.sincronizado, 1e-9);
        assertEquals(0, io.volts, 1e-9);
    }

    @Test
    void habilitarNaoDaTranco() {
        io.bruto = 30;
        sub.periodic();            // desabilitado
        habilitar(true);
        sub.periodic();
        // parado no objetivo: só o feedforward do peso, que é pequeno
        assertEquals(Incliner_Sub.tensaoGravidade(30, 0), io.volts, 1e-6);
        assertTrue(Math.abs(io.volts) < 1, "tensão " + io.volts);
    }

    @Test
    void semThroughBoreUsaOEncoderDoMotorEContinuaSegurando() {
        io.bruto = 30;
        sub.periodic();            // desabilitado: acerta o encoder do motor
        sub.periodic();            // e confere que os dois concordam
        habilitar(true);
        sub.setObjetivo(70);
        sub.periodic();
        io.conectado = false;
        io.motor = 50;             // a torre continua andando, só o NEO vê
        sub.periodic();
        assertEquals(Incliner_Sub.FonteAngulo.ENCODER_MOTOR, sub.getFonteAngulo());
        assertEquals(50, sub.getAnguloGraus(), 1e-9);
        assertTrue(io.volts != 0, "continua controlando: " + io.volts);
        io.motor = 69;
        for (int i = 0; i < 100; i++) sub.periodic();
        assertTrue(sub.noObjetivo(), "o comando ainda termina");
    }

    @Test
    void semThroughBoreDeitadaOLimiteDaFrenteContinuaValendo() {
        io.bruto = ANGULO_MAX_GRAUS + 9;   // já além do limite da frente
        sub.periodic(); sub.periodic();
        habilitar(true);
        sub.setObjetivo(ANGULO_MAX_GRAUS);
        io.conectado = false;
        io.motor = ANGULO_MAX_GRAUS + 11;
        for (int i = 0; i < 50; i++) {
            sub.periodic();
            assertTrue(io.volts <= 0, "empurrou além do limite: " + io.volts);
        }
    }

    @Test
    void semNenhumSensorOsMotoresParam() {
        io.conectado = false;      // o Through Bore nunca respondeu desde que ligou
        habilitar(true);
        sub.setObjetivo(70);
        sub.periodic();
        assertEquals(Incliner_Sub.FonteAngulo.NENHUMA, sub.getFonteAngulo());
        assertEquals(0, io.volts, 1e-9);
        assertFalse(sub.noObjetivo());
    }

    @Test
    void encoderDoMotorQueNuncaConcordouNaoServeDeReserva() {
        io.sincronizacaoFunciona = false;   // SparkMax não aceita o acerto
        io.bruto = 30; io.motor = 0;
        sub.periodic(); sub.periodic();
        habilitar(true);
        sub.setObjetivo(70);
        io.conectado = false;
        sub.periodic();
        assertEquals(Incliner_Sub.FonteAngulo.NENHUMA, sub.getFonteAngulo());
        assertEquals(0, io.volts, 1e-9);
    }

    @Test
    void throughBoreVoltaEOControleVoltaParaEle() {
        io.bruto = 30;
        sub.periodic(); sub.periodic();
        io.conectado = false;
        sub.periodic();
        assertEquals(Incliner_Sub.FonteAngulo.ENCODER_MOTOR, sub.getFonteAngulo());
        io.conectado = true;
        sub.periodic();
        assertEquals(Incliner_Sub.FonteAngulo.THROUGH_BORE, sub.getFonteAngulo());
    }

    @Test
    void habilitadoSoAcertaOEncoderDoMotorSeADiferencaForGrande() {
        io.bruto = 30; io.motor = 30;
        sub.periodic();
        habilitar(true);
        io.motor = 28;             // andando, 2° de atraso: normal
        io.sincronizado = null;
        sub.periodic();
        assertNull(io.sincronizado);
        io.motor = 0;              // SparkMax reiniciou e perdeu a posição
        sub.periodic();
        assertEquals(30, io.sincronizado, 1e-9);
    }

    @Test
    void throughBoreLendoLixoAoDesconectarNaoEstragaOEncoderDoMotor() {
        // Visto no robô: tirar o Through Bore com o robô habilitado fazia a torre descer.
        // Antes de virar "desconectado" ele lê lixo; o código copiava o lixo para o NEO.
        io.bruto = 30;
        sub.periodic(); sub.periodic();
        habilitar(true);
        sub.setObjetivo(30);
        sub.periodic();
        io.sincronizado = null;
        io.bruto = 200;            // lixo, ainda "conectado"
        sub.periodic();
        assertNull(io.sincronizado, "copiou o lixo para o encoder do motor");
        assertEquals(Incliner_Sub.FonteAngulo.ENCODER_MOTOR, sub.getFonteAngulo());
        assertEquals(30, sub.getAnguloGraus(), 1e-9);
        io.bruto = 120;            // continua errado, mas sem saltar: segue suspeito
        sub.periodic();
        assertNull(io.sincronizado);
        assertEquals(30, sub.getAnguloGraus(), 1e-9);
        io.conectado = false;      // agora desconectou de vez
        sub.periodic();
        assertEquals(Incliner_Sub.FonteAngulo.ENCODER_MOTOR, sub.getFonteAngulo());
        assertEquals(30, sub.getAnguloGraus(), 1e-9);
        assertTrue(Math.abs(io.volts) < 1, "segura parado: " + io.volts);
    }

    @Test
    void throughBoreReencaixadoComLeituraCertaVoltaAComandar() {
        io.bruto = 30;
        sub.periodic(); sub.periodic();
        habilitar(true);
        sub.periodic();
        io.bruto = 300;            // lixo
        sub.periodic();
        assertEquals(Incliner_Sub.FonteAngulo.ENCODER_MOTOR, sub.getFonteAngulo());
        io.bruto = 31; io.motor = 31;   // voltou a ler certo e os dois concordam
        sub.periodic();
        assertEquals(Incliner_Sub.FonteAngulo.THROUGH_BORE, sub.getFonteAngulo());
        assertEquals(31, sub.getAnguloGraus(), 1e-9);
    }

    @Test
    void passandoDoLimiteNaoEmpurraParaFora() {
        io.bruto = 40;
        sub.periodic();
        habilitar(true);
        sub.setObjetivo(ANGULO_MAX_GRAUS);
        // braço "adiantado" 1° do perfil: ultrapassa o limite com o perfil ainda andando para lá
        boolean cortou = false;
        for (int i = 0; i < 200; i++) {
            sub.periodic();
            if (sub.getAnguloGraus() >= ANGULO_MAX_GRAUS) {
                assertTrue(io.volts <= 0, "no limite empurrou para fora: " + io.volts + " em " + sub.getAnguloGraus());
                cortou |= io.volts == 0;
            }
            io.bruto = sub.getPerfilGraus() + 1.0;
        }
        assertTrue(cortou, "o teste devia passar pelo corte");
    }

    @Test
    void chegaNoObjetivoSoDentroDaTolerancia() {
        io.bruto = 30;
        sub.periodic();
        habilitar(true);
        sub.setObjetivo(40);
        sub.periodic();
        assertFalse(sub.noObjetivo());
        io.bruto = 39; io.motor = 39;   // a torre andou: os dois sensores veem
        sub.periodic();
        assertTrue(sub.noObjetivo());
    }

    // ---- peso (CAD) ----

    @Test
    void emPeAGravidadePuxaParaTrasEDeitadaParaAFrente() {
        assertTrue(torqueGravidade(0, 0) < 0, "em pé o CG fica atrás do eixo");
        assertTrue(torqueGravidade(ENCODER_HORIZONTAL_GRAUS, 0) > 0, "deitada puxa para a frente");
        // equilíbrio perto de 15° reais (≈ 5 no encoder) com o carro embaixo
        assertTrue(torqueGravidade(3, 0) < 0 && torqueGravidade(7, 0) > 0);
        // a tensão que segura tem o sinal contrário
        assertTrue(Incliner_Sub.tensaoGravidade(0, 0) > 0);
        assertTrue(Incliner_Sub.tensaoGravidade(ENCODER_HORIZONTAL_GRAUS, 0) < 0);
    }

    @Test
    void carroEmCimaPesaMaisComATorreDeitada() {
        assertTrue(torqueGravidade(ENCODER_HORIZONTAL_GRAUS, 0.34) > torqueGravidade(ENCODER_HORIZONTAL_GRAUS, 0) * 1.5);
        assertTrue(inercia(0.34) > inercia(0) * 2);
    }

    @Test
    void conversaoDeAngulos() {
        assertEquals(0, anguloFisico(ENCODER_VERTICAL_GRAUS), 1e-9);
        assertEquals(90, anguloFisico(ENCODER_HORIZONTAL_GRAUS), 1e-9);
        assertEquals(37, anguloEncoder(anguloFisico(37)), 1e-9);
        assertEquals(-2, anguloComSinal(358), 1e-9);
        assertEquals(80, anguloComSinal(80), 1e-9);
    }
}
