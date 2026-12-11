package frc.robot.simulation;

import static org.junit.jupiter.api.Assertions.*;

import edu.wpi.first.wpilibj.simulation.DutyCycleEncoderSim;
import frc.robot.subsystems.Incliner.InclinerConstants;
import frc.robot.subsystems.Incliner.InclinerIOSpark;
import frc.robot.subsystems.Incliner.Incliner_Sub;
import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;

/** O inclinador inteiro na simulação: subsistema + SparkMax configurado + física com as massas do CAD. */
class InclinerMalhaFechadaTest {
    private InclinerIOSpark io;
    private InclinerSimulation fisica;
    private Incliner_Sub sub;
    private DutyCycleEncoderSim throughBore;
    private double altura = 0;

    @BeforeEach
    void setUp() {
        SimTestUtil.iniciarHal();
        SimTestUtil.desabilitar();
        io = new InclinerIOSpark(SimTestUtil.novoIdCan(), SimTestUtil.novoIdCan(), 5);
        throughBore = new DutyCycleEncoderSim(io.encoder());
        fisica = new InclinerSimulation(io.lider(), throughBore);
        sub = new Incliner_Sub(io, () -> altura);
    }

    @AfterEach
    void tearDown() { io.close(); }

    private void passo() {
        sub.periodic();
        fisica.update(SimConstants.DT, 12.0, altura);
    }

    @Test
    void vaiDeEmPeAteDeitadaESegura() {
        SimTestUtil.rodar(this::passo, 0.2);   // desabilitado: acerta o encoder interno
        SimTestUtil.habilitar(true);
        sub.setObjetivo(InclinerConstants.ANGULO_MAX_GRAUS);
        SimTestUtil.rodar(this::passo, 3.0);
        assertEquals(InclinerConstants.ANGULO_MAX_GRAUS, fisica.getAnguloGraus(), 2.0);
        assertTrue(sub.noObjetivo());
        assertTrue(fisica.getAnguloGraus() < InclinerConstants.SOFT_LIMIT_FRENTE_GRAUS);
        // o encoder interno do NEO acompanha o Through Bore (unidades e sentido certos)
        assertEquals(fisica.getAnguloGraus(), io.lider().getEncoder().getPosition() * InclinerConstants.GRAUS_POR_ROTACAO_MOTOR, 1.0);

        altura = 0.34;   // carro sobe com a torre deitada: mais peso, continua segurando
        SimTestUtil.rodar(this::passo, 2.0);
        assertEquals(InclinerConstants.ANGULO_MAX_GRAUS, fisica.getAnguloGraus(), 2.0);
    }

    @Test
    void voltaParaAVerticalSemPassarDoLimiteDeTras() {
        fisica.setAnguloGraus(45);
        SimTestUtil.rodar(this::passo, 0.2);
        SimTestUtil.habilitar(true);
        sub.setObjetivo(-30);   // fora do limite: vira −2
        double menor = 99;
        for (int i = 0; i < 150; i++) {
            passo();
            edu.wpi.first.wpilibj.simulation.SimHooks.stepTiming(SimConstants.DT);
            menor = Math.min(menor, fisica.getAnguloGraus());
        }
        assertEquals(InclinerConstants.ANGULO_MIN_GRAUS, fisica.getAnguloGraus(), 1.5);
        assertTrue(menor > InclinerConstants.SOFT_LIMIT_TRAS_GRAUS, "passou do soft limit: " + menor);
        assertEquals(fisica.getAnguloGraus(), io.lider().getEncoder().getPosition() * InclinerConstants.GRAUS_POR_ROTACAO_MOTOR, 1.0);
    }

    @Test
    void perfilRespeitaAVelocidadeMaxima() {
        SimTestUtil.rodar(this::passo, 0.2);
        SimTestUtil.habilitar(true);
        sub.setObjetivo(70);
        double maior = 0;
        for (int i = 0; i < 100; i++) {
            passo();
            edu.wpi.first.wpilibj.simulation.SimHooks.stepTiming(SimConstants.DT);
            maior = Math.max(maior, fisica.getVelocidadeGrausPorSeg());
        }
        assertTrue(maior < InclinerConstants.VELOCIDADE_MAX * 1.2, "velocidade " + maior);
        assertEquals(70, fisica.getAnguloGraus(), 2.0);
    }

    @Test
    void throughBoreCaiComATorreDeitadaECarroEmCimaEElaNaoDespenca() {
        SimTestUtil.rodar(this::passo, 0.2);
        SimTestUtil.habilitar(true);
        sub.setObjetivo(InclinerConstants.ANGULO_MAX_GRAUS);
        SimTestUtil.rodar(this::passo, 3.0);
        altura = 0.34;
        throughBore.setConnected(false);
        SimTestUtil.rodar(this::passo, 5.0);
        assertEquals(Incliner_Sub.FonteAngulo.ENCODER_MOTOR, sub.getFonteAngulo());
        assertEquals(InclinerConstants.ANGULO_MAX_GRAUS, fisica.getAnguloGraus(), 2.0);

        // sem o Through Bore o comando para a vertical ainda funciona
        sub.setObjetivo(0);
        SimTestUtil.rodar(this::passo, 3.0);
        assertEquals(0, fisica.getAnguloGraus(), 2.0);
    }
}
