package frc.robot.subsystems.Manipulator.Intake_OutTake;

import org.littletonrobotics.junction.AutoLog;

/**
 * Camada de hardware do rolo da garra (padrão IO do AdvantageKit).
 *
 * Um motor: SparkMax 19. O subsistema só conversa com esta interface; no robô e na simulação
 * quem implementa é {@link IntakeIOSpark}, e no replay esta interface vazia.
 */
public interface IntakeIO {

    /** Tudo que o intake lê do hardware. O @AutoLog gera IntakeIOInputsAutoLogged. */
    @AutoLog
    class IntakeIOInputs {
        /** Posição do encoder interno do NEO, em rotações do motor. */
        public double posicaoRotacoes = 0.0;
        /** Velocidade do NEO, em rotações do motor por segundo. */
        public double velocidadeRotacoesPorSeg = 0.0;
        /** Tensão que o SparkMax está aplicando de verdade (saída × bateria). */
        public double tensaoAplicadaVolts = 0.0;
        /** Corrente do motor. Sobe quando a peça entra e trava o rolo. */
        public double correnteAmps = 0.0;
        /** Temperatura do motor. */
        public double temperaturaC = 0.0;
    }

    /** Lê todos os sensores e preenche {@code inputs}. Chamado uma vez por ciclo (20 ms). */
    default void updateInputs(IntakeIOInputs inputs) {}

    /** Manda tensão ao motor do rolo, em volts (positivo puxa, negativo solta). */
    default void setTensao(double volts) {}

    /** Troca o limite de corrente do motor, em ampères (sem gravar na memória do SparkMax). */
    default void setLimiteCorrente(int amps) {}
}
