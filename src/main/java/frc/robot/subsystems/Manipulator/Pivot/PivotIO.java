package frc.robot.subsystems.Manipulator.Pivot;

import org.littletonrobotics.junction.AutoLog;

/**
 * Camada de hardware do pivô diferencial da garra (padrão IO do AdvantageKit).
 *
 * Dois motores, A (SparkMax 17) e B (SparkMax 18). O subsistema só conversa com esta interface;
 * no robô e na simulação quem implementa é {@link PivotIOSpark}, e no replay esta interface vazia.
 * Todos os vetores têm 2 posições: [A, B].
 */
public interface PivotIO {

    /** Tudo que o pivô lê do hardware. O @AutoLog gera PivotIOInputsAutoLogged. */
    @AutoLog
    class PivotIOInputs {
        /** Posição do encoder interno de cada NEO, em rotações do motor: [A, B]. */
        public double[] posicaoRotacoes = new double[] {0.0, 0.0};
        /** Velocidade de cada NEO, em rotações do motor por segundo: [A, B]. */
        public double[] velocidadeRotacoesPorSeg = new double[] {0.0, 0.0};
        /** Tensão que cada SparkMax está aplicando de verdade (saída × bateria): [A, B]. */
        public double[] tensaoAplicadaVolts = new double[] {0.0, 0.0};
        /** Corrente de cada motor: [A, B]. */
        public double[] correnteAmps = new double[] {0.0, 0.0};
        /** Temperatura de cada motor: [A, B]. */
        public double[] temperaturaC = new double[] {0.0, 0.0};
    }

    /** Lê todos os sensores e preenche {@code inputs}. Chamado uma vez por ciclo (20 ms). */
    default void updateInputs(PivotIOInputs inputs) {}

    /** Manda tensão a cada motor, em volts. */
    default void setTensoes(double voltsA, double voltsB) {}

    /** Zera o encoder interno dos dois motores (posição atual vira a referência). */
    default void zerarEncoders() {}
}
