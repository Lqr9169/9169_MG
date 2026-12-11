package frc.robot.subsystems.Elevator;

import org.littletonrobotics.junction.AutoLog;

/**
 * Camada de hardware do elevador (padrão IO do AdvantageKit).
 *
 * O subsistema só conversa com esta interface. Assim o mesmo código roda:
 * - no robô e na simulação: {@link ElevatorIOSpark} (SparkMax + fim de curso);
 * - no replay: esta interface vazia, e as leituras vêm do log gravado na partida.
 */
public interface ElevatorIO {

    /** Tudo que o elevador lê do hardware. O @AutoLog gera ElevatorIOInputsAutoLogged. */
    @AutoLog
    class ElevatorIOInputs {
        /** Fim de curso de baixo apertado (elevador no zero). */
        public boolean fimDeCursoApertado = false;
        /** Posição do encoder do NEO líder, em rotações do motor (negativo = subiu). */
        public double posicaoRotacoes = 0.0;
        /** Velocidade do NEO líder, em rotações do motor por segundo. */
        public double velocidadeRotacoesPorSeg = 0.0;
        /** Tensão que o SparkMax líder está aplicando de verdade (saída × bateria). */
        public double tensaoAplicadaVolts = 0.0;
        /** Corrente de cada motor: [líder, seguidor]. */
        public double[] correnteAmps = new double[] {0.0, 0.0};
        /** Temperatura de cada motor: [líder, seguidor]. */
        public double[] temperaturaC = new double[] {0.0, 0.0};
    }

    /** Lê todos os sensores e preenche {@code inputs}. Chamado uma vez por ciclo (20 ms). */
    default void updateInputs(ElevatorIOInputs inputs) {}

    /** Manda tensão aos motores (negativo = sobe). */
    default void setTensao(double volts) {}

    /** Zera o encoder interno do NEO líder (elevador embaixo, no fim de curso). */
    default void zerarEncoder() {}
}
