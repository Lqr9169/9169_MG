package frc.robot.subsystems.Incliner;

import org.littletonrobotics.junction.AutoLog;

/**
 * Camada de hardware do inclinador (padrão IO do AdvantageKit).
 *
 * O subsistema só conversa com esta interface. Assim o mesmo código roda:
 * - no robô e na simulação: {@link InclinerIOSpark} (SparkMax + Through Bore de verdade ou simulados);
 * - no replay: esta interface vazia, e as leituras vêm do log gravado na partida.
 */
public interface InclinerIO {

    /** Tudo que o inclinador lê do hardware. O @AutoLog gera InclinerIOInputsAutoLogged. */
    @AutoLog
    class InclinerIOInputs {
        /** Through Bore respondendo (sinal de PWM chegando no DIO). */
        public boolean encoderConectado = false;
        /** Leitura do Through Bore × 360 (0..360), como sai do sensor. */
        public double anguloBrutoGraus = 0.0;
        /**
         * Encoder interno do NEO líder, convertido para graus do eixo. É a reserva do Through Bore:
         * só vale depois de acertado por ele (ver Incliner_Sub). Tem ~2,5° de folga em relação à
         * torre (medido no log de 10/12), então é menos preciso que o Through Bore.
         */
        public double anguloMotorGraus = 0.0;
        /** Velocidade do eixo medida pelo NEO (graus/s). Só para o log. */
        public double velocidadeGrausPorSeg = 0.0;
        /** Tensão que o SparkMax líder está aplicando de verdade (saída × bateria). */
        public double tensaoAplicadaVolts = 0.0;
        /** Corrente de cada motor: [líder, seguidor]. */
        public double[] correnteAmps = new double[] {0.0, 0.0};
        /** Temperatura de cada motor: [líder, seguidor]. */
        public double[] temperaturaC = new double[] {0.0, 0.0};
    }

    /** Lê todos os sensores e preenche {@code inputs}. Chamado uma vez por ciclo (20 ms). */
    default void updateInputs(InclinerIOInputs inputs) {}

    /** Manda tensão aos motores (positivo = deitar a torre para a frente). */
    default void setTensao(double volts) {}

    /** Acerta o encoder interno do NEO (e com ele os soft limits) a partir do Through Bore. */
    default void sincronizarEncoderMotor(double grausComSinal) {}
}
