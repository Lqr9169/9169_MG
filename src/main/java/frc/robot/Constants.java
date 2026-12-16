package frc.robot;

import edu.wpi.first.wpilibj.RobotBase;

public class Constants {

  // ADVANTAGEKIT: MODO DE EXECUÇÃO //

    /**
     * Onde o código está rodando. A lógica é a mesma nos três; só muda de onde vêm os dados.
     * REAL: no roboRIO, lendo o hardware. SIM: simulação no notebook.
     * REPLAY: no notebook, relendo um log gravado de uma partida.
     */
    public enum Mode { REAL, SIM, REPLAY }

    /**
     * Fora do robô, qual modo usar. No roboRIO é sempre REAL.
     * Para fazer replay de uma partida: troque para Mode.REPLAY e rode a simulação com a
     * janela de simulação (GUI) e o Driver Station simulado DESLIGADOS (no VS Code, desmarque
     * as opções no aviso que aparece ao simular). Se estiverem ligados, o AdvantageKit encerra
     * com erro. Volte para Mode.SIM depois.
     */
    public static final Mode SIM_MODE = Mode.SIM;

    public static final Mode CURRENT_MODE = RobotBase.isReal() ? Mode.REAL : SIM_MODE;

  // ENERGY (EnergyLogger) //

    /** ID CAN do PDH (REV). 1 e o padrao de fabrica; confira no REV Hardware Client. */
    public static final int PDH_ID = 1;
    /** smartCurrentLimit aplicado a todos os SparkMax (configurado em cada IOSpark). */
    public static final int LIMITE_CORRENTE_SPARK = 40;

  // POSITIONS //

    // ELEVATOR POSITIONS //
    // Altura do carro em CENTÍMETROS desde 14/12: 0 = embaixo, positivo = sobe.
    // Curso máximo ≈ 27,9 cm (ElevatorConstants.CURSO_MAX_CM). 1 rotação do motor = 1,27 cm
    // (ElevatorConstants.CM_POR_ROTACAO). Ao lado, o valor antigo em rotações do motor (9:1).

      // DEFAULT //
        public static final double Elev_Default = 1.3;      // era -1 rot

      // TOWER //
        public static final double Elev_Tower1 = 0;         // era 0 rot
        public static final double Elev_Tower2 = 11.0;      // era -8.625 rot
        public static final double Elev_Tower3 = 11.0;      // era -8.625 rot

      // MATRIZ //
        public static final double Elev_Mat1 = 0;           // era 0 rot
        public static final double Elev_Mat2 = 0;           // era 0 rot
        public static final double Elev_Mat3 = 27.3;        // era -21.5 rot (EQUIPE 14/12)

    // MANIPULATOR TILT POSITIONS //
    // Graus REAIS da garra (0 = vertical), desde 14/12. Os valores antigos estavam em "graus" de
    // uma redução que não era a real; foram convertidos × 0,56 para a garra ir às MESMAS
    // posições físicas de antes (ver PivotConstants.REDUCAO_INC).

      // DEFAULT //
        public static final double Inc_Default = 0;

      // INTAKE //
        public static final double Inc_Intake = 8.4;   // antes 15 (graus do código antigo)

      // TOWER //
        public static final double Inc_Tower1 = -23.5;   // antes -42 (graus do código antigo)
        public static final double Inc_Tower2 = -12.3;   // antes -21.87 (graus do código antigo)
        public static final double Inc_Tower3 = 0;

      // MATRIZ //
        public static final double Inc_Mat1 = -19.8;   // antes -35.343 (graus do código antigo)
        public static final double Inc_Mat2 = -4.7;   // antes -8.427 (graus do código antigo)
        public static final double Inc_Mat3 = 11;   // EQUIPE 14/12, com a garra girada 180° (era -6.7; -12 no código antigo)

    // MANIPIULATOR ROTATOR POSITIONS //

      public static final double Rot180 = 180;
      public static final double Rot90 = 90;
      public static final double Rot0 = 0;

    // INCLINER POSITIONS //

      // DEFAULT //
        public static final double Ang_Default = 45;

      // TOWER //
        public static final double Ang_Tower1 = 45;
        public static final double Ang_Tower2 = 40;
        public static final double Ang_Tower3 = 0;

      // MATRIZ //
        public static final double Ang_Mat1 = 67;
        public static final double Ang_Mat2 = 38.7;
        public static final double Ang_Mat3 = 20;   // EQUIPE 14/12: era 23
        public static final double Ang_Intake = 85;   // EQUIPE 16/12: no limite máximo (InclinerConstants.ANGULO_MAX_GRAUS = 85), 17° do encoder abaixo da horizontal (68); antes 90 (cortado para 85), 80 e 70
        
  // BUTTONS //

    public static final int Button_A = 1;
    public static final int Button_B = 2;
    public static final int Button_X = 3;
    public static final int Button_Y = 4;
    public static final int Left_Bumper = 5;
    public static final int Right_Bumper = 6;
}
