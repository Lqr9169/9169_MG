package frc.robot.simulation;

import static frc.robot.simulation.SimConstants.*;

import com.revrobotics.spark.SparkMax;
import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.geometry.Pose3d;
import edu.wpi.first.math.geometry.Rotation3d;
import edu.wpi.first.math.util.Units;
import edu.wpi.first.networktables.NetworkTableInstance;
import edu.wpi.first.networktables.StructArrayPublisher;
import edu.wpi.first.wpilibj.simulation.BatterySim;
import edu.wpi.first.wpilibj.simulation.DIOSim;
import edu.wpi.first.wpilibj.simulation.DutyCycleEncoderSim;
import edu.wpi.first.wpilibj.simulation.RoboRioSim;
import edu.wpi.first.wpilibj.smartdashboard.Mechanism2d;
import edu.wpi.first.wpilibj.smartdashboard.MechanismLigament2d;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj.util.Color8Bit;
import frc.robot.RobotContainer;
import frc.robot.subsystems.Elevator.Elevator_Sub;
import frc.robot.subsystems.Incliner.Incliner_Sub;

/**
 * Junta a simulação dos mecanismos: bateria, os quatro mecanismos e o que o AdvantageScope mostra.
 * Só é criada em Robot.simulationInit() — nunca roda no robô real.
 *
 * Publica:
 * - SmartDashboard/Mecanismos (Mechanism2d, vista de lado);
 * - Sim/Componentes (Pose3d[]: elevador, inclinador, garra) para o modelo 3D do robô;
 * - Sim/TemPeca (pode mudar no dashboard) e Sim/Bateria.
 */
public class RobotSim {
    private final ElevatorSimulation elevador;
    private final InclinerSimulation inclinador;
    private final PivotSimulation pivo;
    private final IntakeSimulation intake;
    private double tensaoBateria = BatterySim.calculateDefaultBatteryLoadedVoltage();

    private final Mechanism2d mecanismo = new Mechanism2d(1.0, 1.4);
    private final MechanismLigament2d torre, braco, garra;
    private final StructArrayPublisher<Pose3d> componentes = NetworkTableInstance.getDefault()
        .getStructArrayTopic("Sim/Componentes", Pose3d.struct).publish();
    private boolean temPecaPublicado;

    public RobotSim(SparkMax elevador, DIOSim fimDeCurso, SparkMax inclinador, DutyCycleEncoderSim encoderInclinador,
                    SparkMax pivoA, SparkMax pivoB, SparkMax intake) {
        this.elevador = new ElevatorSimulation(elevador, fimDeCurso);
        this.inclinador = new InclinerSimulation(inclinador, encoderInclinador);
        this.pivo = new PivotSimulation(pivoA, pivoB);
        this.intake = new IntakeSimulation(intake);

        var base = mecanismo.getRoot("base", 0.3, 0.05);
        torre = base.append(new MechanismLigament2d("elevador", INC_EIXO_ALTURA_M, 90, 10, new Color8Bit(120, 120, 120)));
        braco = torre.append(new MechanismLigament2d("inclinador", GARRA_DISTANCIA_M, 0, 8, new Color8Bit(37, 99, 235)));
        garra = braco.append(new MechanismLigament2d("garra", 0.12, 0, 6, new Color8Bit(234, 88, 12)));
        SmartDashboard.putData("Mecanismos", mecanismo);
        temPecaPublicado = this.intake.temPeca();
        SmartDashboard.putBoolean("Sim/TemPeca", temPecaPublicado);
    }

    /** Liga a simulação aos motores e sensores do robô. */
    public static RobotSim doContainer(RobotContainer c) {
        return new RobotSim(
            c.ElevatorSub.Elevator_SPKE, new DIOSim(Elevator_Sub.LimitSwitch),
            c.InclinerSub.Angle_SPKE, new DutyCycleEncoderSim(Incliner_Sub.encoder),
            c.PivotSub.Pivot1, c.PivotSub.Pivot2,
            c.In_Out_Sub.Manipulator_SPK);
    }

    public void update(double dtSegundos) {
        // peça colocada/tirada à mão no dashboard
        boolean pedido = SmartDashboard.getBoolean("Sim/TemPeca", temPecaPublicado);
        if (pedido != temPecaPublicado) intake.setTemPeca(pedido);

        elevador.update(dtSegundos, tensaoBateria);
        inclinador.update(dtSegundos, tensaoBateria);
        pivo.update(dtSegundos, tensaoBateria);
        intake.update(dtSegundos, tensaoBateria);

        tensaoBateria = MathUtil.clamp(BatterySim.calculateDefaultBatteryLoadedVoltage(
                elevador.getCorrenteAmps(), inclinador.getCorrenteAmps(),
                pivo.getCorrenteAmps(), intake.getCorrenteAmps()),
            BATERIA_MIN_V, BATERIA_MAX_V);
        RoboRioSim.setVInVoltage(tensaoBateria);

        publicar();
    }

    private void publicar() {
        double h = elevador.getAlturaMetros();
        double anguloFisica = inclinador.getAnguloGraus() - INC_OFFSET_HORIZONTAL_GRAUS;   // 0 = horizontal
        torre.setLength(INC_EIXO_ALTURA_M + h);
        braco.setAngle(anguloFisica - 90);          // relativo à torre (vertical)
        garra.setAngle(pivo.getInclinacaoGraus());
        componentes.set(getComponentes());
        temPecaPublicado = intake.temPeca();
        SmartDashboard.putBoolean("Sim/TemPeca", temPecaPublicado);
        SmartDashboard.putNumber("Sim/Bateria", tensaoBateria);
    }

    /**
     * Posição de cada parte móvel em relação ao robô, na ordem do modelo 3D:
     * [0] carro do elevador, [1] inclinador (gira no eixo Y), [2] garra (na ponta do braço).
     * Os deslocamentos do CAD entram no próximo projeto (modelo 3D).
     */
    public Pose3d[] getComponentes() {
        double h = elevador.getAlturaMetros();
        double zEixo = h + INC_EIXO_ALTURA_M;
        double theta = Units.degreesToRadians(inclinador.getAnguloGraus() - INC_OFFSET_HORIZONTAL_GRAUS);
        return new Pose3d[] {
            new Pose3d(0, 0, h, new Rotation3d()),
            new Pose3d(0, 0, zEixo, new Rotation3d(0, -theta, 0)),
            new Pose3d(GARRA_DISTANCIA_M * Math.cos(theta), 0, zEixo + GARRA_DISTANCIA_M * Math.sin(theta),
                new Rotation3d(Units.degreesToRadians(pivo.getRotacaoGraus()),
                    -theta - Units.degreesToRadians(pivo.getInclinacaoGraus()), 0)),
        };
    }

    public double getTensaoBateria() { return tensaoBateria; }
    public ElevatorSimulation elevador() { return elevador; }
    public InclinerSimulation inclinador() { return inclinador; }
    public PivotSimulation pivo() { return pivo; }
    public IntakeSimulation intake() { return intake; }
}
