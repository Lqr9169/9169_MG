package frc.robot.simulation;

import static frc.robot.simulation.SimConstants.*;

import com.revrobotics.spark.SparkMax;
import edu.wpi.first.math.MathUtil;
import edu.wpi.first.wpilibj.simulation.BatterySim;
import edu.wpi.first.wpilibj.simulation.DIOSim;
import edu.wpi.first.wpilibj.simulation.DutyCycleEncoderSim;
import edu.wpi.first.wpilibj.simulation.RoboRioSim;
import edu.wpi.first.wpilibj.smartdashboard.Mechanism2d;
import edu.wpi.first.wpilibj.smartdashboard.MechanismLigament2d;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj.util.Color8Bit;
import frc.robot.ModeloRobo;
import frc.robot.RobotContainer;
import frc.robot.subsystems.Elevator.Elevator_Sub;
import frc.robot.subsystems.Incliner.Incliner_Sub;

/**
 * Junta a simulação dos mecanismos: bateria, os quatro mecanismos e o que o AdvantageScope mostra.
 * Só é criada em Robot.simulationInit() — nunca roda no robô real.
 *
 * Publica:
 * - SmartDashboard/Mecanismos (Mechanism2d, vista de lado);
 * - Sim/TemPeca (pode mudar no dashboard) e Sim/Bateria.
 * As poses do modelo 3D (Robot/Componentes) saem dos sensores, em Robot.robotPeriodic(),
 * igual no robô real — ver ModeloRobo.
 */
public class RobotSim {
    private final ElevatorSimulation elevador;
    private final InclinerSimulation inclinador;
    private final PivotSimulation pivo;
    private final IntakeSimulation intake;
    private double tensaoBateria = BatterySim.calculateDefaultBatteryLoadedVoltage();

    private final Mechanism2d mecanismo = new Mechanism2d(1.0, 1.4);
    private final MechanismLigament2d braco, garra;
    private boolean temPecaPublicado;

    public RobotSim(SparkMax elevador, DIOSim fimDeCurso, SparkMax inclinador, DutyCycleEncoderSim encoderInclinador,
                    SparkMax pivoA, SparkMax pivoB, SparkMax intake) {
        this.elevador = new ElevatorSimulation(elevador, fimDeCurso);
        this.inclinador = new InclinerSimulation(inclinador, encoderInclinador);
        this.pivo = new PivotSimulation(pivoA, pivoB);
        this.intake = new IntakeSimulation(intake);

        // vista de lado: suporte do inclinador no chassi, braço (torre + carro) e garra na ponta
        var base = mecanismo.getRoot("base", 0.3, 0.0);
        var suporte = base.append(new MechanismLigament2d("suporte", ModeloRobo.PIVO_INCLINADOR.getZ(), 90, 10,
            new Color8Bit(120, 120, 120)));
        braco = suporte.append(new MechanismLigament2d("braco", GARRA_DISTANCIA_M, 0, 8, new Color8Bit(37, 99, 235)));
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
        braco.setLength(GARRA_DISTANCIA_M + h);     // o carro corre ao longo do braço
        braco.setAngle(anguloFisica - 90);          // relativo ao suporte (vertical)
        garra.setAngle(pivo.getInclinacaoGraus());
        temPecaPublicado = intake.temPeca();
        SmartDashboard.putBoolean("Sim/TemPeca", temPecaPublicado);
        SmartDashboard.putNumber("Sim/Bateria", tensaoBateria);
    }

    public double getTensaoBateria() { return tensaoBateria; }
    public ElevatorSimulation elevador() { return elevador; }
    public InclinerSimulation inclinador() { return inclinador; }
    public PivotSimulation pivo() { return pivo; }
    public IntakeSimulation intake() { return intake; }
}
