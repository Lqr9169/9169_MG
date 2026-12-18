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
import frc.robot.subsystems.Incliner.InclinerConstants;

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
    /** Do eixo do inclinador à garra, com o carro embaixo (CAD). */
    private static final double DISTANCIA_EIXO_GARRA_M = ModeloRobo.PIVO_INCLINADOR.getDistance(ModeloRobo.PIVO_GARRA);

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
        braco = suporte.append(new MechanismLigament2d("braco", DISTANCIA_EIXO_GARRA_M, 0, 8, new Color8Bit(37, 99, 235)));
        garra = braco.append(new MechanismLigament2d("garra", 0.12, 0, 6, new Color8Bit(234, 88, 12)));
        SmartDashboard.putData("Mecanismos", mecanismo);
        temPecaPublicado = this.intake.temPeca();
        SmartDashboard.putBoolean("Sim/TemPeca", temPecaPublicado);
    }

    /** Liga a simulação aos motores e sensores do robô. */
    public static RobotSim doContainer(RobotContainer c) {
        RobotSim sim = new RobotSim(
            c.elevatorHardware.lider(), new DIOSim(c.elevatorHardware.fimDeCurso()),
            c.inclinerHardware.lider(), new DutyCycleEncoderSim(c.inclinerHardware.encoder()),
            c.pivotHardware.motorA(), c.pivotHardware.motorB(),
            c.intakeHardware.motor());
        // o robô começa com 1 cubo; depois disso, só ganha peça coletando um cubo do campo
        sim.intake.setColetaPorTempo(false);
        sim.intake.setTemPeca(true);
        sim.temPecaPublicado = true;
        SmartDashboard.putBoolean("Sim/TemPeca", true);
        c.In_Out_Sub.preCarregar();
        return sim;
    }

    public void update(double dtSegundos) {
        // alguém mudou Sim/TemPeca (ComponentesLogger ou dashboard): avisa o intake simulado
        boolean pedido = SmartDashboard.getBoolean("Sim/TemPeca", temPecaPublicado);
        if (pedido != temPecaPublicado) intake.setTemPeca(pedido);

        elevador.update(dtSegundos, tensaoBateria, InclinerConstants.anguloFisico(inclinador.getAnguloGraus()));
        inclinador.update(dtSegundos, tensaoBateria, elevador.getAlturaMetros());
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
        double daVertical = InclinerConstants.anguloFisico(inclinador.getAnguloGraus());   // 0 = em pé
        braco.setLength(DISTANCIA_EIXO_GARRA_M + h);   // o carro corre ao longo da torre
        braco.setAngle(-daVertical);                   // relativo ao suporte; a frente fica à direita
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