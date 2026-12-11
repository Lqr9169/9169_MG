package frc.robot;


import com.revrobotics.PersistMode;
import com.revrobotics.ResetMode;
import com.revrobotics.spark.config.SparkMaxConfig;
import com.revrobotics.spark.config.SparkBaseConfig.IdleMode;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.CommandScheduler;
import frc.robot.simulation.RobotSim;
import frc.robot.simulation.SimConstants;
import frc.robot.subsystems.Elevator.ElevatorConstants;
import org.littletonrobotics.junction.LogFileUtil;
import org.littletonrobotics.junction.LoggedRobot;
import org.littletonrobotics.junction.Logger;
import org.littletonrobotics.junction.networktables.NT4Publisher;
import org.littletonrobotics.junction.wpilog.WPILOGReader;
import org.littletonrobotics.junction.wpilog.WPILOGWriter;


// LoggedRobot (AdvantageKit) no lugar de TimedRobot: mesmo loop de 20 ms, mas grava
// automaticamente o Driver Station, os joysticks e o tempo de cada ciclo.
public class Robot extends LoggedRobot {

    private Command m_autonomousCommand;
    
    private final RobotContainer container;
    private EnergyLogger energyLogger;
    /** Avisa no Driver Station quando a bateria cai rápido ou está baixa com o robô parado. */
    private MonitorBateria monitorBateria;
    private ComponentesLogger componentesLogger;
    private RobotSim robotSim;   // só existe na simulação

    // CONFIGS //

        // GLOBAL CONFIG
            private final SparkMaxConfig globalConfig;

        // ELEVATOR CONFIG //
            private final SparkMaxConfig LeaderElv;
            private final SparkMaxConfig FollowElv;

        // PIVOT CONFIG 1 //
            private final SparkMaxConfig Pivot1;

        // PIVOT CONFIG 2 //
            private final SparkMaxConfig Pivot2;

        // IN_OUT CONFIG //
            private final SparkMaxConfig In_Out;

    public Robot() {

        // O gravador precisa estar ligado ANTES de criar os subsistemas,
        // senão o que eles gravarem no começo se perde.
        iniciarLogger();

        container = new RobotContainer();

        // CONFIGS //

            // GLOBAL CONFIG
                globalConfig = new SparkMaxConfig();

            // ELEVATOR CONFIG //
                LeaderElv = new SparkMaxConfig();
                FollowElv = new SparkMaxConfig();

            // PIVOT CONFIG 1 //
                Pivot1 = new SparkMaxConfig();

            // PIVOT CONFIG 2 //
                Pivot2 = new SparkMaxConfig();
            
            // IN_OUT CONFIG //
                In_Out = new SparkMaxConfig();
    }

    /**
     * Liga o AdvantageKit. Para onde os dados vão depende do modo (Constants.CURRENT_MODE):
     * - REAL: arquivo .wpilog no pendrive do roboRIO (/U/logs) e ao vivo para o AdvantageScope;
     * - SIM: só ao vivo (conectar o AdvantageScope no simulador);
     * - REPLAY: lê um log gravado e escreve um novo, com sufixo _replay, para comparar.
     */
    private void iniciarLogger() {

        // Qual código estava no robô: aparece no AdvantageScope em Metadata.
        Logger.recordMetadata("Robo", "Tetris");
        Logger.recordMetadata("Equipe", "9169");
        Logger.recordMetadata("GitSHA", BuildConstants.GIT_SHA);
        Logger.recordMetadata("GitBranch", BuildConstants.GIT_BRANCH);
        Logger.recordMetadata("GitDate", BuildConstants.GIT_DATE);
        Logger.recordMetadata("BuildDate", BuildConstants.BUILD_DATE);
        Logger.recordMetadata("GitDirty", switch (BuildConstants.DIRTY) {
            case 0 -> "Tudo commitado";
            case 1 -> "Mudancas NAO commitadas";
            default -> "Desconhecido";
        });

        switch (Constants.CURRENT_MODE) {
            case REAL -> {
                Logger.addDataReceiver(new WPILOGWriter());   // pendrive: /U/logs
                Logger.addDataReceiver(new NT4Publisher());   // ao vivo
            }
            case SIM -> Logger.addDataReceiver(new NT4Publisher());
            case REPLAY -> {
                setUseTiming(false);   // replay roda o mais rápido possível, sem esperar 20 ms
                String caminho = LogFileUtil.findReplayLog();   // pergunta qual log abrir
                Logger.setReplaySource(new WPILOGReader(caminho));
                Logger.addDataReceiver(new WPILOGWriter(LogFileUtil.addPathSuffix(caminho, "_replay")));
            }
        }

        Logger.start();
    }

    @Override
    public void robotInit() {
        
        // CONFIGS //
        
            // GLOBAL CONFIG //
                globalConfig
                    .smartCurrentLimit(Constants.LIMITE_CORRENTE_SPARK)
                    .idleMode(IdleMode.kBrake);

            // ELEVATOR CONFIG //
                LeaderElv.apply(globalConfig);

                container.ElevatorSub.Elevator_SPKE.configure(
                    LeaderElv, 
                    ResetMode.kResetSafeParameters, 
                    PersistMode.kPersistParameters
                );

                FollowElv
                    .apply(globalConfig)
                    .follow(ElevatorConstants.Elev_ME, true);

                container.ElevatorSub.Elevator_SPKD.configure(
                    FollowElv, 
                    ResetMode.kResetSafeParameters, 
                    PersistMode.kPersistParameters
                );

            // INCLINER CONFIG: fica em InclinerIOSpark (junto com os soft limits) //

            // PIVOT CONFIG 1 //
                Pivot1
                    .apply(globalConfig);

                container.PivotSub.Pivot1.configure(
                    Pivot1, 
                    ResetMode.kResetSafeParameters, 
                    PersistMode.kPersistParameters
                );

            // PIVOT CONFIG 2 //
                Pivot2
                    .apply(globalConfig);


                container.PivotSub.Pivot2.configure(
                    Pivot2, 
                    ResetMode.kResetSafeParameters, 
                    PersistMode.kPersistParameters
                );

            // IN_OUT CONFIG //
                In_Out
                    .apply(globalConfig);

                container.In_Out_Sub.Manipulator_SPK.configure(
                    In_Out, 
                    ResetMode.kResetSafeParameters, 
                    PersistMode.kPersistParameters
                );

        // Depois de todos os configure, para o log registrar a configuracao que ficou de fato nos SparkMax.
        // No replay não há PDH nem motores para ler: a energia já está no log original.
        if (Constants.CURRENT_MODE != Constants.Mode.REPLAY) {
            energyLogger = new EnergyLogger(container);
            monitorBateria = new MonitorBateria();   // no replay a tensão já está no log original
        }
        componentesLogger = new ComponentesLogger(container);   // modelo 3D no AdvantageScope
    }

    @Override
    public void robotPeriodic() {

        CommandScheduler.getInstance().run();

        if (energyLogger != null) energyLogger.periodic();
        if (monitorBateria != null) monitorBateria.periodic();
        componentesLogger.periodic();
    }

    @Override
    public void disabledInit() {}

    @Override
    public void disabledPeriodic() {}

    @Override
    public void disabledExit() {}

    @Override
    public void autonomousInit() {
        m_autonomousCommand = container.getAutonomousCommand();

        if (m_autonomousCommand != null) {
            CommandScheduler.getInstance().schedule(m_autonomousCommand);
        }

        container.setAutonomousMode(true);
    }

    @Override
    public void autonomousPeriodic() {}

    @Override
    public void autonomousExit() {}

    @Override
    public void teleopInit() {
        if (m_autonomousCommand != null) {
            CommandScheduler.getInstance().cancel(m_autonomousCommand);
        }

        container.setAutonomousMode(false);
    }

    @Override
    public void teleopPeriodic() {}

    @Override
    public void teleopExit() {}

    @Override
    public void testInit() {
        CommandScheduler.getInstance().cancelAll();
    }

    @Override
    public void testPeriodic() {}

    @Override
    public void testExit() {}


    @Override
    public void simulationInit() {
        // simulationInit também roda no replay (não é o robô real), mas lá não há o que simular.
        if (Constants.CURRENT_MODE == Constants.Mode.SIM) robotSim = RobotSim.doContainer(container);
    }

    @Override
    public void simulationPeriodic() {
        if (robotSim != null) robotSim.update(SimConstants.DT);
    }
}
