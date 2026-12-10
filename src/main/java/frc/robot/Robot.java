package frc.robot;


import com.ctre.phoenix6.HootAutoReplay;
import com.revrobotics.PersistMode;
import com.revrobotics.ResetMode;
import com.revrobotics.spark.config.SparkMaxConfig;
import com.revrobotics.spark.config.SparkBaseConfig.IdleMode;
import edu.wpi.first.wpilibj.TimedRobot;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.CommandScheduler;
import frc.robot.simulation.RobotSim;
import frc.robot.simulation.SimConstants;
import frc.robot.subsystems.Elevator.ElevatorConstants;
import frc.robot.subsystems.Incliner.InclinerConstants;


public class Robot extends TimedRobot {

    private Command m_autonomousCommand;
    
    private final RobotContainer container;
    private EnergyLogger energyLogger;
    private ComponentesLogger componentesLogger;
    private RobotSim robotSim;   // só existe na simulação

    // CONFIGS //

        // GLOBAL CONFIG
            private final SparkMaxConfig globalConfig;

        // ELEVATOR CONFIG //
            private final SparkMaxConfig LeaderElv;
            private final SparkMaxConfig FollowElv;

        // INCLINER CONFIG //
            private final SparkMaxConfig LeaderIncliner;
            private final SparkMaxConfig FollowIncliner;

        // PIVOT CONFIG 1 //
            private final SparkMaxConfig Pivot1;

        // PIVOT CONFIG 2 //
            private final SparkMaxConfig Pivot2;

        // IN_OUT CONFIG //
            private final SparkMaxConfig In_Out;

    /* log and replay timestamp and joystick data */
    private final HootAutoReplay m_timeAndJoystickReplay = new HootAutoReplay()
        .withTimestampReplay()
        .withJoystickReplay();

    public Robot() {

        container = new RobotContainer();

        // CONFIGS //

            // GLOBAL CONFIG
                globalConfig = new SparkMaxConfig();

            // ELEVATOR CONFIG //
                LeaderElv = new SparkMaxConfig();
                FollowElv = new SparkMaxConfig();

            // INCLINER CONFIG //
                LeaderIncliner = new SparkMaxConfig();
                FollowIncliner = new SparkMaxConfig();

            // PIVOT CONFIG 1 //
                Pivot1 = new SparkMaxConfig();

            // PIVOT CONFIG 2 //
                Pivot2 = new SparkMaxConfig();
            
            // IN_OUT CONFIG //
                In_Out = new SparkMaxConfig();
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

            // INCLINER CONFIG //
                LeaderIncliner.apply(globalConfig);

                container.InclinerSub.Angle_SPKE.configure(
                    LeaderIncliner, 
                    ResetMode.kResetSafeParameters, 
                    PersistMode.kPersistParameters
                );

                FollowIncliner
                    .apply(globalConfig)
                    .follow(InclinerConstants.Ang_ME, true); // invertido: os motores 15 e 16 ficam espelhados no mecanismo

                container.InclinerSub.Angle_SPKD.configure(
                    FollowIncliner, 
                    ResetMode.kResetSafeParameters, 
                    PersistMode.kPersistParameters
                );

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
        energyLogger = new EnergyLogger(container);
        componentesLogger = new ComponentesLogger(container);   // modelo 3D no AdvantageScope
    }

    @Override
    public void robotPeriodic() {

        m_timeAndJoystickReplay.update();

        CommandScheduler.getInstance().run();

        energyLogger.periodic();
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
        robotSim = RobotSim.doContainer(container);
    }

    @Override
    public void simulationPeriodic() {
        robotSim.update(SimConstants.DT);
    }
}
