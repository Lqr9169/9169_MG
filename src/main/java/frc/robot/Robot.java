// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot;

import com.ctre.phoenix6.HootAutoReplay;
import com.revrobotics.PersistMode;
import com.revrobotics.ResetMode;
import com.revrobotics.spark.config.SparkMaxConfig;
import com.revrobotics.spark.config.SparkBaseConfig.IdleMode;

import edu.wpi.first.wpilibj.TimedRobot;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.CommandScheduler;
import frc.robot.subsystems.CommandSwerveDrivetrain;
import frc.robot.subsystems.Angle_Sub;
import frc.robot.subsystems.Pivo_Sub;
import frc.robot.subsystems.Elevator_Sub;
import frc.robot.subsystems.Intake_And_OutTake_Sub;


public class Robot extends TimedRobot {
    private Command m_autonomousCommand;
    SparkMaxConfig globalConfig;
    SparkMaxConfig seguidorElv;
    SparkMaxConfig seguidorElvAng;
    public static SparkMaxConfig seguidorManipulo1;
    public static SparkMaxConfig seguidorManipulo2;
    


    private final RobotContainer m_robotContainer;
    private EnergyLogger energyLogger;
    

    /* log and replay timestamp and joystick data */
    private final HootAutoReplay m_timeAndJoystickReplay = new HootAutoReplay()
        .withTimestampReplay()
        .withJoystickReplay();

    public Robot() {
        m_robotContainer = new RobotContainer();
    }

    @Override
    public void robotInit() {
        
        globalConfig = new SparkMaxConfig();
        seguidorElv = new SparkMaxConfig();
        seguidorManipulo1 = new SparkMaxConfig();
        seguidorManipulo2 = new SparkMaxConfig();
        seguidorElvAng = new SparkMaxConfig();

        globalConfig
        .smartCurrentLimit(Constants.LIMITE_CORRENTE_SPARK)
        .idleMode(IdleMode.kBrake);

        seguidorElv
        .apply(globalConfig)
        .follow(Constants.Elev_ME, true);

        seguidorManipulo1
        .apply(globalConfig)
        .follow(Constants.Inc_Up,true);

        seguidorManipulo2
        .apply(globalConfig)
        .follow(Constants.Inc_Up,false);

        seguidorElvAng
        .apply(globalConfig)
        .follow(Constants.Ang_ME, true);


        Elevator_Sub.Elevator_SPKE.configure(globalConfig, ResetMode.kResetSafeParameters, PersistMode.kPersistParameters);
        Elevator_Sub.Elevator_SPKD.configure(seguidorElv, ResetMode.kResetSafeParameters, PersistMode.kPersistParameters);
        Pivo_Sub.Mrot1.configure(globalConfig, ResetMode.kResetSafeParameters, PersistMode.kPersistParameters);
        // Mrot2 (CAN 18) nao recebia configure: ficava sem limite de 40 A e sem brake garantido.
        // Mantem a inversao que ja esta gravada no controlador para nao mudar a matematica do diferencial.
        SparkMaxConfig configMrot2 = new SparkMaxConfig();
        configMrot2
        .apply(globalConfig)
        .inverted(Pivo_Sub.Mrot2.configAccessor.getInverted());
        Pivo_Sub.Mrot2.configure(configMrot2, ResetMode.kResetSafeParameters, PersistMode.kPersistParameters);
        Angle_Sub.Angle_SPKE.configure(globalConfig, ResetMode.kResetSafeParameters, PersistMode.kPersistParameters);
        Angle_Sub.Angle_SPKD.configure(seguidorElvAng, ResetMode.kResetSafeParameters, PersistMode.kPersistParameters);
        Intake_And_OutTake_Sub.Manipulator_SPK.configure(globalConfig, ResetMode.kResetSafeParameters, PersistMode.kPersistParameters);

        // Depois do configure, para o log registrar a configuracao que ficou de fato nos SparkMax.
        energyLogger = new EnergyLogger(m_robotContainer.drivetrain);
    }

    @Override
    public void robotPeriodic() {
        m_timeAndJoystickReplay.update();
        CommandScheduler.getInstance().run();
        energyLogger.periodic();
        
        
        SmartDashboard.putNumber("encoderElev1", Elevator_Sub.Elevator_SPKE.getEncoder().getPosition());
        SmartDashboard.putNumber("encoderRot", Pivo_Sub.rotAtual);
        SmartDashboard.putNumber("encoderMangulo", Pivo_Sub.incAtual);
        SmartDashboard.putNumber("encoderManipulador", Intake_And_OutTake_Sub.Manipulator_SPK.getEncoder().getPosition());
        SmartDashboard.putNumber("corrente_manipulo", Intake_And_OutTake_Sub.Manipulator_SPK.getOutputCurrent());
        SmartDashboard.putNumber("ang_elev", Angle_Sub.encoder.get() * 360);
        
        SmartDashboard.putBoolean("fim de curso", Elevator_Sub.fim_De_Curso.get());
    
    }

    @Override
    public void disabledInit() {}

    @Override
    public void disabledPeriodic() {}

    @Override
    public void disabledExit() {}

    @Override
    public void autonomousInit() {
        m_autonomousCommand = m_robotContainer.getAutonomousCommand();

        if (m_autonomousCommand != null) {
            CommandScheduler.getInstance().schedule(m_autonomousCommand);
        }

        m_robotContainer.setAutonomousMode(true);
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

        m_robotContainer.setAutonomousMode(false);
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
    public void simulationPeriodic() {}
}
