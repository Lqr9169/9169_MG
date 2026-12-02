package frc.robot;



public class Constants
{
  public static final int Elev_ME = 13;
  public static final int Elev_MD = 14;
  public static final int Inc_Up = 17;
  public static final int Inc_Down = 18;
  public static final int Intake_Motor = 19;
  public static final int Ang_ME = 15;
  public static final int Ang_MD = 16;

  /** ID CAN do PDH (REV). 1 e o padrao de fabrica; confira no REV Hardware Client. */
  public static final int PDH_ID = 1;
  /** smartCurrentLimit aplicado a todos os SparkMax (globalConfig em Robot.robotInit). */
  public static final int LIMITE_CORRENTE_SPARK = 40;


  public static final double Elev_Tower1 = 0;
  public static final double Elev_Tower2 = -11.5;
  public static final double Elev_Tower3 = -11.5;
// max -48

  public static final double Elev_Default = -1;
  public static final double Elev_Mat1 = 0;//ok
  public static final double Elev_Mat2 = 0;//ok
  public static final double Elev_Mat3 = -26.7;//ok


  public static final double Inc_Default = 0;

  public static final double Inc_Tower1 = -42;
  public static final double Inc_Tower2 = -21.87;
  public static final double Inc_Tower3 = 0;

  public static final double Inc_Intake = 22;//ok

  public static final double Inc_Mat1 = -35.343;//ok
  public static final double Inc_Mat2 = -8.427;//ok
  public static final double Inc_Mat3 = -12;//ok



  public static final double Rot180 = 180;//ok
  public static final double Rot90 = 90;//ok
  public static final double Rot0 = 0;//ok


  public static final double Ang_Tower1 = 45;
  public static final double Ang_Tower2 = 40;
  public static final double Ang_Tower3 = 0;


  public static final double Ang_Mat1 = 67;//ok
  public static final double Ang_Mat2 = 38.7;//ok
  public static final double Ang_Mat3 = 23;//ok
  public static final double Ang_Intake = 80;//ok
  public static final double Ang_Default = 45;//ok


  public static final double Speed_Intake = 0.5;//ok
  public static final double Speed_Outtake = -0.6;//ok
  public static final double Speed_OuttakeT = -0.2;//ok
  
  public  final static double GearBoxA = 3.8095202445983887;
  public  final static double GearBoxB = 3.833329677581787; 

  public static final int Button_A = 1;
  public static final int Button_B = 2;
  public static final int Button_X = 3;
  public static final int Button_Y = 4;
  public static final int Left_Bumper = 5;
  public static final int Right_Bumper = 6;
}
