package frc.robot;

import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.GenericHID;
import edu.wpi.first.wpilibj2.command.button.Trigger;

/** Controle do piloto: funciona com PS5 ou Xbox, detectado automaticamente. */
public class ControlePiloto {

    private final GenericHID hid;

    public ControlePiloto(int porta) {
        hid = new GenericHID(porta);
    }

    /** Consultado a cada leitura, então dá para trocar de controle sem reiniciar o código. */
    public boolean isXbox() {
        return DriverStation.getJoystickIsXbox(hid.getPort());
    }

    // EIXOS //
    public double getLeftX() {
        return hid.getRawAxis(0);
    }

    public double getLeftY() {
        return hid.getRawAxis(1);
    }

    public double getRightX() {
        return hid.getRawAxis(isXbox() ? 4 : 2);
    }

    // GATILHOS (0 = solto, 1 = todo apertado) //
    public double getLeftTriggerAxis() {
        return hid.getRawAxis(isXbox() ? 2 : 3);
    }

    public double getRightTriggerAxis() {
        return hid.getRawAxis(isXbox() ? 3 : 4);
    }

    public Trigger leftTrigger() {
        return new Trigger(() -> getLeftTriggerAxis() > 0.5);
    }

    public Trigger rightTrigger() {
        return new Trigger(() -> getRightTriggerAxis() > 0.5);
    }

    // BOTÕES (mesma posição física nos dois controles) //
    private Trigger botao(int ps5, int xbox) {
        return new Trigger(() -> hid.getRawButton(isXbox() ? xbox : ps5));
    }

    public Trigger a()        { return botao(2, 1); }   // Xbox: A
    public Trigger b()        { return botao(3, 2); }   // Xbox: B
    public Trigger x()        { return botao(1, 3); }   // Xbox: X
    public Trigger y()        { return botao(4, 4); }   // Xbox: Y
    public Trigger leftBumper() { return botao(5, 5); }   // Xbox: LB
    public Trigger rightBumper(){ return botao(6, 6); }   // Xbox: RB
    public Trigger back()     { return botao(9, 7); }   // Xbox: Back
    public Trigger start()    { return botao(10, 8); }  // Xbox: Start

    public Trigger povRight() {
        return new Trigger(() -> hid.getPOV() == 90);
    }
}
