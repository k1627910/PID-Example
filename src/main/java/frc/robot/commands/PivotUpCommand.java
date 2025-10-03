package frc.robot.commands;

import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.subsystems.PivotSubsystem;

public class PivotUpCommand extends Command{
    private static PivotSubsystem pivotSubsystem;

    public PivotUpCommand(PivotSubsystem pivotSubsystem){
        this.pivotSubsystem = pivotSubsystem;
    }

    @Override
    public void execute(){
        pivotSubsystem.setSetpoint(45);
    }
}
