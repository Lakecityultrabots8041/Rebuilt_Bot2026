package frc.robot;

import choreo.auto.AutoFactory;
import choreo.auto.AutoRoutine;
import choreo.auto.AutoTrajectory;
import edu.wpi.first.wpilibj2.command.Commands;
import frc.robot.subsystems.drive.CommandSwerveDrivetrain;

public class AutoRoutines {

    private final AutoFactory autoFactory;
    private final CommandSwerveDrivetrain commandSwerveDrivetrain;

    public AutoRoutines(AutoFactory factory,
    CommandSwerveDrivetrain drivetrain){
        commandSwerveDrivetrain = drivetrain;
        autoFactory = factory;
    }

    public AutoRoutine Test(){
        AutoRoutine routine = autoFactory.newRoutine("Test");

        AutoTrajectory testDrive = routine.trajectory("NewPath");
               
        routine.active().onTrue(
            Commands.sequence(
                testDrive.resetOdometry(),
                testDrive.cmd()
            )
        );
        
        return routine;
    };
}
