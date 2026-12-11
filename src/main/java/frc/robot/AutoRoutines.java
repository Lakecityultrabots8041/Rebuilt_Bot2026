package frc.robot;



import choreo.auto.AutoFactory;
import choreo.auto.AutoRoutine;
import choreo.auto.AutoTrajectory;
import edu.wpi.first.wpilibj2.command.Commands;
import frc.robot.subsystems.drive.CommandSwerveDrivetrain;
import frc.robot.commands.ShooterCommands;
import frc.robot.commands.Limelight_Move;
import frc.robot.subsystems.vision.LimelightSubsystem;
import frc.robot.subsystems.vision.VisionConstants;
import frc.robot.subsystems.shoot.ShooterSubsystem;
import frc.robot.RobotContainer;

@SuppressWarnings("unused")

public class AutoRoutines {

    private final AutoFactory autoFactory;
    private final CommandSwerveDrivetrain commandSwerveDrivetrain;
    private final ShooterSubsystem shooterSubsystem;
    private final Limelight_Move limelight_Move;
    private final RobotContainer robotcontainer;

   

    public AutoRoutines(AutoFactory factory,
    CommandSwerveDrivetrain drivetrain, ShooterSubsystem shooter, Limelight_Move limelight, RobotContainer robot){
        commandSwerveDrivetrain = drivetrain;
        shooterSubsystem = shooter;
        autoFactory = factory;
        limelight_Move = limelight;
        robotcontainer = robot;
    }

    public AutoRoutine Test(){
        AutoRoutine routine = autoFactory.newRoutine("Test");

        AutoTrajectory Ctr_To_Shoot = routine.trajectory("Ctr_To_Shoot",0);
        AutoTrajectory Shoot_To_Depot = routine.trajectory("Shoot_To_Depot",0);
        AutoTrajectory Intake_Depot = routine.trajectory("Intake_Depot",0);
        AutoTrajectory Depot_To_Shoot = routine.trajectory("Depot_To_Shoot", 0);
               
        routine.active().onTrue(
            Commands.sequence(
                Ctr_To_Shoot.resetOdometry(),
                Ctr_To_Shoot.cmd(),
                Shoot_To_Depot.cmd(),
                Intake_Depot.cmd(),
                Depot_To_Shoot.cmd()
                
                )

            );
        
        return routine;
    };
}
