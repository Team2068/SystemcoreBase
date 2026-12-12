package first.robot;

import org.wpilib.command2.Command;
import org.wpilib.command2.PrintCommand;
import org.wpilib.telemetry.Telemetry;
import org.wpilib.tunable.Selectable;

import com.pathplanner.lib.auto.AutoBuilder;
import com.pathplanner.lib.auto.NamedCommands;
import com.reduxrobotics.canand.CanandEventLoop;

import first.robot.commands.DriveCommand;
import first.robot.subsystems.Swerve;
import first.robot.utility.AutomatedController;
import first.robot.utility.Util;

public class RobotContainer {
  // Subsystems
  public final Swerve chassis = new Swerve();

  // IO and Auton
  public final AutomatedController main;
  private Selectable<Command> auto_selector;
  Command current_auto = new PrintCommand("");
  final Selectable<Integer> driver_selector = new Selectable<Integer>();

  public RobotContainer() {
    CanandEventLoop.getInstance();
    main = new AutomatedController(0, this);

    auto_selector = AutoBuilder.buildAutoChooser();
    auto_selector.onChange((command) -> {
      current_auto = command;
    });

    Telemetry.log("Autos", auto_selector);
    Telemetry.log("Main-Controller Mode", main.selector);

    Telemetry.log("Driver", driver_selector);
    chassis.setDefaultCommand(new DriveCommand(this, main.controller));
  }

  public void configureAuton() {
    NamedCommands.registerCommand("SyncEncoders", Util.Do(chassis::syncEncoders));
  }

  public Command getAutonomousCommand() {
    return auto_selector.getSelected();
  }
}
