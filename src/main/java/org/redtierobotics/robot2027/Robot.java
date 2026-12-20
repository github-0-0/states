// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package org.redtierobotics.robot2027;

import dev.doglog.DogLog;
import dev.doglog.DogLogOptions;
import org.redtierobotics.lib.subsystem.SubsystemManager;
import org.redtierobotics.robot2027.subsystems.Arm;
import org.redtierobotics.robot2027.subsystems.Elevator;
import org.redtierobotics.robot2027.subsystems.EndEffector;
import org.redtierobotics.robot2027.subsystems.Indexer;
import org.redtierobotics.robot2027.subsystems.IntakePivot;
import org.redtierobotics.robot2027.subsystems.IntakeRoller;
import org.redtierobotics.robot2027.subsystems.Superstructure;
import org.wpilib.driverstation.XboxController;
import org.wpilib.framework.TimedRobot;
import org.wpilib.tunable.Selectable;

/**
 * The methods in this class are called automatically corresponding to each mode, as described in
 * the TimedRobot documentation. If you change the name of this class or the package after creating
 * this project, you must also update the Main.java file in the project.
 */
public class Robot extends TimedRobot {
	private String autoSelected;
	private final Selectable<String> chooser = new Selectable<>();
	public static XboxController controller = new XboxController(0);

	private final SubsystemManager sm;

	/**
	 * This function is run when the robot is first started up and should be used for any
	 * initialization code.
	 */
	public Robot() {
		DogLog.setOptions(
				new DogLogOptions().withCaptureDs(true).withLogExtras(true).withNtTunables(true));

		sm = SubsystemManager.getInstance();
		sm.registerSubsystem(Arm.getInstance());
		sm.registerSubsystem(Elevator.getInstance());
		sm.registerSubsystem(EndEffector.getInstance());
		sm.registerSubsystem(Indexer.getInstance());
		sm.registerSubsystem(IntakePivot.getInstance());
		sm.registerSubsystem(IntakeRoller.getInstance());
		sm.registerSubsystem(Superstructure.getInstance());

		DogLog.log("test", "test");
		DogLog.time("Time");
	}

	/**
	 * This function is called every 20 ms, no matter the mode. Use this for items like diagnostics
	 * that you want ran during disabled, autonomous, teleoperated and utility.
	 *
	 * <p>This runs after the mode specific periodic functions, but before LiveWindow and
	 * SmartDashboard integrated updating.
	 */
	@Override
	public void robotPeriodic() {
		sm.periodic();
	}

	/**
	 * This autonomous (along with the chooser code above) shows how to select between different
	 * autonomous modes using the dashboard. The sendable chooser code works with the Java
	 * SmartDashboard. If you prefer the LabVIEW Dashboard, remove all of the chooser code and
	 * uncomment the getString line to get the auto name from the text box below the Gyro
	 *
	 * <p>You can add additional auto modes by adding additional comparisons to the switch structure
	 * below with additional strings. If using Selectable make sure to add them to the chooser code
	 * above as well.
	 */
	@Override
	public void autonomousInit() {
		autoSelected = chooser.getSelected();
		// autoSelected = SmartDashboard.getString("Auto Selector", DEFAULT_AUTO);
		System.out.println("Auto selected: " + autoSelected);
	}

	/** This function is called periodically during autonomous. */
	@Override
	public void autonomousPeriodic() {}

	/** This function is called once when teleop is enabled. */
	@Override
	public void teleopInit() {}

	/** This function is called periodically during operator control. */
	@Override
	public void teleopPeriodic() {}

	/** This function is called once when the robot is disabled. */
	@Override
	public void disabledInit() {}

	/** This function is called periodically when disabled. */
	@Override
	public void disabledPeriodic() {}

	/** This function is called once when utility mode is enabled. */
	@Override
	public void utilityInit() {}

	/** This function is called periodically during utility mode. */
	@Override
	public void utilityPeriodic() {}

	/** This function is called once when the robot is first started up. */
	@Override
	public void simulationInit() {}

	/** This function is called periodically whilst in simulation. */
	@Override
	public void simulationPeriodic() {}
}
