package org.redtierobotics.robot2027;

import static org.wpilib.units.Units.Amps;
import static org.wpilib.units.Units.Centimeters;
import static org.wpilib.units.Units.Degrees;
import static org.wpilib.units.Units.Inches;
import static org.wpilib.units.Units.Meters;
import static org.wpilib.units.Units.RotationsPerSecond;
import static org.wpilib.units.Units.Seconds;
import static org.wpilib.units.Units.Value;

import com.ctre.phoenix6.hardware.CANrange;
import java.util.Set;
import org.redtierobotics.lib.io.IMotor.ControlMode;
import org.redtierobotics.lib.subsystem.TalonFxSubsystem;
import org.redtierobotics.lib.subsystem.statemachine.SmDecision;
import org.redtierobotics.lib.subsystem.statemachine.SmTrigger;
import org.redtierobotics.lib.subsystem.statemachine.State;
import org.redtierobotics.lib.subsystem.statemachine.StateMachine;
import org.redtierobotics.lib.subsystem.statemachine.Substates;
import org.redtierobotics.lib.subsystem.statemachine.Superstate;
import org.wpilib.framework.RobotBase;
import org.wpilib.smartdashboard.Mechanism2d;
import org.wpilib.smartdashboard.MechanismLigament2d;
import org.wpilib.telemetry.Telemetry;

public class Superstructure {
	public final TalonFxSubsystem arm = Mechanisms.arm();
	public final TalonFxSubsystem elevator = Mechanisms.elevator();
	public final TalonFxSubsystem endEffector = Mechanisms.endEffector();
	public final TalonFxSubsystem indexer = Mechanisms.indexer();
	public final TalonFxSubsystem intakePivot = Mechanisms.intakePivot();
	public final TalonFxSubsystem intakeRoller = Mechanisms.intakeRoller();
	private final CANrange indexerSensor = Ports.INDEXER_SENSOR.getCANrange();

	public final StateMachine sm = new StateMachine("Superstructure");

	private final Superstate idle;
	private final Superstate intaking1;
	private final Superstate intaking2;
	private final Superstate waitForPiece;
	private final Superstate stowPiece2;
	private final Superstate score;

	private final Mechanism2d mechanism = new Mechanism2d(1, 3);
	private final MechanismLigament2d elevatorLigament = new MechanismLigament2d("elevator", 0, 90);
	private final MechanismLigament2d armLigament =
			new MechanismLigament2d("arm", Inches.of(24).in(Meters), 0);
	private final MechanismLigament2d intakeLigament =
			new MechanismLigament2d("intake", Inches.of(12).in(Meters), 0);

	Superstructure() {
		// Substates
		State armOff = offState(arm);
		State elevatorOff = offState(elevator);
		State endEffectorOff = offState(endEffector);
		State indexerOff = offState(indexer);
		State pivotOff = offState(intakePivot);
		State rollerOff = offState(intakeRoller);

		State armHome = armState(0, "Home");
		State armDown = armState(-180, "Down");
		State armPreScore = armState(45, "PreScore");
		State armScore = armState(60, "Score");

		State elevatorHome = elevatorState(0, "Home");
		State elevatorGrab = elevatorState(24, "Grab");
		State elevatorIntake = elevatorState(26, "Intake");
		State elevatorPreScore = elevatorState(60, "PreScore");
		State elevatorScore = elevatorState(55, "Score");

		State endEffectorStop = rollerState(endEffector, 0, "Stop");
		State endEffectorGrab = rollerState(endEffector, 5, "Grab");
		State endEffectorEject = rollerState(endEffector, -5, "Eject");

		State indexerStop = rollerState(indexer, 0, "Stop");
		State indexerIndex = rollerState(indexer, 10, "Index");

		State pivotHome = pivotState(110, "Home");
		State pivotDown = pivotState(0, "Down");

		State rollerStop = rollerState(intakeRoller, 0, "Stop");
		State rollerIntake = rollerState(intakeRoller, 20, "Intake");

		sm.registerSubsystem(arm, Set.of(armOff, armHome, armDown, armPreScore, armScore))
				.registerSubsystem(
						elevator,
						Set.of(
								elevatorOff,
								elevatorHome,
								elevatorGrab,
								elevatorIntake,
								elevatorPreScore,
								elevatorScore))
				.registerSubsystem(
						endEffector,
						Set.of(endEffectorOff, endEffectorStop, endEffectorGrab, endEffectorEject))
				.registerSubsystem(indexer, Set.of(indexerOff, indexerStop, indexerIndex))
				.registerSubsystem(intakePivot, Set.of(pivotOff, pivotHome, pivotDown))
				.registerSubsystem(intakeRoller, Set.of(rollerOff, rollerStop, rollerIntake));

		// Superstates
		// Nothing is powered until the first goal, so enabling the robot does not move it
		Superstate off =
				superstate(
						"Off", armOff, elevatorOff, endEffectorOff, indexerOff, pivotOff, rollerOff);
		idle =
				superstate(
						"Default", armHome, elevatorHome, endEffectorStop, indexerIndex, pivotHome, rollerStop);
		intaking1 =
				superstate(
						"Intaking1",
						armHome, elevatorIntake, endEffectorStop, indexerIndex, pivotDown, rollerIntake);
		intaking2 =
				superstate(
						"Intaking2",
						armDown, elevatorIntake, endEffectorStop, indexerIndex, pivotDown, rollerIntake);
		waitForPiece =
				superstate(
						"WaitForPiece",
						armDown, elevatorIntake, endEffectorStop, indexerIndex, pivotDown, rollerIntake);
		// Brings the arm home before the elevator goes down
		Superstate cancelIntake =
				superstate(
						"CancelIntake",
						armHome, elevatorIntake, endEffectorStop, indexerIndex, pivotDown, rollerStop);
		Superstate grabPiece =
				superstate(
						"GrabPiece",
						armDown, elevatorGrab, endEffectorGrab, indexerStop, pivotHome, rollerStop);
		Superstate stowPiece1 =
				superstate(
						"StowPiece1",
						armHome, elevatorIntake, endEffectorGrab, indexerIndex, pivotHome, rollerStop);
		stowPiece2 =
				superstate(
						"StowPiece2",
						armHome, elevatorHome, endEffectorStop, indexerIndex, pivotHome, rollerStop);
		Superstate preScore =
				superstate(
						"PreScore",
						armPreScore, elevatorPreScore, endEffectorStop, indexerIndex, pivotHome, rollerStop);
		score =
				superstate(
						"Score",
						armScore, elevatorScore, endEffectorEject, indexerIndex, pivotHome, rollerStop);

		// Decisions, opened by the state machine when they lead to its goal
		SmDecision wakeUp = SmDecision.named("Wake up");
		SmDecision startIntake = SmDecision.named("Start intake");
		SmDecision stopIntake = SmDecision.named("Stop intake");
		SmDecision startScore = SmDecision.named("Start score");

		// Triggers
		SmTrigger pieceIndexed =
				new SmTrigger(this::pieceIndexed, "Piece indexed").debounce(Seconds.of(0.1));
		SmTrigger pieceInEndEffector =
				new SmTrigger(this::pieceInEndEffector, "Piece in end effector").debounce(Seconds.of(0.1));
		SmTrigger atTarget = new SmTrigger(this::atTarget, "At target").debounce(Seconds.of(0.1));

		// Transitions. If several from one state are true at once, the first one registered wins.
		sm.registerTransition(off, wakeUp, idle)
				.registerTransition(idle, startIntake, intaking1)
				.registerTransition(intaking1, stopIntake, idle)
				.registerTransition(intaking1, atTarget, intaking2)
				.registerTransition(intaking2, stopIntake, cancelIntake)
				.registerTransition(intaking2, atTarget, waitForPiece)
				.registerTransition(waitForPiece, stopIntake, cancelIntake)
				.registerTransition(waitForPiece, pieceIndexed, grabPiece)
				.registerTransition(cancelIntake, atTarget, idle)
				.registerTransition(grabPiece, pieceInEndEffector, stowPiece1)
				.registerTransition(stowPiece1, atTarget, stowPiece2)
				.registerTransition(stowPiece2, startScore, preScore)
				.registerTransition(preScore, atTarget, score)
				.registerTransition(score, atTarget, idle)
				.setDefault(off);

		mechanism.getRoot("root", Inches.of(12).in(Meters), 0).append(elevatorLigament);
		elevatorLigament.append(armLigament);
		mechanism.getRoot("intakeroot", Inches.of(24).in(Meters), 0).append(intakeLigament);
	}

	/** Picks up a piece and holds it. */
	public void intake() {
		sm.setTarget(stowPiece2);
	}

	/** Scores the held piece, then goes back to the default position. Without one, intakes one first. */
	public void score() {
		sm.setTarget(score);
	}

	/** Stops waiting for a piece. Does nothing once a piece is being grabbed or held. */
	public void cancelIntake() {
		Superstate state = sm.getState();
		if (state == idle || state == intaking1 || state == intaking2 || state == waitForPiece) {
			sm.setTarget(idle);
		}
	}

	/** Hold B to intake, press A to score a held piece. Call this in teleop only. */
	public void teleopControls() {
		if (Robot.controller.getBButton()) {
			intake();
		} else {
			cancelIntake();
		}

		if (Robot.controller.getAButton() && sm.getState() == stowPiece2) {
			score();
		}
	}

	public void periodic() {
		sm.periodic();

		// Once scoring, this goal is done. Keeping it would start the next intake automatically.
		if (sm.getState() == score && sm.getTarget() == score) {
			sm.setTarget(idle);
		}
	}

	private Superstate superstate(String name, State... substates) {
		return sm.createSuperstate(Substates.of(substates), name);
	}

	private static State offState(TalonFxSubsystem subsystem) {
		return subsystem.getControlModeState(ControlMode.NEUTRAL, Value.of(0), "Off");
	}

	private State armState(double degrees, String name) {
		return arm.getControlModeState(
				ControlMode.POSITION_VOLTAGE_TRAPEZOIDAL, Degrees.of(degrees), name);
	}

	private State elevatorState(double inches, String name) {
		return elevator.getControlModeState(
				ControlMode.POSITION_VOLTAGE_TRAPEZOIDAL,
				Mechanisms.elevatorAngle(Inches.of(inches)),
				name);
	}

	private State pivotState(double degrees, String name) {
		return intakePivot.getControlModeState(
				ControlMode.POSITION_VOLTAGE, Degrees.of(degrees), name);
	}

	private static State rollerState(TalonFxSubsystem roller, double rps, String name) {
		return roller.getControlModeState(
				ControlMode.VELOCITY_VOLTAGE, RotationsPerSecond.of(rps), name);
	}

	private boolean armAtTarget() {
		return arm.motor.positionIsNear(Degrees.of(3));
	}

	private boolean elevatorAtTarget() {
		return elevator.motor.positionIsNear(Mechanisms.elevatorAngle(Centimeters.of(0.5)));
	}

	/** The indexer and intake roller are left out, since their speed does not matter. */
	private boolean atTarget() {
		return armAtTarget()
				&& elevatorAtTarget()
				&& (endEffector.motor.velocityIsNear(RotationsPerSecond.of(0.5)) || pieceInEndEffector())
				&& intakePivot.motor.positionIsNear(Degrees.of(3));
	}

	private boolean pieceIndexed() {
		return indexerSensor.getDistance().getValue().lt(Inches.of(0.5));
	}

	/** A held piece stalls the end effector. The simulation has no pieces, so it assumes success. */
	private boolean pieceInEndEffector() {
		return RobotBase.isReal()
				? !endEffector.motor.velocityIsNear(RotationsPerSecond.of(0.4))
						&& endEffector.motor.getCurrent().gt(Amps.of(20))
				: armAtTarget() && elevatorAtTarget();
	}

	public void log() {
		sm.log();

		elevatorLigament.setLength(
				Mechanisms.elevatorHeight(elevator.motor.getPosition()).in(Meters));
		armLigament.setAngle(arm.motor.getPosition().in(Degrees));
		intakeLigament.setAngle(intakePivot.motor.getPosition().in(Degrees));
		Telemetry.log("m2d", mechanism);
	}
}
