package org.redtierobotics.robot2027;

import static org.wpilib.units.Units.Degrees;
import static org.wpilib.units.Units.Inches;
import static org.wpilib.units.Units.Meters;
import static org.wpilib.units.Units.PoundSquareInches;
import static org.wpilib.units.Units.Pounds;
import static org.wpilib.units.Units.Radians;

import com.ctre.phoenix6.configs.CurrentLimitsConfigs;
import com.ctre.phoenix6.configs.FeedbackConfigs;
import com.ctre.phoenix6.configs.MotionMagicConfigs;
import com.ctre.phoenix6.configs.MotorOutputConfigs;
import com.ctre.phoenix6.configs.Slot0Configs;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.configs.VoltageConfigs;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.GravityTypeValue;
import com.ctre.phoenix6.signals.InvertedValue;
import com.ctre.phoenix6.signals.MotorAlignmentValue;
import org.redtierobotics.lib.config.MechanismConfigs.ArmConfig;
import org.redtierobotics.lib.config.MechanismConfigs.ElevatorConfig;
import org.redtierobotics.lib.config.MechanismConfigs.RollerConfig;
import org.redtierobotics.lib.io.IMotor;
import org.redtierobotics.lib.io.ITalonFXWithFollowers.TalonFXFollower;
import org.redtierobotics.lib.subsystem.TalonFxSubsystem;
import org.redtierobotics.lib.util.CtreUtil;
import org.wpilib.math.system.DCMotor;
import org.wpilib.units.measure.Angle;
import org.wpilib.units.measure.Distance;

/** Creates the robot's mechanisms, with their motor configuration and simulation. */
public class Mechanisms {
	public static final ArmConfig ARM =
			new ArmConfig(
					50, Degrees.of(-180), Degrees.of(180), Inches.of(12), PoundSquareInches.of(100));
	public static final ArmConfig INTAKE_PIVOT =
			new ArmConfig(50, Degrees.of(-180), Degrees.of(180), Inches.of(6), PoundSquareInches.of(100));
	public static final ElevatorConfig ELEVATOR =
			new ElevatorConfig(5, Inches.of(1), Inches.of(0), Inches.of(60), Pounds.of(10));
	public static final RollerConfig END_EFFECTOR =
			new RollerConfig(2.5, PoundSquareInches.of(0.05));
	public static final RollerConfig INDEXER = new RollerConfig(1, PoundSquareInches.of(0.5));
	public static final RollerConfig INTAKE_ROLLER = new RollerConfig(1, PoundSquareInches.of(0.5));

	public static TalonFxSubsystem arm() {
		TalonFX motor = Ports.ARM.getTalonFX();
		IMotor io =
				IMotor.getTalonFxIo(
						motor, "Arm", ARM.getSim(ARM.minAngle(), DCMotor.getKrakenX60(1)));
		CtreUtil.applyConfiguration(
				motor,
				positionConfig(ARM.gearRatio())
						.withSlot0(
								new Slot0Configs()
										.withKP(20.0)
										.withKG(0.1)
										.withGravityType(GravityTypeValue.Arm_Cosine)));
		return new TalonFxSubsystem("Arm", io);
	}

	public static TalonFxSubsystem intakePivot() {
		TalonFX motor = Ports.INTAKE_PIVOT.getTalonFX();
		IMotor io =
				IMotor.getTalonFxIo(
						motor,
						"IntakePivot",
						INTAKE_PIVOT.getSim(INTAKE_PIVOT.minAngle(), DCMotor.getKrakenX60(1)));
		CtreUtil.applyConfiguration(
				motor,
				positionConfig(INTAKE_PIVOT.gearRatio())
						.withSlot0(
								new Slot0Configs()
										.withKP(20.0)
										.withKD(1.0)
										.withGravityType(GravityTypeValue.Arm_Cosine)));
		return new TalonFxSubsystem("IntakePivot", io);
	}

	public static TalonFxSubsystem elevator() {
		TalonFX left = Ports.ELEVATOR_LEFT.getTalonFX();
		TalonFX right = Ports.ELEVATOR_RIGHT.getTalonFX();
		IMotor io =
				IMotor.getTalonFxIo(
						left,
						"Elevator",
						ELEVATOR.getSim(ELEVATOR.minHeight(), DCMotor.getKrakenX60(2)),
						new TalonFXFollower(right, MotorAlignmentValue.Opposed, "Right"));
		TalonFXConfiguration config =
				positionConfig(ELEVATOR.gearRatio())
						.withSlot0(
								new Slot0Configs()
										.withKP(10.0)
										.withKD(0.1)
										.withKG(0.3)
										.withGravityType(GravityTypeValue.Elevator_Static));
		CtreUtil.applyConfiguration(left, config);
		// The right motor follows the left one, so only its limits matter
		CtreUtil.applyConfiguration(right, config);
		return new TalonFxSubsystem("Elevator", io);
	}

	public static TalonFxSubsystem endEffector() {
		return roller(Ports.END_EFFECTOR, "EndEffector", END_EFFECTOR, 1.0);
	}

	public static TalonFxSubsystem indexer() {
		return roller(Ports.INDEXER, "Indexer", INDEXER, 0.1);
	}

	public static TalonFxSubsystem intakeRoller() {
		return roller(Ports.INTAKE_ROLLER, "IntakeRoller", INTAKE_ROLLER, 0.3);
	}

	/** Converts an elevator height to the sprocket angle that the motor is controlled with. */
	public static Angle elevatorAngle(Distance height) {
		return Radians.of(height.in(Meters) / ELEVATOR.sprocketRadius().in(Meters));
	}

	/** Converts a sprocket angle back to an elevator height. */
	public static Distance elevatorHeight(Angle angle) {
		return Meters.of(angle.in(Radians) * ELEVATOR.sprocketRadius().in(Meters));
	}

	private static TalonFxSubsystem roller(Ports port, String key, RollerConfig config, double kP) {
		TalonFX motor = port.getTalonFX();
		IMotor io = IMotor.getTalonFxIo(motor, key, config.getSim(DCMotor.getKrakenX44(1)));
		CtreUtil.applyConfiguration(
				motor,
				baseConfig(config.gearRatio())
						.withSlot0(new Slot0Configs().withKP(kP))
						.withMotorOutput(
								new MotorOutputConfigs().withInverted(InvertedValue.CounterClockwise_Positive)));
		return new TalonFxSubsystem(key, io);
	}

	private static TalonFXConfiguration positionConfig(double gearRatio) {
		return baseConfig(gearRatio)
				.withMotionMagic(
						new MotionMagicConfigs()
								.withMotionMagicAcceleration(gearRatio * 5)
								.withMotionMagicCruiseVelocity(gearRatio * 2)
								.withMotionMagicJerk(gearRatio * 10));
	}

	private static TalonFXConfiguration baseConfig(double gearRatio) {
		return new TalonFXConfiguration()
				.withCurrentLimits(
						new CurrentLimitsConfigs()
								.withStatorCurrentLimit(40)
								.withSupplyCurrentLimit(30)
								.withStatorCurrentLimitEnable(true)
								.withSupplyCurrentLimitEnable(true))
				.withVoltage(
						new VoltageConfigs().withPeakForwardVoltage(12.0).withPeakReverseVoltage(-12.0))
				.withFeedback(new FeedbackConfigs().withSensorToMechanismRatio(gearRatio));
	}
}
