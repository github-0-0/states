package org.redtierobotics.lib.config;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertInstanceOf;
import static org.junit.jupiter.api.Assertions.assertSame;
import static org.junit.jupiter.api.Assertions.assertThrows;
import static org.junit.jupiter.api.Assertions.assertTrue;
import static org.wpilib.units.Units.Degrees;
import static org.wpilib.units.Units.Inches;
import static org.wpilib.units.Units.Meters;
import static org.wpilib.units.Units.PoundSquareInches;
import static org.wpilib.units.Units.Pounds;
import static org.wpilib.units.Units.Radians;

import com.ctre.phoenix6.CANBus;
import com.ctre.phoenix6.configs.FeedbackConfigs;
import com.ctre.phoenix6.configs.MotorOutputConfigs;
import com.ctre.phoenix6.configs.Slot0Configs;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.controls.DutyCycleOut;
import com.ctre.phoenix6.controls.MotionMagicVoltage;
import com.ctre.phoenix6.controls.PositionTorqueCurrentFOC;
import com.ctre.phoenix6.controls.PositionVoltage;
import com.ctre.phoenix6.controls.VelocityVoltage;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.InvertedValue;
import com.ctre.phoenix6.signals.MotorAlignmentValue;
import com.ctre.phoenix6.unmanaged.Unmanaged;
import java.util.Set;
import org.junit.jupiter.api.BeforeAll;
import org.junit.jupiter.api.Test;
import org.redtierobotics.lib.config.MechanismConfigs.ArmConfig;
import org.redtierobotics.lib.config.MechanismConfigs.ElevatorConfig;
import org.redtierobotics.lib.config.MechanismConfigs.RollerConfig;
import org.redtierobotics.lib.config.MotorConfig.MotorModel;
import org.redtierobotics.lib.io.IMotor.ControlMode;
import org.redtierobotics.lib.io.ITalonFX;
import org.redtierobotics.lib.subsystem.Subsystem;
import org.redtierobotics.lib.subsystem.TalonFxSubsystem;
import org.redtierobotics.lib.subsystem.statemachine.State;
import org.wpilib.hardware.hal.HAL;
import org.wpilib.hardware.hal.RobotMode;
import org.wpilib.simulation.DriverStationSim;

class MechanismConfigsTest {
	private static final CANBus BUS = new CANBus("Test");
	private static final double EPS = 1e-6;
	// Each test uses its own CAN IDs, since simulated devices keep their settings
	private static int nextId = 1;

	@BeforeAll
	static void initialize() {
		HAL.initialize();
	}

	@Test
	void motorSettingsAreApplied() {
		TalonFXConfiguration settings =
				new TalonFXConfiguration()
						.withSlot0(new Slot0Configs().withKP(3).withKG(0.5))
						.withFeedback(new FeedbackConfigs().withSensorToMechanismRatio(4));
		TalonFxSubsystem roller = roller(SubsystemConfig.of("Roller", motor("Roller", settings)));

		TalonFXConfiguration applied = settingsOf(leader(roller));

		assertEquals(3, applied.Slot0.kP, EPS);
		assertEquals(0.5, applied.Slot0.kG, EPS);
		assertEquals(4, applied.Feedback.SensorToMechanismRatio, EPS);
		// Not set above, so these are the defaults that the editor shows
		assertEquals(120, applied.CurrentLimits.StatorCurrentLimit, EPS);
		assertTrue(applied.CurrentLimits.StatorCurrentLimitEnable);
		assertEquals(70, applied.CurrentLimits.SupplyCurrentLimit, EPS);
		assertTrue(applied.CurrentLimits.SupplyCurrentLimitEnable);
		assertEquals(0.12, applied.MotionMagic.MotionMagicExpo_kV, EPS);
		assertEquals(0.1, applied.MotionMagic.MotionMagicExpo_kA, EPS);
	}

	@Test
	void followersFollowWithTheLeadersSettings() {
		MotorConfig leader =
				motor("Left", new TalonFXConfiguration().withSlot0(new Slot0Configs().withKP(7)));
		MotorConfig follower =
				motor("Right", new TalonFXConfiguration().withSlot0(new Slot0Configs().withKP(1)));
		roller(SubsystemConfig.of("Pair", leader).withFollower(follower, MotorAlignmentValue.Opposed));
		TalonFX device = new TalonFX(follower.id(), BUS);

		assertEquals(7, settingsOf(device).Slot0.kP, EPS);
	}

	@Test
	void followerMustBeOnTheLeadersBus() {
		MotorConfig other =
				new MotorConfig(
						"Other", MotorModel.KRAKEN_X60, 50, new CANBus("Else"), new TalonFXConfiguration());
		SubsystemConfig config = SubsystemConfig.of("Pair", motor("Leader"));

		assertThrows(
				IllegalArgumentException.class,
				() -> config.withFollower(other, MotorAlignmentValue.Aligned));
	}

	@Test
	void elevatorSetpointsAreHeightsInTheUnitBasis() {
		TalonFxSubsystem elevator =
				elevator(
						SubsystemConfig.of("Elevator", motor("Elevator"))
								.withUnits(UnitBasis.IN)
								.withSubstates(
										SubstateConfig.of("Up", ControlMode.POSITION_VOLTAGE_TRAPEZOIDAL, 10),
										SubstateConfig.of("Rising", ControlMode.VELOCITY_VOLTAGE, 10)));

		enter(elevator, "Up");
		var up = assertInstanceOf(MotionMagicVoltage.class, leader(elevator).getAppliedControl());
		// 10 inches on a sprocket with a radius of 2 inches is 5 radians
		assertEquals(5 / (2 * Math.PI), up.Position, EPS);

		enter(elevator, "Rising");
		var rising = assertInstanceOf(VelocityVoltage.class, leader(elevator).getAppliedControl());
		assertEquals(5 / (2 * Math.PI), rising.Velocity, EPS);
	}

	@Test
	void rotationalSetpointsUseTheUnitBasis() {
		assertEquals(90, UnitBasis.DEG.toAngle(90, null).in(Degrees), EPS);
		assertEquals(360, UnitBasis.ROT.toAngle(1, null).in(Degrees), EPS);
		assertEquals(360, UnitBasis.ROT_RPM.toAngle(1, null).in(Degrees), EPS);
		// 60 rpm is one turn per second
		assertEquals(
				UnitBasis.ROT.toVelocity(1, null).baseUnitMagnitude(),
				UnitBasis.ROT_RPM.toVelocity(60, null).baseUnitMagnitude(),
				EPS);
		assertEquals(2, UnitBasis.CM.toAngle(200, Meters.of(1)).in(Radians), EPS);
	}

	@Test
	void linearUnitsNeedASprocket() {
		RollerConfig config =
				new RollerConfig(
						SubsystemConfig.of("Roller", motor("Roller")).withUnits(UnitBasis.M),
						PoundSquareInches.of(1));

		assertThrows(IllegalArgumentException.class, config::createSubsystem);
	}

	@Test
	void focFeedforwardAndSlotAreApplied() {
		TalonFxSubsystem arm =
				arm(
						SubsystemConfig.of("Arm", motor("Arm"))
								.withUnits(UnitBasis.DEG)
								.withSubstates(
										SubstateConfig.of("Volts", ControlMode.POSITION_VOLTAGE, 90)
												.withFoc(false)
												.withFeedforward(1.5)
												.withSlot(2),
										SubstateConfig.of("Amps", ControlMode.POSITION_CURRENT, 45)
												.withFeedforward(6)
												.withSlot(1),
										SubstateConfig.of("Duty", ControlMode.DUTY_CYCLE, 0.25).withFoc(false)));

		enter(arm, "Volts");
		var volts = assertInstanceOf(PositionVoltage.class, leader(arm).getAppliedControl());
		assertEquals(0.25, volts.Position, EPS);
		assertFalse(volts.EnableFOC);
		assertEquals(1.5, volts.FeedForward, EPS);
		assertEquals(2, volts.Slot);

		enter(arm, "Amps");
		var amps = assertInstanceOf(PositionTorqueCurrentFOC.class, leader(arm).getAppliedControl());
		assertEquals(6, amps.FeedForward, EPS);
		assertEquals(1, amps.Slot);

		enter(arm, "Duty");
		var duty = assertInstanceOf(DutyCycleOut.class, leader(arm).getAppliedControl());
		assertEquals(0.25, duty.Output, EPS);
		assertFalse(duty.EnableFOC);
	}

	@Test
	void optionsDoNotLeakIntoTheNextSubstate() {
		TalonFxSubsystem arm =
				arm(
						SubsystemConfig.of("Arm", motor("Arm"))
								.withSubstates(
										SubstateConfig.of("Special", ControlMode.POSITION_VOLTAGE, 1)
												.withFoc(false)
												.withFeedforward(1.5)
												.withSlot(2),
										SubstateConfig.of("Plain", ControlMode.POSITION_VOLTAGE, 0)));

		enter(arm, "Special");
		enter(arm, "Plain");

		var plain = assertInstanceOf(PositionVoltage.class, leader(arm).getAppliedControl());
		assertTrue(plain.EnableFOC);
		assertEquals(0, plain.FeedForward, EPS);
		assertEquals(0, plain.Slot);
	}

	@Test
	void customSubstateIsBuiltForTheSubsystem() {
		TalonFxSubsystem arm =
				arm(
						SubsystemConfig.of("Arm", motor("Arm"))
								.withSubstates(SubstateConfig.custom("Wiggle", Wiggle::new)));

		State wiggle = arm.getSubstate("Wiggle");

		assertInstanceOf(Wiggle.class, wiggle);
		assertSame(arm, wiggle.getSubsystem());
		assertEquals(Set.of(wiggle), arm.getSubstates());
	}

	@Test
	void unknownAndDuplicateSubstatesAreRejected() {
		TalonFxSubsystem arm = arm(SubsystemConfig.of("Arm", motor("Arm")));
		assertThrows(IllegalArgumentException.class, () -> arm.getSubstate("Missing"));

		assertThrows(
				IllegalArgumentException.class,
				() ->
						SubsystemConfig.of("Arm", motor("Arm"))
								.withSubstates(SubstateConfig.neutral("Off"), SubstateConfig.neutral("Off")));
	}

	@Test
	void simulationRespectsTheMotorDirection() throws InterruptedException {
		TalonFXConfiguration settings =
				new TalonFXConfiguration()
						.withMotorOutput(
								new MotorOutputConfigs().withInverted(InvertedValue.Clockwise_Positive))
						.withFeedback(new FeedbackConfigs().withSensorToMechanismRatio(5));
		SubsystemConfig base =
				SubsystemConfig.of("Inverted", motor("Inverted", settings))
						.withSubstates(SubstateConfig.of("Up", ControlMode.VOLTAGE, 6));
		TalonFxSubsystem alone = elevator(base);
		TalonFxSubsystem pair =
				elevator(
						SubsystemConfig.of("InvertedPair", motor("Left", settings))
								.withFollower(motor("Right"), MotorAlignmentValue.Opposed)
								.withSubstates(SubstateConfig.of("Up", ControlMode.VOLTAGE, 6)));
		enter(alone, "Up");
		enter(pair, "Up");

		// Motors only get a voltage while the robot is enabled
		DriverStationSim.setDsAttached(true);
		DriverStationSim.setRobotMode(RobotMode.TELEOPERATED);
		DriverStationSim.setEnabled(true);
		try {
			for (int i = 0; i < 50; i++) {
				DriverStationSim.notifyNewData();
				Unmanaged.feedEnable(100);
				Thread.sleep(20);
			}
		} finally {
			DriverStationSim.setEnabled(false);
			DriverStationSim.notifyNewData();
		}

		// Both start at the bottom, so a wrong direction would hold them there
		assertTrue(alone.motor.getPosition().in(Radians) > 1, "alone " + alone.motor.getPosition());
		assertTrue(pair.motor.getPosition().in(Radians) > 1, "pair " + pair.motor.getPosition());
	}

	private record Wiggle(TalonFxSubsystem subsystem) implements State {
		@Override
		public Subsystem getSubsystem() {
			return subsystem;
		}

		@Override
		public String getName() {
			return "Wiggle";
		}
	}

	private static MotorConfig motor(String name) {
		return motor(name, new TalonFXConfiguration());
	}

	private static MotorConfig motor(String name, TalonFXConfiguration settings) {
		return new MotorConfig(name, MotorModel.KRAKEN_X60, nextId++, BUS, settings);
	}

	private static TalonFxSubsystem roller(SubsystemConfig config) {
		return new RollerConfig(config, PoundSquareInches.of(1)).createSubsystem();
	}

	private static TalonFxSubsystem arm(SubsystemConfig config) {
		return new ArmConfig(
						config, Degrees.of(-180), Degrees.of(180), Inches.of(6), PoundSquareInches.of(100))
				.createSubsystem();
	}

	private static TalonFxSubsystem elevator(SubsystemConfig config) {
		return new ElevatorConfig(config, Inches.of(2), Inches.of(0), Inches.of(60), Pounds.of(10))
				.createSubsystem();
	}

	private static void enter(TalonFxSubsystem subsystem, String substate) {
		subsystem.getSubstate(substate).onEnter(subsystem);
	}

	private static TalonFX leader(TalonFxSubsystem subsystem) {
		return ((ITalonFX) subsystem.motor).getMotor();
	}

	private static TalonFXConfiguration settingsOf(TalonFX motor) {
		TalonFXConfiguration settings = new TalonFXConfiguration();
		assertTrue(motor.getConfigurator().refresh(settings).isOK());
		return settings;
	}
}
