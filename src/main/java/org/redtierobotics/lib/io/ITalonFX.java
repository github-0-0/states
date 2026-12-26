package org.redtierobotics.lib.io;

import static org.wpilib.units.Units.Amps;
import static org.wpilib.units.Units.Degrees;
import static org.wpilib.units.Units.DegreesPerSecond;
import static org.wpilib.units.Units.Volts;

import com.ctre.phoenix6.BaseStatusSignal;
import com.ctre.phoenix6.StatusSignal;
import com.ctre.phoenix6.controls.DutyCycleOut;
import com.ctre.phoenix6.controls.MotionMagicExpoTorqueCurrentFOC;
import com.ctre.phoenix6.controls.MotionMagicExpoVoltage;
import com.ctre.phoenix6.controls.MotionMagicTorqueCurrentFOC;
import com.ctre.phoenix6.controls.MotionMagicVelocityTorqueCurrentFOC;
import com.ctre.phoenix6.controls.MotionMagicVelocityVoltage;
import com.ctre.phoenix6.controls.MotionMagicVoltage;
import com.ctre.phoenix6.controls.NeutralOut;
import com.ctre.phoenix6.controls.PositionTorqueCurrentFOC;
import com.ctre.phoenix6.controls.PositionVoltage;
import com.ctre.phoenix6.controls.TorqueCurrentFOC;
import com.ctre.phoenix6.controls.VelocityTorqueCurrentFOC;
import com.ctre.phoenix6.controls.VelocityVoltage;
import com.ctre.phoenix6.controls.VoltageOut;
import com.ctre.phoenix6.hardware.TalonFX;
import dev.doglog.DogLog;
import org.wpilib.system.Notifier;
import org.wpilib.units.measure.Angle;
import org.wpilib.units.measure.AngularVelocity;
import org.wpilib.units.measure.Current;
import org.wpilib.units.measure.Temperature;
import org.wpilib.units.measure.Voltage;

public class ITalonFX implements IMotor {
	public final String key;
	protected String positionKey;
	protected String velocityKey;
	protected String voltageKey;
	protected String statorCurrentKey;
	protected String supplyCurrentKey;
	protected String torqueCurrentKey;
	protected String temperatureKey;
	protected String controlRequestKey;

	protected TalonFX motor;

	protected Angle targetPosition = Degrees.of(0);
	protected AngularVelocity targetVelocity = DegreesPerSecond.of(0);

	protected RunMode mode = RunMode.VOLTAGE;
	protected NeutralOut neutralOut = new NeutralOut();
	protected DutyCycleOut dutyCycleOut = new DutyCycleOut(0.0);
	protected VoltageOut voltageOut = new VoltageOut(0.0);
	protected PositionVoltage positionVoltage = new PositionVoltage(0.0);
	protected VelocityVoltage velocityVoltage = new VelocityVoltage(0.0);
	protected PositionTorqueCurrentFOC positionTorqueCurrentFOC = new PositionTorqueCurrentFOC(0.0);
	protected VelocityTorqueCurrentFOC velocityTorqueCurrentFOC = new VelocityTorqueCurrentFOC(0.0);
	protected MotionMagicVoltage motionMagicVoltage = new MotionMagicVoltage(0.0);
	protected MotionMagicVelocityVoltage motionMagicVelocityVoltage =
			new MotionMagicVelocityVoltage(0.0);
	protected MotionMagicTorqueCurrentFOC motionMagicTorqueCurrentFOC =
			new MotionMagicTorqueCurrentFOC(0.0);
	protected MotionMagicVelocityTorqueCurrentFOC motionMagicVelocityTorqueCurrentFOC =
			new MotionMagicVelocityTorqueCurrentFOC(0.0);
	protected MotionMagicExpoVoltage motionMagicExpoVoltage = new MotionMagicExpoVoltage(0.0);
	protected MotionMagicExpoTorqueCurrentFOC motionMagicExpoTorqueCurrentFOC =
			new MotionMagicExpoTorqueCurrentFOC(0.0);

	protected TorqueCurrentFOC torqueCurrentFOC = new TorqueCurrentFOC(0.0);

	protected Voltage positionVoltageFeedforward = Volts.of(0.0);
	protected Voltage velocityVoltageFeedforward = Volts.of(0.0);
	protected Current positionCurrentFeedforward = Amps.of(0.0);
	protected Current velocityCurrentFeedforward = Amps.of(0.0);

	protected StatusSignal<Angle> positionSignal;
	protected StatusSignal<AngularVelocity> velocitySignal;
	protected StatusSignal<Voltage> voltageSignal;
	protected StatusSignal<Current> statorCurrentSignal;
	protected StatusSignal<Current> supplyCurrentSignal;
	protected StatusSignal<Current> torqueCurrentSignal;
	protected StatusSignal<Temperature> temperatureSignal;

	protected final Notifier refreshThread;

	public ITalonFX(TalonFX motor, String key) {
		this.key = key;
		positionKey = key + "/Position";
		velocityKey = key + "/Velocity";
		voltageKey = key + "/Voltage";
		statorCurrentKey = key + "/StatorCurrent";
		supplyCurrentKey = key + "/SupplyCurrent";
		torqueCurrentKey = key + "/TorqueCurrent";
		temperatureKey = key + "/Temperature";
		controlRequestKey = key + "/ControlRequest";
		DogLog.log(key + "/Id", motor.getDeviceID());

		this.motor = motor;
		positionSignal = motor.getPosition();
		velocitySignal = motor.getVelocity();
		voltageSignal = motor.getMotorVoltage();
		statorCurrentSignal = motor.getStatorCurrent();
		supplyCurrentSignal = motor.getSupplyCurrent();
		torqueCurrentSignal = motor.getTorqueCurrent();
		temperatureSignal = motor.getDeviceTemp();

		refreshThread = new Notifier(() -> refresh());
		refreshThread.startPeriodic(0.02);
	}

	@Override
	public void setRunMode(RunMode mode) {
		this.mode = mode;
	}

	@Override
	public void setNeutral() {
		motor.setControl(neutralOut);
	}

	@Override
	public void setDutyCycle(double dutyCycle) {
		dutyCycleOut.withOutput(dutyCycle);
		motor.setControl(dutyCycleOut);
	}

	@Override
	public void setVoltage(Voltage voltage) {
		voltageOut.withOutput(voltage);
		motor.setControl(voltageOut);
	}

	@Override
	public void setPosition(Angle position) {
		targetPosition = position;
		switch (mode) {
			case VOLTAGE:
				positionVoltage.withPosition(position).withFeedForward(positionVoltageFeedforward);
				motor.setControl(positionVoltage);
				break;
			case VOLTAGE_TRAPEZOIDAL:
				motionMagicVoltage.withPosition(position).withFeedForward(positionVoltageFeedforward);
				motor.setControl(motionMagicVoltage);
				break;
			case VOLTAGE_EXPONENTIAL:
				motionMagicExpoVoltage.withPosition(position).withFeedForward(positionVoltageFeedforward);
				motor.setControl(motionMagicExpoVoltage);
				break;
			case CURRENT:
				positionTorqueCurrentFOC.withPosition(position).withFeedForward(positionCurrentFeedforward);
				motor.setControl(positionTorqueCurrentFOC);
				break;
			case CURRENT_TRAPEZOIDAL:
				motionMagicTorqueCurrentFOC
						.withPosition(position)
						.withFeedForward(positionCurrentFeedforward);
				motor.setControl(motionMagicTorqueCurrentFOC);
				break;
			case CURRENT_EXPONENTIAL:
				motionMagicExpoTorqueCurrentFOC
						.withPosition(position)
						.withFeedForward(positionCurrentFeedforward);
				motor.setControl(motionMagicExpoTorqueCurrentFOC);
		}
	}

	@Override
	public void setVelocity(AngularVelocity velocity) {
		targetVelocity = velocity;
		switch (mode) {
			case VOLTAGE:
				velocityVoltage.withVelocity(velocity).withFeedForward(velocityVoltageFeedforward);
				motor.setControl(velocityVoltage);
				break;
			case VOLTAGE_TRAPEZOIDAL:
				motionMagicVelocityVoltage
						.withVelocity(velocity)
						.withFeedForward(velocityVoltageFeedforward);
				motor.setControl(motionMagicVelocityVoltage);
				break;
			case CURRENT:
				velocityTorqueCurrentFOC.withVelocity(velocity).withFeedForward(velocityCurrentFeedforward);
				motor.setControl(velocityTorqueCurrentFOC);
				break;
			case CURRENT_TRAPEZOIDAL:
				motionMagicVelocityTorqueCurrentFOC
						.withVelocity(velocity)
						.withFeedForward(velocityCurrentFeedforward);
				motor.setControl(motionMagicVelocityTorqueCurrentFOC);
				break;
			default:
				System.err.println("Velocity control is not supported for Motion Magic Expo");
		}
	}

	@Override
	public void setCurrent(Current current) {
		torqueCurrentFOC.withOutput(current);
		motor.setControl(torqueCurrentFOC);
	}

	@Override
	public void addPositionFeedforward(Voltage positionFeedforward) {
		this.positionVoltageFeedforward = positionFeedforward;
	}

	@Override
	public void addVelocityFeedforward(Voltage velocityFeedforward) {
		this.velocityVoltageFeedforward = velocityFeedforward;
	}

	@Override
	public void addPositionFeedforward(Current positionFeedforward) {
		this.positionCurrentFeedforward = positionFeedforward;
	}

	@Override
	public void addVelocityFeedforward(Current velocityFeedforward) {
		this.velocityCurrentFeedforward = velocityFeedforward;
	}

	@Override
	public Angle getPosition() {
		return positionSignal.getValue();
	}

	@Override
	public AngularVelocity getVelocity() {
		return velocitySignal.getValue();
	}

	public Current getCurrent() {
		return torqueCurrentSignal.getValue();
	}

	@Override
	public boolean positionIsNear(Angle eps) {
		DogLog.log(key + "/diff", getPosition().minus(targetPosition));
		DogLog.log(key + "/isnear", getPosition().isNear(targetPosition, eps));
		return getPosition().isNear(targetPosition, eps);
	}

	@Override
	public boolean velocityIsNear(AngularVelocity eps) {
		return getVelocity().isNear(targetVelocity, eps);
	}

	public void refresh() {
		BaseStatusSignal.refreshAll(
				positionSignal,
				velocitySignal,
				voltageSignal,
				statorCurrentSignal,
				supplyCurrentSignal,
				torqueCurrentSignal,
				temperatureSignal);
	}

	@Override
	public void reset(Angle angle) {
		motor.setPosition(angle);
	}

	@Override
	public void log() {
		DogLog.log(positionKey, positionSignal.getValue());
		DogLog.log(velocityKey, velocitySignal.getValue());
		DogLog.log(voltageKey, voltageSignal.getValue());
		DogLog.log(statorCurrentKey, statorCurrentSignal.getValue());
		DogLog.log(supplyCurrentKey, supplyCurrentSignal.getValue());
		DogLog.log(torqueCurrentKey, torqueCurrentSignal.getValue());
		DogLog.log(temperatureKey, temperatureSignal.getValue());
		DogLog.log(controlRequestKey, motor.getAppliedControl().getName());
		DogLog.log(key + "/target", targetPosition);
	}

	@Override
	public void setControlOptions(ControlOptions options) {
		setSlot(options.slot());

		dutyCycleOut.withEnableFOC(options.foc());
		voltageOut.withEnableFOC(options.foc());
		positionVoltage.withEnableFOC(options.foc());
		velocityVoltage.withEnableFOC(options.foc());
		motionMagicVoltage.withEnableFOC(options.foc());
		motionMagicVelocityVoltage.withEnableFOC(options.foc());
		motionMagicExpoVoltage.withEnableFOC(options.foc());

		// Each request only uses the ones in its own unit
		positionVoltageFeedforward = Volts.of(options.feedforward());
		velocityVoltageFeedforward = Volts.of(options.feedforward());
		positionCurrentFeedforward = Amps.of(options.feedforward());
		velocityCurrentFeedforward = Amps.of(options.feedforward());
	}

	public void setSlot(int slot) {
		positionVoltage.withSlot(slot);
		velocityVoltage.withSlot(slot);
		positionTorqueCurrentFOC.withSlot(slot);
		velocityTorqueCurrentFOC.withSlot(slot);
		motionMagicVoltage.withSlot(slot);
		motionMagicVelocityVoltage.withSlot(slot);
		motionMagicTorqueCurrentFOC.withSlot(slot);
		motionMagicVelocityTorqueCurrentFOC.withSlot(slot);
		motionMagicExpoVoltage.withSlot(slot);
		motionMagicExpoTorqueCurrentFOC.withSlot(slot);
	}

	public TalonFX getMotor() {
		return motor;
	}
}
