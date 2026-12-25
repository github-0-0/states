package org.redtierobotics.lib.io;

import static org.wpilib.units.Units.Rotations;
import static org.wpilib.units.Units.RotationsPerSecond;

import com.ctre.phoenix6.BaseStatusSignal;
import com.ctre.phoenix6.StatusSignal;
import com.ctre.phoenix6.controls.*;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.MotorAlignmentValue;
import dev.doglog.DogLog;
import org.wpilib.units.measure.Angle;
import org.wpilib.units.measure.AngularVelocity;
import org.wpilib.units.measure.Current;
import org.wpilib.units.measure.Temperature;
import org.wpilib.units.measure.Voltage;

public class ITalonFXWithFollowers extends ITalonFX {
	public record TalonFXFollower(TalonFX talonFx, MotorAlignmentValue alignment, String name) {}

	protected String[] motorNames;
	protected String[] positionKeys;
	protected String[] velocityKeys;
	protected String[] voltageKeys;
	protected String[] statorCurrentKeys;
	protected String[] supplyCurrentKeys;
	protected String[] torqueCurrentKeys;
	protected String[] temperatureKeys;
	protected String[] controlRequestKeys;

	protected TalonFX talonFx;
	protected TalonFXFollower[] followers;
	protected TalonFX[] motors;

	protected RunMode mode = RunMode.VOLTAGE;

	protected StatusSignal<Angle>[] positionSignals;
	protected StatusSignal<AngularVelocity>[] velocitySignals;
	protected StatusSignal<Voltage>[] voltageSignals;
	protected StatusSignal<Current>[] statorCurrentSignals;
	protected StatusSignal<Current>[] supplyCurrentSignals;
	protected StatusSignal<Current>[] torqueCurrentSignals;
	protected StatusSignal<Temperature>[] temperatureSignals;

	// The refresh thread is started by the super constructor, before the signals above exist
	private volatile boolean signalsReady;

	@SuppressWarnings("unchecked")
	public ITalonFXWithFollowers(TalonFX talonFx, String key, TalonFXFollower... followers) {
		super(talonFx, key);

		this.followers = followers;

		for (TalonFXFollower follower : followers) {
			follower.talonFx.setControl(new Follower(talonFx.getDeviceID(), follower.alignment));
		}

		motorNames = new String[followers.length + 1];
		motorNames[0] = "Main";
		for (int i = 0; i < followers.length; i++) {
			motorNames[i + 1] = followers[i].name;
		}

		motors = new TalonFX[followers.length + 1];
		motors[0] = talonFx;

		for (int i = 0; i < followers.length; i++) {
			motors[i + 1] = followers[i].talonFx;
		}

		positionSignals = new StatusSignal[motors.length];
		velocitySignals = new StatusSignal[motors.length];

		for (int i = 0; i < motors.length; i++) {
			positionSignals[i] = motors[i].getPosition();
			velocitySignals[i] = motors[i].getVelocity();
		}

		positionSignals = new StatusSignal[motors.length];
		velocitySignals = new StatusSignal[motors.length];
		voltageSignals = new StatusSignal[motors.length];
		statorCurrentSignals = new StatusSignal[motors.length];
		supplyCurrentSignals = new StatusSignal[motors.length];
		torqueCurrentSignals = new StatusSignal[motors.length];
		temperatureSignals = new StatusSignal[motors.length];

		for (int i = 0; i < motors.length; i++) {
			positionSignals[i] = motors[i].getPosition();
			velocitySignals[i] = motors[i].getVelocity();
			voltageSignals[i] = motors[i].getMotorVoltage();
			statorCurrentSignals[i] = motors[i].getStatorCurrent();
			supplyCurrentSignals[i] = motors[i].getSupplyCurrent();
			torqueCurrentSignals[i] = motors[i].getTorqueCurrent();
			temperatureSignals[i] = motors[i].getDeviceTemp();
		}
		signalsReady = true;

		positionKeys = new String[motors.length];
		velocityKeys = new String[motors.length];
		voltageKeys = new String[motors.length];
		statorCurrentKeys = new String[motors.length];
		supplyCurrentKeys = new String[motors.length];
		torqueCurrentKeys = new String[motors.length];
		temperatureKeys = new String[motors.length];
		controlRequestKeys = new String[motors.length];

		for (int i = 0; i < motors.length; i++) {
			DogLog.log(key + "/" + motorNames[i] + "/Id", motors[i].getDeviceID());
			positionKeys[i] = key + "/" + motorNames[i] + "/Position";
			velocityKeys[i] = key + "/" + motorNames[i] + "/Velocity";
			voltageKeys[i] = key + "/" + motorNames[i] + "/Voltage";
			statorCurrentKeys[i] = key + "/" + motorNames[i] + "/StatorCurrent";
			supplyCurrentKeys[i] = key + "/" + motorNames[i] + "/SupplyCurrent";
			torqueCurrentKeys[i] = key + "/" + motorNames[i] + "/TorqueCurrent";
			temperatureKeys[i] = key + "/" + motorNames[i] + "/Temperature";
			controlRequestKeys[i] = key + "/" + motorNames[i] + "/ControlRequest";
		}
	}

	@Override
	public Angle getPosition() {
		double position = 0.0;

		for (StatusSignal<Angle> signal : positionSignals) {
			position += signal.getValue().in(Rotations);
		}

		position /= positionSignals.length;

		return Rotations.of(position);
	}

	@Override
	public AngularVelocity getVelocity() {
		double velocity = 0.0;

		for (StatusSignal<AngularVelocity> signal : velocitySignals) {
			velocity += signal.getValue().in(RotationsPerSecond);
		}

		velocity /= velocitySignals.length;

		return RotationsPerSecond.of(velocity);
	}

	@Override
	public void refresh() {
		if (!signalsReady) {
			return;
		}

		for (int i = 0; i < positionSignals.length; i++) {
			BaseStatusSignal.refreshAll(
					positionSignals[i],
					velocitySignals[i],
					voltageSignals[i],
					statorCurrentSignals[i],
					supplyCurrentSignals[i],
					torqueCurrentSignals[i],
					temperatureSignals[i]);
		}
	}

	@Override
	public void log() {
		for (int i = 0; i < positionSignals.length; i++) {
			DogLog.log(positionKeys[i], positionSignals[i].getValue());
			DogLog.log(velocityKeys[i], velocitySignals[i].getValue());
			DogLog.log(voltageKeys[i], voltageSignals[i].getValue());
			DogLog.log(statorCurrentKeys[i], statorCurrentSignals[i].getValue());
			DogLog.log(supplyCurrentKeys[i], supplyCurrentSignals[i].getValue());
			DogLog.log(torqueCurrentKeys[i], torqueCurrentSignals[i].getValue());
			DogLog.log(temperatureKeys[i], temperatureSignals[i].getValue());
			DogLog.log(controlRequestKeys[i], motors[i].getAppliedControl().getName());
		}

		DogLog.log(positionKey, getPosition());
		DogLog.log(velocityKey, getVelocity());
	}
}
