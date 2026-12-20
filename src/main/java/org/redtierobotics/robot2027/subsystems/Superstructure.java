package org.redtierobotics.robot2027.subsystems;

import static org.wpilib.units.Units.Degrees;
import static org.wpilib.units.Units.Inches;
import static org.wpilib.units.Units.Meters;
import static org.wpilib.units.Units.Radians;
import static org.wpilib.units.Units.Seconds;

import java.util.LinkedHashMap;
import java.util.Map;
import java.util.function.BooleanSupplier;

import org.redtierobotics.lib.Trigger;
import org.redtierobotics.lib.subsystem.State;
import org.redtierobotics.lib.subsystem.Subsystem;
import org.redtierobotics.lib.subsystem.SubsystemManager;
import org.redtierobotics.robot2027.Robot;
import org.wpilib.smartdashboard.Mechanism2d;
import org.wpilib.smartdashboard.MechanismLigament2d;
import org.wpilib.telemetry.Telemetry;

public class Superstructure implements Subsystem {
	public class SuperState extends State<Superstructure> {
		SubstateData substate;
		Map<BooleanSupplier, State<?>> branches;

		public SuperState(SubstateData substate) {
			super(Superstructure.this);
			this.substate = substate;
			branches = new LinkedHashMap<>();
		}

		public void addBranch(BooleanSupplier trigger, State<?> state) {
			branches.put(trigger, state);
		}

		@Override
		public void onEnter() {
			substate.applyAll();
		}

		@Override
		public void periodic() {
			for (Map.Entry<BooleanSupplier, State<?>> entry : branches.entrySet()) {
				if (entry.getKey().getAsBoolean()) {
					entry.getValue().apply();
					break;
				}
			}
		}
	}

	private static Superstructure instance;

	public static Superstructure getInstance() {
		if (instance == null) {
			instance = new Superstructure();
		}

		return instance;
	}

	// Triggers
	public final BooleanSupplier pieceIndexed = new Trigger(Indexer.getInstance()::pieceSensed).debounce(Seconds.of(0.1));
	public final BooleanSupplier pieceInEndEffector = new Trigger(EndEffector.getInstance()::pieceSensed).debounce(Seconds.of(0.1));
	public final BooleanSupplier atTarget = new Trigger(
			() ->
					Arm.getInstance().atTarget()
							&& Elevator.getInstance().atTarget()
							&& EndEffector.getInstance().atTarget()
							&& Indexer.getInstance().atTarget()
							&& IntakePivot.getInstance().atTarget()
							&& IntakeRoller.getInstance().atTarget()).debounce(Seconds.of(0.1));
	public final BooleanSupplier scoreTriggered = Robot.controller::getAButton;
	public final BooleanSupplier intakeTriggered = Robot.controller::getBButton;
	public final BooleanSupplier intakeCancelled = () -> !Robot.controller.getBButton();

	public final SuperState DEFAULT = new SuperState(SubstateData.DEFAULT);
	public final SuperState INTAKING_1 = new SuperState(SubstateData.INTAKING_1);
	public final SuperState INTAKING_2 = new SuperState(SubstateData.INTAKING_2);
	public final SuperState WAIT_FOR_PIECE = new SuperState(SubstateData.WAIT_FOR_PIECE);
	public final SuperState GRAB_PIECE = new SuperState(SubstateData.GRAB_PIECE);
	public final SuperState STOW_PIECE_1 = new SuperState(SubstateData.STOW_PIECE_1);
	public final SuperState STOW_PIECE_2 = new SuperState(SubstateData.STOW_PIECE_2);
	public final SuperState PRE_SCORE = new SuperState(SubstateData.PRE_SCORE);
	public final SuperState SCORE = new SuperState(SubstateData.SCORE);

	private Superstructure() {
		DEFAULT.addBranch(intakeTriggered, INTAKING_1);
		INTAKING_1.addBranch(atTarget, INTAKING_2);
		INTAKING_1.addBranch(intakeCancelled, DEFAULT);
		INTAKING_2.addBranch(atTarget, WAIT_FOR_PIECE);
		INTAKING_2.addBranch(intakeCancelled, INTAKING_1);
		WAIT_FOR_PIECE.addBranch(pieceIndexed, GRAB_PIECE);
		GRAB_PIECE.addBranch(pieceInEndEffector, STOW_PIECE_1);
		STOW_PIECE_1.addBranch(atTarget, STOW_PIECE_2);
		STOW_PIECE_2.addBranch(scoreTriggered, PRE_SCORE);
		PRE_SCORE.addBranch(atTarget, SCORE);
		SCORE.addBranch(atTarget, DEFAULT);

		m2d = new Mechanism2d(1, 3);
		var root = m2d.getRoot("root", Inches.of(12).in(Meters), 0);
		var inr = m2d.getRoot("intakeroot", Inches.of(24).in(Meters), 0);
		el = new MechanismLigament2d("elevator", 0, 90);
		ar = new MechanismLigament2d("arm", Inches.of(24).in(Meters), 0);
		in = new MechanismLigament2d("intake", Inches.of(12).in(Meters), 0);
		root.append(el);
		el.append(ar);
		inr.append(in);
	}

	@Override
	public State<Superstructure> getDefaultState() {
		return DEFAULT;
	}

	Mechanism2d m2d;
	MechanismLigament2d el;
	MechanismLigament2d ar;
	MechanismLigament2d in;

	@Override
	public void log() {
		Telemetry.log("m2d", m2d);
		el.setLength(Elevator.getInstance().io.getPosition().in(Radians) * (Elevator.getInstance().config.sprocketRadius().in(Meters)));
		ar.setAngle(Arm.getInstance().io.getPosition().in(Degrees));
		in.setAngle(IntakePivot.getInstance().io.getPosition().in(Degrees));

		
		Telemetry.log("Superstructure/State", ((SuperState) SubsystemManager.getInstance().getState(this)).substate.name());
	}
}
