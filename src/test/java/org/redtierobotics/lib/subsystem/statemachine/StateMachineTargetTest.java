package org.redtierobotics.lib.subsystem.statemachine;

import static org.junit.jupiter.api.Assertions.assertDoesNotThrow;
import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertNull;
import static org.junit.jupiter.api.Assertions.assertSame;
import static org.junit.jupiter.api.Assertions.assertThrows;
import static org.junit.jupiter.api.Assertions.assertTrue;

import java.util.Set;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;

class StateMachineTargetTest {
	// The shared machine: home -> ready -> shoot by decision, and home -> stuck by a sensor.
	// Nothing leads back, so home can't be reached from anywhere else.
	private StateMachine shared;
	private Superstate home;
	private Superstate ready;
	private Superstate shoot;
	private Superstate stuck;
	private final SmDecision toReady = SmDecision.named("To ready");
	private final SmDecision toShoot = SmDecision.named("To shoot");
	private boolean jammed = false;
	private boolean unjammed = false;

	@BeforeEach
	void createSharedMachine() {
		shared = new StateMachine("Shared");
		home = shared.createSuperstate(Substates.of(), "Home");
		ready = shared.createSuperstate(Substates.of(), "Ready");
		shoot = shared.createSuperstate(Substates.of(), "Shoot");
		stuck = shared.createSuperstate(Substates.of(), "Stuck");
		shared
				.registerTransition(home, toReady, ready)
				.registerTransition(ready, toShoot, shoot)
				.registerTransition(home, new SmTrigger(() -> jammed, "Jammed"), stuck)
				.registerTransition(shoot, new SmTrigger(() -> unjammed, "Unjammed"), stuck)
				.setDefault(home);
	}

	@Test
	void canReachFollowsTransitionsFromTheCurrentState() {
		shared.start();
		assertTrue(shared.canReach(home), "the current state");
		assertTrue(shared.canReach(shoot), "two transitions away");

		moveToReady();
		assertTrue(shared.canReach(shoot));
		assertFalse(shared.canReach(home), "nothing leads back");
	}

	@Test
	void canReachSearchesFromTheDefaultStateBeforeStart() {
		shared.setDefault(ready);

		assertTrue(shared.canReach(ready));
		assertTrue(shared.canReach(shoot));
		assertFalse(shared.canReach(home));
	}

	@Test
	void reachableTargetOpensOnlyTheNextDecision() {
		shared.start();
		shared.setTarget(shoot);

		assertSame(shoot, shared.getTarget());
		assertDecisions(true, false);

		shared.periodic();
		assertSame(ready, shared.getState());
		assertDecisions(false, true);

		shared.periodic();
		assertSame(shoot, shared.getState());
		assertDecisions(false, false);
	}

	@Test
	void currentStateAsTargetClosesDecisions() {
		shared.start();
		shared.setTarget(shoot);
		shared.setTarget(home);

		assertSame(home, shared.getTarget());
		assertDecisions(false, false);
	}

	@Test
	void unreachableTargetThrowsAndChangesNothing() {
		shared.start();
		moveToReady();
		shared.setTarget(shoot);

		IllegalStateException e =
				assertThrows(IllegalStateException.class, () -> shared.setTarget(home));

		assertTrue(e.getMessage().contains("Shared"), e.getMessage());
		assertTrue(e.getMessage().contains("Ready"), e.getMessage());
		assertTrue(e.getMessage().contains("Home"), e.getMessage());
		assertSame(ready, shared.getState());
		assertSame(shoot, shared.getTarget());
		assertDecisions(false, true);
	}

	@Test
	void reachableTargetBeforeStartIsPursuedAfterStart() {
		shared.setTarget(ready);
		assertNull(shared.getState());
		assertDecisions(false, false);

		shared.start();
		assertSame(home, shared.getState());
		assertDecisions(true, false);
	}

	@Test
	void unreachableTargetBeforeStartThrows() {
		shared.setDefault(ready);

		assertThrows(IllegalStateException.class, () -> shared.setTarget(home));

		assertNull(shared.getTarget());
	}

	@Test
	void transitionAwayFromTheTargetClosesDecisionsWithoutThrowing() {
		shared.start();
		shared.setTarget(shoot);
		assertDecisions(true, false);
		// The sensor's transition must win over the open decision, so close that one
		toReady.override(false);
		jammed = true;

		assertDoesNotThrow(shared::periodic);

		assertSame(stuck, shared.getState());
		assertSame(shoot, shared.getTarget());
		assertDecisions(false, false);
	}

	@Test
	void changeOfModeWithAPathSetsTheTarget() {
		shared.start();
		moveToReady();

		modeWithDefault("Teleop", shoot).start();

		assertSame(shoot, shared.getTarget());
		assertDecisions(false, true);
	}

	@Test
	void changeOfModeWithoutAPathClearsTheTarget() {
		modeWithDefault("Auto", shoot).start();
		shared.periodic();
		assertSame(ready, shared.getState());
		assertDecisions(false, true);

		StateMachine teleop = modeWithDefault("Teleop", home);
		assertDoesNotThrow(teleop::start);

		assertEquals("Teleop default", teleop.getState().getName());
		assertNull(shared.getTarget());
		assertDecisions(false, false);
		shared.periodic();
		assertSame(ready, shared.getState(), "stays where it is");
	}

	@Test
	void transitionsWithoutADecisionStillWorkAfterTheTargetIsCleared() {
		shared.setDefault(shoot).start();
		modeWithDefault("Teleop", home).start();
		assertNull(shared.getTarget());

		unjammed = true;
		shared.periodic();

		assertSame(stuck, shared.getState());
	}

	@Test
	void nextStateOfTheUpperMachineSetsTheTargetAgain() {
		shared.start();
		moveToReady();
		StateMachine teleop = modeWithTransition(home, shoot);
		teleop.start();
		assertNull(shared.getTarget());

		teleop.periodic();

		assertSame(shoot, shared.getTarget());
	}

	@Test
	void upperMachineTransitionToAnUnreachableStateThrows() {
		shared.start();
		moveToReady();
		StateMachine teleop = modeWithTransition(shoot, home);
		teleop.start();
		// The upper machine runs the shared one after its own transition, so nothing moves it first

		assertThrows(IllegalStateException.class, teleop::periodic);

		assertSame(ready, shared.getState());
		assertSame(shoot, shared.getTarget());
		assertDecisions(false, true);
	}

	@Test
	void startingBothMachinesWithAnUnreachableStateThrows() {
		shared.setDefault(ready);
		StateMachine teleop = modeWithDefault("Teleop", home);

		assertThrows(IllegalStateException.class, teleop::start);
	}

	private void moveToReady() {
		shared.setTarget(ready);
		shared.periodic();
		assertSame(ready, shared.getState());
	}

	private void assertDecisions(boolean readyOpen, boolean shootOpen) {
		assertEquals(readyOpen, toReady.getAsBoolean(), "To ready");
		assertEquals(shootOpen, toShoot.getAsBoolean(), "To shoot");
	}

	private StateMachine modeWithDefault(String key, Superstate choice) {
		StateMachine mode = new StateMachine(key);
		mode.registerSubsystem(shared, Set.of(choice));
		return mode.setDefault(mode.createSuperstate(Substates.of(choice), key + " default"));
	}

	/** Its first periodic moves on from the default state. */
	private StateMachine modeWithTransition(Superstate choice, Superstate next) {
		StateMachine mode = new StateMachine("Teleop");
		mode.registerSubsystem(shared, Set.of(choice, next));
		Superstate first = mode.createSuperstate(Substates.of(choice), "First");
		Superstate second = mode.createSuperstate(Substates.of(next), "Second");
		return mode.registerTransition(first, new SmTrigger(() -> true, "Always"), second)
				.setDefault(first);
	}
}
