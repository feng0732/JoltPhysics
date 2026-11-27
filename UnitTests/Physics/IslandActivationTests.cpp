// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2026 Jorrit Rouwe
// SPDX-License-Identifier: MIT

#include "UnitTestFramework.h"
#include "PhysicsTestContext.h"
#include "LoggingBodyActivationListener.h"
#include <Jolt/Physics/Constraints/DistanceConstraint.h>
#include "Layers.h"

// Tests for the activation island contract:
// - Bodies that interact (through contacts or constraints) form a single island that is solved together.
// - An island goes to sleep as a unit, after PhysicsSettings::mTimeBeforeSleep seconds of simulated time below the movement threshold.
// - When connectivity changes (contacts broken, constraints removed), the activity state of each part must match its actual motion.
// - Activation notifications must correspond to real activity state transitions (no spurious or missing events).
// All expectations are expressed in simulated (physics) time by stepping the simulation with a fixed delta time,
// so the tests do not depend on wall clock time or thread scheduling.
TEST_SUITE("IslandActivationTests")
{
	// A stack of boxes forms a single island through their resting contacts. The island must go to sleep
	// as a unit: all bodies deactivate in the same simulation step, after mTimeBeforeSleep seconds of simulated time.
	static void TestIslandSleepsAsUnit(PhysicsTestContext &ioContext)
	{
		PhysicsSystem *system = ioContext.GetSystem();
		BodyInterface &bi = ioContext.GetBodyInterface();

		const float cTimeBeforeSleep = system->GetPhysicsSettings().mTimeBeforeSleep;
		const float cDeltaTime = ioContext.GetDeltaTime();
		const int cNumBoxes = 3;

		// Create a floor
		Body &floor = ioContext.CreateBox(RVec3(0, -1, 0), Quat::sIdentity(), EMotionType::Static, EMotionQuality::Discrete, Layers::NON_MOVING, Vec3(100, 1, 100));
		CHECK(!floor.IsActive());

		// Create a stack of boxes resting on the floor (and on each other), together they form one island
		Body *boxes[cNumBoxes];
		for (int i = 0; i < cNumBoxes; ++i)
		{
			boxes[i] = &ioContext.CreateBox(RVec3(0, 0.5 + i, 0), Quat::sIdentity(), EMotionType::Dynamic, EMotionQuality::Discrete, Layers::MOVING, Vec3::sReplicate(0.5f), EActivation::Activate);
			CHECK(boxes[i]->IsActive());
		}

		// Install the activation listener after creation so we only observe deactivations
		LoggingBodyActivationListener activation_listener;
		system->SetBodyActivationListener(&activation_listener);

		// Step the simulation with a fixed delta time and record the simulated time at which each body goes to sleep
		float sleep_time[cNumBoxes] = { -1.0f, -1.0f, -1.0f };
		float time = 0.0f;
		for (int step = 0, num_steps = int(2.0f / cDeltaTime); step < num_steps; ++step)
		{
			ioContext.SimulateSingleStep();
			time += cDeltaTime;

			for (int i = 0; i < cNumBoxes; ++i)
				if (sleep_time[i] < 0.0f && !boxes[i]->IsActive())
					sleep_time[i] = time;
		}

		for (int i = 0; i < cNumBoxes; ++i)
		{
			// All bodies must have gone to sleep
			CHECK(sleep_time[i] >= 0.0f);

			// A body can only go to sleep after mTimeBeforeSleep seconds of simulated time with little movement
			CHECK(sleep_time[i] >= cTimeBeforeSleep - 1.0e-3f);

			// A resting body must go to sleep shortly after mTimeBeforeSleep seconds of simulated time
			CHECK(sleep_time[i] <= cTimeBeforeSleep + 2.0f * cDeltaTime + 1.0e-3f);

			// A sleeping body must have zero velocity
			CHECK(bi.GetLinearVelocity(boxes[i]->GetID()).IsNearZero());
			CHECK(bi.GetAngularVelocity(boxes[i]->GetID()).IsNearZero());

			// We must have received exactly one deactivation notification for this body
			CHECK(activation_listener.Contains(LoggingBodyActivationListener::EType::Deactivated, boxes[i]->GetID()));
		}

		// The island sleeps as a unit: all bodies must have deactivated in the same simulation step
		CHECK(sleep_time[0] == sleep_time[1]);
		CHECK(sleep_time[1] == sleep_time[2]);

		// We must have received exactly one deactivation notification per body and no activations
		CHECK(activation_listener.GetEntryCount() == cNumBoxes);
	}

	TEST_CASE("TestIslandSleepsAsUnit")
	{
		// Single threaded
		PhysicsTestContext c1;
		TestIslandSleepsAsUnit(c1);

		// Multi threaded: the result must not depend on thread scheduling
		PhysicsTestContext c2(1.0f / 60.0f, 1, 2);
		TestIslandSleepsAsUnit(c2);
	}

	// Activating one body of a group that interacts through contacts must wake the entire group during the
	// next simulation step so that all interacting bodies participate in solving.
	TEST_CASE("TestIslandActivationPropagationThroughContacts")
	{
		PhysicsTestContext c;
		PhysicsSystem *system = c.GetSystem();
		BodyInterface &bi = c.GetBodyInterface();

		const float cPenetrationSlop = system->GetPhysicsSettings().mPenetrationSlop;

		// Create a floor
		c.CreateBox(RVec3(0, -1, 0), Quat::sIdentity(), EMotionType::Static, EMotionQuality::Discrete, Layers::NON_MOVING, Vec3(100, 1, 100));

		// Create two stacked, slightly penetrating (so they are in contact) sleeping boxes
		Body &bottom = c.CreateBox(RVec3(0, 0.5, 0), Quat::sIdentity(), EMotionType::Dynamic, EMotionQuality::Discrete, Layers::MOVING, Vec3::sReplicate(0.5f), EActivation::DontActivate);
		Body &top = c.CreateBox(RVec3(0, 1.5 - cPenetrationSlop, 0), Quat::sIdentity(), EMotionType::Dynamic, EMotionQuality::Discrete, Layers::MOVING, Vec3::sReplicate(0.5f), EActivation::DontActivate);
		CHECK(!bottom.IsActive());
		CHECK(!top.IsActive());

		LoggingBodyActivationListener activation_listener;
		system->SetBodyActivationListener(&activation_listener);

		// Activate the bottom box and slide it from under the top box
		bi.ActivateBody(bottom.GetID());
		bi.SetLinearVelocity(bottom.GetID(), Vec3(5, 0, 0));

		// Only the bottom box is active at this point
		CHECK(bottom.IsActive());
		CHECK(!top.IsActive());
		CHECK(activation_listener.GetEntryCount() == 1);
		CHECK(activation_listener.Contains(LoggingBodyActivationListener::EType::Activated, bottom.GetID()));

		// Step the simulation once: the contact must activate the top box so both participate in solving
		c.SimulateSingleStep();
		CHECK(bottom.IsActive());
		CHECK(top.IsActive());
		CHECK(activation_listener.GetEntryCount() == 2);
		CHECK(activation_listener.Contains(LoggingBodyActivationListener::EType::Activated, top.GetID()));

		// Simulate further: the top box is no longer supported and must have started to fall,
		// proving that it actually participates in the simulation
		c.Simulate(0.5f);
		CHECK(top.IsActive());
		CHECK(top.GetPosition().GetY() < 1.5 - cPenetrationSlop);
	}

	// Bodies connected by a constraint (but not touching) form a single island: activating one body
	// must activate the other during the next simulation step and the island must go to sleep as a unit.
	TEST_CASE("TestIslandActivationPropagationThroughConstraint")
	{
		PhysicsTestContext c;
		c.ZeroGravity();
		PhysicsSystem *system = c.GetSystem();
		BodyInterface &bi = c.GetBodyInterface();

		const float cTimeBeforeSleep = system->GetPhysicsSettings().mTimeBeforeSleep;
		const float cDeltaTime = c.GetDeltaTime();

		// Create two sleeping boxes that are far apart (so they cannot collide) but connected by a distance constraint
		Body &box1 = c.CreateBox(RVec3(0, 0, 0), Quat::sIdentity(), EMotionType::Dynamic, EMotionQuality::Discrete, Layers::MOVING, Vec3::sReplicate(0.5f), EActivation::DontActivate);
		Body &box2 = c.CreateBox(RVec3(10, 0, 0), Quat::sIdentity(), EMotionType::Dynamic, EMotionQuality::Discrete, Layers::MOVING, Vec3::sReplicate(0.5f), EActivation::DontActivate);
		DistanceConstraintSettings constraint_settings;
		constraint_settings.mPoint1 = box1.GetPosition();
		constraint_settings.mPoint2 = box2.GetPosition();
		c.CreateConstraint<DistanceConstraint>(box1, box2, constraint_settings);
		CHECK(!box1.IsActive());
		CHECK(!box2.IsActive());

		LoggingBodyActivationListener activation_listener;
		system->SetBodyActivationListener(&activation_listener);

		// Activate the first box only
		bi.ActivateBody(box1.GetID());
		CHECK(box1.IsActive());
		CHECK(!box2.IsActive());
		CHECK(activation_listener.GetEntryCount() == 1);
		CHECK(activation_listener.Contains(LoggingBodyActivationListener::EType::Activated, box1.GetID()));

		// Step the simulation once: the constraint links the bodies in one island, so the second box must be activated too
		c.SimulateSingleStep();
		CHECK(box1.IsActive());
		CHECK(box2.IsActive());
		CHECK(activation_listener.GetEntryCount() == 2);
		CHECK(activation_listener.Contains(LoggingBodyActivationListener::EType::Activated, box2.GetID()));

		// Step and record the simulated time at which each body goes to sleep
		float sleep_time1 = -1.0f, sleep_time2 = -1.0f;
		float time = cDeltaTime;
		for (int step = 0, num_steps = int(2.0f / cDeltaTime); step < num_steps; ++step)
		{
			c.SimulateSingleStep();
			time += cDeltaTime;

			if (sleep_time1 < 0.0f && !box1.IsActive())
				sleep_time1 = time;
			if (sleep_time2 < 0.0f && !box2.IsActive())
				sleep_time2 = time;
		}

		// Both bodies must have gone to sleep and, since they form one island, in the same simulation step
		CHECK(sleep_time1 >= cTimeBeforeSleep - 1.0e-3f);
		CHECK(sleep_time2 >= cTimeBeforeSleep - 1.0e-3f);
		CHECK(sleep_time1 == sleep_time2);

		// One activation and one deactivation notification per body
		CHECK(activation_listener.GetEntryCount() == 4);
		CHECK(activation_listener.Contains(LoggingBodyActivationListener::EType::Deactivated, box1.GetID()));
		CHECK(activation_listener.Contains(LoggingBodyActivationListener::EType::Deactivated, box2.GetID()));
	}

	// When the connection between two bodies is removed, the island splits: afterwards the activity state
	// of each part must match its actual motion (a moving part stays awake, a resting part stays asleep).
	TEST_CASE("TestIslandSplitOnConstraintRemoval")
	{
		PhysicsTestContext c;
		c.ZeroGravity();
		PhysicsSystem *system = c.GetSystem();
		BodyInterface &bi = c.GetBodyInterface();

		// Create two boxes connected by a distance constraint
		Body &box1 = c.CreateBox(RVec3(0, 0, 0), Quat::sIdentity(), EMotionType::Dynamic, EMotionQuality::Discrete, Layers::MOVING, Vec3::sReplicate(0.5f), EActivation::Activate);
		Body &box2 = c.CreateBox(RVec3(10, 0, 0), Quat::sIdentity(), EMotionType::Dynamic, EMotionQuality::Discrete, Layers::MOVING, Vec3::sReplicate(0.5f), EActivation::Activate);
		DistanceConstraintSettings constraint_settings;
		constraint_settings.mPoint1 = box1.GetPosition();
		constraint_settings.mPoint2 = box2.GetPosition();
		DistanceConstraint &constraint = c.CreateConstraint<DistanceConstraint>(box1, box2, constraint_settings);

		// Let the island go to sleep
		c.Simulate(1.0f);
		CHECK(!box1.IsActive());
		CHECK(!box2.IsActive());

		LoggingBodyActivationListener activation_listener;
		system->SetBodyActivationListener(&activation_listener);

		// Remove the connection between the bodies
		system->RemoveConstraint(&constraint);

		// Give the first box a velocity (this activates it)
		bi.SetLinearVelocity(box1.GetID(), Vec3(1, 0, 0));
		CHECK(box1.IsActive());
		CHECK(!box2.IsActive());

		// Simulate: the second box is no longer connected, so it must not be woken up
		c.Simulate(0.5f);

		// The first box is moving and must still be awake at its predicted position
		CHECK(box1.IsActive());
		CHECK_APPROX_EQUAL(box1.GetPosition(), RVec3(0.5, 0, 0), 1.0e-3);

		// The second box is not moving and must still be asleep at its original position
		CHECK(!box2.IsActive());
		CHECK(box2.GetPosition() == RVec3(10, 0, 0));
		CHECK(bi.GetLinearVelocity(box2.GetID()).IsNearZero());

		// Only the first box may have been activated
		CHECK(activation_listener.GetEntryCount() == 1);
		CHECK(activation_listener.Contains(LoggingBodyActivationListener::EType::Activated, box1.GetID()));
	}

	// A new contact merges islands: a body falling on a sleeping body must wake it up so that
	// the collision is resolved with both bodies participating, afterwards the merged island sleeps as a unit.
	TEST_CASE("TestIslandMergeOnNewContact")
	{
		PhysicsTestContext c;
		PhysicsSystem *system = c.GetSystem();
		BodyInterface &bi = c.GetBodyInterface();

		const float cDeltaTime = c.GetDeltaTime();

		// Create a floor
		c.CreateBox(RVec3(0, -1, 0), Quat::sIdentity(), EMotionType::Static, EMotionQuality::Discrete, Layers::NON_MOVING, Vec3(100, 1, 100));

		// Create a box resting on the floor and let it go to sleep
		Body &bottom = c.CreateBox(RVec3(0, 0.5, 0), Quat::sIdentity(), EMotionType::Dynamic, EMotionQuality::Discrete, Layers::MOVING, Vec3::sReplicate(0.5f), EActivation::Activate);
		c.Simulate(1.0f);
		CHECK(!bottom.IsActive());

		LoggingBodyActivationListener activation_listener;
		system->SetBodyActivationListener(&activation_listener);

		// Drop a second box on top of the sleeping box
		Body &top = c.CreateBox(RVec3(0, 3, 0), Quat::sIdentity(), EMotionType::Dynamic, EMotionQuality::Discrete, Layers::MOVING, Vec3::sReplicate(0.5f), EActivation::Activate);
		activation_listener.Clear();

		// Step until the falling box wakes up the sleeping box (this must happen when they come into contact)
		float time = 0.0f, wake_time = -1.0f;
		for (int step = 0, num_steps = int(2.0f / cDeltaTime); step < num_steps && wake_time < 0.0f; ++step)
		{
			c.SimulateSingleStep();
			time += cDeltaTime;

			if (bottom.IsActive())
				wake_time = time;
		}

		// The sleeping box must have been woken up by the impact
		CHECK(wake_time > 0.0f);
		CHECK(activation_listener.Contains(LoggingBodyActivationListener::EType::Activated, bottom.GetID()));

		// Both boxes must be active right after the impact so that they are solved together
		CHECK(bottom.IsActive());
		CHECK(top.IsActive());

		// Let the boxes settle: the top box must come to rest on the bottom box and the merged island must go to sleep as a unit
		float sleep_time_bottom = -1.0f, sleep_time_top = -1.0f;
		for (int step = 0, num_steps = int(5.0f / cDeltaTime); step < num_steps; ++step)
		{
			c.SimulateSingleStep();
			time += cDeltaTime;

			if (sleep_time_bottom < 0.0f && !bottom.IsActive())
				sleep_time_bottom = time;
			if (sleep_time_top < 0.0f && !top.IsActive())
				sleep_time_top = time;
		}
		CHECK(sleep_time_bottom > 0.0f);
		CHECK(sleep_time_top > 0.0f);
		CHECK(sleep_time_bottom == sleep_time_top);
		CHECK_APPROX_EQUAL(bottom.GetPosition(), RVec3(0, 0.5, 0), 0.05f);
		CHECK_APPROX_EQUAL(top.GetPosition() - bottom.GetPosition(), RVec3(0, 1, 0), 0.05f);
		CHECK(bi.GetLinearVelocity(bottom.GetID()).IsNearZero());
		CHECK(bi.GetLinearVelocity(top.GetID()).IsNearZero());
	}

	// Sleeping is governed by simulated (physics) time, not by wall clock time or the number of updates:
	// a resting body must go to sleep after mTimeBeforeSleep seconds of simulated time, regardless of the step size.
	static void TestSleepAfterPhysicsTime(PhysicsTestContext &ioContext, float &outSleepTime)
	{
		PhysicsSystem *system = ioContext.GetSystem();
		const float cTimeBeforeSleep = system->GetPhysicsSettings().mTimeBeforeSleep;
		const float cDeltaTime = ioContext.GetDeltaTime();

		// Create a floor and a box resting on it
		ioContext.CreateBox(RVec3(0, -1, 0), Quat::sIdentity(), EMotionType::Static, EMotionQuality::Discrete, Layers::NON_MOVING, Vec3(100, 1, 100));
		Body &box = ioContext.CreateBox(RVec3(0, 0.5, 0), Quat::sIdentity(), EMotionType::Dynamic, EMotionQuality::Discrete, Layers::MOVING, Vec3::sReplicate(0.5f), EActivation::Activate);

		// Step until the box goes to sleep
		outSleepTime = -1.0f;
		float time = 0.0f;
		for (int step = 0, num_steps = int(2.0f / cDeltaTime); step < num_steps && outSleepTime < 0.0f; ++step)
		{
			ioContext.SimulateSingleStep();
			time += cDeltaTime;

			if (!box.IsActive())
				outSleepTime = time;
		}

		// The box must have gone to sleep after mTimeBeforeSleep seconds of simulated time (within one step)
		CHECK(outSleepTime >= cTimeBeforeSleep - 1.0e-3f);
		CHECK(outSleepTime <= cTimeBeforeSleep + 2.0f * cDeltaTime + 1.0e-3f);
	}

	TEST_CASE("TestSleepAfterPhysicsTime")
	{
		// Simulate with 1/60s per update
		float sleep_time1;
		PhysicsTestContext c1(1.0f / 60.0f, 1);
		TestSleepAfterPhysicsTime(c1, sleep_time1);

		// Simulate with 1/30s per update
		float sleep_time2;
		PhysicsTestContext c2(1.0f / 30.0f, 1);
		TestSleepAfterPhysicsTime(c2, sleep_time2);

		// Both must go to sleep after (nearly) the same amount of simulated time, even though the number of updates differs by a factor of two
		CHECK(abs(sleep_time1 - sleep_time2) <= 1.0f / 30.0f);
	}

	// A body that keeps moving above the sleep threshold must never go to sleep,
	// a body that is not allowed to sleep must stay awake even when resting.
	TEST_CASE("TestSleepPreconditions")
	{
		// A moving body must not go to sleep
		{
			PhysicsTestContext c;
			c.ZeroGravity();

			Body &box = c.CreateBox(RVec3(0, 0, 0), Quat::sIdentity(), EMotionType::Dynamic, EMotionQuality::Discrete, Layers::MOVING, Vec3::sReplicate(0.5f), EActivation::Activate);
			c.GetBodyInterface().SetLinearVelocity(box.GetID(), Vec3(1, 0, 0));

			c.Simulate(2.0f);

			CHECK(box.IsActive());
			CHECK_APPROX_EQUAL(box.GetPosition(), RVec3(2, 0, 0), 1.0e-3);
		}

		// A body with mAllowSleeping = false must not go to sleep, even when resting
		{
			PhysicsTestContext c;

			c.CreateBox(RVec3(0, -1, 0), Quat::sIdentity(), EMotionType::Static, EMotionQuality::Discrete, Layers::NON_MOVING, Vec3(100, 1, 100));
			Body &box = c.CreateBox(RVec3(0, 0.5, 0), Quat::sIdentity(), EMotionType::Dynamic, EMotionQuality::Discrete, Layers::MOVING, Vec3::sReplicate(0.5f), EActivation::Activate);
			box.SetAllowSleeping(false);

			c.Simulate(2.0f);

			CHECK(box.IsActive());
		}
	}

	// Activation notifications must correspond to real activity state transitions:
	// no notification when the state doesn't change, exactly one notification per actual transition.
	TEST_CASE("TestActivationNotificationsMatchStateTransitions")
	{
		PhysicsTestContext c;
		PhysicsSystem *system = c.GetSystem();
		BodyInterface &bi = c.GetBodyInterface();

		// Create a floor and a sleeping box
		c.CreateBox(RVec3(0, -1, 0), Quat::sIdentity(), EMotionType::Static, EMotionQuality::Discrete, Layers::NON_MOVING, Vec3(100, 1, 100));
		Body &box = c.CreateBox(RVec3(0, 0.5, 0), Quat::sIdentity(), EMotionType::Dynamic, EMotionQuality::Discrete, Layers::MOVING, Vec3::sReplicate(0.5f), EActivation::DontActivate);

		LoggingBodyActivationListener activation_listener;
		system->SetBodyActivationListener(&activation_listener);

		// Deactivating an already sleeping body is not a state transition and must not notify
		bi.DeactivateBody(box.GetID());
		CHECK(!box.IsActive());
		CHECK(activation_listener.GetEntryCount() == 0);

		// Activating the body is a state transition and must notify once
		bi.ActivateBody(box.GetID());
		CHECK(box.IsActive());
		CHECK(activation_listener.GetEntryCount() == 1);
		CHECK(activation_listener.Contains(LoggingBodyActivationListener::EType::Activated, box.GetID()));

		// Activating an already active body is not a state transition and must not notify
		bi.ActivateBody(box.GetID());
		CHECK(box.IsActive());
		CHECK(activation_listener.GetEntryCount() == 1);

		// Setting a velocity on an active body keeps it active and must not notify
		bi.SetLinearVelocity(box.GetID(), Vec3(1, 0, 0));
		CHECK(box.IsActive());
		CHECK(activation_listener.GetEntryCount() == 1);

		// Deactivating the body is a state transition and must notify once, the velocity must be reset
		bi.DeactivateBody(box.GetID());
		CHECK(!box.IsActive());
		CHECK(bi.GetLinearVelocity(box.GetID()).IsNearZero());
		CHECK(activation_listener.GetEntryCount() == 2);
		CHECK(activation_listener.Contains(LoggingBodyActivationListener::EType::Deactivated, box.GetID()));

		// Setting a velocity on a sleeping body activates it and must notify once
		bi.SetLinearVelocity(box.GetID(), Vec3(1, 0, 0));
		CHECK(box.IsActive());
		CHECK(activation_listener.GetEntryCount() == 3);

		// Letting the body come to rest on the floor must deactivate it exactly once more
		bi.SetLinearVelocity(box.GetID(), Vec3::sZero());
		c.Simulate(2.0f);
		CHECK(!box.IsActive());
		CHECK(activation_listener.GetEntryCount() == 4);
	}
}
