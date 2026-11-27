// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2026 Jorrit Rouwe
// SPDX-License-Identifier: MIT

#include "UnitTestFramework.h"
#include "PhysicsTestContext.h"
#include "LoggingContactListener.h"
#include "LoggingBodyActivationListener.h"
#include "Layers.h"
#include <Jolt/Physics/Collision/CollidePointResult.h>
#include <Jolt/Physics/Collision/CollisionCollectorImpl.h>
#include <Jolt/Physics/Constraints/DistanceConstraint.h>

// Tests for BodyInterface::SuspendBodies / BodyInterface::ResumeBodies.
// These functions temporarily take a batch of bodies out of the collision world and put them back later while
// keeping their body ID (game identity) and motion state (transform, linear / angular velocity).
// The tests verify that:
// - spatial queries, contact callbacks and the simulation all observe the same set of participating bodies,
// - a resumed body keeps its identity and motion state and gets its contacts from the current state of the world,
// - a failing batch leaves the participation state of all involved bodies unchanged,
// - the existing (one by one) add / remove / activate interfaces keep working as before.
TEST_SUITE("BodySuspendTests")
{
	using LogEntry = LoggingContactListener::LogEntry;
	using EType = LoggingContactListener::EType;

	// Count the number of bodies that a point query reports at a given location
	static int CountBodiesAtPoint(PhysicsSystem &inSystem, RVec3Arg inPosition)
	{
		AllHitCollisionCollector<CollidePointCollector> collector;
		inSystem.GetNarrowPhaseQuery().CollidePoint(inPosition, collector);
		return (int)collector.mHits.size();
	}

	// Verify that the body manager does not contain any stale or suspended bodies in its active list
	static void CheckBodyStats(PhysicsSystem &inSystem, uint inExpectedStatic, uint inExpectedDynamic, uint inExpectedActiveDynamic)
	{
		PhysicsSystem::BodyStats stats = inSystem.GetBodyStats();
		CHECK(stats.mNumBodiesStatic == inExpectedStatic);
		CHECK(stats.mNumBodiesDynamic == inExpectedDynamic);
		CHECK(stats.mNumActiveBodiesDynamic == inExpectedActiveDynamic);
	}

	// A suspended body must keep its ID and motion state, disappear from spatial queries and not be simulated.
	TEST_CASE("TestSuspendBodies")
	{
		PhysicsTestContext c;
		c.ZeroGravity();
		PhysicsSystem *system = c.GetSystem();
		BodyInterface &bi = c.GetBodyInterface();

		// Create a set of moving boxes, each with a unique user data value that identifies it for the game
		const int cNumBodies = 5;
		BodyID ids[cNumBodies];
		RVec3 initial_positions[cNumBodies];
		Vec3 velocities[cNumBodies];
		for (int i = 0; i < cNumBodies; ++i)
		{
			initial_positions[i] = RVec3(10.0f * i, 0, 0);
			velocities[i] = Vec3(0, 1.0f + i, 0);
			Body &body = c.CreateBox(initial_positions[i], Quat::sIdentity(), EMotionType::Dynamic, EMotionQuality::Discrete, Layers::MOVING, Vec3::sReplicate(1.0f));
			bi.SetLinearVelocity(body.GetID(), velocities[i]);
			bi.SetUserData(body.GetID(), uint64(0x1000 + i));
			ids[i] = body.GetID();
		}

		// Record the expected positions after exactly one step of the suspended set, the other bodies are unaffected
		c.SimulateSingleStep();
		RVec3 expected_positions[cNumBodies];
		for (int i = 0; i < cNumBodies; ++i)
			expected_positions[i] = initial_positions[i] + Vec3(velocities[i].GetX() * c.GetDeltaTime(), velocities[i].GetY() * c.GetDeltaTime(), 0);

		// Find a point inside the second body at its current position
		RVec3 suspension_point = expected_positions[1];
		CHECK(CountBodiesAtPoint(*system, suspension_point) == 1);

		// Suspend all bodies at once
		CHECK(bi.SuspendBodies(ids, cNumBodies));

		// All bodies must still exist with the same identity and motion state
		for (int i = 0; i < cNumBodies; ++i)
		{
			CHECK(bi.GetUserData(ids[i]) == uint64(0x1000 + i));				// Identity survives
			CHECK(bi.IsBodySuspended(ids[i]));
			CHECK(!bi.IsAdded(ids[i]));											// No longer in the collision world
			CHECK(bi.GetPosition(ids[i]) == expected_positions[i]);				// Transform is preserved
			CHECK_APPROX_EQUAL(bi.GetLinearVelocity(ids[i]), velocities[i]);		// Velocity is preserved
			CHECK(!bi.IsActive(ids[i]));										// Not simulated
		}

		// Spatial queries must no longer find the suspended bodies
		CHECK(CountBodiesAtPoint(*system, suspension_point) == 0);

		// The body stats must reflect that the bodies are still alive but not active
		CheckBodyStats(*system, 0, cNumBodies, 0);
		CHECK(system->GetNumBodies() == cNumBodies);

		// Simulate: the suspended bodies must not move, all others (none here) continue normally
		c.Simulate(1.0f);
		for (int i = 0; i < cNumBodies; ++i)
		{
			CHECK(bi.GetPosition(ids[i]) == expected_positions[i]);
			CHECK_APPROX_EQUAL(bi.GetLinearVelocity(ids[i]), velocities[i]);
		}

		// Resuming all bodies must restore the participation state
		CHECK(bi.ResumeBodies(ids, cNumBodies));
		for (int i = 0; i < cNumBodies; ++i)
		{
			CHECK(bi.IsAdded(ids[i]));
			CHECK(!bi.IsBodySuspended(ids[i]));
			CHECK(bi.GetUserData(ids[i]) == uint64(0x1000 + i));
			CHECK(bi.GetPosition(ids[i]) == expected_positions[i]);
			CHECK_APPROX_EQUAL(bi.GetLinearVelocity(ids[i]), velocities[i]);
		}
		CHECK(CountBodiesAtPoint(*system, suspension_point) == 1);
		CheckBodyStats(*system, 0, cNumBodies, cNumBodies);

		// And the simulation must pick up where it left off: each body moves by velocity * delta time per step
		c.SimulateSingleStep();
		for (int i = 0; i < cNumBodies; ++i)
			CHECK_APPROX_EQUAL(bi.GetPosition(ids[i]), expected_positions[i] + velocities[i] * c.GetDeltaTime(), 1.0e-4f);
	}

	// The other bodies in the world must keep simulating normally while a batch is suspended, and a resumed body
	// must interact with the current state of the world.
	TEST_CASE("TestSuspendDoesNotAffectOtherBodies")
	{
		PhysicsTestContext c;
		c.ZeroGravity();
		BodyInterface &bi = c.GetBodyInterface();

		// A suspended body that floats in the path of an observer body
		Body &suspended = c.CreateBox(RVec3(5, 0, 0), Quat::sIdentity(), EMotionType::Dynamic, EMotionQuality::Discrete, Layers::MOVING, Vec3::sReplicate(1.0f));
		BodyID suspended_id = suspended.GetID();
		suspended.SetAllowSleeping(false);
		bi.SetLinearVelocity(suspended_id, Vec3(100, 0, 0)); // It would move far away if it were simulated
		CHECK(bi.SuspendBodies(&suspended_id, 1));

		// An observer body that keeps moving
		Body &observer = c.CreateBox(RVec3::sZero(), Quat::sIdentity(), EMotionType::Dynamic, EMotionQuality::Discrete, Layers::MOVING, Vec3::sReplicate(0.5f));
		BodyID observer_id = observer.GetID();
		bi.SetLinearVelocity(observer_id, Vec3(1, 0, 0));

		// Simulate for a while, the observer must move at constant speed
		const float cSimulationTime = 2.0f;
		c.Simulate(cSimulationTime);
		CHECK_APPROX_EQUAL(bi.GetPosition(observer_id), RVec3(cSimulationTime, 0, 0), 1.0e-3f);

		// The suspended body must not have moved
		CHECK(bi.GetPosition(suspended_id) == RVec3(5, 0, 0));

		// Resume the body: it must keep its velocity and start moving again
		CHECK(bi.ResumeBodies(&suspended_id, 1));
		CHECK_APPROX_EQUAL(bi.GetLinearVelocity(suspended_id), Vec3(100, 0, 0));
		c.SimulateSingleStep();
		CHECK_APPROX_EQUAL(bi.GetPosition(suspended_id), RVec3(5, 0, 0) + Vec3(100.0f * c.GetDeltaTime(), 0, 0), 1.0e-2f);
	}

	// Contact callbacks must follow the participation set: a suspended body generates a contact removed callback,
	// and a resumed body builds its contacts from the current state of the world (not from the pre-suspension cache).
	TEST_CASE("TestSuspendContactEvents")
	{
		PhysicsTestContext c;
		PhysicsSystem *system = c.GetSystem();
		BodyInterface &bi = c.GetBodyInterface();

		LoggingContactListener listener;
		system->SetContactListener(&listener);

		// Create a floor and a box resting on it. The box is not allowed to sleep so that it stays active for the
		// duration of the test (whether suspended bodies that were asleep stay asleep is tested separately).
		Body &floor = c.CreateFloor();
		Body &box = c.CreateBox(RVec3(0, 0.5f, 0), Quat::sIdentity(), EMotionType::Dynamic, EMotionQuality::Discrete, Layers::MOVING, Vec3::sReplicate(0.5f));
		box.SetAllowSleeping(false);
		BodyID box_id = box.GetID();
		BodyID floor_id = floor.GetID();
		CHECK(floor_id < box_id);

		// Let the box come to rest, there must be a contact between the floor and the box
		c.Simulate(1.0f);
		CHECK(listener.Contains(EType::Add, floor_id, box_id));
		listener.Clear();

		// Suspend the box
		CHECK(bi.SuspendBodies(&box_id, 1));

		// The contact must be reported as removed, the box no longer participates
		c.SimulateSingleStep();
		CHECK(listener.Contains(EType::Remove, floor_id, box_id));
		CHECK(!listener.Contains(EType::Add, floor_id, box_id));
		CHECK(!listener.Contains(EType::Persist, floor_id, box_id));
		CHECK(CountBodiesAtPoint(*system, RVec3(0, 0.5f, 0)) == 0);

		// While suspended the box must not get any contact events
		listener.Clear();
		c.Simulate(1.0f);
		CHECK(listener.GetEntryCount() == 0);

		// Resume the box at a position where it is not touching the floor: it must fall freely.
		// If the old contact were reused from the cache, the box would remain suspended in the air.
		const RVec3 cResumePosition(0, 5.0f, 0);
		bi.SetPosition(box_id, cResumePosition, EActivation::DontActivate);
		CHECK(bi.ResumeBodies(&box_id, 1));

		// The box must be active again (it was awake when it was suspended) and start to fall
		CHECK(bi.IsActive(box_id));
		c.Simulate(0.5f);
		CHECK(bi.GetPosition(box_id).GetY() < cResumePosition.GetY() - 0.1f);
	}

	// A resumed body must build its contacts from the current state of the world: a body that moved into the path of
	// the resumed body while it was suspended must generate a contact as soon as the body is resumed.
	TEST_CASE("TestResumedContactComesFromCurrentWorld")
	{
		PhysicsTestContext c;
		c.ZeroGravity();
		PhysicsSystem *system = c.GetSystem();
		BodyInterface &bi = c.GetBodyInterface();

		LoggingContactListener listener;
		system->SetContactListener(&listener);

		// Create a sleeping sensor-like setup: a static box and a dynamic box that is suspended before it touches it
		Body &static_box = c.CreateBox(RVec3(0, 0, 0), Quat::sIdentity(), EMotionType::Static, EMotionQuality::Discrete, Layers::NON_MOVING, Vec3::sReplicate(1.0f));
		Body &dynamic_box = c.CreateBox(RVec3(5, 0, 0), Quat::sIdentity(), EMotionType::Dynamic, EMotionQuality::Discrete, Layers::MOVING, Vec3::sReplicate(1.0f));
		BodyID static_id = static_box.GetID();
		BodyID dynamic_id = dynamic_box.GetID();

		// Suspend the dynamic box while it is far away from the static box
		CHECK(bi.SuspendBodies(&dynamic_id, 1));
		listener.Clear();

		// Move the suspended body into overlap with the static body while it is suspended (this is allowed: it keeps its
		// identity and transform, but does not participate)
		bi.SetPosition(dynamic_id, RVec3::sZero(), EActivation::DontActivate);
		CHECK(bi.GetPosition(dynamic_id) == RVec3::sZero());

		// It must still not generate contacts because it is suspended
		c.SimulateSingleStep();
		CHECK(!listener.Contains(EType::Add, static_id, dynamic_id));

		// Resume: a contact must be created from the current state of the world
		CHECK(bi.ResumeBodies(&dynamic_id, 1));
		c.SimulateSingleStep();
		CHECK(listener.Contains(EType::Add, static_id, dynamic_id));
	}

	// A failing batch must leave the participation state of every involved body unchanged.
	TEST_CASE("TestSuspendBatchIsAtomic")
	{
		PhysicsTestContext c;
		BodyInterface &bi = c.GetBodyInterface();

		Body &body1 = c.CreateBox(RVec3(0, 0, 0), Quat::sIdentity(), EMotionType::Dynamic, EMotionQuality::Discrete, Layers::MOVING, Vec3::sReplicate(0.5f));
		Body &body2 = c.CreateBox(RVec3(2, 0, 0), Quat::sIdentity(), EMotionType::Dynamic, EMotionQuality::Discrete, Layers::MOVING, Vec3::sReplicate(0.5f));
		BodyID ids[] = { body1.GetID(), body2.GetID() };

		// Suspend the second body, so it is in the wrong state for another suspend
		CHECK(bi.SuspendBodies(&ids[1], 1));

		// Suspending both must fail because body 2 is already suspended, and body 1 must remain in the world
		CHECK(!bi.SuspendBodies(ids, 2));
		CHECK(bi.IsAdded(ids[0]));
		CHECK(!bi.IsBodySuspended(ids[0]));
		CHECK(!bi.IsAdded(ids[1]));
		CHECK(bi.IsBodySuspended(ids[1]));

		// Resuming a body that is not suspended must fail and leave the other body suspended
		CHECK(!bi.ResumeBodies(ids, 2));
		CHECK(bi.IsAdded(ids[0]));
		CHECK(!bi.IsBodySuspended(ids[0]));
		CHECK(!bi.IsAdded(ids[1]));
		CHECK(bi.IsBodySuspended(ids[1]));

		// A batch containing an invalid ID must fail without modifying the valid bodies
		BodyID invalid_ids[] = { ids[0], BodyID() };
		CHECK(!bi.SuspendBodies(invalid_ids, 2));
		CHECK(bi.IsAdded(ids[0]));
		CHECK(!bi.IsBodySuspended(ids[0]));

		// A batch containing a duplicate ID must fail without modifying the body
		BodyID duplicate_ids[] = { ids[0], ids[0] };
		CHECK(!bi.SuspendBodies(duplicate_ids, 2));
		CHECK(bi.IsAdded(ids[0]));
		CHECK(!bi.IsBodySuspended(ids[0]));

		// A valid resume of the remaining body must work
		CHECK(bi.ResumeBodies(&ids[1], 1));
		CHECK(bi.IsAdded(ids[1]));
		CHECK(!bi.IsBodySuspended(ids[1]));
	}

	// Suspending and resuming must not change the behavior of the existing add / remove / activate interfaces.
	TEST_CASE("TestExistingInterfacesRemainCompatible")
	{
		PhysicsTestContext c;
		PhysicsSystem *system = c.GetSystem();
		BodyInterface &bi = c.GetBodyInterface();

		Body &body = c.CreateBox(RVec3(0, 0, 0), Quat::sIdentity(), EMotionType::Dynamic, EMotionQuality::Discrete, Layers::MOVING, Vec3::sReplicate(0.5f));
		BodyID id = body.GetID();

		// Existing interfaces keep their original behavior for a removed body: AddBody / RemoveBody / IsAdded operate
		// on the broad phase. A suspended body is not in the broad phase, so RemoveBody must be a no-op (it does not
		// clear the suspension state) and the body can be restored through ResumeBodies.
		CHECK(bi.SuspendBodies(&id, 1));
		CHECK(!bi.IsAdded(id));
		bi.RemoveBody(id);							// No-op, body is not in the broad phase
		CHECK(!bi.IsAdded(id));
		CHECK(bi.IsBodySuspended(id));				// Still suspended, so that ResumeBodies can restore it
		CHECK(bi.ResumeBodies(&id, 1));
		CHECK(bi.IsAdded(id));
		CHECK(!bi.IsBodySuspended(id));

		// Removing a body that was never suspended behaves exactly as before
		bi.RemoveBody(id);
		CHECK(!bi.IsAdded(id));
		CHECK(!bi.IsBodySuspended(id));

		// And it can be added again with the regular interface
		bi.AddBody(id, EActivation::Activate);
		CHECK(bi.IsAdded(id));
		CHECK(bi.IsActive(id));

		// Suspending and resuming a body that is asleep keeps it asleep
		bi.DeactivateBody(id);
		CHECK(!bi.IsActive(id));
		CHECK(bi.SuspendBodies(&id, 1));
		CHECK(bi.ResumeBodies(&id, 1));
		CHECK(!bi.IsActive(id));

		// Suspending and resuming an awake body keeps it awake
		bi.ActivateBody(id);
		CHECK(bi.IsActive(id));
		CHECK(bi.SuspendBodies(&id, 1));
		CHECK(bi.ResumeBodies(&id, 1));
		CHECK(bi.IsActive(id));

		// The system must still work with the body in the world
		c.Simulate(0.5f);
		CHECK(system->GetNumBodies() == 1);
	}

	// A suspended body that is asleep must stay asleep on resume, but if it is given a velocity while it is suspended
	// it must wake up on resume (otherwise we'd have a sleeping body with a non-zero velocity).
	TEST_CASE("TestResumeActivationState")
	{
		PhysicsTestContext c;
		c.ZeroGravity();
		BodyInterface &bi = c.GetBodyInterface();

		// A sleeping body that is suspended and resumed stays asleep
		Body &sleeping = c.CreateBox(RVec3(0, 0, 0), Quat::sIdentity(), EMotionType::Dynamic, EMotionQuality::Discrete, Layers::MOVING, Vec3::sReplicate(0.5f), EActivation::DontActivate);
		BodyID sleeping_id = sleeping.GetID();
		CHECK(bi.SuspendBodies(&sleeping_id, 1));
		CHECK(bi.ResumeBodies(&sleeping_id, 1));
		CHECK(!bi.IsActive(sleeping_id));

		// A sleeping body that is given a velocity while suspended must be awake after resume and actually move
		CHECK(bi.SuspendBodies(&sleeping_id, 1));
		CHECK(bi.IsBodySuspended(sleeping_id));
		bi.SetLinearVelocity(sleeping_id, Vec3(1, 0, 0));
		CHECK(!bi.IsActive(sleeping_id)); // Setting the velocity does not activate a suspended body
		CHECK(bi.ResumeBodies(&sleeping_id, 1));
		CHECK(bi.IsActive(sleeping_id));
		c.SimulateSingleStep();
		CHECK_APPROX_EQUAL(bi.GetPosition(sleeping_id).GetX(), c.GetDeltaTime(), 1.0e-4f);
	}


	// A suspended dynamic body that sits inside a static body must not be simulated, even though static bodies are always
	// considered in the broad phase and are tested against active dynamic bodies. A kinematic body drives the test by
	// making the broad phase / simulation touch that region every step.
	TEST_CASE("TestSuspendedBodyNotSimulatedInsideStatic")
	{
		PhysicsTestContext c;
		c.ZeroGravity();
		PhysicsSystem *system = c.GetSystem();
		BodyInterface &bi = c.GetBodyInterface();

		// A large static body that the suspended body will overlap with
		c.CreateBox(RVec3(0, 0, 0), Quat::sIdentity(), EMotionType::Static, EMotionQuality::Discrete, Layers::NON_MOVING, Vec3::sReplicate(5.0f));

		// A dynamic body that is suspended while it sits at the center of the static body. It keeps its velocity while suspended.
		Body &suspended = c.CreateBox(RVec3(0, 0, 0), Quat::sIdentity(), EMotionType::Dynamic, EMotionQuality::Discrete, Layers::MOVING, Vec3::sReplicate(0.5f));
		BodyID suspended_id = suspended.GetID();
		bi.SetLinearVelocity(suspended_id, Vec3(10, 0, 0));
		CHECK(bi.SuspendBodies(&suspended_id, 1));

		// A kinematic body that moves through the static body, this keeps the region active every step
		Body &kinematic = c.CreateBox(RVec3(-8, 0, 0), Quat::sIdentity(), EMotionType::Kinematic, EMotionQuality::Discrete, Layers::MOVING, Vec3::sReplicate(0.5f));
		bi.SetLinearVelocity(kinematic.GetID(), Vec3(1, 0, 0));

		// Simulate for a while: the suspended body must not move or be activated
		c.Simulate(2.0f);
		CHECK(bi.GetPosition(suspended_id) == RVec3::sZero());
		CHECK(!bi.IsActive(suspended_id));
		CHECK(bi.IsBodySuspended(suspended_id));
		CHECK_APPROX_EQUAL(bi.GetLinearVelocity(suspended_id), Vec3(10, 0, 0));

		// Resuming it must push it out of the static body again
		CHECK(bi.ResumeBodies(&suspended_id, 1));
		CHECK(bi.IsActive(suspended_id));
		c.Simulate(0.5f);
		CHECK(!bi.GetPosition(suspended_id).IsClose(RVec3::sZero(), 0.01f));

		// The other bodies keep working
		CHECK(system->GetNumBodies() == 3);
	}

	// A constraint can no longer wake up a suspended body, and when both bodies are resumed the constraint works again.
	TEST_CASE("TestSuspendedBodyNotWokenByConstraint")
	{
		PhysicsTestContext c;
		c.ZeroGravity();
		BodyInterface &bi = c.GetBodyInterface();

		const float cConstraintLength = 5.0f;

		// Create two boxes connected by a distance constraint
		Body &box1 = c.CreateBox(RVec3(0, 0, 0), Quat::sIdentity(), EMotionType::Dynamic, EMotionQuality::Discrete, Layers::MOVING, Vec3::sReplicate(0.5f));
		Body &box2 = c.CreateBox(RVec3(cConstraintLength, 0, 0), Quat::sIdentity(), EMotionType::Dynamic, EMotionQuality::Discrete, Layers::MOVING, Vec3::sReplicate(0.5f));
		DistanceConstraintSettings constraint_settings;
		constraint_settings.mPoint1 = box1.GetPosition();
		constraint_settings.mPoint2 = box2.GetPosition();
		c.CreateConstraint<DistanceConstraint>(box1, box2, constraint_settings);
		BodyID id1 = box1.GetID();

		// Give the first box a velocity and suspend it. The suspended body keeps its velocity.
		bi.SetLinearVelocity(id1, Vec3(0, 10, 0));
		CHECK(bi.SuspendBodies(&id1, 1));

		// Simulating must not move the suspended body or wake it up through the constraint
		c.Simulate(1.0f);
		CHECK(bi.GetPosition(id1) == RVec3(0, 0, 0));
		CHECK(!bi.IsActive(id1));
		CHECK_APPROX_EQUAL(bi.GetLinearVelocity(id1), Vec3(0, 10, 0));

		// Resume: the constraint must pull on the body again
		CHECK(bi.ResumeBodies(&id1, 1));
		CHECK(bi.IsActive(id1));
		c.SimulateSingleStep();
		CHECK(bi.GetPosition(id1).GetY() > 0.0f);
	}
}
