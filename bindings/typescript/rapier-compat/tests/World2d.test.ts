import {
    ActiveEvents,
    ActiveHooks,
    ColliderDesc,
    Compound,
    Cuboid,
    EventQueue,
    init,
    JointData,
    JointType,
    PrismaticImpulseJoint,
    RigidBodyDesc,
    RopeImpulseJoint,
    SoftBodyDesc,
    SpringImpulseJoint,
    Vector2,
    World,
} from "../builds/2d-deterministic/pkg";

describe("2d/World", () => {
    let world: World;

    beforeAll(init);

    afterAll(async () => {
        await Promise.resolve();
    });

    beforeEach(() => {
        world = new World(new Vector2(0, 9.8));
    });

    afterEach(() => {
        world.free();
    });

    test("constructor", () => {
        expect(world.colliders.len()).toBe(0);
    });

    test("soft contact impulses account for the pair's force event", () => {
        const block = (x: number) =>
            world.createSoftBody(
                SoftBodyDesc.grid(
                    new Vector2(x, 0),
                    new Vector2(0.5, 0.5),
                    5,
                    5,
                ),
            );
        const moving = block(-0.6);
        const a = moving.meshCollider(0)!;
        const b = block(0.6).meshCollider(0)!;
        expect(world.softContactImpulses(a, b)).toEqual([]);
        for (let i = 0; i < moving.numParticles(); ++i) {
            moving.setParticleVelocity(i, new Vector2(2, 0.5));
        }
        a.setActiveEvents(ActiveEvents.CONTACT_FORCE_EVENTS);
        const events = new EventQueue(true);
        let force = 0;
        try {
            for (let i = 0; i < 20 && !force; ++i) {
                world.step(events);
                events.drainContactForceEvents((event) => {
                    force = event.totalForceMagnitude();
                });
            }
        } finally {
            events.free();
        }

        expect(force).toBeGreaterThan(0);
        const contacts = world.softContactImpulses(a, b);
        const total = contacts.reduce((sum, c) => sum + c.impulse, 0);
        expect(total).toBeCloseTo(force * world.timestep);
        expect(contacts.some((c) => Math.abs(c.tangentImpulse.y) > 0)).toBe(
            true,
        );
        const reverse = world.softContactImpulses(b, a);
        expect(reverse).toHaveLength(contacts.length);
        contacts.forEach((c, i) => {
            expect(reverse[i].impulse).toBe(c.impulse);
            expect(reverse[i].normal.x).toBeCloseTo(-c.normal.x);
            expect(reverse[i].normal.y).toBeCloseTo(-c.normal.y);
        });
    });

    test("spring, rope, prismatic axis, and soft-attachment ownership survive retuning, snapshot, and body removal", () => {
        const anchor = world.createRigidBody(RigidBodyDesc.fixed());
        const body = world.createRigidBody(
            RigidBodyDesc.dynamic().setTranslation(0, 0.2),
        );
        world.createCollider(
            ColliderDesc.cuboid(0.05, 0.05).setDensity(1),
            body,
        );
        expect(
            world.impulseJoints.hasJointsAttachedToRigidBody(body.handle),
        ).toBe(false);

        const spring = world.createImpulseJoint(
            JointData.spring(0.1, 20, 2, new Vector2(0, 0), new Vector2(0, 0)),
            anchor,
            body,
            true,
        );
        expect(spring).toBeInstanceOf(SpringImpulseJoint);
        expect(spring.type()).toBe(JointType.Spring);
        expect(
            world.impulseJoints.hasJointsAttachedToRigidBody(body.handle),
        ).toBe(true);
        (spring as SpringImpulseJoint).configureMotorPosition(0.05, 40, 4);

        const rope = world.createImpulseJoint(
            JointData.rope(0.3, new Vector2(0, 0), new Vector2(0, 0)),
            anchor,
            body,
            true,
        );
        expect(rope).toBeInstanceOf(RopeImpulseJoint);
        expect(rope.type()).toBe(JointType.Rope);
        (rope as RopeImpulseJoint).setLimits(0, 0.15);
        expect((rope as RopeImpulseJoint).limitsMax()).toBeCloseTo(0.15);

        const railBody = world.createRigidBody(
            RigidBodyDesc.dynamic().setTranslation(0.1, 0.1),
        );
        world.createCollider(
            ColliderDesc.cuboid(0.05, 0.05).setDensity(1),
            railBody,
        );
        const rail = world.createImpulseJoint(
            JointData.prismatic(
                new Vector2(0, 0),
                new Vector2(0, 0),
                new Vector2(1, 0),
            ),
            anchor,
            railBody,
            true,
        ) as PrismaticImpulseJoint;
        expect(rail.localAxis1().x).toBeCloseTo(1);
        rail.setLocalAxis1(new Vector2(0, 1));
        rail.setLocalAxis2(new Vector2(0, 1));
        expect(rail.localAxis1().x).toBeCloseTo(0);
        expect(rail.localAxis1().y).toBeCloseTo(1);
        expect(rail.frameX1()).toBeCloseTo(Math.PI / 2);

        const restored = World.restoreSnapshot(world.takeSnapshot());
        try {
            expect(restored.getImpulseJoint(spring.handle)).toBeInstanceOf(
                SpringImpulseJoint,
            );
            expect(restored.getImpulseJoint(rope.handle)).toBeInstanceOf(
                RopeImpulseJoint,
            );
        } finally {
            restored.free();
        }

        const soft = world.createSoftBody(
            SoftBodyDesc.grid(new Vector2(0, 0.5), new Vector2(0.1, 0.1), 2, 2),
        );
        expect(world.softBodies.hasAttachmentsToRigidBody(anchor.handle)).toBe(
            false,
        );
        soft.attachParticle(0, anchor);
        expect(world.softBodies.hasAttachmentsToRigidBody(anchor.handle)).toBe(
            true,
        );
        world.removeRigidBody(anchor);
        expect(soft.numAttachments()).toBe(0);
        expect(world.softBodies.hasAttachmentsToRigidBody(anchor.handle)).toBe(
            false,
        );
        expect(
            world.impulseJoints.hasJointsAttachedToRigidBody(body.handle),
        ).toBe(false);
    });

    test("nonlinear shape and collider casts detect pure rotation, compound hits, and initial overlap geometry", () => {
        const bar = world.createCollider(
            ColliderDesc.cuboid(0.024, 0.009),
            world.createRigidBody(RigidBodyDesc.kinematicPositionBased()),
        );
        const shelf = world.createCollider(
            ColliderDesc.cuboid(0.024, 0.009).setTranslation(0, 0.021),
            world.createRigidBody(RigidBodyDesc.fixed()),
        );
        world.step();

        const zero = new Vector2(0, 0);
        const spin = 40;
        const expectedAngle =
            Math.asin(12 / Math.hypot(24, 9)) - Math.atan2(9, 24);

        const linearMiss = bar.castCollider(zero, shelf, zero, 0, 0.01, true);
        expect(linearMiss).toBeNull();

        const hit = bar.castColliderNonlinear(
            zero,
            zero,
            spin,
            shelf,
            zero,
            zero,
            0,
            0,
            0.01,
            true,
        )!;
        expect(hit).not.toBeNull();
        expect(hit.collider.handle).toBe(shelf.handle);
        expect(hit.time_of_impact).toBeCloseTo(expectedAngle / spin, 4);
        expect(hit.witness1.x).toBeCloseTo(0.024, 3);
        expect(hit.witness1.y).toBeCloseTo(0.009, 3);

        const worldHit = world.castShapeNonlinear(
            zero,
            0,
            zero,
            zero,
            spin,
            new Cuboid(0.024, 0.009),
            0,
            0.01,
            true,
            undefined,
            undefined,
            bar,
        )!;
        expect(worldHit).not.toBeNull();
        expect(worldHit.collider.handle).toBe(shelf.handle);
        expect(worldHit.time_of_impact).toBeCloseTo(expectedAngle / spin, 4);
        expect(worldHit.normal1.y).toBeCloseTo(-1, 3);

        const compound = new Compound(
            [new Cuboid(0.004, 0.009)],
            [new Vector2(0.02, 0)],
            [0],
        );
        const compoundHit = compound.castShapeNonlinear(
            zero,
            0,
            zero,
            zero,
            spin,
            new Cuboid(0.024, 0.009),
            new Vector2(0, 0.021),
            0,
            zero,
            zero,
            0,
            0,
            0.01,
            true,
        )!;
        expect(compoundHit).not.toBeNull();
        expect(compoundHit.time_of_impact).toBeCloseTo(expectedAngle / spin, 4);

        // Initial overlap at translated/rotated pose populates local vs world contact geometry.
        const overlapWorld = world.castShapeNonlinear(
            new Vector2(0, 0.015),
            0,
            zero,
            zero,
            0,
            new Cuboid(0.01, 0.01),
            0,
            0.01,
            true,
            undefined,
            undefined,
            bar,
        )!;
        expect(overlapWorld.time_of_impact).toBe(0);
        expect(overlapWorld.normal1.y).toBeCloseTo(-1, 3);
        expect(overlapWorld.normal2.y).toBeCloseTo(1, 3);

        // Dyadic time_of_impact (maxToi / 4) still reports impact-time corner witnesses and normals.
        const dyadicY =
            0.009 +
            Math.hypot(0.024, 0.009) *
                Math.sin(Math.atan2(9, 24) + spin * 0.0025);
        const dyadicShelf = world.createCollider(
            ColliderDesc.cuboid(0.024, 0.009).setTranslation(0, dyadicY),
            world.createRigidBody(RigidBodyDesc.fixed()),
        );
        world.propagateModifiedBodyPositionsToColliders();
        const dyadicHit = bar.castColliderNonlinear(
            zero,
            zero,
            spin,
            dyadicShelf,
            zero,
            zero,
            0,
            0,
            0.01,
            true,
        )!;
        expect(dyadicHit.time_of_impact).toBeCloseTo(0.0025, 4);
        expect(dyadicHit.witness1.x).toBeCloseTo(0.024, 3);
        expect(dyadicHit.witness1.y).toBeCloseTo(0.009, 3);

        // With stop_at_penetration = false, a compound receding from one child hits the second child with that child's witness.
        const twoSpan = new Compound(
            [new Cuboid(0.005, 0.005), new Cuboid(0.005, 0.005)],
            [new Vector2(0, 0), new Vector2(0.03, 0)],
            [0, 0],
        );
        const secondSpanHit = twoSpan.castShapeNonlinear(
            zero,
            0,
            zero,
            zero,
            0,
            new Cuboid(0.005, 0.005),
            new Vector2(0.008, 0),
            0,
            zero,
            new Vector2(1, 0),
            0,
            0,
            0.05,
            false,
        )!;
        expect(secondSpanHit.time_of_impact).toBeCloseTo(0.012, 4);
        expect(secondSpanHit.witness1.x).toBeCloseTo(0.025, 3);
    });

    test("step with EventQueue and omitted PhysicsHooks solves contacts on FILTER_CONTACT_PAIRS colliders", () => {
        const floor = world.createCollider(
            ColliderDesc.cuboid(1, 0.1)
                .setTranslation(0, 0.2)
                .setActiveHooks(ActiveHooks.FILTER_CONTACT_PAIRS)
                .setActiveEvents(ActiveEvents.CONTACT_FORCE_EVENTS),
            world.createRigidBody(RigidBodyDesc.fixed()),
        );
        const dropBody = world.createRigidBody(
            RigidBodyDesc.dynamic().setLinvel(0, 5),
        );
        world.createCollider(
            ColliderDesc.cuboid(0.1, 0.1)
                .setActiveHooks(ActiveHooks.FILTER_CONTACT_PAIRS)
                .setActiveEvents(ActiveEvents.CONTACT_FORCE_EVENTS),
            dropBody,
        );
        expect(floor).toBeDefined();

        const events = new EventQueue(true);
        let forceEvents = 0;
        try {
            for (let i = 0; i < 10; i++) {
                world.step(events);
                events.drainContactForceEvents(() => {
                    forceEvents++;
                });
            }
        } finally {
            events.free();
        }
        expect(forceEvents).toBeGreaterThan(0);
    });

    test("oriented 2D deformable polyline colliders report solid interior contacts, outward normals, and world AABBs", () => {
        const stripBox = (x: number, y: number, w: number, h: number) =>
            world
                .createSoftBody(
                    SoftBodyDesc.grid(
                        new Vector2(x + w / 2, y + h / 2),
                        new Vector2(w / 2, h / 2),
                        9,
                        3,
                    ),
                )
                .meshCollider(0)!;
        const rigidBox = (x: number, y: number, w: number, h: number) =>
            world.createCollider(
                ColliderDesc.cuboid(w / 2, h / 2).setTranslation(
                    x + w / 2,
                    y + h / 2,
                ),
                world.createRigidBody(RigidBodyDesc.fixed()),
            );

        const strip = stripBox(0.008, 0, 0.04, 0.028);
        const aabb = strip.computeAabb();
        expect(aabb.mins.x).toBeCloseTo(0.008, 5);
        expect(aabb.mins.y).toBeCloseTo(0, 5);
        expect(aabb.maxs.x).toBeCloseTo(0.048, 5);
        expect(aabb.maxs.y).toBeCloseTo(0.028, 5);
        expect(strip.containsPoint(new Vector2(0.028, 0.014))).toBe(true);
        expect(strip.containsPoint(new Vector2(0.002, 0.014))).toBe(false);

        // Enclosed 6x6 mm peg 0.1 mm above bottom edge: exit depth is 6.1 mm downward.
        const enclosedPeg = rigidBox(0.025, 0.0219, 0.006, 0.006);
        const enclosed = strip.contactCollider(enclosedPeg, 0.001)!;
        expect(enclosed).not.toBeNull();
        expect(enclosed.normal1.x).toBeCloseTo(0, 4);
        expect(enclosed.normal1.y).toBeCloseTo(1, 4);
        expect(enclosed.distance).toBeCloseTo(-0.0061, 4);
        const enclosedRev = enclosedPeg.contactCollider(strip, 0.001)!;
        expect(enclosedRev.distance).toBeCloseTo(enclosed.distance, 5);
        expect(enclosedRev.normal1.y).toBeCloseTo(-1, 4);

        // Straddling internal grid vertex at x = 0.028 on bottom edge y = 0.028 keeps face normal [0, 1].
        const straddle = rigidBox(0.027, 0.026, 0.002, 0.004);
        const straddleHit = strip.contactCollider(straddle, 0.001)!;
        expect(straddleHit.normal1.x).toBeCloseTo(0, 4);
        expect(straddleHit.normal1.y).toBeCloseTo(1, 4);
        expect(straddleHit.distance).toBeCloseTo(-0.002, 4);

        // 19.5 mm x 3 mm bottom support with 0.5 mm left overhang separates vertically (-3 mm), not horizontally.
        const overhangShelf = rigidBox(0.0075, 0.025, 0.02, 0.0031);
        const overhangHit = strip.contactCollider(overhangShelf, 0.001)!;
        expect(overhangHit.normal1.x).toBeCloseTo(0, 4);
        expect(overhangHit.normal1.y).toBeCloseTo(1, 4);
        expect(overhangHit.distance).toBeCloseTo(-0.003, 4);

        // Horizontal soft-soft overlap (3 mm x 10 mm) separates along [+1, 0] with witnesses centered in the patch.
        const softA = stripBox(0, 0, 0.04, 0.012);
        const softB = stripBox(0.037, 0.001, 0.04, 0.01);
        const horiz = softA.contactCollider(softB, 0.001)!;
        expect(horiz.normal1.x).toBeCloseTo(1, 4);
        expect(horiz.normal1.y).toBeCloseTo(0, 4);
        expect(horiz.distance).toBeCloseTo(-0.003, 4);
        expect(0.5 * (horiz.point1.x + horiz.point2.x)).toBeCloseTo(0.0385, 4);
        expect(0.5 * (horiz.point1.y + horiz.point2.y)).toBeCloseTo(0.006, 4);

        // Vertical soft-soft overlap (36 mm x 3 mm) separates along [0, +1].
        const softC = stripBox(0.002, 0.009, 0.036, 0.012);
        const vert = softA.contactCollider(softC, 0.001)!;
        expect(vert.normal1.x).toBeCloseTo(0, 4);
        expect(vert.normal1.y).toBeCloseTo(1, 4);
        expect(vert.distance).toBeCloseTo(-0.003, 4);
    });
});
