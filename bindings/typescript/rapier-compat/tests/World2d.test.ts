import {
    ColliderDesc,
    Compound,
    Cuboid,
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

    test("particle bounds include a displaced interior particle before stepping", () => {
        const body = world.createSoftBody(
            SoftBodyDesc.grid(new Vector2(0, 0), new Vector2(1, 1), 3, 3),
        );
        const initial = body.computeParticleAabb();
        expect(body.particlePosition(4)).toEqual(new Vector2(0, 0));
        body.setParticlePosition(4, new Vector2(3, -2));
        expect(body.computeParticleAabb()).toEqual({
            mins: new Vector2(-1, -2),
            maxs: new Vector2(3, 1),
        });
        expect(initial).toEqual({
            mins: new Vector2(-1, -1),
            maxs: new Vector2(1, 1),
        });
    });

    test("particle bounds reject an empty soft body", () => {
        const empty = world.createSoftBody(new SoftBodyDesc());
        expect(() => empty.computeParticleAabb()).toThrow(
            /at least one particle/,
        );
    });

    test("soft contact snapshots use solver impulses without force events", () => {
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
        let contacts = world.softContactImpulses(a, b);
        for (let i = 0; i < 20 && !contacts.some((c) => c.impulse > 0); ++i) {
            world.step();
            contacts = world.softContactImpulses(a, b);
        }
        expect(contacts.some((c) => c.impulse > 0)).toBe(true);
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

    test("spring, rope and prismatic joints support retuning, snapshot, and body removal", () => {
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

        world.removeRigidBody(anchor);
        expect(
            world.impulseJoints.hasJointsAttachedToRigidBody(body.handle),
        ).toBe(false);
    });

    test("nonlinear shape and collider casts detect pure rotation and compound hits", () => {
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

        const aabb = shelf.computeAabb();
        expect(aabb.mins.x).toBeCloseTo(-0.024, 5);
        expect(aabb.maxs.y).toBeCloseTo(0.03, 5);
    });
});
