import {
    ActiveEvents,
    ColliderDesc,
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
});
