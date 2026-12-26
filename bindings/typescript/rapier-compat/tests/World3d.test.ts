import {
    ColliderDesc,
    Cuboid,
    init,
    JointData,
    JointType,
    RigidBodyDesc,
    RopeImpulseJoint,
    RotationOps,
    SoftBodyDesc,
    SpringImpulseJoint,
    Vector3,
    World,
} from "../builds/3d-deterministic/pkg";

describe("3d/World", () => {
    let world: World;

    beforeAll(init);

    afterAll(async () => {
        await Promise.resolve();
    });

    beforeEach(() => {
        world = new World(new Vector3(0, 9.8, 0));
    });

    afterEach(() => {
        world.free();
    });

    test("constructor", () => {
        expect(world.colliders.len()).toBe(0);
    });

    test("particle bounds include a displaced interior particle before stepping", () => {
        const body = world.createSoftBody(
            SoftBodyDesc.cuboid(
                new Vector3(0, 0, 0),
                new Vector3(1, 1, 1),
                3,
                3,
                3,
            ),
        );
        const initial = body.computeParticleAabb();
        expect(body.particlePosition(13)).toEqual(new Vector3(0, 0, 0));
        body.setParticlePosition(13, new Vector3(3, -2, 4));
        expect(body.computeParticleAabb()).toEqual({
            mins: new Vector3(-1, -2, -1),
            maxs: new Vector3(3, 1, 4),
        });
        expect(initial).toEqual({
            mins: new Vector3(-1, -1, -1),
            maxs: new Vector3(1, 1, 1),
        });
    });

    test("particle bounds reject an empty soft body", () => {
        const empty = world.createSoftBody(new SoftBodyDesc());
        expect(() => empty.computeParticleAabb()).toThrow(
            /at least one particle/,
        );
    });

    test("soft contact snapshots work without force events", () => {
        const block = (z: number) =>
            world.createSoftBody(
                SoftBodyDesc.cuboid(
                    new Vector3(0, 0, z),
                    new Vector3(0.5, 0.5, 0.5),
                    3,
                    3,
                    3,
                ),
            );
        const moving = block(-0.5);
        const a = moving.meshCollider(0)!;
        const b = block(0.5).meshCollider(0)!;
        for (let i = 0; i < moving.numParticles(); ++i) {
            moving.setParticleVelocity(i, new Vector3(0, 0, 2));
        }
        world.step();
        const hit = world.softContactImpulses(a, b).find((c) => c.impulse > 0)!;
        expect(hit.normal.z).toBeGreaterThan(0);
        expect(Number.isFinite(hit.tangentImpulse.z)).toBe(true);

        const impulse = hit.impulse;
        world.step();
        world.softContactImpulses(b, a);
        expect(hit.impulse).toBe(impulse);
        expect(hit.normal.z).toBeGreaterThan(0);
    });

    test("3d spring, rope and local axis", () => {
        const anchor = world.createRigidBody(RigidBodyDesc.fixed());
        const body = world.createRigidBody(
            RigidBodyDesc.dynamic().setTranslation(0, -0.2, 0),
        );
        world.createCollider(
            ColliderDesc.cuboid(0.05, 0.05, 0.05).setDensity(1),
            body,
        );
        const spring = world.createImpulseJoint(
            JointData.spring(
                0.1,
                20,
                2,
                new Vector3(0, 0, 0),
                new Vector3(0, 0, 0),
            ),
            anchor,
            body,
            true,
        );
        expect(spring).toBeInstanceOf(SpringImpulseJoint);
        expect(spring.type()).toBe(JointType.Spring);
        (spring as SpringImpulseJoint).configureMotorPosition(0.05, 40, 4);

        const rope = world.createImpulseJoint(
            JointData.rope(0.3, new Vector3(0, 0, 0), new Vector3(0, 0, 0)),
            anchor,
            body,
            true,
        );
        expect(rope).toBeInstanceOf(RopeImpulseJoint);
        expect(rope.type()).toBe(JointType.Rope);
        (rope as RopeImpulseJoint).setLimits(0, 0.15);

        spring.setLocalAxis1(new Vector3(0, 1, 0));
        expect(spring.localAxis1().y).toBeCloseTo(1);
    });

    test("nonlinear shape and collider casts detect 3D pure rotation", () => {
        const bar = world.createCollider(
            ColliderDesc.cuboid(0.5, 0.1, 0.1),
            world.createRigidBody(RigidBodyDesc.kinematicPositionBased()),
        );
        const target = world.createCollider(
            ColliderDesc.cuboid(0.5, 0.1, 0.1).setTranslation(0, 0.3, 0),
            world.createRigidBody(RigidBodyDesc.fixed()),
        );
        world.step();

        const zero = new Vector3(0, 0, 0);
        const angvel = new Vector3(0, 0, 10);
        const hit = bar.castColliderNonlinear(
            zero,
            zero,
            angvel,
            target,
            zero,
            zero,
            zero,
            0,
            1.0,
            true,
        )!;
        expect(hit).not.toBeNull();
        expect(hit.collider.handle).toBe(target.handle);
        expect(hit.time_of_impact).toBeGreaterThan(0);
        expect(hit.time_of_impact).toBeLessThan(0.1);

        const worldHit = world.castShapeNonlinear(
            zero,
            RotationOps.identity(),
            zero,
            zero,
            angvel,
            new Cuboid(0.5, 0.1, 0.1),
            0,
            1.0,
            true,
            undefined,
            undefined,
            bar,
        )!;
        expect(worldHit).not.toBeNull();
        expect(worldHit.collider.handle).toBe(target.handle);
        expect(worldHit.time_of_impact).toBeCloseTo(hit.time_of_impact, 5);

        const aabb = target.computeAabb();
        expect(aabb.mins.x).toBeCloseTo(-0.5, 5);
        expect(aabb.mins.y).toBeCloseTo(0.2, 5);
        expect(aabb.maxs.y).toBeCloseTo(0.4, 5);
        expect(aabb.maxs.z).toBeCloseTo(0.1, 5);
    });
});
