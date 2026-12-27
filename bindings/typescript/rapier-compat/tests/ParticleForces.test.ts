import * as dim2 from "../builds/2d-deterministic/pkg";
import * as dim3 from "../builds/3d-deterministic/pkg";

describe("2d/SoftBody.particleForces", () => {
    beforeAll(dim2.init);

    test("only retained user forces persist across steps, until reset", () => {
        const {World, SoftBodyDesc, Vector2} = dim2;
        const world = new World(new Vector2(0, 9.8));
        try {
            const body = world.createSoftBody(
                SoftBodyDesc.grid(new Vector2(0, 0), new Vector2(1, 1), 3, 3),
            );
            body.addForce(new Vector2(-2, 1), true);
            body.addParticleForce(4, new Vector2(0.5, 3), true);
            const expected = new Float32Array(2 * body.numParticles());
            for (let i = 0; i < expected.length; i += 2) {
                expected.set([-2, 1], i);
            }
            expected.set([-1.5, 4], 8);
            const before = body.particleForces();
            expect(before).toEqual(expected);
            before.fill(0);
            world.step();
            expect(body.particleForces()).toEqual(expected);
            body.resetForces(false);
            expect(body.particleForces()).toEqual(
                new Float32Array(expected.length),
            );
        } finally {
            world.free();
        }
    });
});

describe("3d/SoftBody.particleForces", () => {
    beforeAll(dim3.init);

    test("reports all three components in particle order after restore", () => {
        const {World, SoftBodyDesc, Vector3} = dim3;
        const world = new World(new Vector3(0, 0, 0));
        try {
            const body = world.createSoftBody(
                SoftBodyDesc.cuboid(
                    new Vector3(0, 0, 0),
                    new Vector3(1, 1, 1),
                    3,
                    3,
                    3,
                ),
            );
            body.addParticleForce(1, new Vector3(1, 2, 3), true);
            body.addParticleForce(2, new Vector3(4, 5, 6), true);
            const snapshot = world.takeSnapshot();
            const restored = World.restoreSnapshot(snapshot);
            try {
                const expected = new Float32Array(3 * body.numParticles());
                expected.set([1, 2, 3, 4, 5, 6], 3);
                expect(
                    restored.getSoftBody(body.handle).particleForces(),
                ).toEqual(expected);
            } finally {
                restored.free();
            }
        } finally {
            world.free();
        }
    });
});
