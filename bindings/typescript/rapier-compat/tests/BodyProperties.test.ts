import * as dim2 from "../builds/2d-deterministic/pkg";
import * as dim3 from "../builds/3d-deterministic/pkg";

describe("2d/Body properties", () => {
    beforeAll(dim2.init);

    test("an offset shape measures inertia about its center, independent of body pose", () => {
        const shape = new dim2.Compound(
            [new dim2.Cuboid(1, 2)],
            [{x: 2, y: -1}],
            [0],
        );
        const props = shape.massProperties(3);
        const world = new dim2.World({x: 0, y: 0});
        try {
            const body = world.createRigidBody(
                dim2.RigidBodyDesc.dynamic()
                    .setTranslation(4, 5)
                    .setRotation(Math.PI / 2),
            );
            world.createCollider(
                new dim2.ColliderDesc(shape).setDensity(3),
                body,
            );
            expect(props.localCom).toEqual(body.localCom());
            expect(props.localCom).toEqual({x: 2, y: -1});
            expect(props.mass).toBeCloseTo(24);
            expect(props.principalInertia).toBeCloseTo(40);
            expect(body.kineticEnergy()).toBe(0);
            body.setLinvel({x: 3, y: 4}, true);
            body.setAngvel(2, true);
            // 300 from translation and 80 from rotation.
            expect(body.kineticEnergy()).toBeCloseTo(380);

            body.sleep();
            const target = {x: 0, y: 0};
            expect(body.worldPoint(props.localCom, target)).toBe(target);
            expect(target).toEqual(body.worldCom());
            expect(target.x).toBeCloseTo(5);
            expect(target.y).toBeCloseTo(7);
            expect(body.localPoint(target, target)).toBe(target);
            expect(target.x).toBeCloseTo(2);
            expect(target.y).toBeCloseTo(-1);
            expect(body.kineticEnergy()).toBe(0);
            expect(body.isSleeping()).toBe(true);
        } finally {
            world.free();
        }
    });
});

describe("3d/Body properties", () => {
    beforeAll(dim3.init);

    test("an oriented shape retains its inertia frame and its local origin", () => {
        const shape = new dim3.Compound(
            [new dim3.Cuboid(1, 2, 3)],
            [{x: 2, y: -1, z: 3}],
            [{x: 0, y: 0, z: 0.5, w: Math.sqrt(0.75)}],
        );
        const props = shape.massProperties(0.5);
        const world = new dim3.World({x: 0, y: 0, z: 0});
        try {
            const body = world.createRigidBody(
                dim3.RigidBodyDesc.dynamic()
                    .setTranslation(4, 5, 6)
                    .setRotation({x: 0, y: 1, z: 0, w: 0}),
            );
            world.createCollider(
                new dim3.ColliderDesc(shape).setDensity(0.5),
                body,
            );
            expect(props.mass).toBeCloseTo(24);
            expect(props.localCom).toEqual({x: 2, y: -1, z: 3});
            expect(props.principalInertia).toEqual(body.principalInertia());
            expect(props.principalInertiaLocalFrame).toEqual(
                body.principalInertiaLocalFrame(),
            );
            body.setLinvel({x: 0, y: 3, z: 4}, true);
            body.setAngvel({x: 0, y: 0, z: 2}, true);
            expect(body.kineticEnergy()).toBeCloseTo(380);

            const point = body.worldPoint({x: 1, y: 2, z: 3});
            expect(point).toEqual({x: 3, y: 7, z: 3});
            expect(body.localPoint(point)).toEqual({x: 1, y: 2, z: 3});
        } finally {
            world.free();
        }
    });
});
