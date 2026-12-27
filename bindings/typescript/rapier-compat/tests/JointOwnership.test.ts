import * as dim2 from "../builds/2d-deterministic/pkg";
import * as dim3 from "../builds/3d-deterministic/pkg";

describe("2d/ImpulseJoint", () => {
    beforeAll(dim2.init);

    test("a spring keeps its motor and impulse when its endpoint is replaced", () => {
        const zero = new dim2.Vector2(0, 0);
        const world = new dim2.World(zero);
        try {
            const anchor = world.createRigidBody(dim2.RigidBodyDesc.fixed());
            const ball = (x: number) => {
                const body = world.createRigidBody(
                    dim2.RigidBodyDesc.dynamic().setTranslation(x, 0),
                );
                world.createCollider(dim2.ColliderDesc.ball(0.1), body);
                return body;
            };
            const original = ball(2);
            const replacement = ball(-2);
            const spring = world.createImpulseJoint(
                dim2.JointData.spring(1, 20, 2, zero, zero),
                anchor,
                original,
                true,
            ) as dim2.SpringImpulseJoint;
            const handle = spring.handle;
            spring.setMotorMaxForce(10);
            const initial = spring.motor();
            expect(initial).toEqual({
                targetPos: 1,
                targetVel: 0,
                stiffness: 20,
                damping: 2,
                maxForce: 10,
                model: dim2.MotorModel.ForceBased,
                impulse: 0,
            });
            world.step();
            const loaded = spring.motor();
            expect(Math.abs(loaded.impulse)).toBeGreaterThan(0);
            expect(initial.impulse).toBe(0);

            expect(spring.setBodies(anchor, replacement, true)).toBe(true);
            expect(spring.body2()).toBe(replacement);
            expect(spring.motor()).toEqual(loaded);
            world.removeRigidBody(original);
            expect(world.getImpulseJoint(handle)).toBe(spring);
            world.step();
            expect(replacement.linvel().x).toBeGreaterThan(0);

            world.removeImpulseJoint(spring, true);
            expect(spring.setBodies(anchor, replacement, true)).toBe(false);
        } finally {
            world.free();
        }
    });
});

describe("3d/ImpulseJoint", () => {
    beforeAll(dim3.init);

    test("a passive hinge reports a motor only after configuration", () => {
        const zero = new dim3.Vector3(0, 0, 0);
        const world = new dim3.World(zero);
        try {
            const first = world.createRigidBody(dim3.RigidBodyDesc.fixed());
            const second = world.createRigidBody(dim3.RigidBodyDesc.fixed());
            const body = world.createRigidBody(dim3.RigidBodyDesc.dynamic());
            world.createCollider(dim3.ColliderDesc.ball(1), body);
            const joint = world.createImpulseJoint(
                dim3.JointData.revolute(zero, zero, new dim3.Vector3(0, 1, 0)),
                first,
                body,
                true,
            ) as dim3.RevoluteImpulseJoint;
            expect(joint.motor()).toBeUndefined();
            joint.configureMotor(0.5, -1, 30, 3);
            expect(joint.setBodies(second, body, false)).toBe(true);
            expect(joint.body1()).toBe(second);
            world.step();
            body.sleep();
            expect(joint.motor()).toMatchObject({
                targetPos: 0.5,
                targetVel: -1,
                stiffness: 30,
                damping: 3,
                model: dim3.MotorModel.AccelerationBased,
            });
            world.step();
            expect(body.isSleeping()).toBe(true);
        } finally {
            world.free();
        }
    });
});
