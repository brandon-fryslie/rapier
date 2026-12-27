import * as dim2 from "../builds/2d-deterministic/pkg";
import * as dim3 from "../builds/3d-deterministic/pkg";

const triangles = new Uint32Array([0, 1, 2, 3, 4, 5]);

test("2D projections replace the triangle index on result reuse", async () => {
    await dim2.init();
    const mesh = new dim2.TriMesh(
        new Float32Array([0, 0, 1, 0, 0, 1, 4, 0, 5, 0, 4, 1]),
        triangles,
    );
    const pos = dim2.VectorOps.zeros();
    const hit = mesh.projectPoint(pos, 0, {x: 6, y: 0}, true);
    expect(hit.subshape).toBe(1);
    expect(hit.point.x).toBeCloseTo(5);
    expect(mesh.projectPoint(pos, 0, {x: -1, y: 0}, true, hit)).toBe(hit);
    expect(hit.subshape).toBe(0);
    expect(hit.point.x).toBeCloseTo(0);
});

test("3D collider projection identifies the nearest triangle", async () => {
    await dim3.init();
    const world = new dim3.World(dim3.VectorOps.zeros());
    try {
        world.createCollider(
            dim3.ColliderDesc.trimesh(
                new Float32Array([
                    0, 0, 0, 1, 0, 0, 0, 1, 0, 4, 0, 0, 5, 0, 0, 4, 1, 0,
                ]),
                triangles,
            ),
        );
        world.step();
        const hit = world.projectPoint({x: 4.25, y: 0.25, z: 1}, false);
        expect(hit.subshape).toBe(1);
        expect(hit.point.z).toBeCloseTo(0);
    } finally {
        world.free();
    }
});
