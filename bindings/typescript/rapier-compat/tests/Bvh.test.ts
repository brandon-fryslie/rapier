import * as dim2 from "../builds/2d-deterministic/pkg";
import * as dim3 from "../builds/3d-deterministic/pkg";

for (const [dim, rapier] of [
    [2, dim2],
    [3, dim3],
] as const) {
    describe(`${dim}d/Bvh`, () => {
        beforeAll(rapier.init);

        // All but the last axis coincide, so skipping an axis creates false hits.
        const box = (min: number, max: number) => [
            ...Array(dim - 1).fill(0),
            min,
            ...Array(dim - 1).fill(1),
            max,
        ];

        test("reports each touching or overlapping pair once by input index", () => {
            const bounds = new Float32Array([
                ...box(0, 2),
                ...box(5, 6),
                ...box(2, 3),
                ...box(1, 1),
            ]);
            const tree = new rapier.Bvh(bounds);
            bounds.fill(0);
            const pairs = tree.intersectingPairs();
            tree.free();
            const hits: number[][] = [];
            for (let i = 0; i < pairs.length; i += 2) {
                hits.push([pairs[i], pairs[i + 1]].sort());
            }
            expect(hits.sort()).toEqual([
                [0, 2],
                [0, 3],
            ]);
        });

        test("a batch returns tree and query indices without query-query hits", () => {
            const tree = new rapier.Bvh(new Float32Array(box(0, 2)));
            const queries = new Float32Array([
                ...box(3, 5),
                ...box(4, 6),
                ...box(2, 4),
            ]);
            expect(tree.intersectingPairs()).toHaveLength(0);
            expect(tree.intersectionsWithAabbs(queries)).toEqual(
                new Uint32Array([0, 2]),
            );
            tree.free();
        });

        test("empty input has no intersections", () => {
            const tree = new rapier.Bvh(new Float32Array(0));
            expect(tree.intersectingPairs()).toHaveLength(0);
            expect(
                tree.intersectionsWithAabbs(new Float32Array(box(0, 1))),
            ).toHaveLength(0);
            tree.free();
        });

        test("invalid boxes throw without changing the tree", () => {
            const input = new Float32Array(box(0, 1));
            const tree = new rapier.Bvh(input);
            for (const bounds of [
                new Float32Array([0]),
                new Float32Array(box(2, 1)),
                new Float32Array(box(0, Infinity)),
                new Float32Array(box(NaN, 1)),
            ]) {
                expect(() => new rapier.Bvh(bounds)).toThrow(/AABB/);
                expect(() => tree.intersectionsWithAabbs(bounds)).toThrow(
                    /AABB/,
                );
            }
            expect(tree.intersectionsWithAabbs(input)).toEqual(
                new Uint32Array([0, 0]),
            );
            tree.free();
        });
    });
}
