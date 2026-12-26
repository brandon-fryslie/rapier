import {RawBvh} from "../raw";

/**
 * A standalone bounding volume hierarchy for a fixed set of axis-aligned
 * boxes. Independent of a physics world. Call `free()` when done.
 *
 * Each box is packed as its minimum corner followed by its maximum corner,
 * in axis order. Coordinates must be finite, with min <= max on every axis.
 * Box indices are zero-based positions in the input. Touching boxes intersect.
 * Queries return new arrays in traversal order, which is unspecified.
 */
export class Bvh {
    private raw: RawBvh;

    /**
     * Copies the input boxes. Throws for incomplete boxes or invalid bounds.
     */
    constructor(bounds: Float32Array) {
        this.raw = new RawBvh(bounds);
    }

    /**
     * Returns every intersecting pair of distinct boxes once, as a flat
     * array of alternating first and second box indices.
     */
    public intersectingPairs(): Uint32Array {
        return this.raw.intersectingPairs();
    }

    /**
     * Returns pairs of [tree box index, query box index]. Query boxes use
     * the constructor's format and are only tested against the tree.
     * Throws for incomplete boxes or invalid bounds.
     */
    public intersectionsWithAabbs(queries: Float32Array): Uint32Array {
        return this.raw.intersectionsWithAabbs(queries);
    }

    /** Releases the tree's WASM memory. Previous results remain valid. */
    public free() {
        this.raw.free();
    }
}
