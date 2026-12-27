# @promptctl/rapier2d-compat

Promptctl maintains this temporary, unofficial build of [Rapier](https://rapier.rs) for Candybar. Rapier and its JavaScript bindings are the work of Sébastien Crozet and the [Dimforge contributors](https://github.com/dimforge/rapier). See the included Apache 2.0 license.

This package exposes native soft contact impulses, joint parameters, nonlinear casts and collider bounds to JavaScript. It uses the unmodified [Rapier engine](https://github.com/dimforge/rapier/tree/475caa3ff4646fd9a796b67d14116256f4962bc7).

## Native state in promptctl.10

Use `joint.setBodies(a, b, wakeUp)` to move an existing impulse joint to another pair in the same world. It retains its handle, local frames and solver impulses. Read a unit joint’s active motor with `joint.motor()`.

`shape.massProperties(density)` measures a shape without creating a body. Rigid bodies expose `kineticEnergy()`, `localPoint(world)` and `worldPoint(local)`. Point projections include the native `subshape` index. `softBody.particleForces()` returns a flat copy of the retained user forces in particle order.

## Spatial queries in promptctl.9

`Bvh` indexes a snapshot of axis-aligned boxes. Pass a `Float32Array` of successive minimum and maximum corners. Call `intersectingPairs()` for overlaps in the tree or `intersectionsWithAabbs(queries)` for overlaps between the tree and another set of boxes. Each result contains pairs of input indices. Free the tree after use.

`softBody.computeParticleAabb()` returns world-space bounds for all current particles, including interior particles, before or after a step.

## Migration from promptctl.7

Polyline queries use upstream surface semantics. A closed outline alone does not represent filled material. Nonlinear casts return the native hit without computing a separate contact. Supply explicit hooks on colliders configured for filtering. Read solved soft contacts directly instead of waiting for force events. Detach particle supports before removing their bodies. The fork-specific soft attachment search has been removed.

## Read the last step's soft contact impulses

```ts
for (const { normal, impulse, tangentImpulse } of world.softContactImpulses(a, b)) {
    if (impulse > 0) console.log(normal, impulse, tangentImpulse)
}
```

Pass the two soft surface colliders as `a` and `b`. Normals point from the first collider to the second. The result is an owned snapshot and requires no event subscription. The solver exposes impulses without contact positions or patch areas. Use `world.contactPair` for contact manifolds involving a rigid surface.

Built from [e1ca2d8](https://github.com/brandon-fryslie/rapier/tree/e1ca2d886a1df75c76251576053e548edcc0ee0d). The upstream distribution is [@dimforge/rapier2d-compat](https://www.npmjs.com/package/@dimforge/rapier2d-compat).
