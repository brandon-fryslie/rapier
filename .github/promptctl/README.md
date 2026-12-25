# @promptctl/rapier2d-compat

Promptctl maintains this temporary, unofficial build of [Rapier](https://rapier.rs) for Candybar. Rapier and its JavaScript bindings are the work of Sébastien Crozet and the [Dimforge contributors](https://github.com/dimforge/rapier). See the included Apache 2.0 license.

This package contains the standard 2D compatibility build with WebAssembly embedded. It is based on Rapier's 0.21.0 JavaScript bindings. [Our changes](https://github.com/dimforge/rapier/pull/1115) enable contact force events for deformable surfaces and expose snapshots of the solver's contact impulses between two soft surfaces.

## Read the last step

```ts
world.step()
for (const { normal, impulse, tangentImpulse } of world.softContactImpulses(a, b)) {
    if (impulse > 0) console.log(normal, impulse, tangentImpulse)
}
```

Pass the two soft surface colliders as `a` and `b`. Normals point from the first collider to the second. The result is an owned snapshot and requires no event subscription. The solver exposes impulses without contact positions or patch areas. Use `world.contactPair` for contact manifolds involving a rigid surface.

Built from [8af797f](https://github.com/brandon-fryslie/rapier/tree/8af797f87451c94c7a9b10cdfb21a0d7fa7f661b). The upstream distribution is [@dimforge/rapier2d-compat](https://www.npmjs.com/package/@dimforge/rapier2d-compat).
