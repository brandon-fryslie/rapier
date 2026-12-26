# @promptctl/rapier2d-compat

Promptctl maintains this temporary, unofficial build of [Rapier](https://rapier.rs) for Candybar. Rapier and its JavaScript bindings are the work of Sébastien Crozet and the [Dimforge contributors](https://github.com/dimforge/rapier). See the included Apache 2.0 license.

This package exposes native soft contact impulses, joint parameters, nonlinear casts and collider bounds to JavaScript. It uses the unmodified [Rapier engine](https://github.com/dimforge/rapier/tree/475caa3ff4646fd9a796b67d14116256f4962bc7).

## Migration from promptctl.7

Polyline queries use upstream surface semantics. A closed outline alone does not represent filled material. Nonlinear casts return the native hit without computing a separate contact. Supply explicit hooks on colliders configured for filtering. Read solved soft contacts directly instead of waiting for force events. Detach particle supports before removing their bodies. The fork-specific soft attachment search has been removed.

## Read the last step's soft contact impulses

```ts
for (const { normal, impulse, tangentImpulse } of world.softContactImpulses(a, b)) {
    if (impulse > 0) console.log(normal, impulse, tangentImpulse)
}
```

Pass the two soft surface colliders as `a` and `b`. Normals point from the first collider to the second. The result is an owned snapshot and requires no event subscription. The solver exposes impulses without contact positions or patch areas. Use `world.contactPair` for contact manifolds involving a rigid surface.

Built from [4b6fed0](https://github.com/brandon-fryslie/rapier/tree/4b6fed057af843f1738f3c3385657ed8ba9787d5). The upstream distribution is [@dimforge/rapier2d-compat](https://www.npmjs.com/package/@dimforge/rapier2d-compat).
