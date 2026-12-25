# @promptctl/rapier2d-compat

Promptctl maintains this temporary, unofficial build of [Rapier](https://rapier.rs) for Candybar. Rapier and its JavaScript bindings are the work of Sébastien Crozet and the [Dimforge contributors](https://github.com/dimforge/rapier). See the included Apache 2.0 license.

This package contains the standard 2D compatibility build with WebAssembly embedded. It is based on Rapier's 0.21.0 JavaScript bindings. Our changes ([dimforge/rapier#1115](https://github.com/dimforge/rapier/pull/1115), joint ownership bindings, and [dimforge/rapier#1120](https://github.com/dimforge/rapier/pull/1120)) enable contact force events for deformable surfaces, expose snapshots of the solver's contact impulses between two soft surfaces, expose typed spring/rope and attachment ownership queries, and expose nonlinear rotational shape and collider casts.

## Receive force events

For a pair of colliders `a` and `b` in an initialized world, enable force events on at least one collider. Pass the queue to each step and drain it before the next step.

```ts
import { ActiveEvents, EventQueue } from "@promptctl/rapier2d-compat"

a.setActiveEvents(a.activeEvents() | ActiveEvents.CONTACT_FORCE_EVENTS)
const events = new EventQueue(true)
try {
    world.step(events)
    events.drainContactForceEvents(event => {
        console.log(event.collider1(), event.collider2(), event.totalForceMagnitude())
    })
} finally {
    events.free()
}
```

## Read the last step's soft contact impulses

```ts
for (const { normal, impulse, tangentImpulse } of world.softContactImpulses(a, b)) {
    if (impulse > 0) console.log(normal, impulse, tangentImpulse)
}
```

Pass the two soft surface colliders as `a` and `b`. Normals point from the first collider to the second. The result is an owned snapshot and requires no event subscription. The solver exposes impulses without contact positions or patch areas. Use `world.contactPair` for contact manifolds involving a rigid surface.

Built from [cd8a0a6](https://github.com/brandon-fryslie/rapier/tree/cd8a0a66b4a1d230ad6c7dabbabb34710d123a1e). The upstream distribution is [@dimforge/rapier2d-compat](https://www.npmjs.com/package/@dimforge/rapier2d-compat).
