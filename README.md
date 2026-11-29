# NucleantMotion

2D rigid body physics in Swift: bodies, circle / segment / polygon shapes,
collisions with persistent contacts, ten kinds of joints, collision
callbacks, queries and sleeping.

Every type is generic over the number it runs in, `Float` or `Double`. A
`Space<Double>` hands out positions that are NucleantUI's `Point`s
(`SIMD2<Double>`); a `Space<Float>` hands out ones a Skia canvas takes as
they are. The vector math runs on NucleantSIMD, and the API is `@inlinable`,
so your build gets a version specialized for the type you picked.

```swift
.package(url: "https://github.com/NucleantUI/NucleantMotion.git", .upToNextMinor(from: "0.0.1"))
```

```swift
.product(name: "NucleantMotion", package: "NucleantMotion")
```

## Use

```swift
import NucleantMotion

let space = Space<Double>()
space.gravity = SIMD2(0, 900)          // y down, as on screen

// The ground, on the space's own static body.
let ground = SegmentShape(body: space.staticBody, from: SIMD2(0, 500), to: SIMD2(800, 500), radius: 2)
ground.friction = 1
space.add(ground)

// A box.
let box = Body<Double>(mass: 1, moment: momentForBox(mass: 1, width: 40, height: 40))
box.position = SIMD2(400, 100)
space.add(box)
let shape = space.add(PolyShape(box: box, width: 40, height: 40))
shape.friction = 0.7

// Each frame:
space.step(1.0 / 60)
let position = box.position, angle = box.angle   // or box.transform, to draw with
```

## What is in it

- **Bodies**: dynamic, kinematic and static. Their mass comes from what you
  give them or from their shapes' `density`. Forces, impulses, and
  conversions between body and world coordinates.
- **Shapes**: `CircleShape`, `SegmentShape` (with neighbors, for smooth
  terrain) and `PolyShape` (any convex outline, corners optionally rounded,
  `PolyShape(box:width:height:)`). Friction, elasticity, surface velocity,
  sensors, filters by group, category and mask.
- **Collisions**: a bounding box tree as the broad phase; GJK / EPA and edge
  clipping as the narrow phase, with contacts that keep their impulses from
  step to step.
- **Joints**: `PinJoint`, `SlideJoint`, `PivotJoint`, `GrooveJoint`,
  `DampedSpring`, `DampedRotarySpring`, `RotaryLimitJoint`, `RatchetJoint`,
  `GearJoint`, `SimpleMotor`. Each has a max force, an error bias and solve
  callbacks.
- **Collision handlers** per pair of collision types, wildcard handlers per
  type, and a default handler, with `begin` / `preSolve` / `postSolve` /
  `separate`. Post-step callbacks are where a callback adds or removes things.
- **Queries**: nearest point, every shape near a point, ray casts (first hit
  or all hits), bounding box, and shape overlap.
- **Sleeping**: still groups of bodies drop out of the step until something
  touches them.
- **Geometry**: moments and areas of circles, segments, polygons and boxes,
  centroids, convex hulls.

## Protocols, not class hierarchies

What a body, shape, constraint or space can do is a protocol:
`PhysicsBody`, `PhysicsShape`, `PhysicsConstraint`, `PhysicsSpace`. Shapes
and joints are protocols themselves: `CollisionShape`, which `CircleShape`,
`SegmentShape` and `PolyShape` conform to, and `Constraint`, which every
joint conforms to. Each is a final class, and none inherits from another.

A query, an arbiter or a body hands a shape back as a `ShapeReference`:
`.circle`, `.segment` or `.poly`, to switch on. A body's constraints come back
as `ConstraintReference`s, which `as(PinJoint<Double>.self)` turns back into
the joint itself.

A kind of joint of your own conforms to `Constraint` with its state and its
three solver steps, and the space solves it like the others.

## Classes of your own

The library's own classes are their own `base`. Your class conforms by
holding one as its `base`, and then has the whole API and can be added to a
space as it is:

```swift
final class Crate: PhysicsBody {
    let base = Body<Double>(mass: 1, moment: momentForBox(mass: 1, width: 20, height: 20))
    let sprite: Sprite
}

space.add(crate)
crate.applyImpulse(SIMD2(0, -300), atLocalPoint: .zero)
```

## Examples

`Examples/Tetris`: a NucleantUI app where cleared lines burst into physics
debris. Run it with `swift run` in that folder.

## License

MIT, see [LICENSE](LICENSE). NucleantMotion is a Swift rewrite of
[Chipmunk2D](https://github.com/slembcke/Chipmunk2D) by Scott Lembcke and
Howling Moon Software, also MIT; its notice is in the same file.
