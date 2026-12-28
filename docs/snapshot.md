# Snapshots {#snapshots}

A snapshot is a serialized image of a world's simulation state between world steps. It captures
everything the engine needs to continue the simulation: bodies, shapes, joints, contacts with their
warm-start impulses, the island and sleep partition, the broad-phase trees, and the id pools. It is
a lot of data. It does not capture application hooks (worker count, task callbacks, user data, the
friction and restitution mixers). That is rebuilt or reinstalled at restore.

Snapshots are useful for save states and rollback. A [recording](@ref recording) also starts with a
snapshot.

> [!note]
> Snapshots are considered experimental and may change in the future as the system is optimized.

## Saving and restoring

```c
// Serialize: query the size, then fill a buffer you own.
size_t size = b2World_GetSnapshot( worldId, NULL, 0 );
uint8_t* image = malloc( size );
b2World_GetSnapshot( worldId, image, size );

// ... keep simulating ...

// Restore the same world in place. Ids that existed at snapshot creation keep working.
b2World_RestoreFromSnapshot( worldId, image, size );

// You can also load the image into a brand new world. The new world has a fresh id. All body,
// shape, joint, ids are fresh as well. Application hooks are reset to default. User data is null.
b2WorldId loaded = b2CreateWorldFromSnapshot( image, size, /*workerCount*/ 1 );
```

`b2World_GetSnapshot` and `b2World_RestoreFromSnapshot` must be called between world steps.

`b2World_RestoreFromSnapshot` keeps the world's slot and generation, so the `b2WorldId` and every
`b2BodyId` / `b2ShapeId` / `b2JointId` / `b2ChainId` you held at the snapshot instant resolve again.
Ids created after the snapshot will fail validation after a restore rather than aliasing a different
object. Callbacks and the worker count are kept. User data onbodies, shapes, and joints is set to
`NULL`, so reassign it after a restore.

`b2CreateWorldFromSnapshot` allocates a new world, so use it only when there is no existing world to
restore into.

## Validation

You can validate your snapshot workflow using `b2World_GetStateHash()`. This function also might be
useful for determining if rollback is needed in client prediction scenarios.

Like recording, snapshots are worker-count independent: a world snapshotted single-threaded restores
and continues with any worker count.

## Compatibility

A snapshot is a raw struct image. It only loads into a build with an identical struct layout. The
snapshot carries a layout hash that is validated before loading, and a mismatch stops the load. The
writer and reader builds must also use the same [floating point precision](@ref large-worlds).

See [Snapshots cover the whole world](@ref snapshot-limits) for the limitations of snapshots in
rollback and networking.
