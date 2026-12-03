# Simulation {#simulation}

Rigid body simulation is the primary feature of Box2D. It is the most complex part of Box2D and is
the part you will likely interact with the most. Simulation sits on top of the foundation and
collision layers, so you should be somewhat familiar with those by now.

Rigid body simulation contains:

- @subpage world "World"
- @subpage bodies "Rigid Bodies"
- @subpage shapes "Shapes"
- @subpage contacts "Contacts"
- @subpage joints "Joints"
- @subpage events "Events"
- @subpage spatial "Spatial Queries"

There are many dependencies between these objects so it is difficult to describe one without
referring to another. In the following, you may see some references to objects that have not been
described yet. Therefore, you may want to quickly skim these pages before reading them closely.

Every object is accessed through an id. See [Ids and definitions](@ref ids).
