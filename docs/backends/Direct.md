# direct

The `direct` backend runs the [graph](../Circuits.md) of a plot node by node, one tick after another.
It is built for speed and is the backend that [Redpiler](../Redpiler.md) uses unless another is configured.

[Semantics](../Semantics.md#compiled-plots) lists how every compiled plot differs from vanilla. This page covers what is specific to `direct`.

## Tick Order

A *scheduled tick* names one component, one redstone tick and a priority.
When a scheduled tick runs, its component may change. If it changes, every component it powers is updated, and an update may schedule a new tick.
A *propagation* is one scheduled tick running, together with the updates that follow from it. Applying an input starts a propagation too.

### Rules

1. Propagations never overlap. One propagation finishes before the next one starts.
2. Scheduled ticks run sorted by redstone tick, then by priority, then by the order in which they were scheduled.

### Unspecified

Two things inside a propagation are left open:

1. The order in which the powered components are updated.
2. Whether a component is updated once or twice when the same change reaches both its rear and its side input, and in which order when twice.

Everything else is fixed.

### Consequences

- The ticks that one propagation schedules for the same redstone tick and priority stay together. They run before the ticks that any later propagation schedules for that redstone tick and priority.
- A graph can have several valid tick orders. Unless nodes were [merged](#coalesce), they lead to different results only if the build is [order-dependent](../Semantics.md#ticks-and-updates).
- Which valid tick order runs can change from one compile to the next, so an order-dependent build is not guaranteed to behave the same after a recompile.

A build that is not order-dependent behaves as in vanilla, except for some builds with [lamps](../Semantics.md#lamps).

## Passes

Without `--optimize`, `direct` runs only `sort-links`.
With it, it runs these [passes](../Circuits.md#passes) in order:

1. `constant-fold`
2. `constant-coalesce`
3. `prune-orphans`
4. `sort-links`
5. `coalesce`

### Coalesce

A merged node ticks once where its nodes tick one after another.
Each of them updates the nodes it powers, so these are scheduled node by node, and the merged node has to schedule them in the same order from one list of links.
`direct` updates a changed node's targets in graph link order, one link at a time, so a merged node's links cannot be reordered freely after `coalesce`.
That is why `sort-links` runs before `coalesce`.

`coalesce` puts the nodes of a merged node in an order.
Nodes that could change are merged only if both of the following hold:

- No two of them power the same input of a node that ticks. Each of the two would update it, and the merged node updates it once.
- The links of the merged node have an order in which no input is powered by an earlier node than an input before it in the list.

Two inputs of different nodes are exempt from the second condition if the order of the two nodes never matters:

- The two nodes cannot be scheduled with the same delay and priority, so they never share a queue.
- The two nodes are independent: neither powers the other, they power no common node, and every two nodes that their ticks can schedule into one queue are independent too.

`coalesce` does not find every merge that these conditions allow.

## Flags

| Flag | Short | Description |
| --- | --- | --- |
| `--optimize` | `-o` | Run the passes. Redstone wire is removed from the graph unless it is an output or a probe reads it. |
| `--io-only` | `-i` | Send block changes only for inputs, outputs and the components probes read. |
| `--wire-dot-out` | `-d` | Treat redstone wire without connections (dots) as outputs. |
| `--wire-cross-out` | `-c` | Treat redstone wire connected on all four sides (crosses) as outputs. |
| `--illegal-states-out` | `-l` | Treat redstone wire connected on exactly one side as outputs. |

Inputs are levers, buttons and pressure plates.
Outputs are redstone lamps, iron trapdoors, note blocks and the wires that the last three flags select.
[Shown Blocks](../Semantics.md#shown-blocks) states what `--optimize` and `--io-only` change about the blocks shown.
