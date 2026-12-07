# Spatial tree

| Native operation | Managed API |
| --- | --- |
| Empty owner tree, top node, parent and child pointers, node data and owner | `FromHierarchy`, `Root`, `SpatialTreeNode<T>.Join`, typed `Data`, and `node.Tree.Owner` |
| Single-point constructor with optional object-list marker | `FromPoint` |
| Spatial-extent constructor and split settings | `SpatialTree<T>(bounds)`, `MaximumEntriesPerNode`, `MinimumSizeRatio`, `NodeReduction` |
| `IsDescendant`, `GetOffspring`, `GetAllTreeNodes` | `IsDescendantOf`, `EnumerateDescendants`, and `Nodes` |
| `FindNode`, `GetFirstLeafNode`, `GetNextLeafNode` | `FindContainingNode`, `FirstLeaf`, and `GetNextLeaf` |
| `SmTreeNode::GetObjectList`, `SmTree::GetObjectList` | Node and tree `EnumerateEntries` |
| `GetObjectListInBox`, `GetObjectsInBox`, `IntersectsBox` | `Query` returns typed entries and their bounds. `Intersects` tests leaf bounds |
| `AddToSpatialTree`, `RmFromSpatialTree` | `Add`, `EnsureContains` for a bounds-only insertion, and `Remove` |

## Hierarchy and traversal

Nodes form ordered binary subtrees. A detached pair can be joined with the
union of the child bounds or with an explicit enclosure. Joining checks
containment and assigns both parent links. Adopting the root assigns the
tree reference. Indexed nodes are registered in native allocation order.
An adopted hierarchy registers an explicit root followed by its
breadth-first descendants.

Containment descends into the first child when both child boxes enclose the
query within `1e-12`. Leaf enumeration follows first-child order. Box object
queries visit each node's entries before visiting its second subtree and
then its first. The queries prune disjoint subtrees and compare the entry's
own bounds, with touching counted as intersection. A leaf can intersect
a box while the entry query returns an empty result.

An empty hierarchy has no query results. The native containment code
returns a sole root leaf even for an outside query. The managed containment
check applies the root bounds before descending.

## Item index

Insertion compares item references within the preferred containing node.
An existing entry in that node takes the union of both bounds, and the
same item may appear in another node. The index splits an eligible leaf
when its entry count reaches the configured threshold. It reduces child
boxes along the longest axis, with X winning ties against Y and Z and Y
winning ties against Z. The ratio of root and leaf diagonals limits small
splits. Entries that span both child boxes can remain at the parent.

When an insertion exceeds the root bounds, the new root starts from the
union of the requested bounds and all indexed entry bounds. The native
margin expands the result by `1e-24 * maximum axis length` and 15 percent
of the original union width on both sides of each axis. The tree rebuilds
in node and list order. Rebuilding detaches all old nodes. Removal searches
the preferred node and its ancestors using reference identity, and leaves
the existing node geometry in place.

The pinned test corpus contains no standalone test entry for these core tree
operations. This slice adds zero TUnit cases. They exercise manual
hierarchies, single-point trees, descendant and leaf order, hierarchy gaps,
item identity, touching and empty-leaf queries, each split axis, minimum-size
suppression, ancestor removal, and rebuilds with and without an item. The
native singleton outside-query discrepancy has a separate assertion. The
[surface subdivision slice](surface-subdivision.md) covers the neighbor and
trim-state operations of surface-specific tree nodes.
