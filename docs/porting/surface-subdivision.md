# Surface subdivision relationships

| Native operation | Managed API |
| --- | --- |
| `GetLeftNeighbors`, `GetRightNeighbors`, `GetBotNeighbors`, `GetTopNeighbors` | `EnumerateNeighbors(side)` |
| `GetLeftSide`, `GetRightSide`, `GetBotSide`, `GetTopSide` | Internal side descent that matches the tangential split path |
| `GetNeighbors` | `EnumerateNeighbors()` in left, right, bottom, and top order |
| `GetFamily` | `EnumerateFamily()` from the highest ancestor in breadth-first order |
| `GetUpperLeftMostDescendant` | `GetUpperLeftChildOrSelf()` for the actual single-step behavior |
| `PropagateToParents`, `PropagateToChildren`, `SmTree::ClearNodeMarks` | `PropagateToParents`, `PropagateMarkToDescendants`, and `ClearMarks` |

## Neighbor traversal

A U split places the first child on the left. A V split places the first child
below the second. A side search ascends until it can cross to a sibling in
the requested direction. Ascending across orthogonal splits records the
tangential child choices. The search descends the sibling edge, matching
those choices in reverse ascent order. When the path is exhausted, it
visits both tangential children in first-child order. A leaf reached
before the path is exhausted is a valid coarser neighbor.

The topology follows split choices. For aligned subdivision cuts, the
result is the set of leaf rectangles with positive overlap along that
side. The managed traversal stores the path as a sequence. The native
path uses shifts on a fixed-width bit mask. An independent managed case
exercises 40 tangential splits.

The upper-left operation takes one child step, even when that child has
further descendants. U selects the first child and V selects the second.
The original branch falls back to the second child when its surface
split is unspecified. A branch with missing surface data takes the first
child. A family query includes the highest ancestor and all of its
descendants.

## Mark and classification propagation

The upward operation sets the parent mark when both children are
marked. Clearing a child mark leaves an already marked ancestor in
place. State is propagated farther only when something changes at the
current parent.

| Updated child | Sibling | Parent classification applied |
| --- | --- | --- |
| Boundary | Any | Boundary |
| Inside | Inside | Inside |
| Outside | Inside | Outside |
| Other combinations | | Existing classification retained |

The last two rows reflect the v1.0.2 implementation. The result is
order-dependent when the two children are inside and outside, and two
outside children do not promote their parent. Entering the inside state
copies the updated child's face reference. Later face changes leave an
already-inside parent's face unchanged. The downward operation copies
the mark to all descendants and preserves classification and face
references. Clearing marks applies the downward operation from an
unmarked root.

The pinned test corpus has no dedicated test entry for these methods. This
slice adds zero TUnit cases. They compare 1,789 observations in 104 groups,
including ordered neighbors, breadth-first family membership, upper-left
steps, mark transitions, trim classifications, and face reference identity.
The managed probe also checks neighbor membership using the UV intervals
directly.
