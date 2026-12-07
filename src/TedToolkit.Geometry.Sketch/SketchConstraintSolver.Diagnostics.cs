using System.Collections.Immutable;

namespace TedToolkit.Geometry.Sketch;

public static partial class SketchConstraintSolver
{
    private sealed class SolveDiagnostics
    {
        private HashSet<SketchConstraintRef2d>? _failing;

        public bool ExceededBudget { get; set; }

        public void Add(SketchConstraintRef2d constraint) => (_failing ??= []).Add(constraint);

        public ImmutableArray<SketchConstraintRef2d> Snapshot() => _failing is null ? [] :
            _failing.OrderBy(constraint => constraint.Family).ThenBy(constraint => constraint.Index).ToImmutableArray();
    }

    private sealed partial class CoordinateGroups
    {
        private readonly record struct FixedCoordinate(int Index, double Value);
        private readonly record struct CoordinateJoin(int First, int Second, SketchConstraintRef2d Owner);
        private readonly record struct AnchorVisit(int Index, int Parent, SketchConstraintRef2d Owner);

        private List<CoordinateJoin>? _joins;
        private List<int>? _anchorConflicts;
        private HashSet<int>? _conflictingRoots;

        public bool IsInconsistent(int index) => _conflictingRoots?.Contains(Find(index)) == true;

        public void MarkInconsistent(int index) => (_conflictingRoots ??= []).Add(Find(index));

        public bool ReportAnchorConflicts(SolveDiagnostics diagnostics, CancellationToken cancellationToken)
        {
            if (_anchorConflicts is null)
                return false;

            if (_joins is null)
            {
                foreach (var index in _anchorConflicts)
                {
                    cancellationToken.ThrowIfCancellationRequested();
                    MarkInconsistent(index);
                }

                return true;
            }

            // The unions retain a spanning forest of the authored ties. Trace only the parts
            // connecting incompatible fixed values, leaving unrelated branches out of the report.
            var adjacency = new List<(int Index, SketchConstraintRef2d Owner)>?[_parents.Length];
            foreach (var join in _joins)
            {
                cancellationToken.ThrowIfCancellationRequested();
                (adjacency[join.First] ??= []).Add((join.Second, join.Owner));
                (adjacency[join.Second] ??= []).Add((join.First, join.Owner));
            }

            var visited = new bool[_parents.Length];
            var needed = new bool[_parents.Length];
            var walk = new List<AnchorVisit>();
            foreach (var index in _anchorConflicts)
            {
                cancellationToken.ThrowIfCancellationRequested();
                needed[index] = true;
                var root = Find(index);
                MarkInconsistent(root);
                var anchor = _fixedValues[root]!.Value.Index;
                if (visited[anchor])
                    continue;

                visited[anchor] = true;
                walk.Add(new(anchor, -1, default));
            }

            for (var index = 0; index < walk.Count; index++)
            {
                cancellationToken.ThrowIfCancellationRequested();
                var vertex = walk[index].Index;
                if (adjacency[vertex] is not { } adjacent)
                    continue;

                foreach (var (next, owner) in adjacent)
                {
                    if (visited[next])
                        continue;

                    visited[next] = true;
                    walk.Add(new(next, vertex, owner));
                }
            }

            for (var index = walk.Count - 1; index >= 0; index--)
            {
                cancellationToken.ThrowIfCancellationRequested();
                var (vertex, parent, owner) = walk[index];
                if (parent < 0 || !needed[vertex])
                    continue;

                diagnostics.Add(owner);
                needed[parent] = true;
            }

            return true;
        }
    }
}
