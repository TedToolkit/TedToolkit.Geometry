// Follows the edge-use reference and primary walk in SolidCore's solidcore-record/src/brep/topology.rs.

namespace TedToolkit.Geometry;

public sealed partial class Brep
{
    private readonly BrepEdgeUseReference[]?[]? _authoredRadialUses;
    private BrepEdgeUseReference[][]? _computedRadialUses;

    /// <summary>Gets the occurrences of an edge in radial order about its intrinsic increasing parameter direction.</summary>
    /// <param name="edge">The edge ID in this snapshot.</param>
    /// <returns>The primary occurrence followed by the radial cycle. A wire edge has no face occurrences.</returns>
    /// <remarks>The primary is the first occurrence when walking region shells and their faces. Each loop is
    /// walked in the direction of its face's first side. For edges without authored order, incident
    /// inward directions determine the cycle. Coincident directions and unevaluable frames use traversal order.</remarks>
    /// <exception cref="ArgumentOutOfRangeException">The edge ID is outside the snapshot.</exception>
    public ReadOnlySpan<BrepEdgeUseReference> GetRadialEdgeUses(BrepEdgeId edge)
    {
        if ((uint)edge.Index >= (uint)_edges.Length)
            throw new ArgumentOutOfRangeException(nameof(edge));
        return _authoredRadialUses?[edge.Index] ??
            LazyInitializer.EnsureInitialized(ref _computedRadialUses, ComputeRadialUses)[edge.Index];
    }

    internal BrepEdgeUseReference[]? GetAuthoredRadialUses(int edge) => _authoredRadialUses?[edge];

    internal Brep ReanchorAuthoredRadialUses(CancellationToken cancellationToken)
    {
        if (_authoredRadialUses is null)
            return this;
        // Face and loop edits can change the first occurrence in the shell walk without changing cyclic neighbors.
        var walked = WalkEdgeUses();
        BrepEdgeUseReference[]?[]? radial = null;
        for (var i = 0; i < _authoredRadialUses.Length; i++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            if (_authoredRadialUses[i] is not { Length: > 1 } cycle || walked[i] is not { Count: > 0 } uses)
                continue;
            var first = Array.IndexOf(cycle, uses[0]);
            if (first <= 0)
                continue;
            radial ??= (BrepEdgeUseReference[]?[])_authoredRadialUses.Clone();
            radial[i] = [.. cycle.AsSpan(first), .. cycle.AsSpan(0, first)];
        }
        return radial is null ? this : new(_vertices, _edges, _loops, _faces, _shells, _regions, radial, tolerance: Tolerance);
    }

    private BrepEdgeUseReference[][] ComputeRadialUses()
    {
        var walked = WalkEdgeUses();
        var result = new BrepEdgeUseReference[walked.Length][];
        for (var index = 0; index < result.Length; index++)
        {
            var uses = walked[index]?.ToArray() ?? [];
            if (uses.Length > 2)
                SortRadially(_edges[index], uses);
            result[index] = uses;
        }
        return result;
    }

    private List<BrepEdgeUseReference>?[] WalkEdgeUses()
    {
        var walked = new List<BrepEdgeUseReference>?[_edges.Length];
        var visited = new bool[_faces.Length];
        foreach (var region in _regions)
            foreach (var shell in region.Shells)
                foreach (var face in GetShell(shell).Faces)
                    Visit(face.Face, face.IsReversed);
        for (var index = 0; index < _faces.Length; index++)
            Visit(new(index), _faces[index].FirstSideIsReversed);
        return walked;

        void Visit(BrepFaceId id, bool reverse)
        {
            if (visited[id.Index])
                return;
            visited[id.Index] = true;
            var loops = GetFace(id).Loops;
            for (var loop = 0; loop < loops.Length; loop++)
            {
                var boundary = GetLoop(loops[loop]);
                for (var i = 0; i < boundary.TrimCount; i++)
                {
                    var position = reverse ? boundary.TrimCount - 1 - i : i;
                    var trim = boundary.GetTrim(position);
                    if (trim.Edge is { } edge)
                        (walked[edge.Index] ??= []).Add(new(id, loop, position, trim.IsReversed));
                }
            }
        }
    }

    private void SortRadially(BrepEdge edge, BrepEdgeUseReference[] uses)
    {
        ReadOnlySpan<double> fractions = [.5, .25, .75];
        var inward = new Vector3d[uses.Length];
        foreach (var fraction in fractions)
        {
            if (!TryGetRadialDirections(edge, uses, fraction, inward, out var tangent))
                continue;
            var primary = inward[0];
            var order = new (double Angle, int Index)[uses.Length - 1];
            for (var i = 1; i < inward.Length; i++)
            {
                var angle = Math.Atan2(tangent.Dot(primary.Cross(inward[i])), primary.Dot(inward[i]));
                if (Math.Abs(angle) <= 1e-12)
                    angle = 0;
                else if (angle < 0)
                    angle += Math.Tau;
                order[i - 1] = (angle, i);
            }
            Array.Sort(order);
            var original = (BrepEdgeUseReference[])uses.Clone();
            for (var i = 0; i < order.Length; i++)
                uses[i + 1] = original[order[i].Index];
            return;
        }
    }

    private bool TryGetRadialDirections(BrepEdge edge, BrepEdgeUseReference[] uses, double fraction,
        Vector3d[] inward, out Vector3d tangent)
    {
        tangent = default;
        try
        {
            var derivative = edge.Curve.EvaluateJet(edge.Interval.Evaluate(fraction), SplineKnotSide.Right).FirstDerivative;
            if (!derivative.TryNormalizeDirection(out tangent))
                return false;
            for (var i = 0; i < uses.Length; i++)
            {
                var use = uses[i];
                var trim = GetLoop(GetFace(use.Face).Loops[use.LoopIndex]).GetTrim(use.TrimIndex);
                if (!TryGetRadialFrame(new(use.Face, false), new(trim.Edge!.Value, trim.IsReversed, trim.ParameterCurve),
                    fraction, tangent, out _, out inward[i]))
                    return false;
            }
            return true;
        }
        catch (ArithmeticException)
        {
            return false;
        }
    }

    private BrepEdgeUseReference[]?[] ReflectRadialUses(BrepEdgeUseReference[]?[] authored)
    {
        var walked = WalkEdgeUses();
        var result = (BrepEdgeUseReference[]?[])authored.Clone();
        for (var index = 0; index < result.Length; index++)
        {
            if (authored[index] is not { Length: > 1 } cycle)
                continue;
            var anchor = Array.IndexOf(cycle, walked[index]![0]);
            var reflected = new BrepEdgeUseReference[cycle.Length];
            for (var i = 0; i < reflected.Length; i++)
                reflected[i] = cycle[(anchor - i + cycle.Length) % cycle.Length];
            result[index] = reflected;
        }
        return result;
    }
}
