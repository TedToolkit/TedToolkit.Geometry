// Removes degenerate imprint cuts after SolidCore's local step-wall cleanup in offset/offset_executive/step_gaps.rs.

namespace TedToolkit.Geometry;

public sealed partial class Brep
{
    private Brep RemovePlanarOffsetSlits(CancellationToken cancellationToken)
    {
        var body = this;
        for (var i = 0; i < body._faces.Length; i++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var id = new BrepFaceId(i);
            var face = body.GetFace(id);
            if (ReadPlane(face) is not { } plane)
                continue;
            var loops = new List<BrepLoop>(face.Loops.Length);
            var changed = false;
            for (var j = 0; j < face.Loops.Length; j++)
            {
                var loop = body.GetLoop(face.Loops[j]);
                var cuts = loop.Edges.ToArray().Select(use => use.Edge).Where(edge =>
                {
                    var entity = body.GetEdge(edge);
                    if (entity is not { StartVertex: { } start, EndVertex: { } end, MassAttribute: null, CurveLabel: null } ||
                        start == end || body.GetVertex(start).MassAttribute.HasValue || body.GetVertex(end).MassAttribute.HasValue ||
                        !IsAffineBooleanEdge(entity.Curve))
                        return false;
                    var uses = body.GetRadialEdgeUses(edge);
                    return uses.Length == 2 && uses[0].Face == id && uses[1].Face == id &&
                        uses[0].LoopIndex == j && uses[1].LoopIndex == j && uses[0].IsUpper != uses[1].IsUpper;
                }).ToHashSet();
                if (cuts.Count > 0 && body.TryReconnectPlanarLoop(loop, cuts) is { } rings)
                {
                    loops.AddRange(rings);
                    changed = true;
                }
                else
                    loops.Add(loop);
            }
            if (changed && body.TryWriteMergedFace(id, id, loops, plane, null, SurfaceSeamDirections.None, [], false, cancellationToken) is { } edit &&
                edit.Body.CheckFaceLoops(id, checkIntersections: true, cancellationToken).Length == 0)
                body = edit.Body;
        }
        return body;
    }

    private BrepLoop[]? TryReconnectPlanarLoop(BrepLoop loop, HashSet<BrepEdgeId> cuts)
    {
        // Each surviving directed use must belong to one closed ring after the paired slit uses are removed.
        var outgoing = new Dictionary<BrepVertexId, (BrepTrim Trim, BrepVertexId End)>();
        for (var i = 0; i < loop.TrimCount; i++)
        {
            var trim = loop.GetTrim(i);
            if (trim.Edge is not { } id)
                return null;
            if (cuts.Contains(id))
                continue;
            var edge = GetEdge(id);
            if (edge.StartVertex is not { } a || edge.EndVertex is not { } b)
                return null;
            var (start, end) = trim.IsReversed ? (b, a) : (a, b);
            if (!outgoing.TryAdd(start, (trim, end)))
                return null;
        }
        var rings = new List<BrepLoop>();
        while (outgoing.Count > 0)
        {
            var start = outgoing.Keys.First();
            var next = start;
            var ring = new List<BrepTrim>();
            do
            {
                if (!outgoing.Remove(next, out var use))
                    return null;
                ring.Add(use.Trim);
                next = use.End;
            } while (next != start);
            if (ring.Count < 3)
                return null;
            rings.Add(new(ring.ToArray()));
        }
        return rings.Count == 0 ? null : rings.ToArray();
    }
}
