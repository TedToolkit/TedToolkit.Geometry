// Adapts SolidCore's assembly.rs::split_long_wound_edges and assembly/seams.rs::split_edge.

using System.Collections.Immutable;
using System.Diagnostics.CodeAnalysis;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Convert;

/// <summary>Contains a wound face's recovered loops and expanded geometry tables.</summary>
/// <param name="Vertices">The vertex table, including new vertices at the splits.</param>
/// <param name="Edges">The input spatial edge table with split pieces added. The recovered loops index this table.</param>
/// <param name="Loops">The recovered, oriented loops in input order.</param>
/// <param name="EdgePieces">The edges replacing each input edge in increasing parameter order.</param>
public sealed record WoundParameterLoopAssembly(
    ImmutableArray<VertexRecord> Vertices, ImmutableArray<EdgeRecord> Edges,
    ImmutableArray<LoopRecord> Loops, ImmutableArray<ImmutableArray<int>> EdgePieces);

public static partial class BrepConverter
{
    /// <summary>Recovers wound loops and subdivides spline edges with large trim control nets.</summary>
    /// <param name="form">The multi-turn cylinder or cone form.</param>
    /// <param name="vertices">The input vertex table referenced by the edge endpoints.</param>
    /// <param name="edges">The input edge table referenced by the boundary occurrences.</param>
    /// <param name="boundaries">The ordered edge occurrences of each loop.</param>
    /// <param name="assembly">The updated tables and loops on success.</param>
    /// <param name="tolerance">The positive model-space tracing tolerance, at most 1000 model units.</param>
    /// <returns>True when the subdivided loops can be placed on the multi-turn form.</returns>
    /// <remarks>Use during face assembly, before authoring the body's radial incidence lists.
    /// When exporting only the recovered faces, <see cref="BrepRecord.CreateCanonicalPart"/> removes unreachable table entries.</remarks>
    /// <exception cref="ArgumentException">An input table, form, edge occurrence, or tolerance is invalid.</exception>
    public static bool TryRecoverWoundParameterLoops(SurfaceSplineForm form,
        ImmutableArray<VertexRecord> vertices, ImmutableArray<EdgeRecord> edges,
        IReadOnlyList<IReadOnlyList<ParameterLoopUse>> boundaries,
        [NotNullWhen(true)] out WoundParameterLoopAssembly? assembly, double tolerance = 1e-7)
    {
        ArgumentNullException.ThrowIfNull(form);
        ArgumentNullException.ThrowIfNull(boundaries);
        ValidateWoundSplitTolerance(tolerance);
        if (form.ModeledDomain.Width <= 4)
            throw new ArgumentException("The form must span more than one turn.", nameof(form));
        if (vertices.IsDefault || edges.IsDefault || edges.Any(edge => edge is null || edge.Uses.HasValue))
            throw new ArgumentException("Supply vertex and edge tables before authoring radial incidence.");
        var cuts = new Dictionary<int, SortedSet<double>>();
        var reaches = new Dictionary<int, double>();
        var count = 0;
        foreach (var boundary in boundaries)
        {
            ArgumentNullException.ThrowIfNull(boundary);
            if (boundary.Count == 0 || boundary.Count > SurfaceParameterCurves.MaximumBoundaryUses - count)
                throw new ArgumentOutOfRangeException(nameof(boundaries));
            count += boundary.Count;
            foreach (var use in boundary)
            {
                if (use.Edge < 0 || use.Edge >= edges.Length)
                    throw new ArgumentOutOfRangeException(nameof(boundaries), $"An occurrence references edge {use.Edge}.");
                if (use.AuthoredCurve is null)
                {
                    var reach = use.EdgeTolerance > tolerance && use.EdgeTolerance <= SurfaceParameterCurves.MaximumTolerance
                        ? use.EdgeTolerance : tolerance;
                    reaches[use.Edge] = Math.Min(reaches.GetValueOrDefault(use.Edge, reach), reach);
                }
            }
        }
        foreach (var (edge, reach) in reaches)
            AddWoundCuts(edges, edge, form.Label, reach, cuts);

        var partition = PartitionEdges(vertices, edges, cuts);
        var expanded = new ParameterLoopUse[boundaries.Count][];
        for (var i = 0; i < boundaries.Count; i++)
        {
            var uses = new List<ParameterLoopUse>();
            foreach (var use in boundaries[i])
            {
                var pieces = partition.EdgePieces[use.Edge];
                if (pieces.Length == 1)
                {
                    uses.Add(use);
                    continue;
                }
                var original = edges[use.Edge];
                var authored = use.AuthoredCurve is { } supplied ? UvCurveConverter.ToKernel(supplied) : null;
                if (authored is not null)
                    SurfaceParameterCurves.ValidateAuthoredCurve(authored, new(original.Start, original.End));
                for (var j = 0; j < pieces.Length; j++)
                {
                    var index = pieces[use.IsReversed ? pieces.Length - 1 - j : j];
                    var piece = partition.Edges[index];
                    var uv = authored is null ? null : ExtractUv(authored,
                        CutInterval(original, piece, new(authored.DomainStart, authored.DomainEnd)));
                    uses.Add(use with { Edge = index, AuthoredCurve = uv });
                }
            }
            expanded[i] = [.. uses];
        }
        assembly = null;
        if (!TryRecoverWoundParameterLoops(form, partition.Edges, expanded, out var loops, tolerance))
            return false;
        assembly = new(partition.Vertices, partition.Edges, [.. loops], partition.EdgePieces);
        return true;
    }

    /// <summary>Splits long spline edges of assembled multi-turn faces and updates every incident trim.</summary>
    /// <param name="record">A valid B-rep containing the original topology and trims.</param>
    /// <param name="tolerance">The positive model-space tracing tolerance, at most 1000 model units.</param>
    /// <returns>The subdivided B-rep, or the input instance when no split is needed.</returns>
    /// <remarks>
    /// The initial part retains the original edge index. Each split vertex is shared by all
    /// occurrences. Existing UV supports keep their parameterization and receive active windows.
    /// </remarks>
    /// <exception cref="ArgumentException">The record structure, incidence, or tolerance is invalid.</exception>
    public static BrepRecord SplitLongWoundEdges(BrepRecord record, double tolerance = 1e-7)
    {
        ArgumentNullException.ThrowIfNull(record);
        ValidateWoundSplitTolerance(tolerance);
        record.ValidateTopology();
        var cuts = new Dictionary<int, SortedSet<double>>();
        var inspected = new Dictionary<int, BrepEdge>();
        foreach (var face in record.Faces)
        {
            if (face.SurfaceLabel is not (CylinderSurfaceRecord or ConeSurfaceRecord))
                continue;
            var label = ReadLabel(face.SurfaceLabel);
            TrimRecord[][] boundaries = face.Loops.Select(loop => record.Loops[loop].Trims.Where(trim => trim.Edge.HasValue).ToArray())
                .Where(loop => loop.Length > 0).ToArray();
            var indices = boundaries.SelectMany(loop => loop.Select(trim => trim.Edge!.Value)).Distinct()
                .Where(index => record.Edges[index].Curve is SplineCurveRecord or HomogeneousSplineCurveRecord).Order().ToArray();
            if (indices.Length == 0 || !IsWound(label, boundaries))
                continue;
            foreach (var index in indices)
                AddWoundCuts(record.Edges, index, label, tolerance, cuts);
        }
        if (cuts.Count == 0)
            return record;
        var partition = PartitionEdges(record.Vertices, record.Edges, cuts);
        return RewriteEdgeOccurrences(record, partition);

        bool IsWound(IBrepFaceLabel label, TrimRecord[][] boundaries)
        {
            SurfaceBoundaryEdge Read(TrimRecord trim)
            {
                var id = trim.Edge!.Value;
                if (!inspected.TryGetValue(id, out var edge))
                {
                    edge = ReadEdge(record.Edges[id]);
                    inspected.Add(id, edge);
                }
                return new(edge.Curve, edge.Interval, trim.IsReversed);
            }
            var spatial = boundaries.Select(loop => loop.Select(Read).ToArray()).ToArray();
            try
            {
                return SurfaceBoundaryExtent.TryMeasure(label, spatial, tolerance, out var domain) &&
                    domain.Width > SurfaceSplineForm.MaximumSingleTurn;
            }
            catch (ArithmeticException)
            {
                return false;
            }
        }
    }

    private static void ValidateWoundSplitTolerance(double tolerance)
    {
        if (!(tolerance > 0 && tolerance <= SurfaceParameterCurves.MaximumTolerance))
            throw new ArgumentOutOfRangeException(nameof(tolerance));
    }

    private static void AddWoundCuts(ImmutableArray<EdgeRecord> edges, int index, IBrepFaceLabel label, double tolerance,
        Dictionary<int, SortedSet<double>> cuts)
    {
        var edge = edges[index];
        if (edge.Curve is not (SplineCurveRecord or HomogeneousSplineCurveRecord))
            return;
        if (!(edge.Start < edge.End))
            throw new ArgumentException($"Edge {index} must have an increasing modeled interval.", nameof(edges));
        var source = ReadEdge(edge);
        var existing = cuts.GetValueOrDefault(index);
        double[] bounds = existing is null ? [edge.Start, edge.End] : [edge.Start, .. existing, edge.End];
        for (var i = 0; i + 1 < bounds.Length; i++)
        {
            var planned = SurfaceParameterCurves.PlanWoundSplits(label, new(source.Curve, new(bounds[i], bounds[i + 1])), tolerance);
            if (planned.Length == 0)
                continue;
            if (existing is null)
            {
                existing = [];
                cuts.Add(index, existing);
            }
            existing.UnionWith(planned);
        }
    }

    private static EdgePartition PartitionEdges(ImmutableArray<VertexRecord> vertices, ImmutableArray<EdgeRecord> edges,
        Dictionary<int, SortedSet<double>> cuts)
    {
        var points = vertices.ToBuilder();
        var spatial = edges.ToBuilder();
        var map = ImmutableArray.CreateBuilder<ImmutableArray<int>>(edges.Length);
        for (var i = 0; i < edges.Length; i++)
        {
            if (!cuts.TryGetValue(i, out var locations))
            {
                map.Add([i]);
                continue;
            }
            var edge = edges[i];
            var support = ReadEdge(edge).Curve;
            var first = edge.StartVertex;
            var start = edge.Start;
            var ids = ImmutableArray.CreateBuilder<int>(locations.Count + 1);
            foreach (var location in locations)
            {
                var next = points.Count;
                points.Add(new(CoordinateConversion.Write(support.Evaluate(location)), null));
                Append(location, next);
                start = location;
                first = next;
            }
            Append(edge.End, edge.EndVertex);
            map.Add(ids.MoveToImmutable());

            void Append(double end, int? last)
            {
                var piece = edge with { Start = start, End = end, StartVertex = first, EndVertex = last };
                if (ids.Count == 0)
                {
                    spatial[i] = piece;
                    ids.Add(i);
                }
                else
                {
                    ids.Add(spatial.Count);
                    spatial.Add(piece);
                }
            }
        }
        return new(points.ToImmutable(), spatial.ToImmutable(), map.MoveToImmutable());
    }

    private static BrepRecord RewriteEdgeOccurrences(BrepRecord record, EdgePartition partition)
    {
        var loops = record.Loops.ToBuilder();
        var offsets = new int[loops.Count][];
        for (var i = 0; i < loops.Count; i++)
        {
            var loop = loops[i];
            var trims = ImmutableArray.CreateBuilder<TrimRecord>();
            offsets[i] = new int[loop.Trims.Length];
            for (var j = 0; j < loop.Trims.Length; j++)
            {
                offsets[i][j] = trims.Count;
                var trim = loop.Trims[j];
                if (trim.Edge is not { } index || partition.EdgePieces[index].Length == 1)
                {
                    trims.Add(trim);
                    continue;
                }
                var pieces = partition.EdgePieces[index];
                var curve = ReadTrim(trim).ParameterCurve;
                var active = new ParameterInterval(curve.DomainStart, curve.DomainEnd);
                for (var k = 0; k < pieces.Length; k++)
                {
                    var piece = pieces[trim.IsReversed ? pieces.Length - 1 - k : k];
                    var range = CutInterval(record.Edges[index], partition.Edges[piece], active);
                    trims.Add(trim with { Edge = piece, ParameterInterval = new(range.Min, range.Max) });
                }
            }
            loops[i] = loop with { Trims = trims.ToImmutable() };
        }

        var edges = partition.Edges.ToBuilder();
        for (var i = 0; i < record.Edges.Length; i++)
        {
            if (record.Edges[i].Uses is not { } oldUses)
                continue;
            var pieces = partition.EdgePieces[i];
            for (var part = 0; part < pieces.Length; part++)
            {
                var uses = ImmutableArray.CreateBuilder<EdgeUseReferenceRecord>(oldUses.Length);
                foreach (var use in oldUses)
                {
                    var loop = record.Faces[use.Face].Loops[use.LoopIndex];
                    var position = offsets[loop][use.TrimIndex] + (use.IsUpper ? pieces.Length - 1 - part : part);
                    uses.Add(use with { TrimIndex = position });
                }
                var index = pieces[part];
                edges[index] = edges[index] with { Uses = uses.MoveToImmutable() };
            }
        }
        var result = record with
        {
            Vertices = partition.Vertices, Edges = edges.MoveToImmutable(), Loops = loops.MoveToImmutable(),
            Shells = [.. record.Shells.Select(shell => shell with
            {
                WireEdges = [.. shell.WireEdges.SelectMany(index => partition.EdgePieces[index])],
            })],
        };
        result.ValidateTopology();
        return result;
    }

    private static ParameterInterval CutInterval(EdgeRecord original, EdgeRecord piece, ParameterInterval active)
    {
        if (active.HasSameBounds(original.Start, original.End))
            return new(piece.Start, piece.End);
        var length = original.End - original.Start;
        return new(active.Evaluate((piece.Start - original.Start) / length), active.Evaluate((piece.End - original.Start) / length));
    }

    private static UvCurveRecord ExtractUv(ICurve2d curve, ParameterInterval interval)
    {
        var source = curve is BSplineCurve2d polynomial ? polynomial.EmbeddedCurve : ((HomogeneousBSplineCurve2d)curve).EmbeddedCurve;
        var bounded = source.Extract(interval);
        if (curve is BSplineCurve2d)
        {
            var points = bounded.ControlPoints.ToArray().Select(p => new Point2d(p.Numerator.X, p.Numerator.Y)).ToArray();
            return UvCurveConverter.ToRecord(new BSplineCurve2d(bounded.Degree, points, bounded.Knots));
        }
        var controls = bounded.ControlPoints.ToArray().Select(p => new HomogeneousPoint2d(new(p.Numerator.X, p.Numerator.Y), p.Weight)).ToArray();
        return UvCurveConverter.ToRecord(new HomogeneousBSplineCurve2d(bounded.Degree, controls, bounded.Knots));
    }

    private sealed record EdgePartition(ImmutableArray<VertexRecord> Vertices, ImmutableArray<EdgeRecord> Edges,
        ImmutableArray<ImmutableArray<int>> EdgePieces);
}
