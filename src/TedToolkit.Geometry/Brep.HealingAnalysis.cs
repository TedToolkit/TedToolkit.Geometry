// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the initial healer property caches in heal/heal_data/p2.rs.

using System.Collections.Immutable;

namespace TedToolkit.Geometry;

/// <summary>Findings from the initial tolerance and edge-geometry scan.</summary>
[Flags]
public enum BrepHealingFindings
{
    /// <summary>The scan found no defect or warning.</summary>
    None = 0,
    /// <summary>The stored tolerance is below the value implied by the measured gaps.</summary>
    SmallTolerance = 1,
    /// <summary>The stored tolerance exceeds the value implied by the measured gaps.</summary>
    LargeTolerance = 2,
    /// <summary>A measured gap is at least the reference tolerance.</summary>
    LargeGap = 4,
    /// <summary>The spatial edge is degenerate at the reference approximation scale.</summary>
    DegenerateEdge = 8,
    /// <summary>The modeled edge interval extends outside the natural curve domain.</summary>
    UncontainedEdge = 16,
    /// <summary>At least one applicable gap could not be measured.</summary>
    UnmeasuredGap = 32,
    /// <summary>The spatial curve could not be evaluated over its modeled interval.</summary>
    UnmeasuredCurve = 64,
}

/// <summary>The largest measured gap and the occurrence that supplied it.</summary>
/// <param name="Distance">The measured gap in model units.</param>
/// <param name="Occurrence">The incident trim, or null for free wire and point topology.</param>
/// <param name="AtEnd">Whether this gap uses the end of the directed occurrence, when applicable.</param>
/// <param name="ReverseFaceSide">Whether the measurement traverses the face in reverse.</param>
public readonly record struct BrepHealingGap(double Distance, BrepEdgeUseReference? Occurrence = null,
    bool AtEnd = false, bool ReverseFaceSide = false);

/// <summary>The first-stage healing properties of a spatial edge.</summary>
/// <param name="Edge">The spatial edge in the analyzed snapshot.</param>
/// <param name="Tolerance">The edge's stored tolerance.</param>
/// <param name="Interval">The modeled edge interval.</param>
/// <param name="NaturalInterval">The natural curve domain, if available.</param>
/// <param name="ApproximateLength">The five-chord length in model units, if available.</param>
/// <param name="LoopGap">The largest gap from an occurrence to the next edge along a face loop.</param>
/// <param name="FaceGap">The largest distance from an occurrence to its face support.</param>
/// <param name="Findings">The tolerance and geometry findings for this edge.</param>
public readonly record struct BrepHealingEdgeProperties(BrepEdgeId Edge, double Tolerance, ParameterInterval Interval,
    ParameterInterval? NaturalInterval, double? ApproximateLength, BrepHealingGap? LoopGap, BrepHealingGap? FaceGap,
    BrepHealingFindings Findings);

/// <summary>The first-stage healing properties of a topological vertex.</summary>
/// <param name="Vertex">The vertex in the analyzed snapshot.</param>
/// <param name="Tolerance">The vertex's stored tolerance.</param>
/// <param name="EdgeGap">The largest gap to an incident edge endpoint.</param>
/// <param name="FaceGap">The largest gap to an incident face support.</param>
/// <param name="Findings">The tolerance findings for this vertex.</param>
public readonly record struct BrepHealingVertexProperties(BrepVertexId Vertex, double Tolerance,
    BrepHealingGap? EdgeGap, BrepHealingGap? FaceGap, BrepHealingFindings Findings);

/// <summary>The initial tolerance findings for a face.</summary>
/// <param name="Face">The face in the analyzed snapshot.</param>
/// <param name="Tolerance">The face's authored tolerance.</param>
/// <param name="Findings">How the authored value compares with the reference tolerance.</param>
public readonly record struct BrepHealingFaceProperties(BrepFaceId Face, double Tolerance, BrepHealingFindings Findings);

/// <summary>Measurements used by the first stage of body healing, in topology order.</summary>
/// <param name="Edges">Properties indexed by spatial edge.</param>
/// <param name="Vertices">Properties indexed by vertex.</param>
/// <param name="Faces">Initial tolerance properties indexed by face.</param>
/// <param name="EdgeLengths">The eleven native length buckets.</param>
/// <param name="LoopGaps">The eleven native gap buckets for loop junctions.</param>
/// <param name="EdgeFaceGaps">The eleven native gap buckets for edge-to-support measurements.</param>
/// <param name="VertexEdgeGaps">The eleven native gap buckets for vertex-to-edge measurements.</param>
/// <param name="VertexFaceGaps">The eleven native gap buckets for vertex-to-support measurements.</param>
/// <param name="LongestEdge">The longest measured nondegenerate edge, or zero if absent.</param>
/// <param name="ShortestEdge">The shortest measured nondegenerate edge, if present.</param>
/// <param name="AverageEdgeLength">The mean length of measured nondegenerate edges, or zero if absent.</param>
/// <param name="MeasuredNondegenerateEdgeCount">The number of edges contributing to the length statistics.</param>
public sealed record BrepHealingAnalysis(ImmutableArray<BrepHealingEdgeProperties> Edges,
    ImmutableArray<BrepHealingVertexProperties> Vertices, ImmutableArray<BrepHealingFaceProperties> Faces,
    ImmutableArray<long> EdgeLengths, ImmutableArray<long> LoopGaps, ImmutableArray<long> EdgeFaceGaps,
    ImmutableArray<long> VertexEdgeGaps, ImmutableArray<long> VertexFaceGaps, double LongestEdge,
    double? ShortestEdge, double AverageEdgeLength, int MeasuredNondegenerateEdgeCount);

public sealed partial class Brep
{
    private const double HealingGapGain = 1.1;
    private const double HealingToleranceDelta = 1e-12;

    /// <summary>Measures the entity properties and gaps used to select the first healing edits.</summary>
    /// <param name="cancellationToken">Cancels the topology, edge and surface scans.</param>
    /// <returns>Measurements, tolerance findings and distributions in snapshot order.</returns>
    /// <exception cref="OperationCanceledException">Cancellation was requested.</exception>
    public BrepHealingAnalysis AnalyzeHealing(CancellationToken cancellationToken = default) =>
        new HealingMeasurements(this).Read(cancellationToken);

    private static bool NeedsHealingTolerance(BrepHealingFindings findings) =>
        (findings & (BrepHealingFindings.SmallTolerance | BrepHealingFindings.LargeTolerance)) != 0 &&
        (findings & (BrepHealingFindings.UnmeasuredGap | BrepHealingFindings.UnmeasuredCurve)) == 0;

    private static BrepHealingFindings CompareHealingTolerance(double tolerance, double desired) =>
        tolerance <= desired - HealingToleranceDelta ? BrepHealingFindings.SmallTolerance :
        tolerance >= desired + HealingToleranceDelta ? BrepHealingFindings.LargeTolerance : BrepHealingFindings.None;

    private static double HealingTolerance(double baseline, double firstGap, double faceGap, double incident = 0) =>
        Math.Max(Math.Max(baseline, incident), Math.Max(HealingGapGain * firstGap / 2, HealingGapGain * faceGap - baseline));

    private static int HealingGapBucket(double gap) => gap > 10 ? 10 : gap > 1e-6 ?
        (int)Math.Floor(Math.Log10(gap)) + 9 : gap > 1e-8 ? 2 : gap > 1e-10 ? 1 : 0;

    private sealed class HealingMeasurements(Brep body)
    {
        private readonly GapPair[] _edges = new GapPair[body.Edges.Length];
        private readonly GapPair[] _vertices = new GapPair[body.Vertices.Length];
        private readonly long[] _lengths = new long[11];
        private readonly long[] _loopGaps = new long[11];
        private readonly long[] _edgeFaceGaps = new long[11];
        private readonly long[] _vertexEdgeGaps = new long[11];
        private readonly long[] _vertexFaceGaps = new long[11];
        private readonly bool[] _faceEdges = new bool[body.Edges.Length];

        internal BrepHealingAnalysis Read(CancellationToken token)
        {
            token.ThrowIfCancellationRequested();
            var faces = ImmutableArray.CreateBuilder<BrepHealingFaceProperties>(body.Faces.Length);
            for (var i = 0; i < body.Faces.Length; i++)
            {
                var face = body.Faces[i];
                var id = new BrepFaceId(i);
                faces.Add(new(id, face.Tolerance, CompareHealingTolerance(face.Tolerance, DefaultTolerance)));
                for (var j = 0; j < face.Loops.Length; j++)
                    ReadLoop(id, face, j, token);
            }

            var edges = ImmutableArray.CreateBuilder<BrepHealingEdgeProperties>(body.Edges.Length);
            var longest = 0d;
            double? shortest = null;
            var average = 0d;
            var measured = 0;
            for (var i = 0; i < body.Edges.Length; i++)
            {
                token.ThrowIfCancellationRequested();
                var id = new BrepEdgeId(i);
                var edge = body.Edges[i];
                if (!_faceEdges[i])
                    ReadWireEndpoints(edge);
                var values = _edges[i];
                var findings = Findings(edge.Tolerance, values);
                var natural = ReadEdgeMetadata(edge, token, ref findings, out var length);
                edges.Add(new(id, edge.Tolerance, edge.Interval, natural, length, values.First, values.Face, findings));
                if (length is not { } finite)
                    continue;
                _lengths[LengthBucket(finite)]++;
                if ((findings & BrepHealingFindings.DegenerateEdge) != 0)
                    continue;
                longest = Math.Max(longest, finite);
                shortest = Math.Min(shortest ?? finite, finite);
                measured++;
                average += (finite - average) / measured;
            }

            var vertices = ImmutableArray.CreateBuilder<BrepHealingVertexProperties>(body.Vertices.Length);
            for (var i = 0; i < body.Vertices.Length; i++)
            {
                var tolerance = body.Vertices[i].Tolerance;
                var values = _vertices[i];
                vertices.Add(new(new(i), tolerance, values.First, values.Face, Findings(tolerance, values)));
            }
            return new(edges.MoveToImmutable(), vertices.MoveToImmutable(), faces.MoveToImmutable(),
                [.. _lengths], [.. _loopGaps], [.. _edgeFaceGaps], [.. _vertexEdgeGaps], [.. _vertexFaceGaps],
                longest, shortest, average, measured);
        }

        private void ReadLoop(BrepFaceId id, BrepFace face, int loopIndex, CancellationToken token)
        {
            var loopId = face.Loops[loopIndex];
            var loop = body.GetLoop(loopId);
            if (loop.Vertex is { } point)
                ReadPointFace(point, face, default, null);
            for (var i = 0; i < loop.TrimCount; i++)
            {
                token.ThrowIfCancellationRequested();
                var trim = loop.GetTrim(i);
                var occurrence = new BrepEdgeUseReference(id, loopIndex, i, trim.IsReversed);
                if (trim.Edge is not { } edge)
                {
                    if (trim.SingularVertex is { } singular)
                        ReadPointFace(singular, face, trim, occurrence);
                    continue;
                }
                _faceEdges[edge.Index] = true;
                ref var values = ref _edges[edge.Index];
                try
                {
                    var forward = body.GetLoopEndGap(new(id, false), loopId, i);
                    Add(ref values.First, new(forward.Distance, occurrence, AtEnd: true), _loopGaps);
                    var reverse = body.GetLoopEndGap(new(id, true), loopId, loop.TrimCount - 1 - i);
                    Add(ref values.First, new(reverse.Distance, occurrence, AtEnd: true, ReverseFaceSide: true), _loopGaps);
                    if (body.TryGetMaximumEdgeFaceGap(occurrence, out var support, token))
                        Add(ref values.Face, new(support.Target.Distance, occurrence), _edgeFaceGaps, count: 2);
                    else
                        values.Incomplete = true;
                }
                catch (Exception error) when (CannotMeasure(error))
                {
                    values.Incomplete = true;
                }

                ReadEndpoint(occurrence, body.Edges[edge.Index], atEnd: false, trim.IsReversed);
                ReadEndpoint(occurrence, body.Edges[edge.Index], atEnd: true, trim.IsReversed);
            }
        }

        private void ReadEndpoint(BrepEdgeUseReference occurrence, BrepEdge edge, bool atEnd, bool reversed)
        {
            if ((atEnd == reversed ? edge.StartVertex : edge.EndVertex) is not { } id)
                return;
            ref var values = ref _vertices[id.Index];
            try
            {
                if (body.GetEdgeUseVertexGap(occurrence, atEnd) is not { } gap)
                {
                    values.Incomplete = true;
                    return;
                }
                Add(ref values.First, new(gap.EdgeDistance, occurrence, atEnd), _vertexEdgeGaps);
                if (gap.FaceFoot is { } foot)
                    Add(ref values.Face, new(foot.Distance, occurrence, atEnd), _vertexFaceGaps);
                else
                    values.Incomplete = true;
            }
            catch (Exception error) when (CannotMeasure(error))
            {
                values.Incomplete = true;
            }
        }

        private void ReadPointFace(BrepVertexId vertex, BrepFace face, BrepTrim trim, BrepEdgeUseReference? occurrence)
        {
            ref var values = ref _vertices[vertex.Index];
            try
            {
                if (body.TryProjectVertexToFace(face, body.Vertices[vertex.Index].Point, trim, false, out var foot))
                    Add(ref values.Face, new(foot.Distance, occurrence), _vertexFaceGaps, count: 2);
                else
                    values.Incomplete = true;
            }
            catch (Exception error) when (CannotMeasure(error))
            {
                values.Incomplete = true;
            }
        }

        private void ReadWireEndpoints(BrepEdge edge)
        {
            Sample(edge.StartVertex, edge.Interval.Min, SplineKnotSide.Right, atEnd: false);
            Sample(edge.EndVertex, edge.Interval.Max, SplineKnotSide.Left, atEnd: true);

            void Sample(BrepVertexId? id, double parameter, SplineKnotSide side, bool atEnd)
            {
                if (id is not { } vertex)
                    return;
                ref var values = ref _vertices[vertex.Index];
                try
                {
                    var distance = edge.Curve.Evaluate(parameter, side).OffsetFrom(body.Vertices[vertex.Index].Point).Length;
                    if (double.IsFinite(distance))
                        Add(ref values.First, new(distance, AtEnd: atEnd), _vertexEdgeGaps);
                    else
                        values.Incomplete = true;
                }
                catch (Exception error) when (CannotMeasure(error))
                {
                    values.Incomplete = true;
                }
            }
        }

        private static ParameterInterval? ReadEdgeMetadata(BrepEdge edge, CancellationToken token,
            ref BrepHealingFindings findings, out double? length)
        {
            length = null;
            var curve = edge.Curve;
            if (curve is null || !(curve.DomainStart <= curve.DomainEnd))
            {
                findings |= BrepHealingFindings.UnmeasuredCurve;
                return null;
            }
            var natural = new ParameterInterval(curve.DomainStart, curve.DomainEnd);
            if (!natural.Contains(edge.Interval.Min) || !natural.Contains(edge.Interval.Max))
                findings |= BrepHealingFindings.UncontainedEdge;
            try
            {
                length = MeasureEdgeValidationLength(edge.Interval, curve.Evaluate, token);
                if (IsHealingDegenerate(curve, edge.Interval, natural, length.Value))
                    findings |= BrepHealingFindings.DegenerateEdge;
            }
            catch (Exception error) when (CannotMeasure(error))
            {
                findings |= BrepHealingFindings.UnmeasuredCurve;
            }
            return natural;
        }

        private static bool IsHealingDegenerate(ICurve3d curve, ParameterInterval range, ParameterInterval natural, double length)
        {
            const double approximate = DefaultTolerance / 2;
            if (curve is LineSegment3d or Line3d)
                return length < approximate;
            if (range == natural && curve is BSplineCurve spline)
            {
                var hull = Bounds3d.Empty;
                foreach (var point in spline.ControlPoints)
                    hull = hull.Include(point);
                return hull.IsPointSized(Math.Max(approximate,
                    HealingToleranceDelta * (1 + Math.Max(hull.Min.MaximumMagnitude, hull.Max.MaximumMagnitude))));
            }
            if (range.Min == range.Max)
                return true;
            var start = curve.Evaluate(range.Min);
            var tolerance = Math.Max(approximate, HealingToleranceDelta * (1 + start.MaximumMagnitude));
            return curve.Evaluate(range.Max, SplineKnotSide.Left).OffsetFrom(start).Length < tolerance &&
                curve.EvaluateJet(range.Min, SplineKnotSide.Right).FirstDerivative.Length * range.Length <= tolerance &&
                curve.EvaluateJet(range.Max, SplineKnotSide.Left).FirstDerivative.Length * range.Length <= tolerance &&
                curve.EvaluateJet(range.Evaluate(.4567), SplineKnotSide.Right).FirstDerivative.Length * range.Length <= tolerance;
        }

        private static BrepHealingFindings Findings(double tolerance, GapPair values)
        {
            var first = values.First?.Distance ?? 0;
            var face = values.Face?.Distance ?? 0;
            var findings = CompareHealingTolerance(tolerance, HealingTolerance(DefaultTolerance, first, face));
            if (Math.Max(first, face) >= DefaultTolerance)
                findings |= BrepHealingFindings.LargeGap;
            return values.Incomplete ? findings | BrepHealingFindings.UnmeasuredGap : findings;
        }

        private static void Add(ref BrepHealingGap? maximum, BrepHealingGap value, long[] histogram, int count = 1)
        {
            if (maximum is null || value.Distance > maximum.Value.Distance)
                maximum = value;
            histogram[HealingGapBucket(value.Distance)] += count;
        }

        private static int LengthBucket(double length) => length < 1e-5 ? 0 : length > 1e4 ?
            10 : (int)Math.Floor(Math.Log10(length)) + 6;

        private static bool CannotMeasure(Exception error) =>
            error is ArithmeticException or ArgumentOutOfRangeException or NotSupportedException;

        private struct GapPair
        {
            internal BrepHealingGap? First;
            internal BrepHealingGap? Face;
            internal bool Incomplete;
        }
    }
}
