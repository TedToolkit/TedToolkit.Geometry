// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts section_frames and section_frames_outward in sweep/section_blend.rs.

using System.Collections.Immutable;

namespace TedToolkit.Geometry;

public sealed partial class Brep
{
    /// <summary>Samples an edge chain and reads the departure shape from a face common to the chain.</summary>
    /// <param name="chain">The ordered edge IDs. Adjacent edges must share their traversed endpoint.</param>
    /// <param name="leave">The finite direction, with length at least 1e-12, to project into the support face at each station.</param>
    /// <param name="stations">The number of equally spaced arc-length stations, from two through 257.</param>
    /// <param name="minimumInPlaneShare">The minimum fraction of the leave direction in the support tangent plane at the first edge's parameter midpoint.</param>
    /// <returns>Frames from the start to the end of the walked chain, including both endpoints.</returns>
    /// <remarks>A single edge follows its increasing parameter direction. A station at a shared endpoint uses
    /// the preceding edge. The incident face that retains the most of <paramref name="leave"/> at the first
    /// edge's midpoint supplies all station derivatives. Ties follow the first edge's radial order.
    /// The derivatives use the untrimmed spline form, including the fitted spline for a procedural face.</remarks>
    /// <exception cref="ArgumentException">The chain is empty, disconnected, or has no positive length, or the direction is invalid.</exception>
    /// <exception cref="ArgumentOutOfRangeException">An edge ID, the station count, or the plane share is invalid.</exception>
    /// <exception cref="NotSupportedException">No common support meets the request or a station has no regular departure.</exception>
    /// <exception cref="ArithmeticException">A required length or derivative exceeds double precision.</exception>
    public ImmutableArray<SectionBlendFrame> GetSectionBlendFrames(ReadOnlySpan<BrepEdgeId> chain, Vector3d leave,
        int stations, double minimumInPlaneShare = 0)
    {
        if (!(minimumInPlaneShare >= 0 && minimumInPlaneShare <= 1))
            throw new ArgumentOutOfRangeException(nameof(minimumInPlaneShare));
        if (!leave.TryUnitize(out var direction))
            throw new ArgumentException("Supply a finite leave direction with length at least 1e-12.", nameof(leave));
        return SampleSectionBlendChain(chain, direction, stations, minimumInPlaneShare, outward: false);
    }

    /// <summary>Samples an edge chain using the departure across the common support face's boundary.</summary>
    /// <param name="chain">The ordered edge IDs. Adjacent edges must share their traversed endpoint.</param>
    /// <param name="toward">The finite direction, with length at least 1e-12, used to choose between support faces.</param>
    /// <param name="stations">The number of equally spaced arc-length stations, from two through 257.</param>
    /// <returns>Frames whose leave directions point out of the selected face across its first occurrence of each edge.</returns>
    /// <remarks>The selected face maximizes the dot product of <paramref name="toward"/> with the outward
    /// direction at the first edge's parameter midpoint. Ties follow that edge's radial order. Reversing the
    /// chain can change station order and support selection. Outward remains across the same local face edge.
    /// The derivatives use the untrimmed spline form, including the fitted spline for a procedural face.</remarks>
    /// <exception cref="ArgumentException">The chain is empty, disconnected, or has no positive length, or the direction is invalid.</exception>
    /// <exception cref="ArgumentOutOfRangeException">An edge ID or the station count is invalid.</exception>
    /// <exception cref="NotSupportedException">There is no common support or a station has no regular departure.</exception>
    /// <exception cref="ArithmeticException">A required length, binormal, or derivative exceeds double precision.</exception>
    public ImmutableArray<SectionBlendFrame> GetOutwardSectionBlendFrames(ReadOnlySpan<BrepEdgeId> chain, Vector3d toward, int stations)
    {
        if (!toward.TryUnitize(out var direction))
            throw new ArgumentException("Supply a finite direction toward the blend with length at least 1e-12.", nameof(toward));
        return SampleSectionBlendChain(chain, direction, stations, 0, outward: true);
    }

    private readonly record struct SectionBlendRun(BrepEdgeId Id, BrepEdge Edge, bool IsReversed, double Length, double Accuracy);

    private ImmutableArray<SectionBlendFrame> SampleSectionBlendChain(ReadOnlySpan<BrepEdgeId> chain, Vector3d direction,
        int stations, double minimumInPlaneShare, bool outward)
    {
        if (stations is < 2 or > SectionBlendDefinition.MaximumStations)
            throw new ArgumentOutOfRangeException(nameof(stations));
        if (chain.IsEmpty)
            throw new ArgumentException("Supply at least one edge.", nameof(chain));

        var runs = WalkSectionBlendChain(chain, out var total);
        var first = runs[0];
        var middle = double.Lerp(first.Edge.Interval.Min, first.Edge.Interval.Max, 0.5);
        var middlePoint = first.Edge.Curve.Evaluate(middle);
        var support = SelectSectionBlendSupport(chain, direction, outward, middle, middlePoint, minimumInPlaneShare);
        var surface = GetFace(support).NurbsForm;
        var result = ImmutableArray.CreateBuilder<SectionBlendFrame>(stations);
        var current = 0;
        var walked = 0d;
        for (var i = 0; i < stations; i++)
        {
            var distance = total * (i / (stations - 1d));
            // A station exactly at a join carries the incoming edge's occurrence.
            while (current < runs.Length - 1 && distance > walked + runs[current].Length)
                walked += runs[current++].Length;
            var run = runs[current];
            var parameter = FindSectionBlendParameter(run, distance - walked);
            var point = run.Edge.Curve.Evaluate(parameter);
            var leave = outward ? ReadSectionBlendOutward(run.Id, support, parameter) : direction;
            result.Add(ReadSectionBlendFrame(surface, point, leave));
        }
        return result.MoveToImmutable();
    }

    private SectionBlendRun[] WalkSectionBlendChain(ReadOnlySpan<BrepEdgeId> chain, out double total)
    {
        var runs = new SectionBlendRun[chain.Length];
        BrepVertexId? at = null;
        total = 0;
        for (var i = 0; i < chain.Length; i++)
        {
            var id = chain[i];
            var edge = RequireEdgeForQuery(id);
            var reversed = false;
            if (i == 0 && chain.Length > 1)
            {
                var next = RequireEdgeForQuery(chain[1]);
                reversed = edge.EndVertex is not { } end || (end != next.StartVertex && end != next.EndVertex);
            }
            else if (i > 0)
            {
                if (at is null || (at != edge.StartVertex && at != edge.EndVertex))
                    throw new ArgumentException("Consecutive section edges must share a traversed endpoint.", nameof(chain));
                reversed = at != edge.StartVertex;
            }
            at = reversed ? edge.StartVertex : edge.EndVertex;
            var chord = edge.Curve.Evaluate(edge.Interval.Max).OffsetFrom(edge.Curve.Evaluate(edge.Interval.Min)).Length;
            var accuracy = 1e-9 * (1 + chord);
            if (!double.IsFinite(accuracy))
                throw new ArithmeticException("The section edge chord exceeds double precision.");
            var length = BrepCurveGeometry.GetLength(edge, accuracy);
            runs[i] = new(id, edge, reversed, length, accuracy);
            total += length;
        }
        if (!double.IsFinite(total))
            throw new ArithmeticException("The section chain length exceeds double precision.");
        if (total <= 0)
            throw new ArgumentException("The section chain requires positive length.", nameof(chain));
        return runs;
    }

    private BrepFaceId SelectSectionBlendSupport(ReadOnlySpan<BrepEdgeId> chain, Vector3d direction, bool outward,
        double middle, Point3d position, double minimumInPlaneShare)
    {
        var common = new HashSet<BrepFaceId>();
        var candidates = new List<BrepFaceId>();
        foreach (var use in GetRadialEdgeUses(chain[0]))
            if (common.Add(use.Face))
                candidates.Add(use.Face);
        foreach (var edge in chain[1..])
        {
            var incident = new HashSet<BrepFaceId>();
            foreach (var use in GetRadialEdgeUses(edge))
                incident.Add(use.Face);
            common.IntersectWith(incident);
        }

        BrepFaceId? selected = null;
        var best = double.NegativeInfinity;
        foreach (var face in candidates)
        {
            if (!common.Contains(face))
                continue;
            double score;
            if (outward)
                score = ReadSectionBlendOutward(chain[0], face, middle).Dot(direction);
            else
            {
                var surface = GetFace(face).NurbsForm;
                if (!surface.TryDropPoint(position, out var foot))
                    continue;
                var uv = foot.Parameters;
                const SplineKnotSide left = SplineKnotSide.Left;
                var (_, du, dv) = surface.EvaluateWithDerivatives(uv.X, uv.Y, left, left);
                if (!du.Cross(dv).TryUnitize(out var normal))
                    continue;
                score = direction.Subtract(normal.Scale(direction.Dot(normal))).Length;
            }
            if (score > best)
                (selected, best) = (face, score);
        }
        if (selected is not { } support || !outward && best < minimumInPlaneShare)
            throw new NotSupportedException("No support face common to the section edges meets the departure request.");
        return support;
    }

    private Vector3d ReadSectionBlendOutward(BrepEdgeId edge, BrepFaceId face, double parameter)
    {
        foreach (var use in GetRadialEdgeUses(edge))
        {
            if (use.Face != face)
                continue;
            if (TryGetEdgeUseBinormal(use, parameter, new(face, false), out var value, projectWhenTrimMissing: true))
                return value.Binormal.Scale(-1);
            break;
        }
        throw new NotSupportedException("The support face has no regular outward direction at this station.");
    }

    private static double FindSectionBlendParameter(SectionBlendRun run, double distance)
    {
        var interval = run.Edge.Interval;
        var start = run.IsReversed ? interval.Max : interval.Min;
        var end = run.IsReversed ? interval.Min : interval.Max;
        if (distance <= 0)
            return start;
        if (distance >= run.Length)
            return end;
        if (run.Edge.Curve is Line3d or LineSegment3d or Circle3d or CircularArc3d)
            return double.Lerp(start, end, distance / run.Length);
        if (run.Edge.Curve is BSplineCurve spline)
            return interval.Clamp(spline.FindParameterAtArcLength(start, run.IsReversed ? -distance : distance, 1e-10).Parameter);

        // Keep the original parameter when the edge is a trace or an analytic curve of variable speed.
        var lower = start;
        var upper = end;
        var parameter = double.Lerp(start, end, distance / run.Length);
        for (var iteration = 0; iteration < 64; iteration++)
        {
            var partial = BrepCurveGeometry.GetLength(run.Edge with { Interval = new(start, parameter) }, run.Accuracy);
            if (Math.Abs(partial - distance) <= run.Accuracy)
                return parameter;
            if (partial < distance)
                lower = parameter;
            else
                upper = parameter;
            parameter = double.Lerp(lower, upper, 0.5);
            if (parameter == lower || parameter == upper)
                return parameter;
        }
        throw new ArithmeticException("An arc-length station could not be located on the edge.");
    }

    private static SectionBlendFrame ReadSectionBlendFrame(BSplineSurface surface, Point3d point, Vector3d leave)
    {
        if (!surface.TryDropPoint(point, out var foot))
            throw new NotSupportedException("The station has no closest point on its support surface.");
        var uv = foot.Parameters;
        var sideU = SplineKnotSide.Left;
        var sideV = SplineKnotSide.Left;
        Span<Vector3d> derivatives = stackalloc Vector3d[15];
        for (var attempt = 0; attempt < 4; attempt++)
        {
            surface.EvaluateDerivatives(uv.X, uv.Y, 3, 3, derivatives, sideU, sideV);
            var su = derivatives[3];
            var sv = derivatives[0];
            if (!su.Cross(sv).TryUnitize(out var normal) ||
                !leave.Subtract(normal.Scale(leave.Dot(normal))).TryUnitize(out var tangent))
                throw new NotSupportedException("The station is singular or the leave direction is normal to its support.");
            var (a, b, c) = (su.Dot(su), su.Dot(sv), sv.Dot(sv));
            var determinant = a * c - b * b;
            if (!(determinant > 0))
                throw new NotSupportedException("The station has a singular surface parameter basis.");
            var (wu, wv) = (tangent.Dot(su), tangent.Dot(sv));
            var u = (c * wu - b * wv) / determinant;
            var v = (a * wv - b * wu) / determinant;
            // Read the derivatives on the existing support side, approaching the knot along the leave direction.
            var nextU = SupportKnotSide(u, sideU);
            var nextV = SupportKnotSide(v, sideV);
            if (nextU != sideU || nextV != sideV)
            {
                (sideU, sideV) = (nextU, nextV);
                continue;
            }

            var first = su.Scale(u).Add(sv.Scale(v));
            var second = derivatives[7].Scale(u * u).Add(derivatives[4].Scale(2 * u * v)).Add(derivatives[1].Scale(v * v));
            var third = derivatives[11].Scale(u * u * u).Add(derivatives[8].Scale(3 * u * u * v))
                .Add(derivatives[5].Scale(3 * u * v * v)).Add(derivatives[2].Scale(v * v * v));
            return ReadSectionBlendShape(point, tangent, first, second, third);
        }
        throw new NotSupportedException("The support frame has no consistent one-sided derivative at this station.");
    }

    private static SplineKnotSide SupportKnotSide(double velocity, SplineKnotSide current) =>
        velocity < 0 ? SplineKnotSide.Right : velocity > 0 ? SplineKnotSide.Left : current;

    private static SectionBlendFrame ReadSectionBlendShape(Point3d point, Vector3d leave, Vector3d first, Vector3d second, Vector3d third)
    {
        if (!first.TryGetLengthAndDirection(out var speed, out var tangent) || !double.IsFinite(speed))
            throw new ArithmeticException("The departure speed is not finite and positive.");
        var speedDerivative = tangent.Dot(second);
        var across = second.Subtract(tangent.Scale(speedDerivative));
        var tangentDerivative = across.Divide(speed);
        var curvature = tangentDerivative.Divide(speed);
        var speedSecond = tangentDerivative.Dot(second) + tangent.Dot(third);
        var acrossDerivative = third.Subtract(tangentDerivative.Scale(speedDerivative)).Subtract(tangent.Scale(speedSecond));
        var curvatureChange = acrossDerivative.Divide(speed).Divide(speed)
            .Subtract(curvature.Scale(2 * (speedDerivative / speed))).Divide(speed);
        if (!curvature.IsFinite || !curvatureChange.IsFinite)
            throw new ArithmeticException("The station's departure shape exceeds double precision.");
        return new(point, leave, curvature, curvatureChange);
    }
}
