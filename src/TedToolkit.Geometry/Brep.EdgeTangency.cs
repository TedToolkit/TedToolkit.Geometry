// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts SolidCore's query/tangent_edge.rs.

namespace TedToolkit.Geometry;

/// <summary>The result of certifying the angle between two face normals along a shared edge.</summary>
public enum BrepEdgeTangency
{
    /// <summary>The angle is within the requested limit along the entire edge.</summary>
    Tangent,
    /// <summary>A point on the edge exceeds the requested angle.</summary>
    NotTangent,
    /// <summary>The available enclosures cannot decide the angle.</summary>
    Undecided,
}

/// <summary>A tangency decision and the geometric evidence available for it.</summary>
/// <param name="Tangency">The outcome of the certificate.</param>
/// <param name="EdgeParameter">The witness or undecided piece's midpoint in the edge's parameter units, if applicable.</param>
/// <param name="AngleBoundRadians">An upper angle bound, or a lower bound when the result has a witness of departure.</param>
public readonly record struct BrepEdgeTangencyResult(BrepEdgeTangency Tangency, double? EdgeParameter, double AngleBoundRadians);

public sealed partial class Brep
{
    private const double TangencyUnitRoundoff = 1.1102230246251565e-16;
    private const double TangencyTrigAllowance = 1 + 8 * TangencyUnitRoundoff;

    /// <summary>Certifies whether the two face normals remain within the requested angle along an edge.</summary>
    /// <param name="edge">The edge ID in this snapshot.</param>
    /// <param name="maximumAngleRadians">The maximum allowed normal angle in [0, π).</param>
    /// <param name="cancellationToken">A token that cancels the search.</param>
    /// <returns>A decision with its evidence, or null when the edge has no pair of face uses.</returns>
    /// <remarks>The two orientations bound the same radial sector. Both uses of a periodic seam
    /// retain their own trims. A regular plane, spline, or certified constant-radius circular definition
    /// can provide a certificate.</remarks>
    /// <exception cref="ArgumentOutOfRangeException">The edge ID or maximum angle is invalid.</exception>
    /// <exception cref="OperationCanceledException">The search was canceled.</exception>
    public BrepEdgeTangencyResult? GetEdgeTangency(BrepEdgeId edge, double maximumAngleRadians,
        CancellationToken cancellationToken = default)
    {
        if (!(maximumAngleRadians >= 0 && maximumAngleRadians < Math.PI))
            throw new ArgumentOutOfRangeException(nameof(maximumAngleRadians));
        var entity = RequireEdgeForQuery(edge);
        cancellationToken.ThrowIfCancellationRequested();
        var uses = GetRadialEdgeUses(edge);
        if (uses.Length != 2)
            return null;
        if (!TryReadEdgeNormalUse(uses[0], reversed: false, entity.Tolerance, out var first) ||
            !TryReadEdgeNormalUse(uses[1], uses[0].IsUpper == uses[1].IsUpper, entity.Tolerance, out var second))
            return new(BrepEdgeTangency.Undecided, entity.Interval.Midpoint, Math.PI);

        return CertifyEdgeTangency(entity.Interval, first, second, maximumAngleRadians, cancellationToken);
    }

    private static BrepEdgeTangencyResult CertifyEdgeTangency(ParameterInterval edge, EdgeNormalUse first,
        EdgeNormalUse second, double limit, CancellationToken cancellationToken)
    {
        const int maximumPolynomialDegree = 4096;
        const int maximumEvaluations = 1_000_000;
        const int maximumSingleCellSplits = 12;
        const int maximumCellSplits = 48;
        var degree = first.PolynomialDegree + second.PolynomialDegree;
        var breaks = new SortedSet<double> { 0, 1 };
        first.AddBreaks(breaks);
        second.AddBreaks(breaks);
        BrepEdgeTangencyResult? undecided = null;
        var maximum = 0d;
        var start = 0d;
        foreach (var end in breaks)
        {
            if (end <= start)
                continue;
            var pending = new Stack<(double Start, double End, int CellSplits, int SingleCellSplits)>();
            pending.Push((start, end, 0, 0));
            var evaluations = 0;
            while (pending.TryPop(out var piece))
            {
                cancellationToken.ThrowIfCancellationRequested();
                var mid = piece.Start + (piece.End - piece.Start) * .5;
                var at = edge.Evaluate(mid);
                if (evaluations >= maximumEvaluations)
                {
                    undecided ??= new(BrepEdgeTangency.Undecided, at, Math.PI);
                    break;
                }

                evaluations++;
                var statusA = first.Enclose(piece.Start, piece.End, out var a, out var oneCellA);
                var statusB = second.Enclose(piece.Start, piece.End, out var b, out var oneCellB);
                if (statusA == NormalEnclosure.OutsideChart || statusB == NormalEnclosure.OutsideChart)
                {
                    undecided ??= new(BrepEdgeTangency.Undecided, at, Math.PI);
                    continue;
                }
                var upper = statusA == NormalEnclosure.Available && statusB == NormalEnclosure.Available
                    ? BoundNormalAngle(a, b) : Math.PI;
                if (upper <= limit)
                {
                    maximum = Math.Max(maximum, upper);
                    continue;
                }

                var oneCell = oneCellA && oneCellB && degree is >= 0 and <= maximumPolynomialDegree &&
                    evaluations + degree + 1 < maximumEvaluations;
                if (oneCell)
                {
                    evaluations += (int)degree + 1;
                    var witness = MeasureInterpolatedAngle(first, second, piece.Start, piece.End, (int)degree, limit,
                        cancellationToken, out var estimatedUpper);
                    if (witness is { } found)
                        return new(BrepEdgeTangency.NotTangent, edge.Evaluate(found.Parameter), found.Angle);
                    upper = Math.Min(upper, estimatedUpper);
                }
                else
                {
                    evaluations++;
                    if (first.Enclose(mid, mid, out a, out _) == NormalEnclosure.Available &&
                        second.Enclose(mid, mid, out b, out _) == NormalEnclosure.Available)
                    {
                        var angle = LowerNormalAngle(a, b);
                        if (angle > limit)
                            return new(BrepEdgeTangency.NotTangent, at, angle);
                    }
                }

                if (upper <= limit)
                {
                    maximum = Math.Max(maximum, upper);
                    continue;
                }
                var canSplit = oneCell ? piece.SingleCellSplits < maximumSingleCellSplits : piece.CellSplits < maximumCellSplits;
                if (first.IsProcedural || second.IsProcedural)
                    canSplit &= CanSplitDefinition(piece.CellSplits, statusA, statusB);
                // Subdivision cannot tighten the normal enclosure of a pair of affine planes.
                if (!canSplit || mid <= piece.Start || mid >= piece.End ||
                    first.Surface is PlanarSurface3d && second.Surface is PlanarSurface3d)
                {
                    undecided ??= new(BrepEdgeTangency.Undecided, at, upper);
                    continue;
                }

                var cellSplits = piece.CellSplits + (oneCell ? 0 : 1);
                var singleCellSplits = piece.SingleCellSplits + (oneCell ? 1 : 0);
                pending.Push((mid, piece.End, cellSplits, singleCellSplits));
                pending.Push((piece.Start, mid, cellSplits, singleCellSplits));
            }
            start = end;
        }

        return undecided ?? new(BrepEdgeTangency.Tangent, null, maximum);
    }

    private static (double Parameter, double Angle)? MeasureInterpolatedAngle(EdgeNormalUse first, EdgeNormalUse second,
        double start, double end, int degree, double limit, CancellationToken cancellationToken, out double upper)
    {
        upper = Math.PI;
        var count = degree + 1;
        var mid = .5 * (start + end);
        var half = .5 * (end - start);
        var crossMaximum = 0d;
        var dotMinimum = double.PositiveInfinity;
        var dotMaximum = double.NegativeInfinity;
        var allEnclosed = true;
        for (var i = 0; i < count; i++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var parameter = mid + half * Math.Cos((2 * i + 1) * Math.PI / (2 * count));
            if (first.Enclose(parameter, parameter, out var a, out _, polynomial: true) != NormalEnclosure.Available ||
                second.Enclose(parameter, parameter, out var b, out _, polynomial: true) != NormalEnclosure.Available)
            {
                allEnclosed = false;
                continue;
            }
            var angle = LowerNormalAngle(a, b);
            if (angle > limit)
                return (parameter, angle);
            crossMaximum = Math.Max(crossMaximum, a.Cross(b).Length().High);
            var dot = a.Dot(b);
            dotMinimum = Math.Min(dotMinimum, dot.Low);
            dotMaximum = Math.Max(dotMaximum, dot.High);
        }
        if (!allEnclosed)
            return null;

        // Chebyshev interpolation bounds the cross and dot polynomials. Markov's inequality
        // accounts for rounding the nodes when mapping them into the original interval.
        var (lebesgue, eta, room) = GetChebyshevEnclosure(start, end, degree);
        if (room.Low > 0)
        {
            var cross = (RoundedInterval)lebesgue * crossMaximum / room;
            var dotNorm = (RoundedInterval)lebesgue * Math.Max(Math.Abs(dotMinimum), Math.Abs(dotMaximum)) / room;
            var center = ((RoundedInterval)dotMinimum + dotMaximum) * .5;
            var radius = ((RoundedInterval)dotMaximum - dotMinimum) * .5;
            var floor = center - (RoundedInterval)lebesgue * (radius + (RoundedInterval)eta * dotNorm);
            if (floor.Low > 0)
                upper = AngleUpper(cross, floor);
        }
        return null;

    }

    private static (double Lebesgue, double Eta, RoundedInterval Room) GetChebyshevEnclosure(double start, double end, int degree)
    {
        var mid = .5 * (start + end);
        var half = .5 * (end - start);
        var lebesgue = Math.BitIncrement((1 + 2 / Math.PI * Math.Log(degree + 1)) * TangencyTrigAllowance);
        var nodeError = (Gamma(4) * Math.PI + 4 * TangencyUnitRoundoff + Gamma(3) * (mid / half + 1)) * (1 + Gamma(4));
        var eta = Math.BitIncrement(nodeError * degree * degree * (1 + Gamma(2)));
        return (lebesgue, eta, (RoundedInterval)1 - (RoundedInterval)lebesgue * eta);

        static double Gamma(int operations) => operations * TangencyUnitRoundoff / (1 - operations * TangencyUnitRoundoff);
    }

    private static double BoundNormalAngle(RoundedVector3d first, RoundedVector3d second)
    {
        var dot = first.Dot(second);
        var cross = first.Cross(second).Length();
        if (dot.Low > 0)
            return AngleUpper(cross, dot);

        // query/tangent_edge.rs::obtuse_bound uses the cross product's lower
        // bound on this side of π/2. An unproved cross product leaves folds open.
        return cross.Low > 0 && double.IsFinite(cross.Low) && dot.Low <= 0 && double.IsFinite(dot.Low)
            ? Math.Atan2(cross.Low, dot.Low) * TangencyTrigAllowance : Math.PI;
    }

    private static double AngleUpper(RoundedInterval cross, RoundedInterval dot)
    {
        if (cross.High == 0)
            return 0;
        var bound = Math.Atan((cross / dot).High) * TangencyTrigAllowance;
        return double.IsFinite(bound) ? Math.Min(Math.PI, Math.BitIncrement(bound)) : Math.PI;
    }

    private static double LowerNormalAngle(RoundedVector3d first, RoundedVector3d second)
    {
        if (!(first.Length().Low > 0 && second.Length().Low > 0))
            return 0;
        var angle = Math.Atan2(first.Cross(second).Length().Low, first.Dot(second).High);
        return Math.Max(0, Math.BitDecrement(angle / TangencyTrigAllowance));
    }

    private bool TryReadEdgeNormalUse(BrepEdgeUseReference use, bool reversed, double tolerance, out EdgeNormalUse normalUse)
    {
        normalUse = default;
        var face = GetFace(use.Face);
        var trim = GetLoop(face.Loops[use.LoopIndex]).GetTrim(use.TrimIndex).ParameterCurve;
        if (trim is null || !(trim.DomainEnd > trim.DomainStart))
            return false;
        var certificate = face.ProceduralBlend is { } blend ? BlendDefinitionCertificate.TryCreate(blend) : null;
        if (face.ProceduralBlend is not null && certificate is null)
            return false;
        normalUse = new(certificate is null && face.Plane is { } plane ? plane : face.Surface,
            trim, reversed, tolerance, certificate);
        return true;
    }

    private static bool CanSplitDefinition(int splits, NormalEnclosure first, NormalEnclosure second) =>
        splits < (first == NormalEnclosure.DefinitionUnavailable || second == NormalEnclosure.DefinitionUnavailable ? 8 : 12);

    private enum NormalEnclosure
    {
        Unavailable,
        DefinitionUnavailable,
        OutsideChart,
        Available,
    }

    private readonly struct EdgeNormalUse(ISurface3d surface, ICurve3d trim, bool reversed, double tolerance,
        BlendDefinitionCertificate? definition)
    {
        private readonly double[] _knots = ReadKnots(trim);
        private readonly int _trimDegree = ReadDegree(trim);
        private readonly int _uvDegree = surface is BSplineSurface spline
            ? (spline.Weights.IsEmpty ? 2 : 4) * (spline.DegreeU + spline.DegreeV) - 2
            : 0;

        public ISurface3d Surface { get; } = surface;
        public bool IsProcedural => definition is not null;
        public long PolynomialDegree => _uvDegree == 0 ? 0 : _trimDegree < 0 ? -1 : (long)_trimDegree * _uvDegree;
        public long BendDegree => _uvDegree == 0 ? 0 : _trimDegree < 0 ? -1 : (3L * _uvDegree + 4) * _trimDegree - 4;

        public SurfaceCertification.CertifiedUvDirection? ReadUvDirection() =>
            SurfaceCertification.CertifiedUvDirection.TryCreate(trim);

        public void AddBreaks(SortedSet<double> breaks)
        {
            var width = trim.DomainEnd - trim.DomainStart;
            foreach (var knot in _knots)
            {
                var fraction = (knot - trim.DomainStart) / width;
                if (fraction > 0 && fraction < 1)
                    breaks.Add(fraction);
            }
            // Blend forms often put a station knot where a contact reaches a
            // support knot. Seed the interval search with these stations when
            // the parameter curve consists of one straight segment.
            if (definition is not null && Surface is BSplineSurface spline && _trimDegree == 1 && _knots.Length <= 4 &&
                CertifiedCurveSegments.TryGetPoint(trim, trim.DomainStart, SplineKnotSide.Right, out var start) &&
                CertifiedCurveSegments.TryGetPoint(trim, trim.DomainEnd, SplineKnotSide.Left, out var end))
            {
                AddChartBreaks(spline.KnotsU, start.X, end.X, breaks);
                AddChartBreaks(spline.KnotsV, start.Y, end.Y, breaks);
            }
        }

        private static void AddChartBreaks(ReadOnlySpan<double> knots, RoundedInterval start, RoundedInterval end,
            SortedSet<double> breaks)
        {
            var from = double.Lerp(start.Low, start.High, .5);
            var to = double.Lerp(end.Low, end.High, .5);
            if (from == to)
                return;
            foreach (var knot in knots)
            {
                var fraction = (knot - from) / (to - from);
                if (fraction > 0 && fraction < 1)
                    breaks.Add(fraction);
            }
        }

        public NormalEnclosure Enclose(double start, double end, out RoundedVector3d normal, out bool oneCell, bool polynomial = false)
        {
            oneCell = false;
            normal = default;
            if (Surface is PlanarSurface3d)
            {
                oneCell = true;
                return SurfaceCertification.TryEncloseNormal(Surface, default, default, reversed, out normal, normalize: false)
                    ? NormalEnclosure.Available : NormalEnclosure.Unavailable;
            }

            var status = ReadChart(start, end, out _, out var u, out var v, out var weight, out oneCell);
            if (status != NormalEnclosure.Available)
                return status;
            if (definition is not null)
            {
                oneCell = false;
                if (!definition.TryRead(u, v, 1, out var partials))
                    return NormalEnclosure.DefinitionUnavailable;
                normal = partials.Direction(reversed);
                return normal.IsFinite ? NormalEnclosure.Available : NormalEnclosure.DefinitionUnavailable;
            }
            if (!SurfaceCertification.TryEncloseNormal(Surface, u, v, reversed, out normal,
                    normalize: false, includeBothLimits: true))
                return NormalEnclosure.Unavailable;
            if (polynomial)
                normal *= Power(weight, _uvDegree);
            return normal.IsFinite ? NormalEnclosure.Available : NormalEnclosure.Unavailable;
        }

        public NormalEnclosure ReadBends(double start, double end, SurfaceCertification.CertifiedUvDirection? direction,
            List<SurfaceBendBounds> bends, out bool oneCell, bool polynomial = false)
        {
            bends.Clear();
            if (Surface is PlanarSurface3d)
            {
                oneCell = true;
                if (!SurfaceCertification.TryEncloseNormal(Surface, default, default, reversed, out var normal, normalize: false))
                    return NormalEnclosure.Unavailable;
                bends.Add(new(normal, default, 1));
                return NormalEnclosure.Available;
            }

            var status = ReadChart(start, end, out var window, out var u, out var v, out var weight, out oneCell);
            if (status != NormalEnclosure.Available)
                return status;
            if (direction is null || !direction.TryRead(window, out var du, out var dv))
                return NormalEnclosure.Unavailable;
            if (definition is not null)
            {
                oneCell = false;
                if (!definition.TryRead(u, v, 2, out var partials))
                    return NormalEnclosure.DefinitionUnavailable;
                var bend = SurfaceCertification.EncloseBend(partials, du, dv, reversed, 1);
                if (!bend.Normal.IsFinite || !bend.Numerator.IsFinite || !double.IsFinite(bend.Denominator.High))
                    return NormalEnclosure.DefinitionUnavailable;
                bends.Add(bend);
                return NormalEnclosure.Available;
            }
            if (Surface is not BSplineSurface spline || !SurfaceCertification.TryReadSurfaceBends(spline, u, v, du, dv, reversed, bends))
                return NormalEnclosure.Unavailable;
            if (polynomial)
            {
                var normalScale = Power(weight, _uvDegree);
                var bendScale = Power(weight, 3 * _uvDegree);
                for (var i = 0; i < bends.Count; i++)
                    bends[i] = new(bends[i].Normal * normalScale, bends[i].Numerator * bendScale, bends[i].Denominator * bendScale);
            }
            return NormalEnclosure.Available;
        }

        private NormalEnclosure ReadChart(double start, double end, out ParameterInterval window,
            out RoundedInterval u, out RoundedInterval v, out RoundedInterval weight, out bool oneCell)
        {
            window = default;
            u = v = weight = default;
            oneCell = false;
            var width = (RoundedInterval)trim.DomainEnd - trim.DomainStart;
            if (!double.IsFinite(width.High))
                return NormalEnclosure.Unavailable;
            var lo = start == 0 ? trim.DomainStart : (width * start + trim.DomainStart).Low;
            var hi = end == 1 ? trim.DomainEnd : (width * end + trim.DomainStart).High;
            window = new ParameterInterval(Math.Max(lo, trim.DomainStart), Math.Min(hi, trim.DomainEnd));
            if (!TryGetUvBox(window, out var uv, out weight) ||
                Surface is not BSplineSurface spline)
                return NormalEnclosure.Unavailable;
            var clamp = SurfaceCertification.CertifyChartClamp(spline, uv.X, uv.Y, tolerance, out u, out v);
            if (clamp == SplineChartClamp.BeyondTolerance)
                return NormalEnclosure.OutsideChart;
            if (clamp == SplineChartClamp.Undecided)
                return NormalEnclosure.Unavailable;

            var domain = spline.ActiveSurfaceBounds;
            var range = window;
            oneCell = _trimDegree >= 0 && !_knots.Any(knot => knot > range.Min && knot < range.Max) &&
                !CrossesBoundary(uv.X, domain.U) && !CrossesBoundary(uv.Y, domain.V) &&
                LiesInsideOneSpan(u, spline.KnotsU, spline.DegreeU) &&
                LiesInsideOneSpan(v, spline.KnotsV, spline.DegreeV);
            return NormalEnclosure.Available;
        }

        private bool TryGetUvBox(ParameterInterval range, out RoundedVector3d uv, out RoundedInterval weight)
        {
            uv = default;
            weight = default;
            if (!CertifiedCurveSegments.TryReadProfile(trim, range, out var nets))
                return false;
            var found = false;
            foreach (var net in nets)
            foreach (var control in net)
            {
                if (!(control.Weight.Low > 0))
                    return false;
                var point = new RoundedVector3d(control.X, control.Y, default);
                if (control.Weight != (RoundedInterval)1)
                    point /= control.Weight;
                uv = found ? new(uv.X.Hull(point.X), uv.Y.Hull(point.Y), default) : point;
                weight = found ? weight.Hull(control.Weight) : control.Weight;
                found = true;
            }
            return found && uv.IsFinite;
        }

        private static bool CrossesBoundary(RoundedInterval range, ParameterInterval domain) =>
            range.Low < domain.Min && range.High > domain.Min || range.Low < domain.Max && range.High > domain.Max;

        private static bool LiesInsideOneSpan(RoundedInterval range, ReadOnlySpan<double> knots, int degree) =>
            SplineBasis.FindSpan(knots, degree, range.Low, SplineKnotSide.Left) ==
            SplineBasis.FindSpan(knots, degree, range.High, SplineKnotSide.Right);

        private static RoundedInterval Power(RoundedInterval weight, int degree)
        {
            if (weight == (RoundedInterval)1)
                return 1;
            RoundedInterval result = 1;
            while (degree > 0)
            {
                if ((degree & 1) != 0)
                    result *= weight;
                degree >>= 1;
                if (degree > 0)
                    weight *= weight;
            }
            return result;
        }

        private static ICurve3d Unwrap(ICurve3d curve)
        {
            while (curve is BoundedUvCurve bounded)
                curve = bounded.Source;
            return curve;
        }

        private static int ReadDegree(ICurve3d curve) => Unwrap(curve) switch
        {
            BSplineCurve spline => spline.Degree,
            BSplineCurve2d spline => spline.Degree,
            HomogeneousBSplineCurve spline => spline.Degree,
            HomogeneousBSplineCurve2d spline => spline.Degree,
            Line3d or LineSegment3d => 1,
            _ => -1,
        };

        private static double[] ReadKnots(ICurve3d curve) => Unwrap(curve) switch
        {
            BSplineCurve spline => spline.Knots.ToArray(),
            BSplineCurve2d spline => spline.Knots.ToArray(),
            HomogeneousBSplineCurve spline => spline.Knots.ToArray(),
            HomogeneousBSplineCurve2d spline => spline.Knots.ToArray(),
            _ => [],
        };
    }
}
