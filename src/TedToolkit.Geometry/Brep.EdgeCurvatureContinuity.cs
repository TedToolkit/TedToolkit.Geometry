// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts g2_all_along in SolidCore's query/tangent_edge.rs.

namespace TedToolkit.Geometry;

/// <summary>The geometric continuity of the two face uses along a B-rep edge.</summary>
public enum BrepEdgeCurvatureContinuity
{
    /// <summary>The normals and cross-edge curvatures agree within their tolerances.</summary>
    Continuous,
    /// <summary>The edge has a certified departure from tangency.</summary>
    NotTangent,
    /// <summary>The cross-edge curvature jump exceeds tolerance somewhere along the edge.</summary>
    CurvatureJump,
    /// <summary>The enclosures could not certify either continuity or departure.</summary>
    Undecided,
}

/// <summary>An edge curvature continuity result and its evidence.</summary>
/// <param name="Continuity">The decision.</param>
/// <param name="EdgeParameter">The parameter of a witness or undecided piece, if available.</param>
/// <param name="SignedJump">The signed difference between the two face-use curvatures at a jump witness.</param>
/// <param name="JumpUpperBound">An upper bound on the jump over an undecided piece, or positive infinity if unavailable.</param>
public readonly record struct BrepEdgeCurvatureResult(BrepEdgeCurvatureContinuity Continuity, double? EdgeParameter = null,
    ParameterInterval? SignedJump = null, double JumpUpperBound = double.PositiveInfinity);

public sealed partial class Brep
{
    /// <summary>Certifies tangency and the normal curvature across the full length of an edge.</summary>
    /// <param name="edge">The edge ID in this snapshot.</param>
    /// <param name="maximumAngleRadians">The maximum allowed angle between the normals, in [0, π).</param>
    /// <param name="relativeJumpTolerance">The finite nonnegative relative curvature jump, measured against the larger
    /// absolute cross-edge curvature or the reciprocal of the edge length, whichever is greater.</param>
    /// <param name="cancellationToken">A token that cancels the search.</param>
    /// <returns>The decision, or null when the edge has no pair of face uses.</returns>
    /// <exception cref="ArgumentOutOfRangeException">The edge ID, angle, or relative tolerance is invalid.</exception>
    /// <exception cref="ArgumentException">The edge has no finite positive length.</exception>
    /// <exception cref="OperationCanceledException">The search was canceled.</exception>
    public BrepEdgeCurvatureResult? GetEdgeCurvatureContinuity(BrepEdgeId edge, double maximumAngleRadians,
        double relativeJumpTolerance, CancellationToken cancellationToken = default)
    {
        if (!(relativeJumpTolerance >= 0 && double.IsFinite(relativeJumpTolerance)))
            throw new ArgumentOutOfRangeException(nameof(relativeJumpTolerance));
        var entity = RequireEdgeForQuery(edge);
        cancellationToken.ThrowIfCancellationRequested();
        var length = GetEdgeLength(edge);
        if (!(length > 0 && double.IsFinite(length)))
            throw new ArgumentException("The edge must have finite positive length.", nameof(edge));
        if (!(maximumAngleRadians >= 0 && maximumAngleRadians < Math.PI))
            throw new ArgumentOutOfRangeException(nameof(maximumAngleRadians));
        var uses = GetRadialEdgeUses(edge);
        if (uses.Length != 2)
            return null;
        if (!TryReadEdgeNormalUse(uses[0], reversed: false, entity.Tolerance, out var first) ||
            !TryReadEdgeNormalUse(uses[1], uses[0].IsUpper == uses[1].IsUpper, entity.Tolerance, out var second))
            return new(BrepEdgeCurvatureContinuity.Undecided, entity.Interval.Midpoint);

        var angle = CertifyEdgeTangency(entity.Interval, first, second, maximumAngleRadians, cancellationToken);
        if (angle.Tangency == BrepEdgeTangency.NotTangent)
            return new(BrepEdgeCurvatureContinuity.NotTangent, angle.EdgeParameter);
        var result = CertifyEdgeCurvature(entity.Interval, first, second, relativeJumpTolerance, 1 / length, cancellationToken);
        return result.Continuity == BrepEdgeCurvatureContinuity.Continuous && angle.Tangency == BrepEdgeTangency.Undecided
            ? new(BrepEdgeCurvatureContinuity.Undecided, angle.EdgeParameter) : result;
    }

    private static BrepEdgeCurvatureResult CertifyEdgeCurvature(ParameterInterval edge, EdgeNormalUse first, EdgeNormalUse second,
        double limit, double curvatureFloor, CancellationToken cancellationToken)
    {
        const int maximumPolynomialDegree = 4096;
        const int maximumEvaluations = 1_000_000;
        const int maximumSingleCellSplits = 12;
        const int maximumCellSplits = 48;
        var firstDirection = first.ReadUvDirection();
        var secondDirection = second.ReadUvDirection();
        if ((first.Surface is not PlanarSurface3d && firstDirection is null) ||
            (second.Surface is not PlanarSurface3d && secondDirection is null))
            return new(BrepEdgeCurvatureContinuity.Undecided, edge.Midpoint);

        var fa = first.PolynomialDegree;
        var fb = second.PolynomialDegree;
        var pa = first.BendDegree;
        var pb = second.BendDegree;
        var degree = Math.Max(fa + pa + pb, Math.Max(Math.Max(fa + pa, fb + pb), 2 * Math.Max(fa, fb)));
        var breaks = new SortedSet<double> { 0, 1 };
        first.AddBreaks(breaks);
        second.AddBreaks(breaks);
        var a = new List<SurfaceBendBounds>();
        var b = new List<SurfaceBendBounds>();
        BrepEdgeCurvatureResult? undecided = null;
        var start = 0d;
        foreach (var end in breaks)
        {
            if (end <= start)
                continue;
            var pending = new Stack<(double Start, double End, int CellSplits, int SingleCellSplits)>();
            pending.Push((start, end, 0, 0));
            var evaluations = 0;
            while (pending.TryPop(out var part))
            {
                cancellationToken.ThrowIfCancellationRequested();
                var mid = part.Start + (part.End - part.Start) * .5;
                var at = edge.Evaluate(mid);
                if (evaluations >= maximumEvaluations)
                {
                    undecided ??= new(BrepEdgeCurvatureContinuity.Undecided, at);
                    break;
                }
                evaluations++;
                var statusA = first.ReadBends(part.Start, part.End, firstDirection, a, out var oneCellA);
                var statusB = second.ReadBends(part.Start, part.End, secondDirection, b, out var oneCellB);
                if (statusA == NormalEnclosure.OutsideChart || statusB == NormalEnclosure.OutsideChart)
                {
                    undecided ??= new(BrepEdgeCurvatureContinuity.Undecided, at);
                    continue;
                }
                var upper = double.PositiveInfinity;
                if (statusA == NormalEnclosure.Available && statusB == NormalEnclosure.Available &&
                    TryGetBendRange(a, out var ca) && TryGetBendRange(b, out var cb))
                {
                    upper = (ca - cb).Magnitude;
                    var scale = Math.Max(curvatureFloor, Math.Max(MagnitudeLower(ca), MagnitudeLower(cb)));
                    if (upper <= RelativeBound(limit, scale).Low)
                        continue;
                }

                var oneCell = oneCellA && oneCellB && degree is >= 0 and <= maximumPolynomialDegree &&
                    evaluations + degree + 1 < maximumEvaluations;
                if (oneCell)
                {
                    var count = (int)degree + 1;
                    var nodes = new BendNode[count];
                    var allAvailable = true;
                    for (var i = 0; i < count; i++)
                    {
                        cancellationToken.ThrowIfCancellationRequested();
                        evaluations++;
                        var location = mid + .5 * (part.End - part.Start) * Math.Cos((2 * i + 1) * Math.PI / (2 * count));
                        if (!ReadAt(location, polynomial: true) || a.Count != 1 || b.Count != 1)
                        {
                            allAvailable = false;
                            continue;
                        }
                        if (JumpWitness() is { } jump)
                            return JumpResult(edge.Evaluate(location), jump);
                        nodes[i] = new(a[0], b[0]);
                    }
                    if (allAvailable && TryBoundCurvatureInterpolant(nodes, part.Start, part.End, curvatureFloor,
                            out var interpolatedUpper, out var interpolatedScale))
                    {
                        upper = Math.Min(upper, interpolatedUpper);
                        if (interpolatedUpper <= RelativeBound(limit, interpolatedScale).Low)
                            continue;
                    }
                }
                else
                {
                    evaluations++;
                    if (ReadAt(mid, polynomial: false) && JumpWitness() is { } jump)
                        return JumpResult(at, jump);
                }

                var canSplit = oneCell ? part.SingleCellSplits < maximumSingleCellSplits : part.CellSplits < maximumCellSplits;
                if (first.IsProcedural || second.IsProcedural)
                    canSplit &= CanSplitDefinition(part.CellSplits, statusA, statusB);
                if (!canSplit || mid <= part.Start || mid >= part.End)
                {
                    undecided ??= new(BrepEdgeCurvatureContinuity.Undecided, at, JumpUpperBound: upper);
                    continue;
                }
                var cellSplits = part.CellSplits + (oneCell ? 0 : 1);
                var singleCellSplits = part.SingleCellSplits + (oneCell ? 1 : 0);
                pending.Push((mid, part.End, cellSplits, singleCellSplits));
                pending.Push((part.Start, mid, cellSplits, singleCellSplits));
            }
            start = end;
        }
        return undecided ?? new(BrepEdgeCurvatureContinuity.Continuous);

        bool ReadAt(double position, bool polynomial) =>
            first.ReadBends(position, position, firstDirection, a, out _, polynomial) == NormalEnclosure.Available &&
            second.ReadBends(position, position, secondDirection, b, out _, polynomial) == NormalEnclosure.Available;

        RoundedInterval? JumpWitness()
        {
            if (!TryGetBendRange(a, out var ca) || !TryGetBendRange(b, out var cb))
                return null;
            var jump = ca - cb;
            var scale = Math.Max(curvatureFloor, Math.Max(ca.Magnitude, cb.Magnitude));
            return MagnitudeLower(jump) > RelativeBound(limit, scale).High ? jump : null;
        }

        static BrepEdgeCurvatureResult JumpResult(double parameter, RoundedInterval jump) =>
            new(BrepEdgeCurvatureContinuity.CurvatureJump, parameter, new(jump.Low, jump.High), jump.Magnitude);
    }

    private static bool TryGetBendRange(List<SurfaceBendBounds> bends, out RoundedInterval range)
    {
        range = default;
        for (var i = 0; i < bends.Count; i++)
        {
            if (!bends[i].TryGetCurvature(out var curvature))
                return false;
            range = i == 0 ? curvature : range.Hull(curvature);
        }
        return bends.Count != 0;
    }

    private readonly record struct BendNode
    {
        internal BendNode(SurfaceBendBounds a, SurfaceBendBounds b)
        {
            AA = a.Normal.LengthSquared();
            BB = b.Normal.LengthSquared();
            QA = a.Denominator;
            QB = b.Denominator;
            KA = a.Normal.Dot(a.Numerator);
            KB = b.Normal.Dot(b.Numerator);
            JumpNumerator = a.Normal.Dot(a.Numerator * QB - b.Numerator * QA);
            AngularDot = a.Normal.Dot(b.Normal);
            AngularCross = a.Normal.Cross(b.Normal).Length().High;
            SecondNumerator = b.Numerator.Length().High;
        }

        internal RoundedInterval AA { get; }
        internal RoundedInterval BB { get; }
        internal RoundedInterval QA { get; }
        internal RoundedInterval QB { get; }
        internal RoundedInterval KA { get; }
        internal RoundedInterval KB { get; }
        internal RoundedInterval JumpNumerator { get; }
        internal RoundedInterval AngularDot { get; }
        internal double AngularCross { get; }
        internal double SecondNumerator { get; }
    }

    private static bool TryBoundCurvatureInterpolant(BendNode[] nodes, double start, double end, double curvatureFloor,
        out double upper, out double scale)
    {
        upper = double.PositiveInfinity;
        scale = curvatureFloor;
        var (lebesgue, eta, room) = GetChebyshevEnclosure(start, end, nodes.Length - 1);
        if (!(room.Low > 0))
            return false;
        if (!Range(static n => n.AA, out var aa) || !Range(static n => n.BB, out var bb) ||
            !Range(static n => n.QA, out var qa) || !Range(static n => n.QB, out var qb) ||
            !Range(static n => n.KA, out var ka) || !Range(static n => n.KB, out var kb) ||
            !Range(static n => n.JumpNumerator, out var j) || !Range(static n => n.AngularDot, out var dot) ||
            !(aa.Low > 0 && bb.Low > 0 && qa.Low > 0 && qb.Low > 0 && dot.Low > 0))
            return false;

        var theta = AngleUpper(VectorBound(static n => n.AngularCross), dot);
        var pb = VectorBound(static n => n.SecondNumerator);
        var againstFirst = (RoundedInterval)j.Magnitude /
            (SquareRoot(aa.Low) * (RoundedInterval)qa.Low * qb.Low);
        // Account for evaluating the second curvature against its own normal.
        var difference = againstFirst + (RoundedInterval)theta * pb / (RoundedInterval)qb.Low;
        var scaleA = ((RoundedInterval)MagnitudeLower(ka) / (SquareRoot(aa.High) * qa.High)).Low;
        var scaleB = ((RoundedInterval)MagnitudeLower(kb) / (SquareRoot(bb.High) * qb.High)).Low;
        upper = difference.High;
        scale = Math.Max(curvatureFloor, Math.Max(scaleA, scaleB));
        return double.IsFinite(upper);

        bool Range(Func<BendNode, RoundedInterval> read, out RoundedInterval bounds)
        {
            bounds = default;
            var lo = double.PositiveInfinity;
            var hi = double.NegativeInfinity;
            foreach (var node in nodes)
            {
                var value = read(node);
                lo = Math.Min(lo, value.Low);
                hi = Math.Max(hi, value.High);
            }
            if (!(double.IsFinite(lo) && double.IsFinite(hi)))
                return false;
            var center = ((RoundedInterval)lo + hi) * .5;
            var radius = ((RoundedInterval)hi - lo) * .5;
            var size = (RoundedInterval)lebesgue * Math.Max(Math.Abs(lo), Math.Abs(hi)) / room;
            var reach = (RoundedInterval)lebesgue * (radius + (RoundedInterval)eta * size);
            bounds = new((center - reach).Low, (center + reach).High);
            return true;
        }

        RoundedInterval VectorBound(Func<BendNode, double> read) =>
            (RoundedInterval)lebesgue * nodes.Max(read) / room;

        static RoundedInterval SquareRoot(double value) =>
            new(Math.BitDecrement(Math.Sqrt(value)), Math.BitIncrement(Math.Sqrt(value)));

    }

    private static double MagnitudeLower(RoundedInterval range) =>
        range.Low > 0 ? range.Low : range.High < 0 ? -range.High : 0;

    private static RoundedInterval RelativeBound(double limit, double scale) => (RoundedInterval)limit * scale;
}
