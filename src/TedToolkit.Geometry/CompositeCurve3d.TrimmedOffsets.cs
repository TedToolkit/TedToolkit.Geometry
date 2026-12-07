// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
// Adapts sm_CheckBowTies, sm_FixBowTie, and sm_CurveClassify, USD BRep v1.0.2.

using System.Runtime.InteropServices;

namespace TedToolkit.Geometry;

public sealed partial class CompositeCurve3d
{
    /// <summary>Offsets a set of oriented composites and removes pieces in the original profiles' exclusion zone.</summary>
    /// <param name="requests">The source composites and their requested sides.</param>
    /// <param name="normal">A finite nonzero reference normal.</param>
    /// <param name="distance">The finite offset distance. A negative value swaps the requested sides.</param>
    /// <param name="corner">The outside corner construction. Corners inside the offset distance can be removed by classification.</param>
    /// <param name="tolerance">A finite positive model-space tolerance for joins and intersection splitting.</param>
    /// <returns>The retained geometry in raw piece and parameter order, including source provenance.</returns>
    /// <remarks>
    /// Splits use mutual intersections and distance cuts from applicable open ends. Midpoint classification rejects
    /// reversed tangents and pieces closer to the profiles than the offset distance within the numerical allowance.
    /// The resulting pieces can be fitted and assembled into composite chains.
    /// </remarks>
    /// <exception cref="ArgumentException">The reference normal or a source composite is invalid.</exception>
    /// <exception cref="ArgumentOutOfRangeException">The distance, tolerance, side choice, or corner kind is invalid.</exception>
    /// <exception cref="ArithmeticException">The offset, trim, or required search could not be resolved.</exception>
    public static CompositeOffsetPiece[] CreateTrimmedOffsets(ReadOnlySpan<CompositeOffsetRequest> requests,
        Vector3d normal, double distance, CurveOffsetCorner corner = CurveOffsetCorner.Fillet, double tolerance = 1e-5) =>
        TrimOffsetPieces(requests, RemoveCollapsedOffsets(CreateUntrimmedOffsets(requests, normal, distance, corner, tolerance)),
            Math.Abs(distance), tolerance);

    private static CompositeOffsetPiece[] RemoveCollapsedOffsets(CompositeOffsetPiece[] pieces) =>
        pieces.Where(piece => piece.Curve is not OffsetCurve3d offset || !offset.IsDegenerate()).ToArray();

    private static CompositeOffsetPiece[] TrimOffsetPieces(ReadOnlySpan<CompositeOffsetRequest> requests,
        CompositeOffsetPiece[] offsets, double magnitude, double tolerance)
    {
        if (offsets.Length == 0)
            return [];
        if (magnitude == 0)
            return SplitOffsetsAtIntersections(offsets, tolerance);

        var originals = new List<OffsetClassificationSource>();
        foreach (var request in requests)
        foreach (var segment in request.Curve.Segments)
            originals.Add(new(segment.Curve, OffsetClassificationCurve(segment.Curve, tolerance), ReadOffsetPointError(segment.Curve)));

        var cutoff = magnitude * (1 - 1e-12);
        var endpointTargets = new List<Point3d>();
        foreach (var piece in offsets)
        {
            var origin = piece.Provenance;
            if (origin.Kind != CurveOffsetPieceKind.Segment)
                continue;
            var chain = requests[origin.CompositeIndex].Curve;
            var first = origin.Source.SegmentIndex == 0;
            var last = origin.Source.SegmentIndex == chain.Segments.Length - 1;
            if ((!first && !last) || chain.IsClosed)
                continue;
            var start = chain.Evaluate(chain.DomainStart, SplineKnotSide.Right);
            var end = chain.Evaluate(chain.DomainEnd, SplineKnotSide.Left);
            if (start.OffsetFrom(end).Length < tolerance)
                continue;
            if (first && IsInsideOffsetZone(piece.Curve.Evaluate(piece.Curve.DomainStart), originals, cutoff))
                AddEndpoint(start);
            if (last && IsInsideOffsetZone(piece.Curve.Evaluate(piece.Curve.DomainEnd), originals, cutoff))
                AddEndpoint(end);
        }

        var result = new List<CompositeOffsetPiece>();
        var slices = SplitOffsets(offsets, tolerance, CollectionsMarshal.AsSpan(endpointTargets), magnitude);
        foreach (var piece in slices)
        {
            var curve = piece.Curve;
            var midpoint = new ParameterInterval(curve.DomainStart, curve.DomainEnd).Midpoint;
            Point3d position;
            if (curve is OffsetCurve3d offset)
            {
                var evaluated = offset.EvaluateWithDerivative(midpoint);
                if (offset.IsRetrograde(midpoint, evaluated.Derivative))
                    continue;
                position = evaluated.Point;
            }
            else
                position = curve.Evaluate(midpoint);

            if (!IsInsideOffsetZone(position, originals, cutoff))
                result.Add(piece);
        }
        return result.ToArray();

        void AddEndpoint(Point3d point)
        {
            if (!endpointTargets.Contains(point))
                endpointTargets.Add(point);
        }
    }

    private static ICurve3d OffsetClassificationCurve(ICurve3d curve, double tolerance)
    {
        if (ConvertExact(curve) is { } exact)
            return exact;
        return curve is Circle3d or CircularArc3d or Ellipse3d or EllipticalArc3d or Hyperbola3d
            ? curve
            : OffsetIntersectionSpline(curve, tolerance / 1000);
    }

    private static bool IsInsideOffsetZone(Point3d point, List<OffsetClassificationSource> originals, double cutoff)
    {
        var options = new CurvePointSearchOptions(SingleResult: true);
        foreach (var (curve, search, pointError) in originals)
        {
            var candidates = search.SolvePoint(point, options);
            if (candidates.Length == 0)
                continue;
            var candidate = candidates[0];
            var sourcePosition = ReferenceEquals(curve, search) ? candidate.Point : curve.Evaluate(candidate.Parameters.Min, candidate.Side);
            if (pointError is { } bound)
            {
                var distance = CertifiedGeometry.Distance(point, sourcePosition);
                if (new BoundedScalar(distance.Value, distance.ErrorBound + 2 * bound).AtMost(cutoff) == ToleranceVerdict.Yes)
                    return true;
            }
            else if (sourcePosition.OffsetFrom(point).Length < cutoff)
                return true;
        }
        return false;
    }

    private static double? ReadOffsetPointError(ICurve3d curve)
    {
        if (curve is BSplineCurve { IsClamped: true } spline)
        {
            for (var i = spline.Degree + 1; i < spline.ControlPoints.Length; i++)
                if (spline.Knots[i] == spline.Knots[i + spline.Degree])
                    return null;
            var size = 0d;
            foreach (var control in spline.ControlPoints)
                size = Math.Max(size, control.MaximumMagnitude);
            var minimum = 1d;
            var maximum = 1d;
            if (!spline.Weights.IsEmpty)
            {
                minimum = double.PositiveInfinity;
                maximum = 0;
                foreach (var weight in spline.Weights)
                {
                    minimum = Math.Min(minimum, weight);
                    maximum = Math.Max(maximum, weight);
                }
            }
            const double epsilon = 2.220446049250313e-16;
            return 16 * (2 * spline.Degree + 2) * epsilon * size * (maximum / minimum);
        }
        if (curve is LineSegment3d line)
            return CertifiedGeometry.Gamma(5) * (line.Start.MaximumMagnitude + line.End.MaximumMagnitude);
        return null;
    }

    private readonly record struct OffsetClassificationSource(ICurve3d Curve, ICurve3d Search, double? PointError);

    private static void AddOffsetEndpointBreaks(ICurve3d source, BSplineCurve fit, ParameterInterval domain,
        ReadOnlySpan<Point3d> targets, double distance, double tolerance, SortedSet<double> breaks)
    {
        foreach (var target in targets)
        {
            var options = new CurvePointSearchOptions(CurvePointQuery.AtDistance, tolerance / 4) { TargetDistance = distance };
            var contacts = fit.SolvePoint(target, options, domain);
            for (var i = 0; i < contacts.Length; i++)
            {
                var contact = contacts[i];
                var lower = i == 0 ? domain.Min : new ParameterInterval(contacts[i - 1].Parameters.Max, contact.Parameters.Min).Midpoint;
                var upper = i + 1 == contacts.Length ? domain.Max : new ParameterInterval(contact.Parameters.Max, contacts[i + 1].Parameters.Min).Midpoint;
                AddCut(contact.Parameters.Min, new(lower, upper));
                if (contact.IsRange)
                    AddCut(contact.Parameters.Max, new(lower, upper));
            }

            void AddCut(double seed, ParameterInterval bracket)
            {
                var scale = Math.Max(distance, target.MaximumMagnitude);
                var solver = new LocalSolver1d(ReadDistance, 32);
                var result = solver.Solve(seed, 1e-12, bracket);
                if (result.HasSolution && ReadDistance(result.Parameter, false, out var sample) && sample.IsAccepted)
                    breaks.Add(result.Parameter);

                bool ReadDistance(double parameter, bool signalErrors, out LocalFunctionSample sample)
                {
                    var side = parameter == domain.Max ? SplineKnotSide.Left : SplineKnotSide.Right;
                    var jet = BSplineCurve.GetLocalPointJet(source, parameter, side);
                    var gap = jet.Point.OffsetFrom(target);
                    var residual = gap.Length - distance;
                    var roundoff = 8 * 2.220446049250313e-16 * Math.Max(target.MaximumMagnitude, jet.Point.MaximumMagnitude);
                    var floor = Math.Max(1e-12 * distance, roundoff);
                    var slope = gap.TryNormalizeDirection(out var direction) ? jet.Tangent.Dot(direction) : 0;
                    sample = new(residual / scale, slope / scale, Math.Abs(residual) <= floor);
                    return double.IsFinite(sample.Value) && double.IsFinite(sample.Derivative);
                }
            }
        }
    }
}
