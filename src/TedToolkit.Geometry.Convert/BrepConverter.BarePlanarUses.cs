// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts solidcore-convert/src/brep.rs::to_kernel_with_bare_uses and solidcore/src/eval/pcurve.rs.

using System.Collections.Immutable;
using System.Diagnostics.CodeAnalysis;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Convert;

public static partial class BrepConverter
{
    /// <summary>Reconstructs selected UV trims for bare line segments and rational quadratic edges on planar faces.</summary>
    /// <param name="record">The complete B-rep whose selected trims contain placeholders in the edge intervals.</param>
    /// <param name="bareUses">Distinct edge occurrences in ascending face, loop, and trim index order.</param>
    /// <param name="recovered">The record with reconstructed trims on success, or <see langword="null"/> on refusal.</param>
    /// <param name="tolerance">The finite positive model-space lift tolerance, at most 1000 model units.</param>
    /// <returns>True when every selected trim can be reconstructed in its face chart.</returns>
    /// <remarks>The spatial edges and all unselected occurrences retain their authored geometry and parameters.
    /// A selected loop must belong to one face. A curved edge uses either one clamped positive-weight rational
    /// quadratic span with distinct projected endpoints, or a complete circle of four canonical rational
    /// quadratic quarters with one seam vertex and one trim. The circle must cover the full spline domain,
    /// fit the existing seam tolerance at both the spatial endpoint and its UV lift, and follow the loop's UV winding.
    /// The UV spline keeps the intrinsic edge parameter. Angular <see cref="CircleRecord"/> carriers require
    /// a different UV representation.</remarks>
    /// <exception cref="ArgumentNullException"><paramref name="record"/> is null.</exception>
    /// <exception cref="ArgumentOutOfRangeException"><paramref name="tolerance"/> is outside its supported range.</exception>
    /// <exception cref="ArgumentException">The record fails strict topology validation, or an occurrence is invalid or out of order.</exception>
    public static bool TryRecoverBarePlanarUses(BrepRecord record, ReadOnlySpan<EdgeUseReferenceRecord> bareUses,
        [NotNullWhen(true)] out BrepRecord? recovered, double tolerance = 1e-7) =>
        TryRecoverBareUsesCore(record, bareUses, out recovered, tolerance, includeCylinders: false);

    private static bool TryRecoverBareUsesCore(BrepRecord record, ReadOnlySpan<EdgeUseReferenceRecord> bareUses,
        [NotNullWhen(true)] out BrepRecord? recovered, double tolerance, bool includeCylinders)
    {
        ArgumentNullException.ThrowIfNull(record);
        if (!(tolerance > 0 && tolerance <= SurfaceParameterCurves.MaximumTolerance))
            throw new ArgumentOutOfRangeException(nameof(tolerance));

        record.ValidateTopology(requireMatchingTrimParameters: true);
        recovered = null;
        var previous = (-1, -1, -1);
        var selected = includeCylinders ? new HashSet<(int Face, int Loop, int Trim)>() : null;
        foreach (var use in bareUses)
        {
            var position = (use.Face, use.LoopIndex, use.TrimIndex);
            if (position.CompareTo(previous) <= 0 || (uint)use.Face >= (uint)record.Faces.Length)
                throw new ArgumentException("Bare uses must be distinct valid occurrences in order.", nameof(bareUses));
            var face = record.Faces[use.Face];
            if ((uint)use.LoopIndex >= (uint)face.Loops.Length)
                throw new ArgumentException("A bare use has an invalid loop index.", nameof(bareUses));
            var trims = record.Loops[face.Loops[use.LoopIndex]].Trims;
            if ((uint)use.TrimIndex >= (uint)trims.Length || trims[use.TrimIndex].Edge is null ||
                trims[use.TrimIndex].IsReversed != use.IsUpper)
                throw new ArgumentException("A bare use must identify an oriented spatial edge occurrence.", nameof(bareUses));
            previous = position;
            selected?.Add(position);
        }
        if (bareUses.IsEmpty)
        {
            recovered = record;
            return true;
        }

        var owners = new int[record.Loops.Length];
        foreach (var face in record.Faces)
            foreach (var loop in face.Loops)
                owners[loop]++;

        var replacements = new Dictionary<int, ImmutableArray<TrimRecord>.Builder>();
        foreach (var use in bareUses)
        {
            var face = record.Faces[use.Face];
            var loop = face.Loops[use.LoopIndex];
            var loopTrims = record.Loops[loop].Trims;
            var trim = loopTrims[use.TrimIndex];
            var edge = record.Edges[trim.Edge!.Value];
            if (owners[loop] != 1 || edge.CurveLabel is not null)
                return false;

            ICurve2d curve;
            if (face.Plane is not { } plane)
            {
                if (selected is null || !TryRecoverBareCylinderRuling(record, face, edge, loopTrims, use, selected, tolerance,
                    out var ruling))
                    return false;
                curve = ruling;
            }
            else if (edge.Curve is SegmentRecord segment)
            {
                if (segment.Start == segment.End)
                    return false;
                var spatial = ReadEdge(edge);
                var boundary = new SurfaceBoundaryEdge(spatial.Curve, spatial.Interval, trim.IsReversed);
                if (!SurfaceParameterCurves.TryRecoverExact(SurfaceConverter.ReadPlane(plane), boundary, out var line, tolerance) ||
                    (line is BSplineCurve2d { Degree: 1, ControlPoints: [var first, var last] } && first == last))
                    return false;
                curve = line;
            }
            else
            {
                var seam = loopTrims.Length == 1 && edge.StartVertex is { } vertex && edge.EndVertex == vertex
                    ? record.Vertices[vertex] : null;
                var intrinsicCounterclockwise = (use.LoopIndex == 0) != trim.IsReversed;
                if (face.ModeledDomain is not { } domain ||
                    !TryRecoverBarePlanarQuadratic(edge, trim.IsReversed, plane, domain, seam, intrinsicCounterclockwise,
                        tolerance, out var quadratic))
                    return false;
                curve = quadratic;
            }

            if (!replacements.TryGetValue(loop, out var trims))
                replacements.Add(loop, trims = record.Loops[loop].Trims.ToBuilder());
            trims[use.TrimIndex] = trim with { ParameterCurve = UvCurveConverter.ToRecord(curve), ParameterInterval = null };
        }

        var loops = record.Loops.ToBuilder();
        foreach (var (index, trims) in replacements)
            loops[index] = loops[index] with { Trims = trims.ToImmutable() };
        var result = record with { Loops = loops.ToImmutable() };
        result.ValidateTopology(requireMatchingTrimParameters: true);
        recovered = result;
        return true;
    }

    private static bool TryRecoverBarePlanarQuadratic(EdgeRecord edge, bool reversed, PlanarSurfaceRecord planeRecord,
        FaceDomainRecord chart, VertexRecord? seam, bool intrinsicCounterclockwise, double tolerance,
        [NotNullWhen(true)] out HomogeneousBSplineCurve2d? curve)
    {
        curve = null;
        if (edge.Curve is not HomogeneousSplineCurveRecord { Degree: 2 } source || !(edge.Start < edge.End))
            return false;
        var open = source is { Controls: [var first, var middle, var last],
            Knots: [var a, var second, var third, var fourth, var fifth, var b] } &&
            first.Weight > 0 && middle.Weight > 0 && last.Weight > 0 &&
            a == second && a == third && b == fourth && b == fifth;
        var closed = seam is not null && source.Controls.Length == 9 &&
            source.Knots is [var start, var s1, var s2, var q1, var q1End, var q2, var q2End, var q3, var q3End, var end, var e1, var e2] &&
            start == s1 && start == s2 && end == e1 && end == e2 && q1 == q1End && q2 == q2End && q3 == q3End &&
            start < q1 && q1 < q2 && q2 < q3 && q3 < end && edge.Start == start && edge.End == end;
        if (!open && !closed)
            return false;

        try
        {
            var spatial = ReadEdge(edge);
            var plane = SurfaceConverter.ReadPlane(planeRecord);
            var range = spatial.Interval;
            if (closed && !IsCanonicalBareCircle((HomogeneousBSplineCurve)spatial.Curve, seam!, tolerance))
                return false;
            if (!SurfaceParameterCurves.TryRecoverExact(plane, new(spatial.Curve, range, reversed), out var recovered, tolerance) ||
                recovered is not HomogeneousBSplineCurve2d projected ||
                !range.HasSameBounds(projected.DomainStart, projected.DomainEnd))
                return false;
            var projectedStart = projected.Evaluate(range.Min);
            var projectedEnd = projected.Evaluate(range.Max, SplineKnotSide.Left);
            if (!projectedStart.IsFinite || !projectedEnd.IsFinite ||
                (closed ? projectedStart != projectedEnd : projectedStart == projectedEnd))
                return false;
            if (closed && (!HasBareCircleWinding(projected, projectedStart, intrinsicCounterclockwise) ||
                !IsWithinBareCircleSeam(plane.Evaluate(projectedStart.X, projectedStart.Y), seam!, tolerance)))
                return false;

            var patch = plane.CreatePatch(new(chart.UStart, chart.VStart, chart.UEnd, chart.VEnd));
            var halfTolerance = tolerance / 2;
            if (!(halfTolerance > 0) || !PlanePatchIsWithin(plane, patch, halfTolerance) ||
                !spatial.Curve.TryBoundLiftGap(projected, patch, out var gap, range,
                    resolution: halfTolerance, sufficientBound: halfTolerance) || !(gap <= halfTolerance))
                return false;
            curve = projected;
            return true;
        }
        catch (Exception error) when (error is ArgumentException or ArithmeticException or NotSupportedException)
        {
            return false;
        }
    }

    private const double BareCircleRoundoff = 64 * 2.220446049250313e-16;

    private static bool IsCanonicalBareCircle(HomogeneousBSplineCurve curve, VertexRecord seam, double tolerance)
    {
        var controls = curve.ControlPoints;
        var weight = controls[0].Weight;
        if (!(weight > 0) || controls[0] != controls[^1])
            return false;

        // Common homogeneous scaling leaves the canonical rational quarter weights unchanged in ratio.
        for (var i = 1; i < controls.Length; i++)
        {
            var ratio = (i & 1) == 0 ? 1 : Math.Sqrt(.5);
            if (!(Math.Abs(controls[i].Weight / weight - ratio) <= BareCircleRoundoff))
                return false;
        }

        var first = curve.Evaluate(curve.DomainStart);
        if (!IsWithinBareCircleSeam(first, seam, tolerance))
            return false;

        var knots = curve.Knots;
        if (!Circle3d.TryCreateThroughPoints(first, curve.Evaluate(knots[3]), curve.Evaluate(knots[5]), out var circle) ||
            !HasLocalBareCircleControls(controls, circle) ||
            !HomogeneousBSplineCurve.TryMeasureConicSweep(curve, circle.Frame, circle.Radius, circle.Radius, out var sweep) ||
            !(Math.Abs(sweep - Math.Tau) <= BareCircleRoundoff))
            return false;

        var previous = circle.Frame.XAxis;
        for (var i = 3; i <= 9; i += 2)
        {
            var point = curve.Evaluate(knots[i], SplineKnotSide.Left);
            if (!point.OffsetFrom(circle.Center).TryNormalizeDirection(out var radial) ||
                !(Math.Abs(previous.Dot(radial)) <= BareCircleRoundoff &&
                  circle.Frame.ZAxis.Dot(previous.Cross(radial)) >= 1 - BareCircleRoundoff))
                return false;
            previous = radial;
        }
        return true;
    }

    private static bool IsWithinBareCircleSeam(Point3d endpoint, VertexRecord seam, double tolerance)
    {
        var seamPoint = CoordinateConversion.Read(seam.Point);
        var seamLimit = Math.Min(seam.Tolerance, tolerance) / 2;
        // A zero authored vertex tolerance requires an exact seam.
        return endpoint == seamPoint ||
            (new RoundedVector3d(endpoint) - new RoundedVector3d(seamPoint)).ScaledLength().High <= seamLimit;
    }

    private static bool HasLocalBareCircleControls(ReadOnlySpan<HomogeneousPoint3d> controls, Circle3d circle)
    {
        var x = circle.Frame.XAxis;
        var y = circle.Frame.YAxis;
        ReadOnlySpan<Vector3d> radial = [x, y, x.Scale(-1), y.Scale(-1)];
        var center = new RoundedVector3d(circle.Center);
        for (var i = 0; i < controls.Length; i++)
        {
            var control = controls[i];
            var axis = i / 2 % radial.Length;
            var expected = (i & 1) == 0 ? radial[axis] : radial[axis].Add(radial[(axis + 1) % radial.Length]);
            var centered = new RoundedVector3d(control.Numerator) - center * control.Weight;
            var normalized = centered / ((RoundedInterval)control.Weight * circle.Radius);
            // Bound the residual in radius units, independently of the world position of the circle.
            if (!((normalized - new RoundedVector3d(expected)).ScaledLength().High <= BareCircleRoundoff))
                return false;
        }
        return true;
    }

    private static bool HasBareCircleWinding(HomogeneousBSplineCurve2d projected, Point2d first, bool counterclockwise)
    {
        var quarter = projected.Evaluate(projected.Knots[3]);
        var opposite = projected.Evaluate(projected.Knots[5]);
        // An affine chart can give an ellipse, whose winding is fixed by any three ordered quarter stations.
        var origin = new RoundedVector3d(first.X, first.Y, 0);
        var u = new RoundedVector3d(quarter.X, quarter.Y, 0) - origin;
        var v = new RoundedVector3d(opposite.X, opposite.Y, 0) - origin;
        var signed = u.Cross(v).Z;
        return signed.IsFinite && (counterclockwise ? signed.Low > 0 : signed.High < 0);
    }

    private static bool PlanePatchIsWithin(PlanarSurface3d plane, BSplineSurface patch, double limit)
    {
        var domain = patch.ActiveSurfaceBounds;
        var origin = new RoundedVector3d(plane.Origin);
        var u = new RoundedVector3d(plane.AxisU);
        var v = new RoundedVector3d(plane.AxisV);
        // Bilinear interpolation encloses the analytic plane's deviation from the stored patch by its four corner errors.
        for (var i = 0; i < 4; i++)
        {
            var x = i < 2 ? domain.Min.X : domain.Max.X;
            var y = (i & 1) == 0 ? domain.Min.Y : domain.Max.Y;
            var error = origin - new RoundedVector3d(patch.ControlPoints[i]) + u * x + v * y;
            if (!(error.ScaledLength().High <= limit))
                return false;
        }
        return true;
    }
}
