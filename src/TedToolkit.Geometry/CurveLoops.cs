// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts SolidCore's topology/trimming_tools.rs loop ordering and shared-vertex turn selection. See NOTICE.

using System.Diagnostics.CodeAnalysis;

namespace TedToolkit.Geometry;

/// <summary>A traversal of an input curve.</summary>
/// <param name="CurveIndex">The zero-based curve index in the input collection.</param>
/// <param name="Reversed">Whether the traversal runs from the upper parameter bound to the lower bound.</param>
public readonly record struct OrientedCurveIndex(int CurveIndex, bool Reversed);

/// <summary>The ordered uses and geometric data of one or more closed planar curve loops.</summary>
public sealed class CurveLoopOrdering
{
    private readonly OrientedCurveIndex[] _curves;
    private readonly int[] _curveCounts;

    internal CurveLoopOrdering(OrientedCurveIndex[] curves, int[] curveCounts, Plane3d plane, Bounds3d bounds)
    {
        _curves = curves;
        _curveCounts = curveCounts;
        Plane = plane;
        Bounds = bounds;
    }

    /// <summary>Gets the input curve indices and orientations, grouped by consecutive loop.</summary>
    public ReadOnlySpan<OrientedCurveIndex> Curves => _curves;

    /// <summary>Gets the number of consecutive uses for each loop.</summary>
    public ReadOnlySpan<int> CurveCounts => _curveCounts;

    /// <summary>Gets the estimated common plane, oriented by the traversal of the first loop.</summary>
    public Plane3d Plane { get; }

    /// <summary>Gets an axis-aligned enclosure of the input splines.</summary>
    public Bounds3d Bounds { get; }
}

/// <summary>Orders bounded spline curves into planar loops.</summary>
public static partial class CurveLoops
{
    /// <summary>Orders curves into closed traversals and finds their common plane within tolerance.</summary>
    /// <param name="curves">At least one finite, nonconstant spline curve in arbitrary order.</param>
    /// <param name="ordering">The loop data on success, otherwise null.</param>
    /// <param name="tolerance">A positive distance. Endpoint joins use the larger of this value and the enclosure radius divided by 1000.</param>
    /// <returns>True when each curve can be used once and all loops are planar within 1000 times the supplied tolerance.</returns>
    /// <remarks>
    /// Each loop starts at the first unused curve in its forward direction. The closest eligible endpoint determines the next
    /// vertex. At a shared vertex, curves are selected by their outgoing tangent and then their curvature.
    /// </remarks>
    public static bool TryOrder(ReadOnlySpan<BSplineCurve?> curves, [NotNullWhen(true)] out CurveLoopOrdering? ordering,
        double tolerance = 1e-5)
    {
        ordering = null;
        var planeTolerance = 1000 * tolerance;
        if (curves.IsEmpty || curves.Length > Array.MaxLength / 2 || !(tolerance > 0 && double.IsFinite(planeTolerance)))
            return false;

        try
        {
            return TryOrderCore(curves, tolerance, planeTolerance, out ordering);
        }
        catch (ArithmeticException)
        {
            return false;
        }
    }

    /// <summary>Orders bounded analytic and spline curves into closed traversals on a common plane.</summary>
    /// <param name="curves">At least one finite, nonconstant segment, polyline, conic, or positive-weight spline.</param>
    /// <param name="ordering">The original input indices, traversal directions, and plane on success, otherwise null.</param>
    /// <param name="tolerance">A positive finite distance. Endpoint joins also account for the size of the enclosure.</param>
    /// <returns>True when every input can be used exactly once in closed coplanar loops.</returns>
    public static bool TryOrderBounded(ReadOnlySpan<ICurve3d?> curves,
        [NotNullWhen(true)] out CurveLoopOrdering? ordering, double tolerance = 1e-5)
    {
        ordering = null;
        if (curves.IsEmpty || curves.Length > Array.MaxLength / 2 || !(tolerance > 0 && double.IsFinite(1000 * tolerance)))
            return false;

        try
        {
            var splines = new BSplineCurve?[curves.Length];
            for (var i = 0; i < curves.Length; i++)
            {
                var curve = curves[i];
                if (curve is null || !(curve.DomainStart < curve.DomainEnd) ||
                    !double.IsFinite(curve.DomainEnd - curve.DomainStart))
                    return false;

                splines[i] = curve switch
                {
                    BSplineCurve spline => spline,
                    LineSegment3d segment => segment.ToBSplineCurve(),
                    Polyline3d polyline => polyline.ToBSplineCurve(),
                    Circle3d { Radius: > 0 } circle => circle.ToBSplineCurve(),
                    CircularArc3d { Circle.Radius: > 0 } arc => arc.ToBSplineCurve(),
                    Ellipse3d { XRadius: > 0, YRadius: > 0 } ellipse => ellipse.ToBSplineCurve(),
                    EllipticalArc3d { Ellipse.XRadius: > 0, Ellipse.YRadius: > 0, SweepRadians: not 0 } arc => arc.ToBSplineCurve(),
                    HomogeneousBSplineCurve spline when spline.TryToBSplineCurve(out var cartesian) => cartesian,
                    _ => null,
                };
                if (splines[i] is null)
                    return false;
            }
            return TryOrder(splines, out ordering, tolerance);
        }
        catch (ArgumentException)
        {
            return false;
        }
        catch (ArithmeticException)
        {
            return false;
        }
    }

    private static bool TryOrderCore(ReadOnlySpan<BSplineCurve?> curves, double tolerance, double planeTolerance,
        [NotNullWhen(true)] out CurveLoopOrdering? ordering)
    {
        ordering = null;
        var endpoints = new Point3d[2 * curves.Length];
        var curveBounds = new Bounds3d[curves.Length];
        var bounds = default(Bounds3d);
        for (var i = 0; i < curves.Length; i++)
        {
            var curve = curves[i];
            if (curve is null)
                return false;
            var box = GetCurveBounds(curve);
            if (box.Min == box.Max)
                return false;
            curveBounds[i] = box;
            bounds = i == 0 ? box : bounds.Union(box);
            endpoints[2 * i] = curve.Evaluate(curve.DomainStart);
            endpoints[2 * i + 1] = curve.Evaluate(curve.DomainEnd);
        }

        if (curves.Length == 1 && !(endpoints[1].OffsetFrom(endpoints[0]).Length < tolerance))
            return false;
        var halfSize = HalfSize(bounds);
        var joinTolerance = Math.Max(tolerance, halfSize.Scale(.001).Length);
        var reference = bounds.Min.Midpoint(bounds.Max);
        var globalScale = Math.Max(halfSize.MaximumMagnitude, double.Epsilon);
        var faceRadius = halfSize.Length;
        var seen = new bool[curves.Length];
        var uses = new OrientedCurveIndex[curves.Length];
        var counts = new List<int>();
        var samples = new List<Point3d>();
        var normal = default(Vector3d);
        var areaSum = default(Vector3d);
        var areaMagnitude = 0d;
        var areaScale = 0d;
        Vector3d? turnNormal = null;
        var sum = default(Vector3d);
        var sampleCount = 0L;
        var used = 0;
        for (var seed = 0; seed < curves.Length; seed++)
        {
            if (seen[seed])
                continue;
            var first = 2 * seed;
            var entrance = first;
            var preceding = used;
            samples.Clear();
            do
            {
                var index = entrance / 2;
                var reversed = (entrance & 1) != 0;
                var curve = curves[index]!;
                seen[index] = true;
                uses[used++] = new(index, reversed);
                var exit = entrance ^ 1;
                if (!HasContinuousSpans(curve, joinTolerance))
                    return false;
                AddSamples(samples, curve, endpoints[2 * index], endpoints[2 * index + 1], reversed, tolerance);
                entrance = FindNextEndpoint(endpoints, seen, exit, first, joinTolerance);
                if (entrance < 0)
                    return false;
                var candidates = ReadVertexCandidates(endpoints, curveBounds, seen, exit, first, entrance, tolerance);
                if (candidates is { Count: > 1 })
                {
                    turnNormal ??= ReadTurnNormal(curves, reference, globalScale);
                    if (turnNormal.Value != default)
                        entrance = FindNextTurn(curves, candidates, exit, turnNormal.Value);
                    if (entrance < 0)
                        return false;
                }
                else if (candidates is { Count: 1 })
                    entrance = candidates[0];
            } while (entrance != first);

            if (!TryGetLoopNormal(samples, faceRadius, tolerance, out var direction,
                    out var loopArea, out var loopAreaMagnitude, out var loopScale))
                return false;
            if (counts.Count == 0)
                normal = direction;
            else
                normal = normal.Add(direction.Scale(normal.Dot(direction) < 0 ? -1 : 1)).Scale(.5);

            // Scale by the largest individual loop encountered, not the distance between
            // loops. Align before rescaling so a small preceding loop still supplies its sign.
            var sign = areaSum.TryNormalizeDirection(out var previousAreaDirection) &&
                loopArea.TryNormalizeDirection(out var loopAreaDirection) &&
                previousAreaDirection.Dot(loopAreaDirection) < 0 ? -1 : 1;
            if (loopScale > areaScale)
            {
                var prior = areaScale / loopScale;
                areaSum = areaSum.Scale(prior).Scale(prior);
                areaMagnitude = areaMagnitude * prior * prior;
                areaScale = loopScale;
            }
            var relative = loopScale / areaScale;
            areaSum = areaSum.Add(loopArea.Scale(sign * relative).Scale(relative));
            areaMagnitude += loopAreaMagnitude * relative * relative;
            counts.Add(used - preceding);
            for (var i = 0; i < samples.Count; i += 2)
                sum = sum.Add(samples[i].OffsetFrom(reference).Divide(globalScale));
            sampleCount += samples.Count / 2;
        }

        // Each closed loop contributes its chord area, aligned with the accumulated
        // direction. A small hole with a near-tolerance join cannot tilt the plane as
        // much as a large outer loop. Retain the unit-normal average if the sum has no
        // certified direction. The common power-of-two scale preserves relative areas.
        if (counts.Count > 1 && areaSum.TryGetLengthAndDirection(out var areaLength, out var areaDirection) &&
            areaLength > 2 * ChordAreaRounding(checked((int)(sampleCount + counts.Count + 4)), areaMagnitude))
            normal = areaDirection;

        var origin = reference.Along(sum.Divide(sampleCount), globalScale);
        if (!origin.IsFinite || !normal.TryNormalizeDirection(out var unitNormal))
            return false;
        foreach (var curve in curves)
        {
            foreach (var point in curve!.ControlPoints)
                if (!(Math.Abs(point.OffsetFrom(origin).Dot(unitNormal)) < planeTolerance))
                    return false;
        }

        ordering = new(uses, [.. counts], new(origin, unitNormal), bounds);
        return true;
    }

    private static int FindNextEndpoint(Point3d[] endpoints, bool[] seen, int exit, int first, double tolerance)
    {
        var best = -1;
        var closest = tolerance;
        for (var i = first; i < endpoints.Length; i++)
        {
            if (i == exit || (i != first && seen[i / 2]))
                continue;
            var distance = endpoints[i].OffsetFrom(endpoints[exit]).Length;
            if (distance < closest)
            {
                best = i;
                closest = distance;
            }
        }
        return best;
    }

    private static List<int>? ReadVertexCandidates(Point3d[] endpoints, Bounds3d[] bounds, bool[] seen, int exit,
        int first, int nearest, double tolerance)
    {
        var vertex = endpoints[nearest];
        int? single = null;
        List<int>? candidates = null;
        for (var i = first; i < endpoints.Length; i++)
        {
            if (i == exit || (i != first && seen[i / 2]) || endpoints[i].OffsetFrom(vertex).Length > tolerance)
                continue;
            if ((i & 1) != 0 && endpoints[i - 1].OffsetFrom(vertex).Length <= tolerance &&
                bounds[i / 2].Min.Midpoint(bounds[i / 2].Max).OffsetFrom(vertex).Length + HalfSize(bounds[i / 2]).Length <= tolerance)
                continue;
            if (candidates is not null)
                candidates.Add(i);
            else if (single is { } previous)
                candidates = [previous, i];
            else
                single = i;
        }
        return candidates ?? (single is { } end && end != nearest ? [end] : null);
    }

    private static int FindNextTurn(ReadOnlySpan<BSplineCurve?> curves, List<int> candidates, int arriving, Vector3d normal)
    {
        if (!ReadLeavingJet(curves[arriving / 2]!, arriving).FirstDerivative.TryNormalizeDirection(out var back))
            return -1;

        const double angleTolerance = 1e-6;
        var best = -1;
        var bestAngle = double.PositiveInfinity;
        var bestBend = double.PositiveInfinity;
        foreach (var end in candidates)
        {
            var leaving = ReadLeavingJet(curves[end / 2]!, end);
            if (!(leaving with { ThirdDerivative = null }).TryGetFrenetFrame(out var frame))
                return -1;
            var angle = Math.Atan2(normal.Dot(back.Cross(frame.Tangent)), back.Dot(frame.Tangent));
            if (angle <= 0)
                angle += Math.Tau;
            var bend = normal.Dot(frame.Tangent.Cross(frame.CurvatureVector));
            if (angle < bestAngle - angleTolerance || (angle < bestAngle + angleTolerance && bend < bestBend))
                (best, bestAngle, bestBend) = (end, angle, bend);
        }
        return best;
    }

    private static CurveDerivatives3d ReadLeavingJet(BSplineCurve curve, int endpoint)
    {
        if ((endpoint & 1) == 0)
            return curve.EvaluateJet(curve.DomainStart, SplineKnotSide.Right);

        var jet = curve.EvaluateJet(curve.DomainEnd, SplineKnotSide.Left);
        return jet with { FirstDerivative = jet.FirstDerivative.Scale(-1) };
    }

    private static Vector3d ReadTurnNormal(ReadOnlySpan<BSplineCurve?> curves, Point3d center, double scale)
    {
        var terms = new List<Vector3d>();
        var area = default(Vector3d);
        var largest = default(Vector3d);
        foreach (var spline in curves)
        {
            var curve = spline!;
            var interval = new ParameterInterval(curve.DomainStart, curve.DomainEnd);
            var previous = curve.Evaluate(interval.Min).OffsetFrom(center).Divide(scale);
            for (var quarter = 1; quarter <= 4; quarter++)
            {
                var next = curve.Evaluate(interval.Evaluate(.25 * quarter)).OffsetFrom(center).Divide(scale);
                var term = previous.Cross(next);
                terms.Add(term);
                area = area.Add(term);
                if (term.Length > largest.Length)
                    largest = term;
                previous = next;
            }
        }
        var plane = default(Vector3d);
        foreach (var term in terms)
            plane = plane.Add(term.Dot(largest) < 0 ? term.Scale(-1) : term);
        if (!plane.TryNormalizeDirection(out var normal))
            return default;
        return area.Dot(normal) > 1e-6 * plane.Length ? normal.Scale(-1) : normal;
    }

    private static bool HasContinuousSpans(BSplineCurve curve, double tolerance)
    {
        var knots = curve.Knots;
        for (var i = curve.Degree + 1; i + curve.Degree < curve.ControlPoints.Length; i++)
        {
            var parameter = knots[i];
            if (parameter == knots[i + curve.Degree] &&
                !(curve.Evaluate(parameter, SplineKnotSide.Right).OffsetFrom(curve.Evaluate(parameter, SplineKnotSide.Left)).Length < tolerance))
                return false;
        }
        return true;
    }

    private static void AddSamples(List<Point3d> points, BSplineCurve curve, Point3d first, Point3d last,
        bool reversed, double tolerance)
    {
        var closed = last.OffsetFrom(first).Length < tolerance;
        var domain = new ParameterInterval(curve.DomainStart, curve.DomainEnd);
        var middle = curve.Evaluate(domain.Evaluate(closed ? .3 : .5));
        if (closed)
            last = curve.Evaluate(domain.Evaluate(.6));
        if (reversed)
            (first, last) = (last, first);
        points.Add(first);
        points.Add(middle);
        points.Add(middle);
        points.Add(last);
        if (closed)
        {
            points.Add(last);
            points.Add(first);
        }
    }

    private static bool TryGetLoopNormal(List<Point3d> points, double faceRadius, double tolerance,
        out Vector3d normal, out Vector3d chordArea, out double chordMagnitude, out double loopScale)
    {
        var bounds = new Bounds3d(points[0]);
        foreach (var point in points)
            bounds = bounds.Include(point);
        var anchor = points[0];
        loopScale = PowerOfTwoScale(Math.Max(HalfSize(bounds).MaximumMagnitude, double.Epsilon));
        chordArea = default;
        chordMagnitude = 0d;
        var newell = default(Vector3d);
        var newellMagnitude = 0d;
        for (var i = 0; i < points.Count; i += 2)
        {
            var p = points[i];
            var q = points[i + 1];
            newell = newell.Add(new((p.Y - q.Y) * (p.Z + q.Z), (p.Z - q.Z) * (p.X + q.X),
                (p.X - q.X) * (p.Y + q.Y)));
            var ax = Math.Abs(p.X) + Math.Abs(q.X);
            var ay = Math.Abs(p.Y) + Math.Abs(q.Y);
            var az = Math.Abs(p.Z) + Math.Abs(q.Z);
            newellMagnitude += ay * az + az * ax + ax * ay;

            // Relative to an actual loop point, every chord of an exactly planar loop
            // lies in that plane even when the adjoining curve endpoints only meet within
            // tolerance. Power-of-two normalization keeps the cross products representable.
            var a = ScaledOffset(p, anchor, loopScale);
            var b = ScaledOffset(q, anchor, loopScale);
            chordArea = chordArea.Add(a.Cross(b));
            chordMagnitude += a.Length * b.Length;
        }

        var pairs = points.Count / 2;
        var rounding = ChordAreaRounding(checked(pairs + 5), chordMagnitude);
        if (!(chordArea.TryGetLengthAndDirection(out var areaLength, out var areaDirection) &&
              double.IsFinite(rounding) && areaLength > 2 * rounding))
            return newell.TryUnitize(out normal);

        // Native preserves the original Newell result when the rounding certificate
        // is small across the whole face and both computed normals agree. Otherwise
        // the translation-invariant chord area is the certified direction.
        var newellRounding = CertifiedGeometry.Gamma(checked(pairs + 3)) * newellMagnitude;
        var keepNewell = newell.TryUnitize(out var newellDirection) &&
            newell.TryGetLengthAndDirection(out var newellLength, out _) && double.IsFinite(newellRounding) &&
            double.IsFinite(newellLength) && newellLength > 2 * newellRounding &&
            2 * newellRounding * faceRadius < newellLength * tolerance && newellDirection.Dot(areaDirection) > 0 &&
            newellDirection.Cross(areaDirection).Length <= 2 * (newellRounding / newellLength + rounding / areaLength);
        normal = keepNewell ? newellDirection : areaDirection;
        return true;

        static Vector3d ScaledOffset(Point3d a, Point3d b, double scale) => new(
            Difference(a.X, b.X, scale), Difference(a.Y, b.Y, scale), Difference(a.Z, b.Z, scale));

        static double Difference(double a, double b, double scale)
        {
            var delta = a - b;
            return double.IsFinite(delta) ? delta / scale : a / scale - b / scale;
        }
    }

    private static double PowerOfTwoScale(double magnitude) => Math.ScaleB(1, Math.ILogB(magnitude));

    private static double ChordAreaRounding(int operations, double magnitude) =>
        Math.Sqrt(3) * CertifiedGeometry.Gamma(operations) * magnitude;

    private static Bounds3d GetCurveBounds(BSplineCurve curve)
    {
        var box = new Bounds3d(curve.ControlPoints[0]);
        var middle = curve.DomainStart * .5 + curve.DomainEnd * .5;
        if (curve.IsClamped && curve.Degree is 2 or 3 && curve.ControlPoints.Length == curve.Degree + 1 &&
            curve.DomainStart < middle && middle < curve.DomainEnd)
        {
            var (left, right) = curve.Split(middle);
            box = IncludeControls(box, left.ControlPoints);
            return IncludeControls(box, right.ControlPoints);
        }
        return IncludeControls(box, curve.ControlPoints);
    }

    private static Bounds3d IncludeControls(Bounds3d box, ReadOnlySpan<Point3d> controls)
    {
        foreach (var point in controls)
            box = box.Include(point);
        return box;
    }

    private static Vector3d HalfSize(Bounds3d bounds)
    {
        var max = bounds.Max;
        var min = bounds.Min;
        return new(max.X * .5 - min.X * .5, max.Y * .5 - min.Y * .5, max.Z * .5 - min.Z * .5);
    }
}
