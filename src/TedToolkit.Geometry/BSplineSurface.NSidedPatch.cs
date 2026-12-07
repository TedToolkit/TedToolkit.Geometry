// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
// Adapts N_FillNSidedHole and SmBSplineSurface::CreateNSidedPatch, USD BRep v1.0.2.

namespace TedToolkit.Geometry;

/// <summary>The center of an n-sided patch and the normal of its common tangent plane.</summary>
/// <param name="Point">The point where the radial seams meet.</param>
/// <param name="Normal">The normal direction of the center tangent plane.</param>
public readonly record struct NSidedPatchCenter(Point3d Point, Vector3d Normal);

public sealed partial class BSplineSurface
{
    private const double PatchFanKnotTolerance = 1e-12;

    /// <summary>Fills a closed loop of polynomial spline boundaries with a fan of Coons patches.</summary>
    /// <param name="boundaries">At least three boundaries ordered head to tail around the loop.</param>
    /// <param name="angularToleranceRadians">The angular tolerance for fitting the transverse fields, in radians.</param>
    /// <param name="crossBoundaryFields">An empty span or an optional polynomial vector field for each boundary.</param>
    /// <param name="center">A supplied tangent plane, or null to compute it from the boundary midpoints and fields.</param>
    /// <param name="cornerTolerance">The maximum model-space gap between consecutive boundaries.</param>
    /// <returns>The patches in boundary order and the center tangent plane with a unit normal.</returns>
    /// <remarks>
    /// Each patch starts at a loop vertex and ends at the common center. Its minimum-V edge
    /// follows the first half of the corresponding boundary. Its minimum-U edge follows the
    /// second half of the preceding boundary in reverse. Missing fields are derived from the
    /// neighboring boundary tangents. The shared patch edges use a common spline basis.
    /// </remarks>
    /// <exception cref="ArgumentException">The loop, fields, or supplied center data are invalid.</exception>
    /// <exception cref="ArgumentOutOfRangeException">A tolerance is outside its supported range.</exception>
    /// <exception cref="InvalidOperationException">The endpoint rates cannot meet the directional tolerance.</exception>
    /// <exception cref="ArithmeticException">The fitted geometry or its local frames cannot be represented.</exception>
    public static (BSplineSurface[] Patches, NSidedPatchCenter Center) CreateNSidedPatch(
        ReadOnlySpan<BSplineCurve> boundaries, double angularToleranceRadians,
        ReadOnlySpan<BSplineCurve?> crossBoundaryFields = default, NSidedPatchCenter? center = null,
        double cornerTolerance = LoftModelTolerance) =>
        BuildNSidedPatch(boundaries, angularToleranceRadians, crossBoundaryFields, center, cornerTolerance, limitRadialFields: false);

    private static (BSplineSurface[] Patches, NSidedPatchCenter Center) BuildNSidedPatch(
        ReadOnlySpan<BSplineCurve> boundaries, double angularToleranceRadians, ReadOnlySpan<BSplineCurve?> crossBoundaryFields,
        NSidedPatchCenter? center, double cornerTolerance, bool limitRadialFields)
    {
        if (boundaries.Length < 3 || !crossBoundaryFields.IsEmpty && crossBoundaryFields.Length != boundaries.Length)
            throw new ArgumentException("Provide at least three boundaries and either zero or one field slot per boundary.");
        if (!(angularToleranceRadians >= 0 && angularToleranceRadians <= Math.PI))
            throw new ArgumentOutOfRangeException(nameof(angularToleranceRadians));
        if (!IsCoonsTolerance(cornerTolerance))
            throw new ArgumentOutOfRangeException(nameof(cornerTolerance));

        var count = boundaries.Length;
        var edges = boundaries.ToArray();
        var fields = new BSplineCurve?[count];
        crossBoundaryFields.CopyTo(fields);
        var degree = PreparePatchFanBoundary(edges, fields, cornerTolerance);
        var (forward, backward, midpoints, directions) = SplitPatchFanBoundary(edges, fields, degree);
        var tangentPlane = ResolvePatchFanCenter(center, midpoints, directions);
        var spokes = CreatePatchFanSpokes(forward, backward, midpoints, directions, tangentPlane);
        MatchPatchFanBases(forward, backward, spokes);
        ScalePatchFanFields(forward, backward, spokes);
        FitPatchFanTwists(forward, backward, spokes, angularToleranceRadians);
        MatchPatchFanBases(forward, backward, spokes);
        if (limitRadialFields)
            LimitPatchFanFields(forward, backward, spokes);

        var patches = new BSplineSurface[count];
        var options = new CoonsDerivativeOptions(CoonsDerivativeCompatibility.Unchecked,
            ModelTolerance: cornerTolerance, KnotTolerance: null);
        for (var i = 0; i < count; i++)
        {
            var previous = PreviousPatchFanSide(i, count);
            var right = spokes[i];
            var top = spokes[previous];
            patches[i] = CreateCoonsPatch(forward[i], new(top.Curve, top.LeftField),
                backward[previous], new(right.Curve, right.RightField), options);
        }
        AlignPatchFanSeams(patches);
        return (patches, tangentPlane);
    }

    private static int PreparePatchFanBoundary(BSplineCurve[] edges, BSplineCurve?[] fields, double tolerance)
    {
        var degree = 3;
        for (var i = 0; i < edges.Length; i++)
        {
            var edge = edges[i];
            var field = fields[i];
            if (edge is null || !edge.Weights.IsEmpty || field is not null && !field.Weights.IsEmpty)
                throw new ArgumentException("The loop boundaries and transverse fields must be polynomial splines.");
            edge = edge.Extract(new(edge.DomainStart, edge.DomainEnd));
            if (field is not null)
            {
                var pair = BSplineCurve.MakeCompatible([edge, field], PatchFanKnotTolerance);
                edge = pair[0];
                fields[i] = pair[1];
            }
            degree = Math.Max(degree, edge.Degree);
            edges[i] = edge;
        }
        for (var i = 0; i < edges.Length; i++)
            _ = CoonsCorner(edges[i].ControlPoints[^1], edges[(i + 1) % edges.Length].ControlPoints[0], tolerance);
        return degree;
    }

    private static (CoonsBoundary[] Forward, CoonsBoundary[] Backward, Point3d[] Midpoints, Vector3d[] Directions)
        SplitPatchFanBoundary(BSplineCurve[] edges, BSplineCurve?[] fields, int degree)
    {
        var count = edges.Length;
        var first = new BSplineCurve[count];
        var second = new BSplineCurve[count];
        var midpoints = new Point3d[count];
        var lengths = new double[count];
        for (var i = 0; i < count; i++)
        {
            var edge = edges[i];
            var middle = PatchFanMiddle(edge);
            midpoints[i] = edge.Evaluate(middle);
            (first[i], second[i]) = SplitPatchFanCurve(edge, middle, degree);
            lengths[i] = edge.GetSubdivisionArcLength(.05);
        }

        var forward = new CoonsBoundary[count];
        var backward = new CoonsBoundary[count];
        var directions = new Vector3d[count];
        for (var i = 0; i < count; i++)
        {
            var previous = PreviousPatchFanSide(i, count);
            var next = (i + 1) % count;
            var start = CoonsSplineTangent(second[previous], 0);
            var end = CoonsSplineTangent(first[next], 0);
            var field = fields[i] ?? DefaultPatchFanField(edges[i], start, end);
            var middle = PatchFanMiddle(field);
            var direction = field.Evaluate(middle).OffsetFrom(default);
            var (left, right) = SplitPatchFanCurve(field, middle, degree);
            var flipLeft = left.ControlPoints[0].OffsetFrom(default).Dot(start) < 0;
            var flipRight = right.ControlPoints[0].OffsetFrom(default).Dot(end) < 0;
            if (flipLeft)
                left = FlipPatchFanField(left);
            if (flipRight)
                right = FlipPatchFanField(right);
            if (flipLeft && flipRight)
                direction = direction.Scale(-1);
            directions[i] = PatchFanUnit(direction).Scale(.25 * lengths[previous] + .25 * lengths[next]);
            forward[i] = new(first[i], left);
            backward[i] = new(second[i], right);
        }
        return (forward, backward, midpoints, directions);
    }

    private static BSplineCurve DefaultPatchFanField(BSplineCurve edge, Vector3d start, Vector3d end)
    {
        var field = new BSplineCurve(1, [start.AsPoint(), end.AsPoint()], [0, 0, 1, 1]).ElevateDegree(edge.Degree);
        var interior = edge.Knots.Slice(edge.Degree + 1, edge.ControlPoints.Length - edge.Degree - 1);
        // The native default builds a unit-domain field before inserting the boundary's internal knots.
        if (interior.Length > 1 && interior[0] > 0 && interior[^1] < 1)
            field = field.InsertKnots(interior);
        return field;
    }

    private static BSplineCurve FlipPatchFanField(BSplineCurve field)
    {
        var points = field.ControlPoints.ToArray();
        for (var i = 0; i < points.Length; i++)
            points[i] = new(-points[i].X, -points[i].Y, -points[i].Z);
        return new(field.Degree, points, field.Knots);
    }

    private static double PatchFanMiddle(BSplineCurve curve) =>
        curve.DomainStart + .5 * (curve.DomainEnd - curve.DomainStart);

    private static (BSplineCurve First, BSplineCurve Second) SplitPatchFanCurve(BSplineCurve curve, double parameter, int degree)
    {
        var (first, second) = curve.Split(parameter, 1e-6 * (curve.DomainEnd - curve.DomainStart));
        return (first.ElevateDegree(Math.Max(degree, first.Degree)), second.Reverse().ElevateDegree(Math.Max(degree, second.Degree)));
    }

    private static NSidedPatchCenter ResolvePatchFanCenter(NSidedPatchCenter? supplied,
        Point3d[] midpoints, Vector3d[] directions)
    {
        if (supplied is { } center)
        {
            if (!center.Point.IsFinite || !center.Normal.TryNormalizeDirection(out var unit))
                throw new ArgumentException("The supplied center needs a finite point and a finite nonzero normal.", nameof(supplied));
            return new(center.Point, unit);
        }

        var sum = default(Vector3d);
        for (var i = 0; i < midpoints.Length; i++)
            sum = sum.Add(midpoints[i].Along(directions[i], .5).OffsetFrom(default));
        var point = sum.Divide(midpoints.Length).AsPoint();
        var normal = default(Vector3d);
        for (var i = 0; i < midpoints.Length; i++)
        {
            var first = midpoints[i].OffsetFrom(point);
            var second = midpoints[(i + 1) % midpoints.Length].OffsetFrom(point);
            normal = normal.Add(first.Cross(second));
        }
        return new(point, PatchFanUnit(normal));
    }

    private static PatchFanSpoke[] CreatePatchFanSpokes(CoonsBoundary[] forward, CoonsBoundary[] backward,
        Point3d[] midpoints, Vector3d[] directions, NSidedPatchCenter center)
    {
        var count = midpoints.Length;
        var radial = new BSplineCurve[count];
        for (var i = 0; i < count; i++)
        {
            var midpoint = midpoints[i];
            var firstTangent = PatchFanUnit(directions[i]);
            var chord = center.Point.OffsetFrom(midpoint);
            var lastTangent = PatchFanUnit(chord.Subtract(center.Normal.Scale(chord.Dot(center.Normal))));
            var sum = firstTangent.Add(lastTangent);
            var length = chord.Length;
            var (roots, first, second) = PolynomialRoots.SolveQuadratic(-36,
                12 * sum.Dot(chord.Divide(length)), 16 - sum.LengthSquared, 1e-12);
            if (roots != 2 || !double.IsFinite(length) || !(length > 0))
                throw new ArithmeticException("A radial curve has no finite tangent length.");
            var scale = Math.Max(first, second) / 3 * length;
            radial[i] = new(3, [midpoint, midpoint.Along(firstTangent, scale),
                center.Point.Along(lastTangent, -scale), center.Point], [0, 0, 0, 0, 1, 1, 1, 1]);
        }

        var result = new PatchFanSpoke[count];
        for (var i = 0; i < count; i++)
        {
            var previous = PreviousPatchFanSide(i, count);
            var next = (i + 1) % count;
            var curve = radial[i];
            var normal = PatchFanUnit(CoonsSplineTangent(forward[i].Curve, 1).Cross(CoonsSplineTangent(curve, 0)));
            var left = CreateCrossBoundaryDerivativeCurve(curve, normal, center.Normal,
                CoonsSplineTangent(backward[i].Curve, 1), CoonsSplineTangent(radial[next], 1));
            var right = CreateCrossBoundaryDerivativeCurve(curve, normal, center.Normal,
                CoonsSplineTangent(forward[i].Curve, 1), CoonsSplineTangent(radial[previous], 1));
            result[i] = new(curve, left, right);
        }
        return result;
    }

    private static Vector3d PatchFanUnit(Vector3d direction) =>
        direction.TryNormalizeDirection(out var unit) ? unit :
            throw new ArithmeticException("The patch fan requires a finite nonzero tangent or normal.");

    private static void MatchPatchFanBases(CoonsBoundary[] forward, CoonsBoundary[] backward, PatchFanSpoke[] spokes)
    {
        for (var i = 0; i < spokes.Length; i++)
        {
            var previous = PreviousPatchFanSide(i, spokes.Length);
            var next = (i + 1) % spokes.Length;
            var left = backward[previous];
            var right = forward[next];
            var spoke = spokes[i];
            var basis = BSplineCurve.MakeCompatible(
                [left.Curve, spoke.Curve, right.Curve, left.CrossDerivative, spoke.LeftField, spoke.RightField, right.CrossDerivative],
                PatchFanKnotTolerance);
            backward[previous] = new(basis[0], basis[3]);
            spokes[i] = new(basis[1], basis[4], basis[5]);
            forward[next] = new(basis[2], basis[6]);
        }
    }

    private static void ScalePatchFanFields(CoonsBoundary[] forward, CoonsBoundary[] backward, PatchFanSpoke[] spokes)
    {
        for (var i = 0; i < spokes.Length; i++)
        {
            var previous = PreviousPatchFanSide(i, spokes.Length);
            var bottom = forward[i];
            var left = backward[previous];
            var right = spokes[i];
            var top = spokes[previous];
            backward[previous] = left with
            {
                CrossDerivative = ScalePatchFanField(left.CrossDerivative, CoonsSplineTangent(bottom.Curve, 0), CoonsSplineTangent(top.Curve, 0)),
            };
            forward[i] = bottom with
            {
                CrossDerivative = ScalePatchFanField(bottom.CrossDerivative, CoonsSplineTangent(left.Curve, 0), CoonsSplineTangent(right.Curve, 0)),
            };
            spokes[i] = right with
            {
                RightField = ScalePatchFanField(right.RightField, CoonsSplineTangent(bottom.Curve, 1), CoonsSplineTangent(top.Curve, 1)),
            };
            spokes[previous] = top with
            {
                LeftField = ScalePatchFanField(top.LeftField, CoonsSplineTangent(left.Curve, 1), CoonsSplineTangent(right.Curve, 1)),
            };
        }
    }

    private static BSplineCurve ScalePatchFanField(BSplineCurve field, Vector3d start, Vector3d end)
    {
        var first = ScaledVector3d.From(field.ControlPoints[0].OffsetFrom(default)).Length;
        var last = ScaledVector3d.From(field.ControlPoints[^1].OffsetFrom(default)).Length;
        if (first.IsZero || last.IsZero)
            throw new ArithmeticException("A transverse field has no direction at a patch corner.");
        var a = ScaledVector3d.From(start).Length.Divide(first);
        var b = ScaledVector3d.From(end).Length.Divide(last);
        var domain = new ParameterInterval(field.DomainStart, field.DomainEnd);
        var degree = field.Degree;
        var targetDegree = checked(degree + 1);
        var (knots, sections) = SplineDegreeElevation.Prepare(field.Knots, degree, targetDegree);
        var source = new SurfaceTaylorControl[field.ControlPoints.Length];
        for (var i = 0; i < source.Length; i++)
            source[i] = CreateWeightedTaylorControl(field.ControlPoints[i], ScaledNumber.From(1));
        var scaled = new SurfaceTaylorControl[knots.Length - targetDegree - 1];
        var bezier = new SurfaceTaylorControl[degree + 1];
        var carry = new SurfaceTaylorControl[degree + 1];
        var product = new SurfaceTaylorControl[targetDegree + 1];
        foreach (var section in sections)
            SplineDegreeElevation.TransformSection<SurfaceTaylorControl, SurfaceTaylorControl>(
                field.Knots.Slice(section.SourceStart, section.SourceLength),
                source.AsSpan(section.SourceStart, section.SourceLength - degree - 1),
                knots.AsSpan(section.TargetStart, section.TargetLength),
                scaled.AsSpan(section.TargetStart, section.TargetLength - targetDegree - 1),
                bezier, carry, product, Multiply);
        return BSplineCurve.FromControlNet(targetDegree, Array.ConvertAll(scaled, static c => c.ToVector().AsPoint()), knots);

        SurfaceTaylorControl Multiply(ReadOnlySpan<SurfaceTaylorControl> controls, int target, int row, double low, double high)
        {
            if (row == 0)
                return controls[0].Scale(ScaleAt(low));
            if (row == target)
                return controls[^1].Scale(ScaleAt(high));
            var fraction = (double)row / target;
            return controls[row].Scale(ScaleAt(low).Multiply(ScaledNumber.From(1 - fraction)))
                .Add(controls[row - 1].Scale(ScaleAt(high).Multiply(ScaledNumber.From(fraction))));
        }

        ScaledNumber ScaleAt(double site)
        {
            var fraction = (site - domain.Min) / domain.Length;
            return a.Multiply(ScaledNumber.From(1 - fraction)).Add(b.Multiply(ScaledNumber.From(fraction)));
        }
    }

    private static void FitPatchFanTwists(CoonsBoundary[] forward, CoonsBoundary[] backward, PatchFanSpoke[] spokes,
        double angle)
    {
        var edits = SurfaceBoundarySides.None;
        for (var i = 0; i < spokes.Length; i++)
        {
            var previous = PreviousPatchFanSide(i, spokes.Length);
            var left = backward[previous];
            var bottom = forward[i];
            var right = spokes[i];
            var top = spokes[previous];
            var start = MatchPatchFanTwist(left.CrossDerivative, 0, bottom.CrossDerivative, 0,
                SurfaceBoundarySides.MinimumU | SurfaceBoundarySides.MinimumV, ref edits);
            var bottomRight = MatchPatchFanTwist(bottom.CrossDerivative, 1, right.RightField, 0,
                SurfaceBoundarySides.MinimumV | SurfaceBoundarySides.MaximumU, ref edits);
            var end = MatchPatchFanTwist(right.RightField, 1, top.LeftField, 1,
                SurfaceBoundarySides.MaximumU | SurfaceBoundarySides.MaximumV, ref edits);
            var topLeft = MatchPatchFanTwist(top.LeftField, 0, left.CrossDerivative, 1,
                SurfaceBoundarySides.MaximumV | SurfaceBoundarySides.MinimumU, ref edits);
            if ((edits & SurfaceBoundarySides.MinimumV) != 0)
                forward[i] = bottom with { CrossDerivative = bottom.CrossDerivative.FitCrossBoundaryDerivativeField(start, bottomRight, angle) };
            if ((edits & SurfaceBoundarySides.MaximumU) != 0)
                spokes[i] = right with { RightField = right.RightField.FitCrossBoundaryDerivativeField(bottomRight, end, .5 * angle) };
            if ((edits & SurfaceBoundarySides.MaximumV) != 0)
                spokes[previous] = top with { LeftField = top.LeftField.FitCrossBoundaryDerivativeField(topLeft, end, .5 * angle) };
            if ((edits & SurfaceBoundarySides.MinimumU) != 0)
                backward[previous] = left with { CrossDerivative = left.CrossDerivative.FitCrossBoundaryDerivativeField(start, topLeft, angle) };
        }
    }

    private static Vector3d MatchPatchFanTwist(BSplineCurve first, int firstEnd, BSplineCurve second, int secondEnd,
        SurfaceBoundarySides sides, ref SurfaceBoundarySides edits)
    {
        var a = CoonsSplineTangent(first, firstEnd);
        var b = CoonsSplineTangent(second, secondEnd);
        if (a.Subtract(b).Length > LoftModelTolerance)
            edits |= sides;
        return a.AsPoint().Midpoint(b.AsPoint()).OffsetFrom(default);
    }

    private static void AlignPatchFanSeams(BSplineSurface[] patches)
    {
        for (var i = 0; i < patches.Length; i++)
        {
            var next = (i + 1) % patches.Length;
            var first = patches[i];
            var second = patches[next];
            // V on the first right edge corresponds to U on the next top edge.
            if (first.DegreeV != second.DegreeU)
                throw new ArithmeticException("The radial edges have different degrees after basis alignment.");
            if (first.KnotsV.SequenceEqual(second.KnotsU))
                continue;
            BSplineCurve[] edges = [first.CreateIsoCurveAtU(first.DomainU.End), second.CreateIsoCurveAtV(second.DomainV.End)];
            var (knots, edits) = BSplineCurve.PlanKnotAlignment(edges, first.DegreeV, 1e-8);
            patches[i] = first.ApplySurfaceKnotAlignment(alongU: false, edits[0], knots);
            patches[next] = second.ApplySurfaceKnotAlignment(alongU: true, edits[1], knots);
        }
    }

    private static int PreviousPatchFanSide(int index, int count) => index == 0 ? count - 1 : index - 1;

    private readonly record struct PatchFanSpoke(BSplineCurve Curve, BSplineCurve LeftField, BSplineCurve RightField);
}
