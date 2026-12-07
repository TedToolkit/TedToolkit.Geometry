// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
// Adapts the full-turn SmPrimitiveCreation::CreateSphere and CreateSphereNoPole in USD BRep v1.0.2.

namespace TedToolkit.Geometry;

public static partial class BrepPrimitives
{
    /// <summary>Creates a spherical solid with one face, one meridian seam, and two pole vertices.</summary>
    /// <param name="frame">The center, polar axis, and zero-longitude direction.</param>
    /// <param name="radius">The finite signed radius in model units. Its magnitude must exceed 1e-12.</param>
    /// <returns>The spherical B-rep. A negative radius reverses the support orientation.</returns>
    /// <exception cref="ArgumentException">The frame is invalid.</exception>
    /// <exception cref="ArgumentOutOfRangeException">The radius is nonfinite or its magnitude is at most 1e-12.</exception>
    /// <exception cref="ArithmeticException">The support or meridian is unrepresentable in double precision.</exception>
    public static Brep CreateSphere(Frame3d frame, double radius)
    {
        ValidateFrame(frame);
        RequireSolidDimension(Math.Abs(radius), nameof(radius));
        var surface = SurfaceOfRevolution3d.CreateSphere(frame, Math.Abs(radius)).ToBSplineSurface();
        if (radius < 0)
            surface = surface.ReverseV();
        var (u0, u1) = surface.DomainU;
        var (v0, v1) = surface.DomainV;
        var meridian = surface.CreateIsoCurveAtU(u0);
        ValidateCircularEdge(meridian);
        var boundary = new SolidBoundary();
        var seam = boundary.AddRim(meridian, closed: false);
        Point3d lowerLeft = new(u0, v0, 0), lowerRight = new(u1, v0, 0);
        Point3d upperLeft = new(u0, v1, 0), upperRight = new(u1, v1, 0);
        boundary.AddTrimmedFace(surface,
        [
            new(null, boundary.Start(seam), false, new LineSegment3d(lowerLeft, lowerRight)),
            new(seam, null, false, new LineSegment3d(lowerRight, upperRight)),
            new(null, boundary.End(seam), false, new LineSegment3d(upperRight, upperLeft)),
            new(seam, null, true, new LineSegment3d(lowerLeft, upperLeft))
        ], new SphereFaceLabel(frame, Math.Abs(radius)));
        return boundary.Build(reverseExterior: radius < 0);
    }

    /// <summary>Creates a spherical solid from four patches with nonsingular support surfaces.</summary>
    /// <param name="frame">The center and the directions of the patch layout. The two cap centers lie on the local Y axis.</param>
    /// <param name="radius">The finite signed radius in model units. Its magnitude must exceed 1e-12.</param>
    /// <returns>The four-face sphere with shared circular edges. A negative radius reverses the support orientations.</returns>
    /// <exception cref="ArgumentException">The frame is invalid.</exception>
    /// <exception cref="ArgumentOutOfRangeException">The radius is nonfinite or its magnitude is at most 1e-12.</exception>
    /// <exception cref="ArithmeticException">A patch or its boundary is unrepresentable in double precision.</exception>
    public static Brep CreateSphereWithoutPoles(Frame3d frame, double radius) =>
        CreateSphereWithoutPolesCore(frame, radius, Brep.DefaultTolerance, fitCaps: false);

    /// <summary>Creates a four-patch sphere with spline trims fitted for portable storage.</summary>
    /// <param name="frame">The center and directions of the patch layout. The cap centers lie on the local Y axis.</param>
    /// <param name="radius">The finite signed radius, with magnitude greater than 1e-12.</param>
    /// <param name="tolerance">The finite construction tolerance in model units, greater than 1e-12.</param>
    /// <returns>The four-face sphere with shared circular edges and bounded UV splines.</returns>
    /// <remarks>The cap splines retain the edge parameters. Their lifts are checked at samples on the fitted spans.</remarks>
    /// <exception cref="ArgumentException">The frame is invalid.</exception>
    /// <exception cref="ArgumentOutOfRangeException">The radius or tolerance is invalid.</exception>
    /// <exception cref="ArithmeticException">A support, boundary, or trim fit cannot be represented within tolerance.</exception>
    public static Brep CreateSphereWithoutPoles(Frame3d frame, double radius, double tolerance)
    {
        RequireSolidDimension(tolerance, nameof(tolerance));
        return CreateSphereWithoutPolesCore(frame, radius, tolerance, fitCaps: true);
    }

    private static Brep CreateSphereWithoutPolesCore(Frame3d frame, double radius, double tolerance, bool fitCaps)
    {
        ValidateFrame(frame);
        RequireSolidDimension(Math.Abs(radius), nameof(radius));
        var latitude = Math.Atan2(.8, .6) * (180 / Math.PI);
        var angularDomain = new Bounds2d(0, -latitude, 180, latitude);
        // Work at unit radius so cap projection and derivatives do not depend on placement or scale.
        var firstBand = CreateUnitSpherePatch(new(1, 0, 0), new(0, 0, -1), angularDomain).Spline;
        var secondBand = CreateUnitSpherePatch(new(-1, 0, 0), new(0, 0, 1), angularDomain).Spline;
        var north = CreateUnitSpherePatch(new(-1, 0, 0), new(0, 1, 0), angularDomain);
        var south = CreateUnitSpherePatch(new(-1, 0, 0), new(0, -1, 0), angularDomain);
        var placement = new Transform3d(frame.Origin, frame.XAxis.Scale(radius), frame.YAxis.Scale(radius), frame.ZAxis.Scale(radius));

        var boundary = new SolidBoundary(tolerance);
        var lowerLeft = boundary.AddVertex(placement.Transform(firstBand.Evaluate(0, 0)));
        var lowerRight = boundary.AddVertex(placement.Transform(firstBand.Evaluate(1, 0)));
        var upperLeft = boundary.AddVertex(placement.Transform(firstBand.Evaluate(0, 1)));
        var upperRight = boundary.AddVertex(placement.Transform(firstBand.Evaluate(1, 1)));
        var lowerFirst = firstBand.CreateIsoCurveAtV(0);
        var upperFirst = firstBand.CreateIsoCurveAtV(1);
        var lowerSecond = secondBand.CreateIsoCurveAtV(0);
        var upperSecond = secondBand.CreateIsoCurveAtV(1);
        var lowerFirstEdge = AddEdge(lowerFirst, lowerLeft, lowerRight);
        var upperFirstEdge = AddEdge(upperFirst, upperLeft, upperRight);
        var lowerSecondEdge = AddEdge(lowerSecond, lowerRight, lowerLeft);
        var upperSecondEdge = AddEdge(upperSecond, upperRight, upperLeft);
        var left = AddEdge(firstBand.CreateIsoCurveAtU(0), lowerLeft, upperLeft);
        var right = AddEdge(firstBand.CreateIsoCurveAtU(1), lowerRight, upperRight);

        AddBand(firstBand, lowerFirstEdge, upperFirstEdge, left, right);
        AddBand(secondBand, lowerSecondEdge, upperSecondEdge, right, left);
        BrepEdgeUse[] northTrims =
        [
            new(upperFirstEdge, false, CapTrim(upperFirst, north)),
            new(upperSecondEdge, false, CapTrim(upperSecond, north))
        ];
        BrepEdgeUse[] southTrims =
        [
            new(lowerSecondEdge, true, CapTrim(lowerSecond, south)),
            new(lowerFirstEdge, true, CapTrim(lowerFirst, south))
        ];
        boundary.AddFace(north.Spline.Transform(placement), northTrims);
        boundary.AddFace(south.Spline.Transform(placement), southTrims);
        return boundary.Build(reverseExterior: radius < 0);

        ICurve3d CapTrim(BSplineCurve arc, (SurfaceOfRevolution3d Chart, BSplineSurface Spline) cap)
        {
            var trim = new SphereCapTrim(arc, cap.Chart, cap.Spline);
            return fitCaps ? FitSphereCapTrim(trim, arc, cap.Spline, tolerance / Math.Abs(radius)) : trim;
        }

        BrepEdgeId AddEdge(BSplineCurve curve, BrepVertexId start, BrepVertexId end)
        {
            var world = MapProfile(curve, placement.Transform);
            ValidateCircularEdge(world);
            return boundary.AddSplineEdge(world, start, end);
        }

        void AddBand(BSplineSurface surface, BrepEdgeId bottom, BrepEdgeId top, BrepEdgeId left, BrepEdgeId right)
        {
            Point3d a = new(0, 0, 0), b = new(1, 0, 0), c = new(1, 1, 0), d = new(0, 1, 0);
            BrepEdgeUse[] loop =
            [
                new(bottom, false, new LineSegment3d(a, b)),
                new(right, false, new LineSegment3d(b, c)),
                new(top, true, new LineSegment3d(d, c)),
                new(left, true, new LineSegment3d(a, d))
            ];
            boundary.AddFace(surface.Transform(placement), loop);
        }
    }

    private static BSplineCurve FitSphereCapTrim(ICurve3d trim, BSplineCurve arc, BSplineSurface support, double unitTolerance)
    {
        var uvTolerance = Math.Min(unitTolerance / 32, .001);
        if (!(uvTolerance > 0))
            throw new ArithmeticException("The cap fitting tolerance is below the available precision.");
        var domain = new ParameterInterval(arc.DomainStart, arc.DomainEnd);
        var cuts = new SortedSet<double> { domain.Min, domain.Evaluate(.5), domain.Max };
        foreach (var knot in arc.Knots)
            cuts.Add(knot);
        var options = new CurveApproximationOptions(MatchParameterization: true, RecognizeCircularArcs: false);
        var fit = trim.ApproximateAsSpline(uvTolerance, [.. cuts], options);
        if (fit.Curve is not BSplineCurve spline || fit.MaximumSampledDeviation > uvTolerance)
            throw new ArithmeticException("The cap trim could not be represented within the requested tolerance.");
        var knots = spline.Knots;
        for (var i = spline.Degree; i < spline.ControlPoints.Length; i++)
        {
            var interval = new ParameterInterval(knots[i], knots[i + 1]);
            if (!(interval.Length > 0))
                continue;
            for (var sample = 0; sample <= 8; sample++)
            {
                var parameter = interval.Evaluate(sample / 8d);
                var uv = spline.Evaluate(parameter, sample == 8 ? SplineKnotSide.Left : SplineKnotSide.Right);
                if (!support.ActiveSurfaceBounds.Contains(new(uv.X, uv.Y)) ||
                    support.Evaluate(uv.X, uv.Y).OffsetFrom(arc.Evaluate(parameter)).Length > unitTolerance)
                    throw new ArithmeticException("The cap trim lift exceeds the construction tolerance.");
            }
        }
        return spline;
    }

    private static (SurfaceOfRevolution3d Chart, BSplineSurface Spline) CreateUnitSpherePatch(
        Vector3d x, Vector3d y, Bounds2d angularDomain)
    {
        var chart = SurfaceOfRevolution3d.CreateSphere(MakeFrame(default, x, y), 1).WithStepDomain(angularDomain);
        return (chart, chart.ToBSplineSurface().Reparameterize(UnitParameters));
    }

    // The cap trims are inverse images of exact circular arcs in a nonsingular sphere chart.
    private sealed class SphereCapTrim(BSplineCurve arc, SurfaceOfRevolution3d chart, BSplineSurface support) : ICurve3d
    {
        public double DomainStart => arc.DomainStart;

        public double DomainEnd => arc.DomainEnd;

        public Point3d Evaluate(double parameter, SplineKnotSide side = SplineKnotSide.Right) =>
            ToUv(arc.Evaluate(parameter, side));

        public CurveDerivatives3d EvaluateJet(double parameter, SplineKnotSide side)
        {
            var spatial = arc.EvaluateJet(parameter, side);
            var uv = ToUv(spatial.Position);
            var (_, tangentU, tangentV) = support.EvaluateWithDerivatives(uv.X, uv.Y);
            var first = Coordinates(spatial.FirstDerivative, tangentU, tangentV);
            var jet = support.EvaluateJet(uv.X, uv.Y, Limit(first.X, side), Limit(first.Y, side));
            var curvature = jet.DerivativeUU.Scale(first.X * first.X)
                .Add(jet.DerivativeUV.Scale(2 * first.X * first.Y)).Add(jet.DerivativeVV.Scale(first.Y * first.Y));
            var second = Coordinates(spatial.SecondDerivative.Subtract(curvature), tangentU, tangentV);
            return new(uv, first, second);
        }

        private Point3d ToUv(Point3d point)
        {
            var (x, y, z) = chart.Frame.ToLocal(point);
            const double toDegrees = 180 / Math.PI;
            var step = chart.ConvertStepToSpline(Math.Atan2(y, x) * toDegrees,
                Math.Atan2(z, double.Hypot(x, y)) * toDegrees);
            var range = chart.SplineDomain.V;
            return new(step.X, (step.Y - range.Min) / range.Length, 0);
        }

        private static Vector3d Coordinates(Vector3d vector, Vector3d u, Vector3d v)
        {
            var normal = u.Cross(v);
            var squaredLength = normal.LengthSquared;
            return new(vector.Cross(v).Dot(normal) / squaredLength, u.Cross(vector).Dot(normal) / squaredLength, 0);
        }

        private static SplineKnotSide Limit(double velocity, SplineKnotSide side) => velocity >= 0 ? side :
            side == SplineKnotSide.Left ? SplineKnotSide.Right : SplineKnotSide.Left;
    }
}
