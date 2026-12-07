// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
// Adapts SmSurface::LiftCurve on SmSTEPSurface, USD BRep v1.0.2.

namespace TedToolkit.Geometry;

public sealed partial class SurfaceOfRevolution3d
{
    /// <summary>Lifts a spline in STEP parameter space to a spatial B-spline.</summary>
    /// <param name="parameterCurve">The spline whose X coordinate is the sweep angle in degrees and whose Y coordinate is STEP V.</param>
    /// <param name="tolerance">The finite positive model-space tolerance for the approximation samples.</param>
    /// <param name="interval">The source parameter interval to lift, or null for the whole curve.</param>
    /// <param name="surfaceDomain">A positive-area rectangle inside <see cref="StepDomain"/>, or null to use <see cref="StepDomain"/>.</param>
    /// <param name="skipContinuityChecks">Whether to omit fit cuts at UV and generator knots. Clamping boundaries are still resolved.</param>
    /// <returns>The spatial curve and the maximum sampled model-space deviation during fitting.</returns>
    /// <remarks>UV coordinates are clamped to the selected rectangle. A two-control spline following an isocurve
    /// uses the exact spatial section. The fit measures geometric distance and can use a different parameterization.</remarks>
    /// <exception cref="ArgumentNullException">The parameter curve is null.</exception>
    /// <exception cref="ArgumentOutOfRangeException">The tolerance, interval, or rectangle is invalid.</exception>
    /// <exception cref="ArithmeticException">A general lift has no nondegenerate piece, or the fit cannot be evaluated or joined.</exception>
    public (BSplineCurve Curve, double MaximumSampledDeviation) LiftStepCurve(BSplineCurve parameterCurve,
        double tolerance, ParameterInterval? interval = null, Bounds2d? surfaceDomain = null, bool skipContinuityChecks = false)
    {
        var range = SurfaceLiftTrace.ValidateInterval(parameterCurve, tolerance, interval);
        var bounds = surfaceDomain ?? StepDomain;
        if (!(bounds.Width > 0 && bounds.Height > 0 && StepDomain.U.Contains(bounds.Min.X) &&
            StepDomain.U.Contains(bounds.Max.X) && StepDomain.V.Contains(bounds.Min.Y) && StepDomain.V.Contains(bounds.Max.Y)))
            throw new ArgumentOutOfRangeException(nameof(surfaceDomain));
        parameterCurve = BSplineSurface.ProjectToUvPlane(parameterCurve);
        if (TryLiftStepIsocurve(parameterCurve, range, bounds) is { } section)
            return (section, 0);

        var breaks = skipContinuityChecks ? [] : BSplineSurface.FindLiftCurveKnots(parameterCurve, range);
        var crossings = FindStepLiftCrossings(parameterCurve, range, bounds, skipContinuityChecks);
        var trace = new StepLiftTrace(this, parameterCurve, bounds, crossings);
        return trace.Fit(range, tolerance, breaks, crossings.Keys.Where(parameter => range.Min < parameter && parameter < range.Max));
    }

    private BSplineCurve? TryLiftStepIsocurve(BSplineCurve curve, ParameterInterval range, Bounds2d bounds)
    {
        if (curve.Degree != 1 || curve.ControlPoints.Length != 2)
            return null;
        var first = curve.Evaluate(range.Min);
        var last = curve.Evaluate(range.Max, SplineKnotSide.Left);
        var (start, end) = (bounds.Clamp(new Point2d(first.X, first.Y)), bounds.Clamp(new Point2d(last.X, last.Y)));
        if (curve.ControlPoints[0].X == curve.ControlPoints[1].X && start.Y != end.Y)
            return OrientSection(CreateStepMeridian(start.X, new(start.Y, end.Y)), start.Y > end.Y, range);
        if (curve.ControlPoints[0].Y == curve.ControlPoints[1].Y && start.X != end.X)
        {
            var side = start.Y == bounds.Max.Y ? SplineKnotSide.Left : SplineKnotSide.Right;
            return OrientSection(CreateStepParallel(start.Y, new(start.X, end.X), side), start.X > end.X, range);
        }
        return null;

        static BSplineCurve OrientSection(BSplineCurve section, bool reverse, ParameterInterval target) =>
            (reverse ? section.Reverse() : section).Reparameterize(target);
    }

    private BSplineCurve CreateStepMeridian(double angle, ParameterInterval span)
    {
        var local = _profile is null;
        var profile = local ? CreateLocalSplineProfile(span) : _profile!.Extract(span);
        var placement = local ? Transform3d.FromFrame(Frame) : Transform3d.Identity;
        var rotation = placement.Rotate(Frame.Origin, Frame.ZAxis, (angle % 360) * RadiansPerDegree);
        var controls = profile.ControlPoints.ToArray();
        for (var i = 0; i < controls.Length; i++)
        {
            controls[i] = rotation.Transform(controls[i]);
            if (!controls[i].IsFinite)
                throw new ArithmeticException("The lifted meridian exceeds the finite coordinate range.");
        }
        return BSplineCurve.FromControlNet(profile.Degree, controls, profile.Knots, profile.Weights);
    }

    private BSplineCurve CreateStepParallel(double station, ParameterInterval span, SplineKnotSide side)
    {
        Span<Vector3d> section = stackalloc Vector3d[1];
        ReadSection(station, section, side);
        var point = section[0];
        var center = Frame.ToWorld(new Point3d(0, 0, point.Z));
        var radial = new Vector3d(point.X, point.Y, 0);
        var radius = radial.Length;
        if (!double.IsFinite(radius) || !center.IsFinite)
            throw new ArithmeticException("The lifted parallel exceeds the finite coordinate range.");
        if (radius == 0)
            return new(1, [center, center], [0, 0, 1, 1]);

        var (sin, cos) = SinCosDegrees(span.Min);
        var direction = Rotate(radial.Divide(radius), sin, cos);
        if (!Frame3d.TryCreate(center, Frame.ToWorld(direction), Frame.ToWorld(new Vector3d(-direction.Y, direction.X, 0)), out var frame))
            throw new ArithmeticException("The lifted parallel has no representable frame.");
        return new CircularArc3d(new(frame, radius), 0, span.Length * RadiansPerDegree).ToBSplineCurve();
    }

    private SortedDictionary<double, (double? U, double? V)> FindStepLiftCrossings(BSplineCurve curve,
        ParameterInterval range, Bounds2d bounds, bool skipContinuityChecks)
    {
        var crossings = new SortedDictionary<double, (double? U, double? V)>();
        AddCrossings(bounds.Min.X, alongU: true);
        AddCrossings(bounds.Max.X, alongU: true);
        AddCrossings(bounds.Min.Y, alongU: false);
        AddCrossings(bounds.Max.Y, alongU: false);
        if (!skipContinuityChecks && _profile is { } generator)
            foreach (var knot in BSplineSurface.FindLiftCurveKnots(generator, bounds.V))
                AddCrossings(knot, alongU: false);
        return crossings;

        void AddCrossings(double coordinate, bool alongU)
        {
            var plane = alongU ? new Plane3d(new(coordinate, 0, 0), new(1, 0, 0)) :
                new Plane3d(new(0, coordinate, 0), new(0, 1, 0));
            foreach (var contact in curve.IntersectPlane(plane, range))
            {
                Add(contact.Parameters.Min);
                Add(contact.Parameters.Max);
            }

            void Add(double parameter)
            {
                crossings.TryGetValue(parameter, out var value);
                crossings[parameter] = alongU ? (coordinate, value.V) : (value.U, coordinate);
            }
        }
    }

    private sealed class StepLiftTrace(SurfaceOfRevolution3d surface, BSplineCurve uvCurve, Bounds2d bounds,
        IReadOnlyDictionary<double, (double? U, double? V)> crossings) : SurfaceLiftTrace
    {
        public override double DomainStart => uvCurve.DomainStart;
        public override double DomainEnd => uvCurve.DomainEnd;

        public override Point3d Evaluate(double parameter, SplineKnotSide side = SplineKnotSide.Right)
        {
            var uv = ReadUv(parameter, side, []);
            var point = bounds.Clamp(uv);
            return surface.EvaluateStepDerivatives(point.X, point.Y, 0, [], VSide(point.Y, SplineKnotSide.Right));
        }

        internal override (Point3d Point, Vector3d Derivative) EvaluateWithDerivative(double parameter, SplineKnotSide side)
        {
            var jet = ReadJet(parameter, side, 1);
            return (jet.Position, jet.FirstDerivative);
        }

        public override CurveDerivatives3d EvaluateJet(double parameter, SplineKnotSide side) => ReadJet(parameter, side, 3);

        private CurveDerivatives3d ReadJet(double parameter, SplineKnotSide side, int order)
        {
            side = parameter == DomainStart ? SplineKnotSide.Right : parameter == DomainEnd ? SplineKnotSide.Left : side;
            Span<Vector3d> derivatives = stackalloc Vector3d[3];
            derivatives.Clear();
            var uv = ReadUv(parameter, side, derivatives[..order]);
            var u = CurveOnSurface.MapAxis(uv.X, derivatives[0].X, derivatives[1].X, derivatives[2].X, bounds.Min.X, bounds.Max.X, side);
            var v = CurveOnSurface.MapAxis(uv.Y, derivatives[0].Y, derivatives[1].Y, derivatives[2].Y, bounds.Min.Y, bounds.Max.Y, side);
            Span<Vector3d> partials = stackalloc Vector3d[9];
            var result = surface.EvaluateStepDerivatives(u.Parameter, v.Parameter, order, partials, VSide(v.Parameter, v.Side));
            return CurveOnSurface.ComposeSurfaceJet(result, order, partials, u, v);
        }

        private SplineKnotSide VSide(double v, SplineKnotSide approach) =>
            v == bounds.Min.Y ? SplineKnotSide.Right : v == bounds.Max.Y ? SplineKnotSide.Left : approach;

        private Point2d ReadUv(double parameter, SplineKnotSide side, Span<Vector3d> derivatives)
        {
            var point = uvCurve.EvaluateDerivatives(parameter, derivatives, side);
            crossings.TryGetValue(parameter, out var crossing);
            return new(crossing.U ?? point.X, crossing.V ?? point.Y);
        }
    }
}
