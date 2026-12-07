namespace TedToolkit.Geometry;

public static partial class SurfaceIntersections
{
    private static RadialSurfaceIntersectionCurve CreateMappedTorusIso(TorusSectionChart first, TorusSectionChart second,
        ParameterInterval angles, double fixedAngle, double secondFixedAngle, AngularMap mapping, bool variesU, bool tangent,
        double tolerance)
    {
        var offset = mapping.UnwrapOffset(angles);
        var fixedParameter = first.Parameter(fixedAngle, !variesU);
        var secondFixed = second.Parameter(secondFixedAngle, !variesU);
        var min = first.Parameter(angles.Min, variesU);
        var max = first.Parameter(angles.Max, variesU);
        if (!(max > min))
            throw new ArithmeticException("A torus section collapses in the rational chart.");

        var curve = first.IsoCurve(variesU, fixedParameter, new(min, max));
        var a = Coordinates(min, fixedParameter);
        var b = Coordinates(max, fixedParameter);
        var knots = new List<double> { min };
        var secondTrim = new List<Point3d> { Control(second.Parameter(mapping.Map(angles.Min, offset), variesU), secondFixed) };
        var weights = new List<double> { 1 };
        var bound = 0d;
        foreach (var end in RadialChartSpanEnds(angles, mapping.Sign, offset))
        {
            var start = knots[^1];
            var stop = first.Parameter(end, variesU);
            if (!(stop > start))
                continue;
            var c = variesU ? secondTrim[^1].X : secondTrim[^1].Y;
            var d = second.Parameter(mapping.Map(end, offset), variesU);
            var w = weights[^1] * AngularWeightRatio(start, stop, c, d, mapping.Sign, offset);
            var span = curve.Extract(new(start, stop));
            var origin = span.ControlPoints[0];
            var spatial = span.ControlPoints.ToArray();
            var spatialWeights = span.Weights.ToArray();
            var firstLift = Lift(first, Coordinates(start, fixedParameter), Coordinates(stop, fixedParameter), null, origin);
            var secondLift = Lift(second, Coordinates(c, secondFixed), Coordinates(d, secondFixed), [weights[^1], w], origin);
            bound = Math.Max(bound, Math.Max(BoundRadialResidual(firstLift, spatial, spatialWeights, origin),
                BoundRadialResidual(secondLift, spatial, spatialWeights, origin)));
            knots.Add(stop);
            secondTrim.Add(Control(d, secondFixed));
            weights.Add(w);
        }
        if (!(bound <= tolerance) || knots[^1] != max)
            throw new ArithmeticException("A torus section cannot be lifted within tolerance.");
        var firstUv = new BSplineCurve(1, [new(a.X, a.Y, 0), new(b.X, b.Y, 0)], [min, min, max, max]);
        var secondUv = new BSplineCurve(1, secondTrim.ToArray(), ClampedKnots(knots, 1), weights.ToArray());
        return new(curve, firstUv, secondUv, bound, tangent);

        Point2d Coordinates(double variable, double fixedValue) => variesU ? new(variable, fixedValue) : new(fixedValue, variable);
        Point3d Control(double variable, double fixedValue) => variesU ? new(variable, fixedValue, 0) : new(fixedValue, variable, 0);

        static RadialLift Lift(TorusSectionChart chart, Point2d from, Point2d to, double[]? weights, Point3d origin)
        {
            var patch = SectionPatch.At(chart.Form, new(from.X + (to.X - from.X) / 2, from.Y + (to.Y - from.Y) / 2));
            return ComposeQuadraticPatchLift(patch.Surface, patch.SpanU - 2, patch.SpanV - 2, patch.Knots, [from, to], origin, weights);
        }
    }

    private sealed partial class CoaxialTorusSection
    {
        private void AddIso(ParameterInterval angles, double fixedAngle, double secondFixedAngle,
            AngularMap mapping, bool variesU, bool tangent)
        {
            var offset = mapping.UnwrapOffset(angles);
            if (variesU && Math.Abs(Math.FusedMultiplyAdd(first.Minor, Math.Cos(first.Phase + fixedAngle), first.Major)) <= _roundoff)
            {
                AddPoint(angles.Min, fixedAngle, mapping.Map(angles.Min, offset), secondFixedAngle);
                return;
            }

            _curves.Add(CreateMappedTorusIso(first, second, angles, fixedAngle, secondFixedAngle,
                mapping, variesU, tangent, tolerance));
        }

        private void IntersectCommonSupport()
        {
            var tube = new AngularMap(first.Tube, second.Tube, _axisSign, _axisSign * first.Phase - second.Phase);
            var u = _sweep.Clip();
            var v = tube.Clip();
            foreach (var uPart in u.Arcs)
            foreach (var vPart in v.Arcs)
            {
                var uOffset = _sweep.UnwrapOffset(uPart);
                var vOffset = tube.UnwrapOffset(vPart);
                var u0 = _sweep.Map(uPart.Min, uOffset);
                var u1 = _sweep.Map(uPart.Max, uOffset);
                var v0 = tube.Map(vPart.Min, vOffset);
                var v1 = tube.Map(vPart.Max, vOffset);
                _overlaps.Add(new(new(first.Coordinates(uPart.Min, vPart.Min), first.Coordinates(uPart.Max, vPart.Max)),
                    new(second.Coordinates(u0, v0), second.Coordinates(u1, v1)), _axisSign < 0));

                if (_sweep.IsBoundary(uPart.Min, u0))
                    AddIso(vPart, uPart.Min, u0, tube, variesU: false, tangent: false);
                if (_sweep.IsBoundary(uPart.Max, u1))
                    AddIso(vPart, uPart.Max, u1, tube, variesU: false, tangent: false);
                if (tube.IsBoundary(vPart.Min, v0))
                    AddIso(uPart, vPart.Min, v0, _sweep, variesU: true, tangent: false);
                if (tube.IsBoundary(vPart.Max, v1))
                    AddIso(uPart, vPart.Max, v1, _sweep, variesU: true, tangent: false);
            }

            foreach (var corner in u.Points)
            {
                var sweep = CircleAngle(UnitSectionCircle, corner);
                var otherSweep = _sweep.Wrapped(sweep);
                foreach (var range in v.Arcs)
                    AddIso(range, sweep, otherSweep, tube, variesU: false, tangent: false);
                foreach (var point in v.Points)
                {
                    var angle = CircleAngle(UnitSectionCircle, point);
                    AddPoint(sweep, angle, otherSweep, tube.Wrapped(angle));
                }
            }
            foreach (var point in v.Points)
            {
                var angle = CircleAngle(UnitSectionCircle, point);
                foreach (var range in u.Arcs)
                    AddIso(range, angle, tube.Wrapped(angle), _sweep, variesU: true, tangent: false);
            }
            if (u.Arcs.Length == 0 && u.Points.Length == 0 && first.Major <= first.Minor)
            {
                // Every sweep meets at a pole of a horn or spindle, even for disjoint sweep trims.
                var poles = new List<CircleCut>();
                AddCircularRoots(poles, -first.Major, first.Minor, 0);
                foreach (var pole in poles)
                {
                    var a = NormalizeSectionAngle(pole.Angle - first.Phase);
                    var b = tube.Wrapped(a);
                    if (a <= first.Tube + AngularRoundoff && b <= second.Tube + AngularRoundoff)
                        AddPoint(0, a, 0, b);
                }
            }
        }
    }
}
