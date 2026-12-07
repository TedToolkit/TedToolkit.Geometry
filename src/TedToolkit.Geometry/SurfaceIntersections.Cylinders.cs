// Follows the bounded cylinder sections and general intersection contract of
// SolidCore's surface/cone/p3.rs and surface/surface/p2.rs.

namespace TedToolkit.Geometry;

public static partial class SurfaceIntersections
{
    /// <summary>Intersects two bounded circular cylinders.</summary>
    /// <param name="first">The first cylinder.</param>
    /// <param name="firstDomain">Its angular interval of at most one turn, in radians, and finite axial interval.</param>
    /// <param name="second">The second cylinder.</param>
    /// <param name="secondDomain">Its angular interval of at most one turn, in radians, and finite axial interval.</param>
    /// <param name="tolerance">The finite positive model distance for the lift deviation on either cylinder.</param>
    /// <returns>Curves with corresponding UV trims, isolated contacts, and common regions on the rational charts.</returns>
    /// <remarks>Parallel axes and equal-radius crossing axes use analytic lines and ellipses.
    /// General sections use spline traces split at seams and where the first angular parameter turns.
    /// At internal tangency the incident sections retain nonzero one-sided tangents.
    /// The spatial spline and both UV trims of a piece share the same parameter interval.</remarks>
    /// <exception cref="ArgumentNullException">Either cylinder is null.</exception>
    /// <exception cref="ArgumentOutOfRangeException">A domain or the tolerance is invalid.</exception>
    /// <exception cref="ArithmeticException">A section cannot be represented or lifted within tolerance.</exception>
    public static RadialSurfaceIntersection IntersectCylinders(CylinderSurface3d first, Bounds2d firstDomain,
        CylinderSurface3d second, Bounds2d secondDomain, double tolerance = 1e-6)
    {
        ArgumentNullException.ThrowIfNull(first);
        ArgumentNullException.ThrowIfNull(second);
        ValidateSectionTolerance(tolerance);
        var a = new PairChart(first.Frame, first.Radius, 0, firstDomain, nameof(firstDomain));
        var b = new PairChart(second.Frame, second.Radius, 0, secondDomain, nameof(secondDomain));
        var axis = a.Frame.ZAxis;
        var otherAxis = b.Frame.ZAxis;
        var normal = axis.Cross(otherAxis);
        var scale = Math.Max(first.Radius, second.Radius);
        var reach = Math.Max(scale, Math.Max(a.Heights.MaximumMagnitude, b.Heights.MaximumMagnitude));
        if (!normal.TryNormalizeDirection(out var x) ||
            normal.Length <= AngularRoundoff && normal.Length * reach <= tolerance / 8)
            return new RadialPairSection(a, b, tolerance).Intersect(false);
        var offset = b.Frame.Origin.OffsetFrom(a.Frame.Origin);
        var distance = offset.Dot(x);
        if (!double.IsFinite(distance))
            throw new ArithmeticException("The separation of the cylinder axes cannot be represented.");
        if (first.Radius == second.Radius && Math.Abs(distance) <= Math.Min(tolerance / 4, AngularRoundoff * scale))
            return BuildCrossingCylinderSections(a, b, tolerance);
        var sine = normal.Dot(x);
        var cosine = Math.Clamp(axis.Dot(otherAxis), -1, 1);
        var firstCenter = offset.Cross(otherAxis).Dot(x) / sine;
        var secondCenter = offset.Cross(axis).Dot(x) / sine;
        if (!double.IsFinite(firstCenter) || !double.IsFinite(secondCenter))
            throw new ArithmeticException("The closest stations of the cylinder axes cannot be represented.");
        var firstPhase = Math.Atan2(axis.Cross(x).Dot(a.Frame.XAxis), x.Dot(a.Frame.XAxis));
        var secondPhase = Math.Atan2(otherAxis.Cross(x).Dot(b.Frame.XAxis), x.Dot(b.Frame.XAxis));
        return new CylinderPairTrace(a, b, first.Radius, second.Radius, distance, sine, cosine,
            firstCenter, secondCenter, firstPhase, secondPhase, tolerance).Intersect();
    }

    private sealed partial class CylinderPairTrace(PairChart a, PairChart b, double firstRadius, double secondRadius,
        double distance, double sine, double cosine, double firstCenter, double secondCenter,
        double firstPhase, double secondPhase, double tolerance)
    {
        private readonly List<RadialSurfaceIntersectionCurve> _curves = [];
        private readonly List<SurfaceIntersectionSample> _points = [];
        private readonly List<CircleCut> _turns = [];
        private readonly List<CircleCut> _heights = [];
        private readonly (double Angle, int Sign)? _tangentTurn = distance == firstRadius - secondRadius ? (-firstPhase, 1) :
            distance == secondRadius - firstRadius ? (Math.PI - firstPhase, -1) : null;
        private readonly record struct CylinderTraceSample(Point2d First, Point2d Second);

        public RadialSurfaceIntersection Intersect()
        {
            var separation = Math.Abs(distance);
            if (separation - firstRadius - secondRadius > AngularRoundoff * Math.Max(firstRadius, secondRadius))
                return new(a.Form, b.Form, false, [], [], []);
            var (sinPhase, cosPhase) = Math.SinCos(firstPhase);
            var turnX = firstRadius * cosPhase;
            var turnY = -firstRadius * sinPhase;
            if (_tangentTurn is { } contact)
                _turns.Add(new(NormalizeSectionAngle(contact.Angle), true));
            if (_tangentTurn is not { Sign: 1 })
                AddCircularRoots(_turns, distance + secondRadius, turnX, turnY, true);
            if (_tangentTurn is not { Sign: -1 })
                AddCircularRoots(_turns, distance - secondRadius, turnX, turnY, true);
            AddHeightCuts(a.Heights, firstCenter, firstRadius, secondRadius, -distance, sine, true);
            AddHeightCuts(b.Heights, secondCenter, secondRadius, firstRadius, distance, -sine, false);
            TraceBranch(1);
            TraceBranch(-1);
            var contacts = _points.Where(point => !_curves.Any(curve =>
                curve.Curve.ControlPoints[0].OffsetFrom(point.Point).Length <= tolerance ||
                curve.Curve.ControlPoints[^1].OffsetFrom(point.Point).Length <= tolerance)).ToArray();
            return new(a.Form, b.Form, false, _curves.ToArray(), contacts, []);
        }

        private void TraceBranch(int sign)
        {
            var boundaries = new List<CircleCut> { new(0, true) };
            boundaries.AddRange(_turns);
            boundaries.AddRange(_heights);
            if (a.Width < Math.Tau)
                boundaries.Add(new(a.Width, false));
            var patchCuts = new List<CircleCut>();
            for (var quarter = 1; quarter * ConicSplineForm.QuarterTurn < a.Width; quarter++)
                patchCuts.Add(new(quarter * ConicSplineForm.QuarterTurn, false));
            AddSecondAngleCuts(boundaries, 0, sign, true);
            if (b.Width < Math.Tau)
                AddSecondAngleCuts(boundaries, b.Width, sign, false);
            for (var quarter = 1; quarter * ConicSplineForm.QuarterTurn < b.Width; quarter++)
                AddSecondAngleCuts(patchCuts, quarter * ConicSplineForm.QuarterTurn, sign, false);
            SnapRadialCuts(boundaries, a.Width);
            SnapRadialCuts(patchCuts, a.Width);
            var sections = ClipCircle(UnitSectionCircle, boundaries, point =>
            {
                var angle = CircleAngle(UnitSectionCircle, point);
                if (angle > a.Width + AngularRoundoff || !TryTrace(angle, sign, out var sample))
                    return false;
                return NormalizeSectionAngle(sample.Second.X) <= b.Width + AngularRoundoff &&
                    SectionContains(a.Heights, sample.First.Y) && SectionContains(b.Heights, sample.Second.Y);
            });
            var knots = SortCircleCuts(patchCuts);
            foreach (var arc in sections.Arcs)
                FitBranch(arc, knots, sign);
            foreach (var unit in sections.Points)
                AddPoint(CircleAngle(UnitSectionCircle, unit), sign);
        }

        private void AddSecondAngleCuts(List<CircleCut> cuts, double angle, int sign, bool seam)
        {
            var (s, c) = Math.SinCos(angle + secondPhase);
            if (sign * s < -AngularRoundoff)
                return;
            var (sinPhase, cosPhase) = Math.SinCos(firstPhase);
            AddCircularRoots(cuts, Math.FusedMultiplyAdd(secondRadius, c, distance),
                firstRadius * cosPhase, -firstRadius * sinPhase, seam);
        }

        private bool TryTrace(double angle, int sign, out CylinderTraceSample sample)
        {
            var (sinAngle, cosAngle) = Math.SinCos(angle + firstPhase);
            var x = Math.FusedMultiplyAdd(firstRadius, cosAngle, -distance);
            var y = firstRadius * sinAngle;
            var gap = secondRadius - Math.Abs(x);
            var roundoff = AngularRoundoff * Math.Max(firstRadius, secondRadius);
            if (gap < -roundoff)
            {
                sample = default;
                return false;
            }
            var atTurn = gap <= roundoff && IsTurn(angle);
            var rootGap = Math.Sqrt(Math.Max(0, gap));
            if (_tangentTurn is { } contact && Math.Sign(x) == contact.Sign)
            {
                // At internal tangency the radicand has a double root. The half-angle
                // factor retains the one-sided derivative even when cos rounds to one.
                var half = Math.IEEERemainder(angle - contact.Angle, Math.Tau) / 2;
                rootGap = Math.Sqrt(firstRadius) * (Math.Sqrt(2) * Math.Abs(Math.Sin(half)));
            }
            var other = atTurn ? 0 : sign * rootGap * Math.Sqrt(secondRadius + Math.Abs(x));
            var firstHeight = firstCenter + Math.FusedMultiplyAdd(-cosine, y, other) / sine;
            var secondHeight = secondCenter + Math.FusedMultiplyAdd(cosine, other, -y) / sine;
            sample = new(new(angle, firstHeight), new(Math.Atan2(other, x) - secondPhase, secondHeight));
            return double.IsFinite(firstHeight) && double.IsFinite(secondHeight);
        }

        private bool IsTurn(double angle) => _turns.Any(turn => SameAngle(angle, turn.Angle));

        private bool IsSimpleTurn(double angle) => IsTurn(angle) &&
            !(_tangentTurn is { } contact && SameAngle(angle, contact.Angle));

        private static bool SameAngle(double first, double second) =>
            Math.Abs(Math.IEEERemainder(first - second, Math.Tau)) <= AngularRoundoff;

        private void AddPoint(double angle, int sign)
        {
            if (!TryTrace(angle, sign, out var sample))
                return;
            var u = a.ToU(angle);
            var v = b.ToU(NormalizeSectionAngle(sample.Second.X));
            var ha = a.Heights.Clamp(sample.First.Y);
            var hb = b.Heights.Clamp(sample.Second.Y);
            var point = a.Form.Spline.Evaluate(u, ha);
            if (!(BoundRadialPoint(a, u, ha, point) <= tolerance && BoundRadialPoint(b, v, hb, point) <= tolerance))
                throw new ArithmeticException("A cylinder contact cannot be lifted within tolerance.");
            if (_points.All(contact => contact.Point.OffsetFrom(point).Length > tolerance))
                _points.Add(new(point, new(u, ha), new(v, hb)));
        }
    }
}
