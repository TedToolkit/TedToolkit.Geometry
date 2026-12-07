// Follows the bounded intersection contract of SolidCore's surface/surface/p2.rs.
namespace TedToolkit.Geometry;

public static partial class SurfaceIntersections
{
    /// <summary>Intersects two bounded ring tori with parallel or antiparallel axes.</summary>
    /// <param name="first">The first torus.</param>
    /// <param name="firstDomain">Its sweep and tube angle intervals in radians, each of at most one turn.</param>
    /// <param name="second">The second torus.</param>
    /// <param name="secondDomain">Its sweep and tube angle intervals in radians, each of at most one turn.</param>
    /// <param name="tolerance">The finite positive model-space limit for both chart lifts.</param>
    /// <returns>Clipped curves, isolated contacts, and any coincident regions in the two rational charts.</returns>
    /// <exception cref="ArgumentException">A torus, its domain, or the tolerance is invalid, or the axes are skew.</exception>
    /// <exception cref="ArithmeticException">The intersection cannot be represented within tolerance.</exception>
    public static RadialSurfaceIntersection IntersectParallelTori(TorusSurface3d first, Bounds2d firstDomain,
        TorusSurface3d second, Bounds2d secondDomain, double tolerance = 1e-6)
    {
        ArgumentNullException.ThrowIfNull(first);
        ArgumentNullException.ThrowIfNull(second);
        return IntersectParallelTori(
            new TorusFaceLabel(first.Frame, first.MajorRadius, first.MinorRadius, first.TubeStartRadians), firstDomain,
            new TorusFaceLabel(second.Frame, second.MajorRadius, second.MinorRadius, second.TubeStartRadians), secondDomain, tolerance);
    }

    /// <summary>Intersects bounded ring, horn, or spindle tori with parallel or antiparallel axes.</summary>
    /// <param name="first">The first torus face label with positive radii.</param>
    /// <param name="firstDomain">Its sweep and tube angle intervals in radians, each of at most one turn.</param>
    /// <param name="second">The second torus face label with positive radii.</param>
    /// <param name="secondDomain">Its sweep and tube angle intervals in radians, each of at most one turn.</param>
    /// <param name="tolerance">The finite positive model-space limit for both chart lifts.</param>
    /// <returns>Clipped curves, isolated contacts, and any coincident regions in the two rational charts.</returns>
    /// <exception cref="ArgumentException">A label, its domain, or the tolerance is invalid, or the axes are skew.</exception>
    /// <exception cref="ArithmeticException">The intersection cannot be represented within tolerance.</exception>
    public static RadialSurfaceIntersection IntersectParallelTori(TorusFaceLabel first, Bounds2d firstDomain,
        TorusFaceLabel second, Bounds2d secondDomain, double tolerance = 1e-6)
    {
        ValidateSectionTolerance(tolerance);
        var a = new TorusSectionChart(first, firstDomain, nameof(first), nameof(firstDomain));
        var b = new TorusSectionChart(second, secondDomain, nameof(second), nameof(secondDomain));
        if (a.Frame.ZAxis.Cross(b.Frame.ZAxis).Length > AngularRoundoff)
            throw new ArgumentException("The torus axes must be parallel.", nameof(second));
        return IntersectParallelTori(a, b, tolerance);
    }

    private static RadialSurfaceIntersection IntersectParallelTori(TorusSectionChart a, TorusSectionChart b, double tolerance)
    {
        var relative = new RadialFrameMap(b.Frame, a.Frame);
        var separation = double.Hypot(relative.Origin.X, relative.Origin.Y);
        var radii = Math.Max(Math.Max(a.Major, a.Minor), Math.Max(b.Major, b.Minor));
        if (!(relative.Origin.IsFinite && double.IsFinite(separation)))
            throw new ArithmeticException("The relative torus charts cannot be represented.");
        if (separation <= Math.Min(tolerance / 16, AngularRoundoff * radii))
            return new CoaxialTorusSection(a, b, tolerance).Intersect();
        return new ParallelTorusSection(a, b, relative.Origin, separation, radii, tolerance).Intersect();
    }

    private sealed partial class ParallelTorusSection
    {
        private readonly TorusSectionChart _first;
        private readonly TorusSectionChart _second;
        private readonly HeightProfile _profileA;
        private readonly HeightProfile _profileB;
        private readonly Frame3d _centerB;
        private readonly Vector3d _alongA;
        private readonly Vector3d _acrossA;
        private readonly Vector3d _alongB;
        private readonly Vector3d _acrossB;
        private readonly double _distance;
        private readonly double _tolerance;
        private readonly double _roundoff;
        private readonly double _endpointGap;
        private readonly double _pointRoundoff;
        private readonly double _outsideGap;
        private readonly double _firstHoleGap;
        private readonly double _secondHoleGap;
        private readonly List<RadialSurfaceIntersectionCurve> _curves = [];
        private readonly List<SurfaceIntersectionSample> _points = [];

        public ParallelTorusSection(TorusSectionChart first, TorusSectionChart second,
            Vector3d relative, double separation, double radii, double tolerance)
        {
            _first = first;
            _second = second;
            var scale = Math.Max(radii, Math.Max(separation, Math.Abs(relative.Z)));
            _distance = separation / scale;
            _profileA = new(first.Major / scale, first.Minor / scale, 0, 1);
            _profileB = new(second.Major / scale, second.Minor / scale, relative.Z / scale,
                Math.Sign(first.Frame.ZAxis.Dot(second.Frame.ZAxis)));
            _centerB = Frame3d.Identity.Translate(new(_distance, 0, 0));
            _alongA = new(relative.X / separation, relative.Y / separation, 0);
            _acrossA = new(-_alongA.Y, _alongA.X, 0);
            _alongB = second.Frame.ToLocal(first.Frame.ToWorld(_alongA));
            _acrossB = second.Frame.ToLocal(first.Frame.ToWorld(_acrossA));
            _tolerance = tolerance;
            _endpointGap = tolerance / scale / 128;
            _roundoff = Math.Min(_endpointGap, AngularRoundoff);
            _pointRoundoff = Math.Min(tolerance / 32, 32 * AngularRoundoff * scale);
            _outsideGap = (separation - (first.Major + first.Minor)) - (second.Major + second.Minor);
            _firstHoleGap = (first.Major - first.Minor - separation) - (second.Major + second.Minor);
            _secondHoleGap = (second.Major - second.Minor - separation) - (first.Major + first.Minor);
        }

        public RadialSurfaceIntersection Intersect()
        {
            var supportingGap = Math.Max(_outsideGap, Math.Max(_firstHoleGap, _secondHoleGap));
            if (supportingGap >= 0)
            {
                var a = _firstHoleGap == supportingGap ? -1 : 1;
                var b = _secondHoleGap == supportingGap ? -1 : 1;
                if (supportingGap == 0 && Math.Abs(_profileB.Center) <= _roundoff &&
                    CrossSection(0, 0, a, b, 0, _roundoff, out var contact, forceTangent: true))
                    AddContact(contact);
                return Result();
            }
            var low = Math.Max(-_profileA.Minor, _profileB.Center - _profileB.Minor);
            var high = Math.Min(_profileA.Minor, _profileB.Center + _profileB.Minor);
            if (low > high + _roundoff)
                return Result();
            var range = new ParameterInterval(low, Math.Max(low, high));
            var cuts = HeightCuts(range);
            for (var a = -1; a <= 1; a += 2)
            for (var b = -1; b <= 1; b += 2)
            {
                var tangent = IsSharedMeridian(a, b);
                var turns = new double?[cuts.Length];
                if (!tangent)
                    for (var i = 0; i < cuts.Length; i++)
                    {
                        var before = i == 0 ? double.PositiveInfinity : cuts[i] - cuts[i - 1];
                        var after = i == cuts.Length - 1 ? double.PositiveInfinity : cuts[i + 1] - cuts[i];
                        turns[i] = FindTurn(cuts[i], a, b, Math.Min(before, after) / 128);
                    }
                for (var i = 1; i < cuts.Length; i++)
                {
                    var span = new ParameterInterval(cuts[i - 1], cuts[i]);
                    if (!CrossSection(span.Midpoint, 0, a, b, 0, 0, out var positive) || positive.Count == 1 && !tangent)
                        continue;
                    if (Contains(positive.Angles))
                        Fit(span, a, b, 0, positive, turns[i - 1], turns[i]);
                    if (positive.Count == 2 && CrossSection(span.Midpoint, 0, a, b, 1, 0, out var negative) && Contains(negative.Angles))
                        Fit(span, a, b, 1, negative, turns[i - 1], turns[i]);
                }
                for (var i = 0; i < cuts.Length; i++)
                {
                    var z = cuts[i];
                    var shift = turns[i].GetValueOrDefault();
                    if (!CrossSection(z, shift, a, b, 0, _roundoff, out var positive, turns[i].HasValue))
                        continue;
                    AddContact(positive);
                    if (positive.Count == 2 && CrossSection(z, shift, a, b, 1, _roundoff, out var negative))
                        AddContact(negative);
                }
            }
            return Result();
        }

        private RadialSurfaceIntersection Result() =>
            new(_first.Form, _second.Form, false, _curves.ToArray(), _points.Where(sample =>
                !_curves.Any(curve => curve.Curve.ControlPoints[0].OffsetFrom(sample.Point).Length <= _pointRoundoff ||
                    curve.Curve.ControlPoints[^1].OffsetFrom(sample.Point).Length <= _pointRoundoff)).ToArray(), []);

        private bool CrossSection(double anchor, double heightDelta, int signA, int signB, int side, double contactTolerance,
            out HeightSection section, bool forceTangent = false)
        {
            var a = _profileA.At(anchor, heightDelta, signA);
            var b = _profileB.At(anchor, heightDelta, signB);
            var first = new Circle3d(Frame3d.Identity, Math.Abs(a.Radius));
            var second = new Circle3d(_centerB, Math.Abs(b.Radius));
            Span<Point3d> points = stackalloc Point3d[2];
            int count;
            if (IsSharedMeridian(signA, signB))
            {
                points[0] = new(a.Radius * Math.Sign(_profileA.Major - signA * signB * _profileB.Major), 0, 0);
                count = 1;
            }
            else if (forceTangent)
            {
                var outer = Math.Abs((first.Radius - _distance) + second.Radius);
                var inner = Math.Abs(_distance - Math.Abs(first.Radius - second.Radius));
                var x = outer <= inner ? first.Radius : Math.CopySign(first.Radius, first.Radius - second.Radius);
                points[0] = new(x, 0, 0);
                count = 1;
            }
            else if (!first.TryIntersectProjectedCircle(second, points, out count, out _, 0) ||
                contactTolerance > 0 && count == 0 &&
                !first.TryIntersectProjectedCircle(second, points, out count, out _, contactTolerance))
                throw new ArithmeticException("The transverse torus circles cannot be intersected.");
            section = default;
            if (count == 0)
                return false;
            var point = points[Math.Min(side, count - 1)];
            section = new(new(
                new(SweepAngle(point.X, point.Y, a.Radius, _alongA, _acrossA), NormalizeSectionAngle(a.Angle - _first.Phase)),
                new(SweepAngle(point.X - _distance, point.Y, b.Radius, _alongB, _acrossB), NormalizeSectionAngle(b.Angle - _second.Phase))),
                a.Radius, b.Radius, count, CircleGap(first.Radius, second.Radius));
            return true;
        }

        private bool IsSharedMeridian(int signA, int signB) => Math.Abs(_profileB.Center) <= _roundoff &&
            _profileA.Minor == _profileB.Minor &&
            Math.Abs(Math.Abs(_profileA.Major - signA * signB * _profileB.Major) - _distance) <= _roundoff;

        private double CircleGap(double a, double b) =>
            Math.Min((Math.Max(a, b) - _distance) + Math.Min(a, b), _distance - Math.Abs(a - b));

        private double? FindTurn(double height, int signA, int signB, double maximumShift)
        {
            var margin = Gap(0);
            if (Math.Abs(margin) > _endpointGap)
                return null;
            if (_profileA.IsExtreme(height) || _profileB.IsExtreme(height))
                return Math.Abs(margin) <= _roundoff ? 0 : null;

            // The algebraic height can round close to a tube extremum. Refine
            // its small displacement before evaluating the radii and endpoint.
            var reach = Math.Min(maximumShift, 8 * AngularRoundoff);
            var low = -reach;
            var high = reach;
            var lowSign = Math.Sign(Gap(low));
            if (lowSign == Math.Sign(Gap(high)))
                return margin == 0 ? 0 : null;
            for (var i = 0; i < 40; i++)
            {
                var mid = low + (high - low) / 2;
                var sign = Math.Sign(Gap(mid));
                if (sign == 0)
                    return mid;
                if (sign == lowSign)
                    low = mid;
                else
                    high = mid;
            }
            return low + (high - low) / 2;

            double Gap(double delta) => CircleGap(Math.Abs(_profileA.At(height, delta, signA).Radius),
                Math.Abs(_profileB.At(height, delta, signB).Radius));
        }

        private void Fit(ParameterInterval interval, int signA, int signB, int side, HeightSection middle, double? aTurn, double? bTurn)
        {
            var aShift = aTurn.GetValueOrDefault();
            var bShift = bTurn.GetValueOrDefault();
            var length = interval.Length + bShift - aShift;
            var a = Endpoint(interval.Min, aShift, length * 1e-6, aTurn.HasValue);
            var b = Endpoint(interval.Max, bShift, -length * 1e-6, bTurn.HasValue);
            if (middle.Count == 1)
            {
                var sign = _profileB.AxisSign * signA * signB;
                var offset = sign * _first.Phase - _second.Phase + (signA == signB ? 0 : Math.PI);
                var mapping = new AngularMap(_first.Tube, _second.Tube, sign, offset);
                var start = Math.Clamp(Around(a.Angles.First.Y, middle.Angles.First.Y), 0, _first.Tube);
                var end = Math.Clamp(Around(b.Angles.First.Y, middle.Angles.First.Y), 0, _first.Tube);
                _curves.Add(CreateMappedTorusIso(_first, _second, new(start, end), middle.Angles.First.X, middle.Angles.Second.X,
                    mapping, variesU: false, tangent: true, _tolerance));
                return;
            }

            var easeA = EaseOrder(interval.Min, a);
            var easeB = EaseOrder(interval.Max, b);
            var patchA = SectionPatch.At(_first.Form, _first.Coordinates(middle.Angles.First.X, middle.Angles.First.Y));
            var patchB = SectionPatch.At(_second.Form, _second.Coordinates(middle.Angles.Second.X, middle.Angles.Second.Y));
            var fit = new SectionTraceFit(_first.Frame.Origin, _tolerance);
            fit.FitPatch(patchA, patchB, interval, fraction =>
            {
                var u = Math.Pow(fraction, easeA);
                var v = Math.Pow(1 - fraction, easeB);
                var denominator = u + v;
                var section = fraction == 0 ? a : fraction == 1 ? b :
                    u <= v ? Read(interval.Min, Math.FusedMultiplyAdd(length, u / denominator, aShift)) :
                        Read(interval.Max, Math.FusedMultiplyAdd(-length, v / denominator, bShift));
                return new(patchA.Active.Clamp(Trim(_first, section.Angles.First, middle.Angles.First)),
                    patchB.Active.Clamp(Trim(_second, section.Angles.Second, middle.Angles.Second)));
            }, monotoneU: false);
            var result = fit.Build();
            _curves.Add(new(result.Curve, result.First, result.Second,
                Math.Max(result.FirstBound, result.SecondBound), false));

            HeightSection Read(double height, double delta, bool forceTangent = false)
            {
                if (CrossSection(height, delta, signA, signB, side, _endpointGap, out var hit, forceTangent))
                    return hit;
                throw new ArithmeticException($"A parallel torus branch has no transverse crossing at height {height + delta:R}.");
            }

            HeightSection Endpoint(double height, double shift, double nearHeight, bool forceTangent)
            {
                var hit = Read(height, shift, forceTangent);
                if (Math.Min(Math.Abs(hit.FirstRadius), Math.Abs(hit.SecondRadius)) > 8 * _roundoff)
                    return hit;
                var near = Read(height, shift + nearHeight).Angles;
                var angles = new SectionUvPair(
                    new(Math.Abs(hit.FirstRadius) <= 8 * _roundoff ? near.First.X : hit.Angles.First.X, hit.Angles.First.Y),
                    new(Math.Abs(hit.SecondRadius) <= 8 * _roundoff ? near.Second.X : hit.Angles.Second.X, hit.Angles.Second.Y));
                return hit with { Angles = angles };
            }

            int EaseOrder(double height, HeightSection hit)
            {
                // Both the meridian and the transverse chord can have square-root ends.
                var tube = _profileA.IsExtreme(height) || _profileB.IsExtreme(height);
                var circle = middle.Count == 2 && (hit.Count == 1 || hit.CircleGap <= _endpointGap);
                return (tube ? 2 : 1) * (circle ? 2 : 1);
            }

        }

        private bool Contains(SectionUvPair angles) =>
            angles.First.X <= _first.Sweep + AngularRoundoff && angles.First.Y <= _first.Tube + AngularRoundoff &&
            angles.Second.X <= _second.Sweep + AngularRoundoff && angles.Second.Y <= _second.Tube + AngularRoundoff;

        private void AddContact(HeightSection section)
        {
            var angles = new SectionUvPair(
                new(Math.Abs(section.FirstRadius) <= _roundoff ? 0 : section.Angles.First.X, section.Angles.First.Y),
                new(Math.Abs(section.SecondRadius) <= _roundoff ? 0 : section.Angles.Second.X, section.Angles.Second.Y));
            if (!Contains(angles))
                return;
            var a = _first.Coordinates(angles.First.X, angles.First.Y);
            var b = _second.Coordinates(angles.Second.X, angles.Second.Y);
            var p = _first.Form.Spline.Evaluate(a.X, a.Y);
            if (_second.Form.Spline.Evaluate(b.X, b.Y).OffsetFrom(p).Length > _tolerance)
                throw new ArithmeticException("The isolated parallel torus contact cannot be lifted within tolerance.");
            if (_points.All(point => point.Point.OffsetFrom(p).Length > _pointRoundoff))
                _points.Add(new(p, a, b));
        }

        private static Point2d Trim(TorusSectionChart chart, Point2d angle, Point2d middle) =>
            chart.Coordinates(Around(angle.X, middle.X), Around(angle.Y, middle.Y));

        private static double Around(double angle, double middle) =>
            angle + Math.Round((middle - angle) / Math.Tau) * Math.Tau;

        private static double SweepAngle(double x, double y, double radius, Vector3d along, Vector3d across)
        {
            var sign = Math.CopySign(1, radius);
            return NormalizeSectionAngle(Math.Atan2(sign * Math.FusedMultiplyAdd(x, along.Y, y * across.Y),
                sign * Math.FusedMultiplyAdd(x, along.X, y * across.X)));
        }

        private readonly record struct HeightSection(SectionUvPair Angles, double FirstRadius, double SecondRadius,
            int Count, double CircleGap);

        private readonly record struct HeightProfile(double Major, double Minor, double Center, int AxisSign)
        {
            public bool IsExtreme(double anchor) => anchor == Center - Minor || anchor == Center + Minor;

            public (double Radius, double Angle) At(double anchor, double delta, int sign)
            {
                var baseHeight = anchor == Center - Minor ? -Minor : anchor == Center + Minor ? Minor : anchor - Center;
                var lower = Math.Max(0, (Minor + baseHeight) + delta);
                var upper = Math.Max(0, (Minor - baseHeight) - delta);
                var radial = Math.CopySign(Math.Sqrt(lower * upper), sign);
                var z = Math.Clamp(baseHeight + delta, -Minor, Minor);
                return (Major + radial, Math.Atan2(AxisSign * z, radial));
            }
        }
    }
}
