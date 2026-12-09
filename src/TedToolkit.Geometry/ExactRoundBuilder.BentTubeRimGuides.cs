// Adapts the paired rail fits and independent contact certificates in SolidCore's fillet_solver and fillet_section.

using System.Diagnostics.CodeAnalysis;

namespace TedToolkit.Geometry;

public static partial class ExactRoundBuilder
{
    private readonly record struct BentRimCut(double Station, double Axial, Point2d ClosedContact);
    private readonly record struct BentRailCell(ParameterInterval Clock, Point2d Start, Point2d First, Point2d Second, Point2d End)
    {
        internal BSplineCurve2d ToSpline() => new(3, [Start, First, Second, End],
            [Clock.Min, Clock.Min, Clock.Min, Clock.Min, Clock.Max, Clock.Max, Clock.Max, Clock.Max]);
    }

    private static bool TryLocateBentRimSeam(RollingBallSpine3d spine, Bounds2d chart, ParameterInterval range,
        bool wallFirst, CancellationToken cancellationToken, out BentRimCut cut)
    {
        cut = default;
        if (!ReadBentRimUv(spine, range.Min, wallFirst, out var start) ||
            !ReadBentRimUv(spine, range.Max, wallFirst, out var end) ||
            !chart.Contains(start) || !(start.Y > chart.V.Min && start.Y < chart.V.Max) ||
            !(end.Y > chart.V.Max && end.Y < chart.V.Max + chart.V.Length))
            return false;
        var lo = range.Min;
        var hi = range.Max;
        for (var i = 0; i < 52 && Math.BitIncrement(lo) < hi; i++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var middle = double.Lerp(lo, hi, .5);
            if (!ReadBentRimUv(spine, middle, wallFirst, out var uv))
                return false;
            if (uv.Y < chart.V.Max)
                lo = middle;
            else
                hi = middle;
        }
        var station = double.Lerp(lo, hi, .5);
        if (!(station > range.Min && station < range.Max) ||
            !ReadBentRimUv(spine, station, wallFirst, out var crossing) ||
            !(crossing.X > chart.U.Min && crossing.X < chart.U.Max))
            return false;
        // This solver supplies the seam candidate. The two complete graph fits and the
        // published endpoints are certified independently in the original chart.
        cut = new(station, crossing.X, start);
        return true;
    }

    private static Point2d BentRimUv(RollingBallSpineSample station, bool wallFirst) =>
        wallFirst ? station.FirstParameters : station.SecondParameters;

    private static bool ReadBentRimUv(RollingBallSpine3d spine, double at, bool wallFirst, out Point2d uv)
    {
        uv = default;
        if (!spine.TryEvaluate(at, out var station))
            return false;
        uv = BentRimUv(station, wallFirst);
        return double.IsFinite(uv.X) && double.IsFinite(uv.Y);
    }

    private static bool TryBuildBentRimWallGuide(RollingBallSpine3d spine, BrepEdge selected, Bounds2d chart,
        BentRimCut cut, BSplineCurve rail, ParameterInterval original, bool wallFirst, double budget,
        CancellationToken cancellationToken, [NotNullWhen(true)] out BSplineCurve2d? guide)
    {
        guide = null;
        var wall = spine.GetBentRimWall(wallFirst);
        var cells = new List<BentRailCell>();
        if (!Build(new(cut.Station, original.Max), new(cut.Axial, chart.V.Min), cut.ClosedContact,
                wrapped: true, count: 1) ||
            !Build(new(original.Min, cut.Station), cut.ClosedContact, new(cut.Axial, chart.V.Max),
                wrapped: false, count: 32))
            return false;
        var controls = new List<Point2d>(3 * cells.Count + 1) { cells[0].Start };
        var knots = new List<double> { rail.DomainStart, rail.DomainStart, rail.DomainStart, rail.DomainStart };
        foreach (var cell in cells)
        {
            if (cell.Clock.Min != knots[^1] || cell.Start != controls[^1])
                return false;
            controls.AddRange([cell.First, cell.Second, cell.End]);
            knots.AddRange([cell.Clock.Max, cell.Clock.Max, cell.Clock.Max]);
        }
        if (knots[^1] != rail.DomainEnd)
            return false;
        knots.Add(knots[^1]);
        guide = new(3, controls.ToArray(), knots.ToArray());
        return true;

        bool Build(ParameterInterval span, Point2d a, Point2d last, bool wrapped, int count)
        {
            for (var i = 0; i < count; i++)
            {
                var range = new ParameterInterval(span.Evaluate(i / (double)count), span.Evaluate((i + 1d) / count));
                var b = last;
                if (i + 1 != count && !Read(range.Max, wrapped, out b) || !Fit(range, a, b, wrapped, 0))
                    return false;
                a = b;
            }
            return true;
        }

        bool Fit(ParameterInterval t, Point2d a, Point2d b, bool wrapped, int depth)
        {
            cancellationToken.ThrowIfCancellationRequested();
            if (!(t.Length > 0) || cells.Count >= 256 ||
                !Read(t.Evaluate(1 / 3d), wrapped, out var first) || !Read(t.Evaluate(2 / 3d), wrapped, out var second))
                return false;
            var p = InterpolatePole(a, first, second, b);
            var q = InterpolatePole(b, second, first, a);
            var output = wrapped ? t : new ParameterInterval(
                original.Max + (t.Min - original.Min), original.Max + (t.Max - original.Min));
            var cell = new BentRailCell(output, a, p, q, b);
            if (chart.Contains(p) && chart.Contains(q) &&
                a.Y < p.Y && p.Y < q.Y && q.Y < b.Y &&
                a.X > chart.U.Min && p.X > chart.U.Min && q.X > chart.U.Min && b.X > chart.U.Min &&
                a.X < chart.U.Max && p.X < chart.U.Max && q.X < chart.U.Max && b.X < chart.U.Max &&
                BentRimLift(rail, cell.ToSpline(), wall, output, budget, cancellationToken))
            {
                cells.Add(cell);
                return true;
            }
            return depth < 6 && t.Min < t.Midpoint && t.Midpoint < t.Max && Read(t.Midpoint, wrapped, out var middle) &&
                Fit(new(t.Min, t.Midpoint), a, middle, wrapped, depth + 1) &&
                Fit(new(t.Midpoint, t.Max), middle, b, wrapped, depth + 1);
        }

        bool Read(double t, bool wrapped, out Point2d uv)
        {
            uv = default;
            if (!spine.TryEvaluate(t, out var station))
                return false;
            uv = BentRimUv(station, wallFirst);
            if (!wrapped)
                return chart.Contains(uv);
            if (!(uv.Y > chart.V.Max && uv.Y < chart.V.Max + chart.V.Length) ||
                !spine.TryResolveBentRimContact(selected, t, station, new(uv.X, uv.Y - chart.V.Length), wallFirst, out var resolved))
                return false;
            uv = BentRimUv(resolved, wallFirst);
            return chart.Contains(uv);
        }

        static Point2d InterpolatePole(Point2d a, Point2d b, Point2d c, Point2d d) =>
            new(Coordinate(a.X, b.X, c.X, d.X), Coordinate(a.Y, b.Y, c.Y, d.Y));

        static double Coordinate(double a, double b, double c, double d) =>
            a + (18 * (b - a) - 9 * (c - a) + 2 * (d - a)) / 6;
    }

    private static bool TryBuildBentRimCapGuide(BSplineCurve rail, BrepFace cap, Circle3d rim, double budget,
        CancellationToken cancellationToken, [NotNullWhen(true)] out HomogeneousBSplineCurve2d? guide)
    {
        guide = null;
        if (cap.Plane is not { } plane || cap.ModeledDomain is not { } chart ||
            !TryBoundBentRimCapChart(cap.NurbsForm, chart, plane, out var capDebit) ||
            !TryProjectBentRimRail(rail, plane, out var candidate))
            return false;
        var controls = candidate.ControlPoints;
        var remaining = ((RoundedInterval)budget).TightSubtract(capDebit).Low;
        var rimReach = ((RoundedInterval)rim.Radius).TightSubtract(budget).Low;
        if (!(remaining > 0 && rimReach > 0))
            return false;
        var origin = new RoundedVector3d(plane.Origin);
        var axisU = new RoundedVector3d(plane.AxisU);
        var axisV = new RoundedVector3d(plane.AxisV);
        var circularAxis = new RoundedVector3d(rim.Frame.ZAxis);
        var center = new RoundedVector3d(rim.Center);
        var radiusU = new RoundedVector3d(rim.Frame.XAxis);
        var radiusV = new RoundedVector3d(rim.Frame.YAxis);
        if ((center - origin).Dot(new RoundedVector3d(plane.Normal)).Magnitude > remaining)
            return false;
        var polar = new (RoundedInterval X, RoundedInterval Y)[controls.Length];
        for (var i = 0; i < controls.Length; i++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var control = controls[i];
            var xyz = new RoundedVector3d(rail.ControlPoints[i]);
            var u = ((RoundedInterval)control.Numerator.X).TightDivide(control.Weight);
            var v = ((RoundedInterval)control.Numerator.Y).TightDivide(control.Weight);
            if (!(u.Low > chart.U.Min && u.High < chart.U.Max && v.Low > chart.V.Min && v.High < chart.V.Max) ||
                (origin + axisU * u + axisV * v - xyz).Length().High > remaining)
                return false;
            var radial = xyz - center;
            var x = radial.Dot(radiusU);
            var y = radial.Dot(radiusV);
            if (radial.Dot(circularAxis).Magnitude > remaining ||
                (x.Square() + y.Square()).High >= ((RoundedInterval)rimReach).Square().Low)
                return false;
            polar[i] = (x * control.Weight, y * control.Weight);
        }
        if (!BentRimCapWindsOnce(rail, polar, cancellationToken))
            return false;
        guide = candidate;
        return true;
    }

    private static bool TryProjectBentRimRail(BSplineCurve rail, PlanarSurface3d plane,
        [NotNullWhen(true)] out HomogeneousBSplineCurve2d? guide)
    {
        guide = null;
        if (Math.Abs(plane.AxisU.Length - 1) > 1e-12 || Math.Abs(plane.AxisV.Length - 1) > 1e-12 ||
            Math.Abs(plane.AxisU.Dot(plane.AxisV)) > 1e-12)
            return false;
        var controls = new HomogeneousPoint2d[rail.ControlPoints.Length];
        for (var i = 0; i < controls.Length; i++)
        {
            var delta = rail.ControlPoints[i].OffsetFrom(plane.Origin);
            var weight = rail.Weights.IsEmpty ? 1 : rail.Weights[i];
            if (!(weight > 0 && double.IsFinite(weight)))
                return false;
            controls[i] = new(new(delta.Dot(plane.AxisU) * weight, delta.Dot(plane.AxisV) * weight), weight);
        }
        guide = new(rail.Degree, controls, rail.Knots);
        return true;
    }

    private static bool TryBoundBentRimCapChart(BSplineSurface form, Bounds2d chart, PlanarSurface3d plane, out double bound)
    {
        bound = 0;
        if (form.DegreeU != 1 || form.DegreeV != 1 || form.ControlPointCountU != 2 || form.ControlPointCountV != 2 ||
            !form.Weights.IsEmpty || form.ActiveSurfaceBounds != chart ||
            !form.KnotsU.SequenceEqual([chart.U.Min, chart.U.Min, chart.U.Max, chart.U.Max]) ||
            !form.KnotsV.SequenceEqual([chart.V.Min, chart.V.Min, chart.V.Max, chart.V.Max]))
            return false;
        var origin = new RoundedVector3d(plane.Origin);
        var u = new RoundedVector3d(plane.AxisU);
        var v = new RoundedVector3d(plane.AxisV);
        for (var i = 0; i < 4; i++)
        {
            var expected = origin + u * (i < 2 ? chart.U.Min : chart.U.Max) + v * ((i & 1) == 0 ? chart.V.Min : chart.V.Max);
            bound = Math.Max(bound, (expected - new RoundedVector3d(form.ControlPoints[i])).Length().High);
        }
        return double.IsFinite(bound);
    }

    private static bool BentRimCapWindsOnce(BSplineCurve curve, (RoundedInterval X, RoundedInterval Y)[] poles,
        CancellationToken cancellationToken)
    {
        var degree = curve.Degree;
        var knots = curve.Knots.ToArray().GroupBy(knot => knot).ToArray();
        if (degree <= 0 || knots.Length < 2 || knots[0].Count() != degree + 1 || knots[^1].Count() != degree + 1 ||
            knots.Skip(1).SkipLast(1).Any(knot => knot.Count() != degree) || poles.Length != degree * (knots.Length - 1) + 1)
            return false;
        var sign = 0;
        for (var start = 0; start + degree < poles.Length; start += degree)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var head = poles[start];
            for (var i = start; i <= start + degree; i++)
            {
                var p = poles[i];
                if ((head.X * p.X + head.Y * p.Y).Low <= 0)
                    return false;
                for (var j = start; j < start + degree; j++)
                {
                    var a = poles[j];
                    var b = poles[j + 1];
                    var cross = p.X * (b.Y - a.Y) - p.Y * (b.X - a.X);
                    var direction = cross.Low > 0 ? 1 : cross.High < 0 ? -1 : 0;
                    if (direction == 0 || sign != 0 && sign != direction)
                        return false;
                    sign = direction;
                }
            }
        }
        // The projected curve stays within an open half-plane on each cell; its endpoint
        // polygon has the same winding there. Change rays if one hits a witness band.
        foreach (var slope in new[] { .125, .375, .625 })
        {
            var beginning = poles[0].Y - poles[0].X * slope;
            var ending = poles[^1].Y - poles[^1].X * slope;
            // The tolerance-close endpoint segment stays strictly on one side of
            // the ray's supporting line, so it neither meets the origin nor counts.
            if (!(beginning.Low > 0 && ending.Low > 0 || beginning.High < 0 && ending.High < 0))
                continue;
            var winding = 0;
            var separatedRay = true;
            for (var start = 0; start + degree < poles.Length; start += degree)
            {
                var a = poles[start];
                var b = poles[start + degree];
                var y0 = a.Y - a.X * slope;
                var y1 = b.Y - b.X * slope;
                if (y0.Low <= 0 && y0.High >= 0 || y1.Low <= 0 && y1.High >= 0)
                {
                    separatedRay = false;
                    break;
                }
                var cross = a.X * b.Y - a.Y * b.X;
                if (y0.High < 0 && y1.Low > 0)
                {
                    if (cross.Low <= 0 && cross.High >= 0)
                        return false;
                    if (cross.Low > 0)
                        winding++;
                }
                else if (y0.Low > 0 && y1.High < 0)
                {
                    if (cross.Low <= 0 && cross.High >= 0)
                        return false;
                    if (cross.High < 0)
                        winding--;
                }
            }
            if (separatedRay)
                return Math.Abs(winding) == 1;
        }
        return false;
    }

    private static bool ClearsBentRimFarCap(BSplineSurface moved, Point3d inletCenter, PlanarSurface3d cap,
        PlanarSurface3d far, Point3d farVertex, double debit)
    {
        var inlet = new RoundedVector3d(inletCenter);
        var farOrigin = new RoundedVector3d(far.Origin);
        var farNormal = new RoundedVector3d(far.Normal);
        var inletSide = (inlet - farOrigin).Dot(farNormal);
        var direction = inletSide.Low > 0 ? 1 : inletSide.High < 0 ? -1 : 0;
        if (direction == 0)
            return false;
        var axis = new RoundedVector3d(cap.Normal);
        var inletToFar = (new RoundedVector3d(farVertex) - inlet).Dot(axis);
        var span = inletToFar.Low > 0 ? 1 : inletToFar.High < 0 ? -1 : 0;
        if (span == 0)
            return false;
        foreach (var p in moved.ControlPoints)
        {
            var point = new RoundedVector3d(p);
            if (((point - farOrigin).Dot(farNormal) * direction).Low <= debit ||
                ((point - inlet).Dot(axis) * span).Low < -debit)
                return false;
        }
        return true;
    }

    private static bool TryBuildBentRimDefinition(CircularRoundSurface3d old, ICurve3d leader,
        BSplineSurface wall, BSplineCurve2d wallGuide, BSplineCurve capRail, bool wallFirst,
        [NotNullWhen(true)] out CircularRoundSurface3d? definition)
    {
        definition = null;
        var wallSupport = wallFirst ? old.First : old.Second;
        var capSupport = wallFirst ? old.Second : old.First;
        if (wallSupport.Surface is not BSplineSurface scaled || capSupport.Surface is not PlanarSurface3d plane ||
            scaled.DegreeU != wall.DegreeU || scaled.DegreeV != wall.DegreeV ||
            !scaled.ControlPoints.SequenceEqual(wall.ControlPoints) || !scaled.Weights.SequenceEqual(wall.Weights) ||
            !TryProjectBentRimRail(capRail, plane, out var capSeed))
            return false;
        var source = wall.ActiveSurfaceBounds;
        var target = scaled.ActiveSurfaceBounds;
        var controls = wallGuide.ControlPoints.ToArray();
        for (var i = 0; i < controls.Length; i++)
        {
            var p = controls[i];
            controls[i] = new(target.U.Evaluate((p.X - source.U.Min) / source.U.Length),
                target.V.Evaluate((p.Y - source.V.Min) / source.V.Length));
        }
        var wallSeed = new BSplineCurve2d(wallGuide.Degree, controls, wallGuide.Knots);
        definition = CreateCircularRoundSurface(old.First, old.Second, leader, wallFirst ? wallSeed : capSeed,
            wallFirst ? capSeed : wallSeed, tolerance: old.Tolerance);
        return true;
    }
}

public sealed partial class RollingBallSpine3d
{
    internal BSplineSurface GetBentRimWall(bool wallFirst) =>
        (BSplineSurface)(wallFirst ? _first.Support.Surface : _second.Support.Surface);

    internal bool TryResolveBentRimContact(BrepEdge guide, double t, RollingBallSpineSample at, Point2d seed,
        bool wallFirst, out RollingBallSpineSample resolved)
    {
        var first = _first with { Seed = wallFirst ? seed : at.FirstParameters };
        var second = _second with { Seed = wallFirst ? at.SecondParameters : seed };
        return ExactRoundBuilder.TrySolveSpineStation(first, second,
            guide.Curve.EvaluateJet(t, t == guide.Interval.Max ? SplineKnotSide.Left : SplineKnotSide.Right),
            _tolerance, includeAcceleration: false, out resolved, out _, out _, out _);
    }
}
