// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts goldens/src/units/surface_plane_p2.rs::wr455 at pin 0c742e1,
// including the authored TrimCurve inputs and the minimum 2,000 generator seeds.

using System.Numerics;

namespace TedToolkit.Geometry.Tests;

internal sealed class PlaneTrimTruthParityTests
{
    private sealed record Trial(string Name, PlanarSurface3d Plane, Bounds2d? Owned, Bounds2d Request,
        ICurve3d Curve, double Tolerance);

    [Test]
    public async Task Should_keep_every_interior_stretch_and_only_split_at_the_projected_boundary()
    {
        var authored = Authored().ToArray();
        var generated = Enumerable.Range(0, 2000).Select(Generate).OfType<Trial>().ToArray();
        await Assert.That(authored.Length).IsEqualTo(45);
        await Assert.That(generated.Length).IsEqualTo(377);

        var totals = new Coverage();
        foreach (var trial in authored.Concat(generated))
            CheckTrim(trial, totals);
        await Assert.That(totals.Corner).IsTrue();
        await Assert.That(totals.Judged).IsGreaterThanOrEqualTo(100);
        await Assert.That(totals.Past > 0 && totals.Deep > 0 && totals.Ends > 0 && totals.Whole > 0).IsTrue();
    }

    [Test]
    public async Task Should_keep_the_line_clock_distinct_from_a_degree_one_control_hull_in_gen0206()
    {
        var trial = Generate(206) ?? throw new InvalidOperationException("Missing gen0206.");
        var line = trial.Curve is LineSegment3d segment ? segment : throw new InvalidOperationException("Expected a line.");
        var judge = new RectangleJudge(trial.Plane, trial.Request);
        var gap = judge.PointGap(line.Start);
        await Assert.That(trial.Tolerance).IsEqualTo(.5);
        await Assert.That(gap).IsEqualTo(.8991759790730551).Within(1e-12);

        // Segment is a native Line over [0,1]. The crossing is at t=.5214598...,
        // leaving the first 2,136 stations outside. The point at the authored
        // start is outside by more than tolerance. The pin tests a control hull
        // only when the source is an actual degree-one B-spline.
        var before = new ParameterInterval(0, .521459802901995);
        await Assert.That(judge.WholeGap(line, before)).IsNull();
        var control = judge.WholeGap(line.ToBSplineCurve(), before)
            ?? throw new InvalidOperationException("Missing degree-one bound.");
        await Assert.That(control).IsEqualTo(gap);
        var counts = new Coverage();
        CheckTrim(trial, counts);
        await Assert.That(counts.Judged).IsEqualTo(1);
        await Assert.That(counts.Deep).IsEqualTo(1961);
        await Assert.That(counts.Whole).IsEqualTo(0);
    }

    private sealed class Coverage
    {
        public int Judged, Past, Deep, Ends, Whole;
        public bool Corner;
    }

    private static void CheckTrim(Trial trial, Coverage counts)
    {
        var (name, plane, owned, request, curve, tolerance) = trial;
        var region = owned is { } box ? new Bounds2d(box.Clamp(request.Min), box.Clamp(request.Max)) : request;
        var own = region == request;
        var judge = new RectangleJudge(plane, region);
        var source = new ParameterInterval(curve.DomainStart, curve.DomainEnd);
        var epsilon = 1e-12 * Math.Max(source.Length, Math.Max(Math.Abs(source.Min), Math.Abs(source.Max)));
        var slack = judge.Slack(curve.Evaluate(source.Min), curve.Evaluate(source.Max));
        var limit = tolerance + slack;

        var pieces = plane.TrimCurveToDomain(curve, request, tolerance, owned);
        var repeat = plane.TrimCurveToDomain(curve, request, tolerance, owned);
        Require(pieces.SequenceEqual(repeat), "the second trim changed the source intervals");

        // As in wr455, off-plane curves must still run twice. Their drop is
        // outside the region judgment. Each input station is in the original clock.
        const int divisions = 4096;
        var samples = new (double T, Point3d Point, double Depth)[divisions + 1];
        for (var i = 0; i <= divisions; i++)
        {
            var t = i == divisions ? source.Max : source.Min + source.Length * (i / (double)divisions);
            var point = curve.Evaluate(t);
            var (depth, offset) = judge.DepthAndOffset(point);
            if (!(offset <= tolerance / 4))
                return;
            samples[i] = (t, point, depth);
        }
        counts.Judged++;
        if (!own)
            counts.Past++;

        var near = new List<Point3d>();
        var stretches = new List<ParameterInterval>();
        foreach (var piece in pieces)
        {
            Require(piece.Min >= source.Min - epsilon && piece.Max <= source.Max + epsilon && piece.Min <= piece.Max,
                $"invalid stretch {piece} on {source}");
            if (piece.Min == piece.Max)
            {
                var point = curve.Evaluate(piece.Min);
                counts.Ends++;
                Require(!own || judge.PointGap(point) <= limit, $"point outside at {piece.Min:R}");
                near.Add(point);
                if (name == "adv_tc_segment_diag_corner_touch" && point.OffsetFrom(new(5, 3, 0)).Length <= tolerance + 1e-12)
                    counts.Corner = true;
                continue;
            }

            if (stretches.Count != 0)
            {
                var previous = stretches[^1];
                Require(previous.Min <= piece.Min, $"out of order {previous}, {piece}");
                if (Math.Abs(previous.Max - piece.Min) <= epsilon)
                    Require(judge.DepthAndOffset(curve.Evaluate(previous.Max)).Depth <= limit,
                        $"interior split at {previous.Max:R}");
            }
            stretches.Add(piece);
            CheckEnd(piece.Min);
            CheckEnd(piece.Max);
            if (own && judge.WholeGap(curve, piece) is { } gap)
            {
                counts.Whole++;
                Require(gap <= limit, $"whole piece {piece} has gap {gap:R}, allowance {limit:R}");
            }
        }

        // A requested window beyond the chart still owes coverage and order.
        // The fixed pin restricts the overlap and endpoint bounds to owned windows.
        if (own)
            for (var i = 0; i < stretches.Count; i++)
            for (var j = i + 1; j < stretches.Count; j++)
            {
                var start = Math.Max(stretches[i].Min, stretches[j].Min);
                var end = Math.Min(stretches[i].Max, stretches[j].Max);
                if (end <= start + epsilon)
                    continue;
                for (var sample = 0; sample <= 32; sample++)
                {
                    var t = start + (end - start) * sample / 32;
                    Require(judge.DepthAndOffset(curve.Evaluate(t)).Depth <= limit, $"interior overlap at {t:R}");
                }
            }
        foreach (var (t, point, depth) in samples)
        {
            if (depth <= slack)
                continue;
            counts.Deep++;
            Require(stretches.Any(span => span.Contains(t, epsilon)) || near.Any(end => end.OffsetFrom(point).Length <= limit),
                $"missing t={t:R} depth={depth:R}, trim [{string.Join(", ", pieces)}]");
        }

        void CheckEnd(double t)
        {
            var q = curve.Evaluate(t);
            near.Add(q);
            if (!own || Math.Abs(t - source.Min) <= epsilon || Math.Abs(t - source.Max) <= epsilon)
                return;
            counts.Ends++;
            Require(judge.DepthAndOffset(q).Depth <= limit && judge.PointGap(q) <= limit, $"end off boundary at {t:R}");
        }

        void Require(bool condition, string detail)
        {
            if (!condition)
                throw new InvalidOperationException($"{name}: {detail}");
        }
    }

    // Independent Gram solve, without using the projection that classified the trace.
    private sealed class RectangleJudge
    {
        private readonly Point3d _origin;
        private readonly Bounds2d _box;
        private readonly Vector3d _u, _v, _normal;
        private readonly double _uu, _vv, _uv, _det, _su, _sv, _reach;

        public RectangleJudge(PlanarSurface3d plane, Bounds2d box)
        {
            _origin = plane.Origin;
            _box = box;
            _u = plane.AxisU;
            _v = plane.AxisV;
            _uu = _u.Dot(_u);
            _uv = _u.Dot(_v);
            _vv = _v.Dot(_v);
            _det = _uu * _vv - _uv * _uv;
            _su = Math.Sqrt(_uu);
            _sv = Math.Sqrt(_vv);
            _normal = Unit(_u.Cross(_v));
            _reach = _origin.MaximumMagnitude + _u.MaximumMagnitude * box.U.MaximumMagnitude +
                _v.MaximumMagnitude * box.V.MaximumMagnitude;
        }

        private static double Gamma(double n) => n / (9007199254740992d - n);
        private double U(Vector3d d) => (d.Dot(_u) * _vv - d.Dot(_v) * _uv) / _det;
        private double V(Vector3d d) => (d.Dot(_v) * _uu - d.Dot(_u) * _uv) / _det;
        private Point3d At(double u, double v) => _origin.Along(_u, u).Along(_v, v);

        public double Slack(Point3d first, Point3d last) => 4 * Gamma(16) * Math.Sqrt(3) *
            (_reach + Math.Max(first.MaximumMagnitude, last.MaximumMagnitude));

        public (double Depth, double Offset) DepthAndOffset(Point3d point)
        {
            var d = point.OffsetFrom(_origin);
            var u = U(d);
            var v = V(d);
            var root = Math.Sqrt(_det);
            var depth = Math.Min(Math.Min(u - _box.Min.X, _box.Max.X - u) * (root / _sv),
                Math.Min(v - _box.Min.Y, _box.Max.Y - v) * (root / _su));
            return (depth, point.OffsetFrom(At(u, v)).Length);
        }

        public double PointGap(Point3d point)
        {
            var d = point.OffsetFrom(_origin);
            var nearest = At(_box.U.Clamp(U(d)), _box.V.Clamp(V(d)));
            return point.OffsetFrom(nearest).Length + Gamma(8) * Math.Sqrt(3) *
                (_reach + Math.Max(point.MaximumMagnitude, nearest.MaximumMagnitude));
        }

        public double? WholeGap(ICurve3d curve, ParameterInterval span)
        {
            // surface_plane_p2.rs::wr455 judges Ellipse and unweighted
            // degree-one BSpline pieces. Its Segment input stays CurveKind::Line
            // through copy and trim. The spline used by the managed boundary
            // solver is internal work and does not change the source kind.
            if (curve is BSplineCurve { Degree: 1, Weights.IsEmpty: true } line)
            {
                var worst = Math.Max(PointGap(line.Evaluate(span.Min)), PointGap(line.Evaluate(span.Max)));
                foreach (var knot in line.Knots)
                    if (span.Contains(knot))
                        worst = Math.Max(worst, PointGap(line.Evaluate(knot)));
                return worst;
            }

            // Circular arcs use radians directly. Elliptical arcs expose the
            // fraction of their sweep and need that angle map for the extrema.
            var lo = span.Min;
            var hi = span.Max;
            Ellipse3d e;
            switch (curve)
            {
                case Circle3d circle:
                    e = new(circle.Frame, circle.Radius, circle.Radius);
                    break;
                case CircularArc3d part:
                    e = new(part.Circle.Frame, part.Circle.Radius, part.Circle.Radius);
                    break;
                case EllipticalArc3d arc:
                    e = arc.Ellipse;
                    lo = arc.StartAngleRadians + span.Min * arc.SweepRadians;
                    hi = arc.StartAngleRadians + span.Max * arc.SweepRadians;
                    break;
                default:
                    return null;
            }
            var a = e.Frame.XAxis.Scale(e.XRadius);
            var b = e.Frame.YAxis.Scale(e.YRadius);
            var shift = e.Frame.Origin.OffsetFrom(_origin);
            var du = Excess(U(shift), U(a), U(b), _box.U);
            var dv = Excess(V(shift), V(a), V(b), _box.V);
            var off = Math.Abs(_normal.Dot(shift)) + Math.Abs(_normal.Dot(a)) + Math.Abs(_normal.Dot(b));
            // The pin adds gamma(64)*reach to both the bound and the rejection
            // threshold for arcs. Compare after cancelling that allowance.
            return du * _su + dv * _sv + off;

            double Excess(double center, double x, double y, ParameterInterval range)
            {
                var r = double.Hypot(x, y);
                var phase = Math.Atan2(y, x);
                double Value(double t) => center + x * Math.Cos(t) + y * Math.Sin(t);
                bool Holds(double t) => t + Math.Tau * Math.Ceiling((lo - t) / Math.Tau) <= hi;
                var least = Holds(phase + Math.PI) ? center - r : Math.Min(Value(lo), Value(hi));
                var greatest = Holds(phase) ? center + r : Math.Max(Value(lo), Value(hi));
                return Math.Max(0, Math.Max(range.Min - least, greatest - range.Max));
            }
        }
    }

    // Inputs from fixtures/surface.plane_p2/{upstream,edge,adv}.json.
    private static IEnumerable<Trial> Authored()
    {
        var box = new Bounds2d(-5, -3, 5, 3);
        var xy = new PlanarSurface3d(default, new(1, 0, 0), new(0, 1, 0));
        var huge = new Bounds2d(-500000, -300000, 500000, 300000);
        var narrow = new Bounds2d(-5, -5e-10, 5, 5e-10);
        Trial Basic(string name, ICurve3d curve, double tol = 1e-6) => new(name, xy, box, box, curve, tol);

        Point3d[] rectangle = [new(-5, -3, 0), new(5, -3, 0), new(5, 3, 0), new(-5, 3, 0)];
        for (var i = 0; i < rectangle.Length; i++)
            yield return Basic($"rect_edge_{i}", new LineSegment3d(rectangle[i], rectangle[(i + 1) % 4]));
        Point3d[] hexagon =
        [
            new(5, 0, 0), new(2.5000000000000004, 4.330127018922193, 0), new(-2.499999999999999, 4.330127018922194, 0),
            new(-5, 6.123233995736766e-16, 0), new(-2.500000000000002, -4.330127018922192, 0), new(2.5000000000000004, -4.330127018922193, 0),
        ];
        for (var i = 0; i < hexagon.Length; i++)
            yield return Basic($"hex_edge_{i}", new LineSegment3d(hexagon[i], hexagon[(i + 1) % 6]));
        yield return Basic("hex_circle_trim", new Circle3d(Frame3d.Identity, 5));
        yield return new("far_rect_trim_width", new(new(0, 1e10, 0), xy.AxisU, xy.AxisV), narrow, narrow,
            new LineSegment3d(new(-5, 1e10 - 1, 0), new(-5, 1e10 + 1, 0)), 1e-6);

        yield return Basic("trim_segment_inside", new LineSegment3d(new(-1, -1, 0), new(1, 1, 0)));
        yield return Basic("trim_segment_outside", new LineSegment3d(new(6, -1, 0), new(7, 1, 0)));
        yield return Basic("trim_segment_through_corners", new LineSegment3d(new(-10, -6, 0), new(10, 6, 0)));
        yield return Basic("trim_segment_off_plane", new LineSegment3d(new(-10, 0, 2), new(10, 0, 2)));
        yield return Basic("trim_segment_piercing", new LineSegment3d(new(0, 0, -2), new(0, 0, 2)));
        yield return Basic("trim_circle_tangent_inside", new Circle3d(Frame3d.Identity, 3));
        yield return Basic("trim_circle_tangent_outside", new Circle3d(Frame3d.Identity.Translate(new(0, 6, 0)), 3));
        yield return Basic("trim_ellipse_arc",
            new EllipticalArc3d(new(Frame3d.Identity.Translate(new(4, 0, 0)), 3, 2), Math.PI / 6, 3 * Math.PI / 2));
        yield return Basic("trim_ellipse_big_tol", FullArc(Frame3d.Identity.Translate(new(4, 0, 0)), 3, 2), 0.5d);
        yield return Basic("trim_bspline_wiggle", new BSplineCurve(3,
            [new(-7, 0, 0), new(-3, 5, 0), new(0, -5, 0), new(3, 5, 0), new(7, 0, 0)],
            [0, 0, 0, 0, 0.5, 1, 1, 1, 1]));
        yield return Basic("trim_bspline_along_edge", new BSplineCurve(2,
            [new(-7, 3, 0), new(0, 3, 0), new(7, 3, 0)],
            [0, 0, 0, 1, 1, 1]));
        yield return Basic("trim_rational_arc", RationalArc(6));
        // Extent1d::from_min_max orders 10° and 5°. Rotating both axes by π
        // represents negative radii in a positive-radius control frame. A zero
        // X direction falls back to Z and parallel directions use a perpendicular Y.
        var negative = Axes(new(3, 0, 0), new(-1, 0, 0), new(0, -1, 0));
        var parallel = Axes(new(3, 0, 0), new(1, 0, 0), new(1, 0, 0));
        var fallback = Axes(new(3, 0, 0), new(0, 0, 1), new(0, 1, 0));
        var tilted = Axes(new(0, 0, .5), new(1, 0, 0), new(0, .6, .8));
        yield return Basic("trim_circle_reversed_domain", new CircularArc3d(new(Frame3d.Identity, 4), Math.PI / 36, Math.PI / 18));
        yield return Basic("trim_circle_negative_radius", new Circle3d(negative, 2));
        yield return Basic("trim_ellipse_parallel_axes", FullArc(parallel, 2, 1));
        yield return Basic("trim_circle_zero_axis", new Circle3d(fallback, 2));
        yield return Basic("trim_circle_tiny", new Circle3d(Frame3d.Identity.Translate(new(5, 0, 0)), 1e-12));
        yield return Basic("adv_tc_bspline_c0_corner", new BSplineCurve(1,
            [new(-8, 0, 0), new(-5, -3, 0), new(0, -3, 0), new(5, 3, 0), new(8, 3, 0)],
            [0, 0, 0.25, 0.5, 0.75, 1, 1]));
        yield return Basic("adv_tc_bspline_dim2", new BSplineCurve(2,
            [new(-8, 0, 0), new(0, 6, 0), new(8, 0, 0)],
            [0, 0, 0, 1, 1, 1]));
        yield return Basic("adv_tc_segment_along_edge_part", new LineSegment3d(new(-8, 3, 0), new(2, 3, 0)));
        yield return Basic("adv_tc_segment_on_edge_exact", new LineSegment3d(new(-5, 3, 0), new(5, 3, 0)));
        yield return Basic("adv_tc_segment_diag_corner_touch", new LineSegment3d(new(3, 5, 0), new(7, 1, 0)));
        yield return Basic("adv_tc_segment_end_on_edge", new LineSegment3d(new(0, 0, 0), new(5, 0, 0)));
        yield return Basic("adv_tc_segment_inside_tiny", new LineSegment3d(new(0, 0, 0), new(1e-7, 0, 0)));
        yield return new("adv_tc_circle_partial_dom", xy, box, new(-2, -1, 4, 2),
            new CircularArc3d(new(Frame3d.Identity, 3), -Math.PI / 2, 200 * Math.PI / 180), 0.000001);
        yield return Basic("adv_tc_ellipse_offplane", FullArc(tilted, 6, 2), 0.001d);
        yield return Basic("adv_tc_circle_corner_pass", new Circle3d(Frame3d.Identity, 5.830951894845301));
        yield return new("adv_tc_bspline_rational_huge", xy, huge, huge,
            RationalArc(600000), 0.1);
        yield return Basic("adv_tc_big_tol", new LineSegment3d(new(-8, 0, 0), new(8, 0, 0)), 3.5d);
        yield return Basic("adv_tc_neg_tol", new LineSegment3d(new(-8, 0, 0), new(8, 0, 0)), -0.000001d);
        yield return Basic("adv_tc_zero_tol", new LineSegment3d(new(-8, 0, 0), new(8, 1, 0)), 0d);
        yield return Basic("adv_tc_zero_tol_circle", new Circle3d(Frame3d.Identity, 4), 0d);
        yield return new("adv_tc_dom_degenerate", xy, box, new(0, -3, 0, 3),
            new LineSegment3d(new(-8, 0, 0), new(8, 0, 0)), 0.000001);

        // CurveIn::cpts stores homogeneous numerators. The public constructor
        // takes Cartesian poles and separate weights, including for dimension 2 at Z=0.
        static BSplineCurve RationalArc(double r)
        {
            var w = Math.Sqrt(.5);
            return new(2, [new(r, 0, 0), new(r / w, r / w, 0), new(0, r, 0)], [0, 0, 0, 1, 1, 1], [1, w, 1]);
        }

        static EllipticalArc3d FullArc(Frame3d frame, double x, double y) => new(new(frame, x, y), 0, Math.Tau);
    }

    private static Frame3d Axes(Point3d center, Vector3d x, Vector3d y) =>
        Frame3d.TryCreate(center, x, y, out var frame) ? frame : throw new InvalidOperationException("Invalid frame.");

    // case.rs::seed_for + surface_plane_p2.rs::gen_case. Each operation has
    // an independent stream, so unrelated operations need only the selector.
    private static Trial? Generate(int index)
    {
        var rng = new CaseStream(index);
        var size = rng.Below(10) switch { 0 => 1e-4, 1 => 1e5, _ => 1d };
        if (rng.Below(20) is < 10 or > 13)
            return null;

        var origin = new Point3d(rng.Coordinate() * size, rng.Coordinate() * size, rng.Coordinate() * size);
        var kind = rng.Below(10);
        Vector3d x, y;
        Bounds2d? owned = null;
        double sx = 1, sy = 1;
        Frame3d position;
        if (kind == 0)
        {
            var n = rng.Direction();
            // The generator chooses its own UV pair on a normal-defined plane.
            // Plane::from_normal instead uses MakeUnitOrthoVectors(null).
            var normal = Unit(n);
            x = Unit(normal.Cross(Math.Abs(normal.X) < .9 ? new(1, 0, 0) : new(0, 1, 0)));
            y = normal.Cross(x);
            if (!Frame3d.TryCreateAxes(n, null, out _, out var first, out var second))
                throw new InvalidOperationException($"Invalid normal in gen{index:D4}.");
            position = Axes(origin, first, second);
        }
        else
        {
            x = rng.Direction();
            Vector3d axis;
            do
                axis = rng.Direction();
            while (x.Cross(axis).LengthSquared < .05);
            y = Unit(x.Cross(axis)).Cross(x);
            if (kind != 1)
            {
                if (rng.Chance(.1))
                    y = y.Add(x.Scale(.01));
                if (rng.Chance(.3))
                    (sx, sy) = (rng.Uniform(.2, 3), rng.Uniform(.2, 3));
                owned = rng.Window(size);
            }
            position = Axes(origin, x, y);
            x = Unit(x);
            y = Unit(y);
        }

        _ = rng.Chance(.5); // building the optional plane net consumes a word
        var plane = new PlanarSurface3d(origin, position.XAxis.Scale(sx), position.YAxis.Scale(sy));
        var chart = owned ?? new Bounds2d(-5, -5, 5, 5);
        var request = rng.Below(4) switch
        {
            0 => chart,
            1 => new Bounds2d(Station(rng.Uniform(0, .4)), Station(rng.Uniform(.6, 1))),
            2 => new Bounds2d(chart.Min.X - 1, chart.Min.Y, chart.Max.X + .5, chart.Max.Y),
            _ => rng.Window(1),
        };
        var off = rng.Chance(.2) ? rng.Uniform(-1, 1) * size : 0;
        var curve = Draw();
        var tolerance = rng.Chance(.5) ? 1e-6 * size :
            rng.Below(6) switch { 0 => 1e-9 * size, 1 => 1e-3 * size, 2 => .5 * size, _ => 1e-6 * size };
        return new($"gen{index:D4}", plane, owned, request, curve, tolerance);

        Point2d Station(double a) => new(chart.Min.X + a * chart.Width, chart.Min.Y + a * chart.Height);

        Point3d Sample()
        {
            var u = rng.Uniform(chart.Min.X - .5 * chart.Width, chart.Max.X + .5 * chart.Width);
            var v = rng.Uniform(chart.Min.Y - .5 * chart.Height, chart.Max.Y + .5 * chart.Height);
            return origin.Along(x, u * sx).Along(y, v * sy).Along(x.Cross(y), off);
        }

        ICurve3d Draw()
        {
            var type = rng.Below(5);
            switch (type)
            {
                case 0 or 1:
                    var a = Sample();
                    var b = Sample();
                    return new LineSegment3d(a, a == b ? b.Along(x, 1) : b);
                case 2:
                    var count = 3 + rng.Below(4);
                    var degree = 1 + rng.Below(Math.Min(3, count - 1));
                    var poles = new Point3d[count];
                    for (var i = 0; i < count; i++)
                        poles[i] = Sample();
                    var knots = new double[count + degree + 1];
                    for (var i = degree + 1; i < count; i++)
                        knots[i] = (i - degree) / (double)(count - degree);
                    Array.Fill(knots, 1d, count, degree + 1);
                    return new BSplineCurve(degree, poles, knots);
                default:
                    var center = Sample();
                    var (sin, cos) = Math.SinCos(rng.Uniform(0, Math.Tau));
                    var axisX = x.Scale(cos).Add(y.Scale(sin));
                    var axisY = x.Scale(-sin).Add(y.Scale(cos));
                    var frame = Axes(center, axisX, rng.Chance(.3) ? axisY.Scale(-1) : axisY);
                    var start = rng.Chance(.5) ? 0 : rng.Uniform(-180, 180);
                    var turns = rng.Chance(.5) ? 360 : rng.Uniform(10, 359);
                    var rx = rng.Uniform(.3, 5) * size;
                    var ry = type == 3 ? rx : rng.Uniform(.3, 5) * size;
                    return new EllipticalArc3d(new(frame, rx, ry), start * Math.PI / 180, turns * Math.PI / 180);
            }
        }
    }

    private static Vector3d Unit(Vector3d v) => v.Divide(Math.Sqrt(v.LengthSquared));

    // goldens/src/rng.rs: FNV-1a unit seed, SplitMix64 and xoshiro256**.
    private sealed class CaseStream
    {
        private ulong _a, _b, _c, _d;

        public CaseStream(int index)
        {
            var seed = 0xcbf29ce484222325UL;
            foreach (var ch in "surface.plane_p2")
                seed = unchecked((seed ^ ch) * 0x100000001b3UL);
            seed = unchecked(seed + (ulong)index);
            (_a, _b, _c, _d) = (Split(), Split(), Split(), Split());

            ulong Split()
            {
                unchecked
                {
                    var z = seed += 0x9e3779b97f4a7c15UL;
                    z = (z ^ (z >> 30)) * 0xbf58476d1ce4e5b9UL;
                    z = (z ^ (z >> 27)) * 0x94d049bb133111ebUL;
                    return z ^ (z >> 31);
                }
            }
        }

        private ulong Next()
        {
            var word = unchecked(BitOperations.RotateLeft(_b * 5, 7) * 9);
            var t = _b << 17;
            _c ^= _a;
            _d ^= _b;
            _b ^= _c;
            _a ^= _d;
            _c ^= t;
            _d = BitOperations.RotateLeft(_d, 45);
            return word;
        }

        public int Below(int count) => (int)(Next() % (uint)count);
        public double Uniform(double low, double high) => low + (high - low) * ((Next() >> 11) / 9007199254740992d);
        public bool Chance(double p) => Uniform(0, 1) < p;
        public double Coordinate() => Chance(.3) ? Below(9) - 4 : Uniform(-10, 10);

        public Vector3d Direction()
        {
            if (Chance(.3))
            {
                var axis = Below(3);
                var sign = Chance(.5) ? 1 : -1;
                return new(axis == 0 ? sign : 0, axis == 1 ? sign : 0, axis == 2 ? sign : 0);
            }
            while (true)
            {
                var v = new Vector3d(Uniform(-1, 1), Uniform(-1, 1), Uniform(-1, 1));
                if (Math.Sqrt(v.LengthSquared) > .2)
                    return Unit(v);
            }
        }

        public Bounds2d Window(double scale)
        {
            var u = Coordinate();
            var v = Coordinate();
            var du = Chance(.05) ? 1e-9 : Uniform(.5, 8);
            var dv = Uniform(.5, 8);
            return new(u * scale, v * scale, (u + du) * scale, (v + dv) * scale);
        }
    }
}
