namespace TedToolkit.Geometry.Tests.SurfaceIntersectionCurve3dTests;

internal sealed class TorusPlaneIntersectionTests
{
    private const double Tolerance = 1e-6;
    private static readonly Bounds2d WholeTorus = new(0, 0, Math.Tau, Math.Tau);
    private static readonly Bounds2d LargePlane = new(-20, -20, 20, 20);

    [Test]
    [Arguments("horizontal")]
    [Arguments("equator")]
    [Arguments("top")]
    [Arguments("axis")]
    [Arguments("window")]
    [Arguments("away")]
    [Arguments("horn")]
    [Arguments("spindle")]
    public async Task Should_match_the_native_circular_sections_and_contacts(string fixture)
    {
        var major = fixture switch { "horn" => 2, "spindle" => 1, _ => 5 };
        var torus = new TorusFaceLabel(Frame3d.Identity, major, 2, 0);
        var plane = fixture switch
        {
            "horizontal" or "window" => Flat(1),
            "top" => Flat(2),
            "axis" => Axial(),
            "away" => Flat(3),
            _ => Flat(0),
        };
        var clip = fixture == "window" ? new Bounds2d(0, 0, 10, 10) : LargePlane;
        var result = SurfaceIntersections.IntersectTorusPlane(torus, WholeTorus, plane, clip);
        var native = await SolidCoreReference.ReadObservations("surface_sections", "TEDTOOLKIT_SURFACE_SECTIONS_SOLIDCORE_REFERENCE");
        var key = $"torus-plane-{fixture}";
        var counts = native[key];
        var curves = result.Curves.ToArray();
        await Assert.That(curves.Length).IsEqualTo((int)counts[0]);
        await Assert.That(curves.Count(piece => piece.IsTangent)).IsEqualTo((int)counts[1]);
        await Assert.That(result.Points.Length).IsEqualTo((int)counts[2]);
        await Assert.That(counts[3]).IsEqualTo(0);
        var available = curves.ToList();
        for (var i = 0; i < counts[0] + counts[2]; i++)
        {
            var samples = native[$"{key}-{i}"];
            var start = ReadPoint(samples, 1);
            if (samples[0] == 2)
            {
                await CheckContact(result, result.Points.ToArray().Single(), plane, start);
                continue;
            }
            var end = ReadPoint(samples, samples.Length - 3);
            var piece = available.MinBy(candidate => EndGap(candidate.Curve, start, end))!;
            available.Remove(piece);
            await Assert.That(piece.IsTangent).IsEqualTo(samples[0] == 1);
            await Close(EndGap(piece.Curve, start, end), 0, 2e-9);
            await Assert.That(piece.Curve.Degree).IsEqualTo(2);
            await Assert.That(piece.TorusParameters.Degree).IsEqualTo(1);
            for (var j = 1; j < samples.Length; j += 3)
            {
                var sample = ReadPoint(samples, j);
                var witness = piece.Curve.SolvePoint(sample, new(SingleResult: true)).Single();
                await Close(witness.Distance, 0, 2e-9);
            }
            await CheckLifts(result, piece, torus, plane, clip);
        }
        if (fixture == "window")
            await Close(curves.Sum(piece => piece.Curve.GetArcLength(relativeTolerance: 1e-10)), 5 * Math.PI, 2e-9);
        if (fixture == "axis")
            await Close(curves.Sum(piece => piece.Curve.GetArcLength(relativeTolerance: 1e-10)), 4 * Math.Tau, 2e-9);
    }

    [Test]
    public async Task Should_clip_a_latitude_on_a_phased_torus_and_a_plane_rectangle()
    {
        var torus = new TorusSurface3d(Frame3d.Identity, 5, 2, .3);
        var plane = Flat(1);
        var clip = new Bounds2d(0, 0, 10, 8);
        var result = SurfaceIntersections.IntersectTorusPlane(torus, new(.45, .1, 1.9, .5), plane, clip);
        var curve = result.Curves.ToArray().Single();
        var radius = 5 + Math.Sqrt(3);
        var start = new Point3d(radius * Math.Cos(.45), radius * Math.Sin(.45), 1);
        await Close(EndGap(curve.Curve, start, new(0, radius, 1)), 0, 1e-10);
        await Close(curve.Curve.GetArcLength(relativeTolerance: 1e-10), radius * (Math.PI / 2 - .45), 1e-9);
        var label = new TorusFaceLabel(torus.Frame, torus.MajorRadius, torus.MinorRadius, torus.TubeStartRadians);
        await CheckLifts(result, curve, label, plane, clip);
    }

    [Test]
    public async Task Should_split_a_meridian_at_the_shifted_tube_seam()
    {
        await Assert.That(Frame3d.TryCreateFromStep(new(4, 3, -2), new(0, 1, 1), new(1, -1, 1), out var frame)).IsTrue();
        var torus = new TorusFaceLabel(frame, 5, 2, .2);
        var plane = new PlanarSurface3d(frame.Origin, frame.YAxis.Scale(2), frame.ZAxis.Add(frame.YAxis.Scale(.25)));
        var clip = new Bounds2d(-10, 0, 10, 10);
        var result = SurfaceIntersections.IntersectTorusPlane(torus, new(1, .4, 2, Math.Tau + .4), plane, clip);
        var curves = result.Curves.ToArray();
        await Assert.That(curves.Length).IsEqualTo(2);
        await Close(curves.Sum(piece => piece.Curve.GetArcLength(relativeTolerance: 1e-10)), Math.Tau, 1e-9);
        foreach (var curve in curves)
            await CheckLifts(result, curve, torus, plane, clip);

        var seam = frame.Origin.Along(frame.YAxis, 5 + 2 * Math.Cos(.6)).Along(frame.ZAxis, 2 * Math.Sin(.6));
        var ends = curves.SelectMany(piece => new[] { piece.Curve.Evaluate(piece.Curve.DomainStart), piece.Curve.Evaluate(piece.Curve.DomainEnd) });
        await Assert.That(ends.Count(point => point.OffsetFrom(seam).Length < 1e-10)).IsEqualTo(2);
    }

    [Test]
    public async Task Should_keep_the_spindle_pole_as_one_contact_and_its_other_sheet_as_a_circle()
    {
        var torus = new TorusFaceLabel(Frame3d.Identity, 1, 2, 0);
        var height = Math.Sqrt(3);
        var plane = Flat(height);
        var result = SurfaceIntersections.IntersectTorusPlane(torus, WholeTorus, plane, LargePlane);
        var curve = result.Curves.ToArray().Single();
        await Close(curve.Curve.GetArcLength(relativeTolerance: 1e-10), 2 * Math.Tau, 1e-9);
        await CheckLifts(result, curve, torus, plane, LargePlane);
        await CheckContact(result, result.Points.ToArray().Single(), plane, new(0, 0, height));
    }

    [Test]
    public async Task Should_certify_the_plane_lift_of_a_near_tangent_latitude()
    {
        var torus = new TorusFaceLabel(Frame3d.Identity, 5, 2, 0);
        const double gap = .4e-6;
        var plane = Flat(2 + gap);
        var result = SurfaceIntersections.IntersectTorusPlane(torus, WholeTorus, plane, LargePlane);
        var curve = result.Curves.ToArray().Single();
        await Assert.That(curve.IsTangent).IsTrue();
        await Close(curve.PlaneLiftDeviationBound, gap, 1e-12);
        await CheckLifts(result, curve, torus, plane, LargePlane);
    }

    [Test]
    public async Task Should_keep_an_isolated_contact_with_the_plane_window()
    {
        var torus = new TorusFaceLabel(Frame3d.Identity, 5, 2, 0);
        var plane = Flat(0);
        var result = SurfaceIntersections.IntersectTorusPlane(torus, WholeTorus, plane, new(7, -3, 10, 3));
        await Assert.That(result.Curves.Length).IsEqualTo(0);
        await CheckContact(result, result.Points.ToArray().Single(), plane, new(7, 0, 0));
    }

    [Test]
    [Arguments(true)]
    [Arguments(false)]
    public async Task Should_classify_an_oblique_plane_beyond_the_torus_support(bool near)
    {
        var torus = new TorusFaceLabel(Frame3d.Identity, 5, 2, 0);
        var contact = new Point3d(6.2, 0, 1.6);
        var gap = near ? .4e-6 : 1;
        var origin = contact.Along(new Vector3d(.6, 0, .8), gap);
        var plane = new PlanarSurface3d(origin, new(.8, 0, -.6), new(0, 1, 0));
        var result = SurfaceIntersections.IntersectTorusPlane(torus, WholeTorus, plane, LargePlane);
        await Assert.That(result.Curves.Length).IsEqualTo(0);
        if (!near)
            await Assert.That(result.Points.Length).IsEqualTo(0);
        else
        {
            var point = result.Points.ToArray().Single();
            await Close(point.Point.OffsetFrom(contact).Length, 0, 1e-10);
            await Close(plane.Evaluate(point.SecondParameters.X, point.SecondParameters.Y).OffsetFrom(point.Point).Length, gap, 1e-11);
            var otherSector = new Bounds2d(.5, 0, 1, Math.Tau);
            var clipped = SurfaceIntersections.IntersectTorusPlane(torus, otherSector, plane, LargePlane);
            await Assert.That(clipped.Points.Length).IsEqualTo(0);
        }
    }

    [Test]
    [Arguments("oblique", 2)]
    [Arguments("offset-axial", 2)]
    [Arguments("steep", 2)]
    [Arguments("oblique-window", 3)]
    [Arguments("villarceau", 1)]
    [Arguments("polar-window", 2)]
    public async Task Should_cover_the_native_general_intersection_and_preserve_its_components(string fixture, int components)
    {
        var torus = new TorusFaceLabel(Frame3d.Identity, fixture == "polar-window" ? 1 : 5, 2, 0);
        var plane = fixture switch
        {
            "offset-axial" => new PlanarSurface3d(new(1, 0, 0), new(0, 1, 0), new(0, 0, 1)),
            "steep" => Sloped(new(0, 0, 1), 1.5),
            "villarceau" => Sloped(default, 2 / Math.Sqrt(21)),
            "polar-window" => Sloped(new(0, 0, 1.6), .1),
            _ => Sloped(default, .125),
        };
        var clip = fixture == "oblique-window" ? new Bounds2d(-3, -2, 7, 8) : LargePlane;
        var hit = SurfaceIntersections.IntersectTorusPlane(torus, WholeTorus, plane, clip);
        var pieces = hit.Curves.ToArray();
        await Assert.That(CountComponents(pieces)).IsEqualTo(components);
        await Assert.That(hit.Points.Length).IsEqualTo(0);
        foreach (var piece in pieces)
        {
            await Assert.That(piece.Curve.Degree).IsEqualTo(12);
            await Assert.That(piece.TorusParameters.Degree).IsEqualTo(3);
            await CheckLifts(hit, piece, torus, plane, clip);
            if (fixture == "villarceau")
                await CheckVillarceauCircles(piece);
        }

        var native = await SolidCoreReference.ReadObservations("surface_sections", "TEDTOOLKIT_SURFACE_SECTIONS_SOLIDCORE_REFERENCE");
        var key = $"torus-plane-{fixture}";
        var counts = native[key];
        await Assert.That(counts[3]).IsEqualTo(1);
        for (var i = 0; i < counts[0] + counts[2]; i++)
        {
            var data = native[$"{key}-{i}"];
            for (var j = 1; j < data.Length; j += 3)
                await Close(SectionDistance(pieces, ReadPoint(data, j), torus.MajorRadius < torus.MinorRadius), 0, 3e-5);
        }
    }

    [Test]
    public async Task Should_keep_one_isolated_contact_where_an_oblique_section_touches_the_plane_window()
    {
        var torus = new TorusFaceLabel(Frame3d.Identity, 5, 2, 0);
        var plane = Sloped(default, .125);
        var result = SurfaceIntersections.IntersectTorusPlane(torus, WholeTorus, plane, new(-2, 7, 2, 8));
        await Assert.That(result.Curves.Length).IsEqualTo(0);
        await CheckContact(result, result.Points.ToArray().Single(), plane, new(0, 7, 0));
    }

    [Test]
    public async Task Should_find_a_repeated_quartic_root_at_a_rotated_plane_edge()
    {
        var torus = new TorusFaceLabel(Frame3d.Identity, 5, 2, 0);
        var basePlane = Sloped(default, 2 / Math.Sqrt(21));
        var (sin, cos) = Math.SinCos(.3);
        var plane = new PlanarSurface3d(default, basePlane.AxisU.Scale(cos).Add(basePlane.AxisV.Scale(sin)),
            basePlane.AxisV.Scale(cos).Add(basePlane.AxisU.Scale(-sin)));
        var height = 5 + 2 * cos;
        var clip = new Bounds2d(-10, height, 10, 10);
        var hit = SurfaceIntersections.IntersectTorusPlane(torus, WholeTorus, plane, clip);
        await Assert.That(hit.Curves.Length).IsEqualTo(0);
        await CheckContact(hit, hit.Points.ToArray().Single(), plane, plane.Evaluate(2 * sin, height));
    }

    [Test]
    public async Task Should_keep_the_oblique_horn_pole_as_one_isolated_contact()
    {
        var torus = new TorusFaceLabel(Frame3d.Identity, 2, 2, .3);
        var plane = Sloped(default, .125);
        var hit = SurfaceIntersections.IntersectTorusPlane(torus, WholeTorus, plane, LargePlane);
        await CheckContact(hit, hit.Points.ToArray().Single(), plane, default);
        var pieces = hit.Curves.ToArray();
        await Assert.That(CountComponents(pieces)).IsEqualTo(1);
        foreach (var piece in pieces)
            await CheckLifts(hit, piece, torus, plane, LargePlane);
    }

    [Test]
    public async Task Should_clip_an_oblique_branch_in_a_partial_phased_torus_chart()
    {
        var torus = new TorusFaceLabel(Frame3d.Identity, 5, 2, .2);
        var plane = Sloped(default, .125);
        var clip = new Bounds2d(0, 3, 15, 8);
        var domain = new Bounds2d(.1, -.1, 1.2, .15);
        var hit = SurfaceIntersections.IntersectTorusPlane(torus, domain, plane, clip);
        var piece = hit.Curves.ToArray().Single();
        await CheckLifts(hit, piece, torus, plane, clip);
        var radiusAtTubeEnd = 5 + 2 * Math.Cos(.35);
        var x = 2 * Math.Sin(.35) / .125;
        var edge = new Point3d(x, Math.Sqrt(radiusAtTubeEnd * radiusAtTubeEnd - x * x), 2 * Math.Sin(.35));
        var last = piece.TorusParameters.Evaluate(piece.TorusParameters.DomainEnd);
        await Close(piece.Curve.Evaluate(piece.Curve.DomainStart).OffsetFrom(edge).Length, 0, 2e-9);
        await Close(last.X, hit.Torus.ModeledDomain.U.Max, 1e-12);
    }

    [Test]
    [Arguments("front", 0d)]
    [Arguments("back", 16d)]
    public async Task Should_match_both_native_end_ribs_of_a_concave_toroidal_round(string end, double y)
    {
        if (!Frame3d.TryCreate(new(40, 8, 12), new(0, 1, 0), new(-1, 0, 0), out var frame))
            throw new InvalidOperationException("The fixture torus has no frame.");
        var torus = new TorusFaceLabel(frame, 10, 2, Math.PI);
        var plane = new PlanarSurface3d(new(34, y, 10), new(1, 0, 0), new(0, 0, 1));
        var bounds = new Bounds2d(-1, -1, 7, 3);
        var hit = SurfaceIntersections.IntersectTorusPlane(torus, new(0, 0, Math.PI, Math.PI / 2), plane, bounds, 2.5e-9);
        await Assert.That(hit.Points.Length).IsEqualTo(0);
        var piece = hit.Curves.ToArray().Single();
        await CheckLifts(hit, piece, torus, plane, bounds);
        await Close(EndGap(piece.Curve, new(40, y, 12), new(34, y, 10)), 0, 1e-8);
        var native = await SolidCoreReference.ReadObservations("tangent_end_round", "TEDTOOLKIT_TANGENT_END_ROUND_SOLIDCORE_REFERENCE");
        var row = native[$"concave-{end}-rib"];
        for (var i = 0; i < row.Length; i += 3)
        {
            var drop = piece.Curve.SolvePoint(ReadPoint(row, i), new(SingleResult: true)).Single();
            await Close(drop.Distance, 0, 2e-7);
        }
    }

    [Test]
    [Arguments(.45, .2, 1e-6, 0d)]
    [Arguments(.45, .2, 1e-6, .05)]
    [Arguments(.45, .2, 1e-6, .64)]
    [Arguments(12.5, 2d, 1e-5, 0d)]
    [Arguments(12.5, 2d, 1e-5, .05)]
    [Arguments(12.5, 2d, 1e-5, .64)]
    public async Task Should_keep_one_torus_rib_at_a_shallow_axial_crossing(double radius, double roundRadius,
        double tolerance, double angleDegrees)
    {
        // tangent_end_rib.rs::a_round_rib_at_a_shallow_transverse_crossing_certifies_cleanly.
        // Clip to positive X to select the native rib's branch between its two rail endpoints.
        var (torus, domain, plane) = ReadTransverseRound(radius, roundRadius, angleDegrees);
        var clip = new Bounds2d(0, -roundRadius - .5 * radius, torus.MajorRadius + .5 * radius, .5 * radius);
        var hit = SurfaceIntersections.IntersectTorusPlane(torus, domain, plane, clip, tolerance);
        await Assert.That(hit.Curves.Length).IsEqualTo(1);
        await Assert.That(hit.Points.Length).IsEqualTo(0);
        var rib = hit.Curves.ToArray().Single();
        await Assert.That(rib.TorusParameters.ControlPoints.Length).IsLessThanOrEqualTo(97);
        await CheckLifts(hit, rib, torus, plane, clip, tolerance);

        var y = plane.Origin.Y;
        var theta = angleDegrees * (Math.PI / 180);
        var start = new Point3d(radius * Math.Sin(theta), y, -roundRadius);
        var end = new Point3d(Math.Sqrt((torus.MajorRadius - y) * (torus.MajorRadius + y)), y, 0);
        await Close(EndGap(rib.Curve, start, end), 0, 1e-8);
        for (var i = 1; i < 16; i++)
        {
            var t = double.Lerp(rib.Curve.DomainStart, rib.Curve.DomainEnd, i / 16d);
            var uv = rib.TorusParameters.Evaluate(t);
            var meridian = hit.Torus.Spline.Evaluate(hit.Torus.ModeledDomain.U.Min, uv.Y);
            var rho = double.Hypot(meridian.X, meridian.Y);
            var exact = new Point3d(Math.Sqrt(Math.Max(0, (rho - y) * (rho + y))), y, meridian.Z);
            await Close(rib.Curve.Evaluate(t).OffsetFrom(exact).Length, 0, tolerance);
        }
    }

    [Test]
    public async Task Should_keep_a_short_axial_section_between_distinct_clip_edges()
    {
        var (torus, domain, plane) = ReadTransverseRound(.45, .2, .64);
        const double left = .2;
        const double right = left + 5e-8;
        var clip = new Bounds2d(left, -.425, right, .225);
        var hit = SurfaceIntersections.IntersectTorusPlane(torus, domain, plane, clip);
        var rib = hit.Curves.ToArray().Single();
        var first = rib.Curve.Evaluate(rib.Curve.DomainStart);
        var last = rib.Curve.Evaluate(rib.Curve.DomainEnd);
        await Close(Math.Min(first.X, last.X), left, 1e-12);
        await Close(Math.Max(first.X, last.X), right, 1e-12);
        await CheckLifts(hit, rib, torus, plane, clip);
    }

    private static (TorusFaceLabel Torus, Bounds2d Domain, PlanarSurface3d Plane) ReadTransverseRound(
        double radius, double roundRadius, double angleDegrees)
    {
        var frame = Frame3d.Identity.Translate(new(0, 0, -roundRadius));
        var torus = new TorusFaceLabel(frame, radius + roundRadius, roundRadius, Math.PI / 2);
        var domain = new Bounds2d(Math.PI / 18, 0, 5 * Math.PI / 9, Math.PI / 2);
        var y = radius * Math.Cos(angleDegrees * (Math.PI / 180));
        return (torus, domain, new(new(0, y, 0), new(1, 0, 0), new(0, 0, 1)));
    }

    private static PlanarSurface3d Flat(double height) => new(new(0, 0, height), new(1, 0, 0), new(0, 1, 0));
    private static PlanarSurface3d Axial() => new(default, new(0, 1, 0), new(0, 0, 1));
    private static PlanarSurface3d Sloped(Point3d origin, double slope)
    {
        var length = double.Hypot(1, slope);
        return new(origin, new(1 / length, 0, slope / length), new(0, 1, 0));
    }

    private static double SectionDistance(TorusPlaneIntersectionCurve[] pieces, Point3d reference, bool signed)
    {
        var angle = Math.Atan2(reference.Y, reference.X);
        if (angle < 0)
            angle += Math.Tau;
        var best = AtSweep(angle);
        if (signed)
            best = Math.Min(best, AtSweep((angle + Math.PI) % Math.Tau));
        if (best <= 3e-5)
            return best;
        // Sweep is poorly conditioned near a turn. Compare geometric distance there.
        return pieces.Min(piece => piece.Curve.SolvePoint(reference, new(SingleResult: true)).Single().Distance);

        double AtSweep(double sweep)
        {
            if (sweep <= 1e-7 || sweep >= Math.Tau - 1e-7)
                return Math.Min(AtParameter(0), AtParameter(4));
            return AtParameter(ConicSplineForm.ParameterAtAngle(sweep));
        }

        double AtParameter(double u)
        {
            var distance = double.PositiveInfinity;
            foreach (var piece in pieces)
            {
                var trim = piece.TorusParameters;
                var (first, last) = (trim.DomainStart, trim.DomainEnd);
                var a = trim.Evaluate(first).X;
                var b = trim.Evaluate(last).X;
                if (u < a - 5e-6 || u > b + 5e-6)
                    continue;
                for (var j = 0; j < 52; j++)
                {
                    var mid = first + (last - first) / 2;
                    if (trim.Evaluate(mid).X < u)
                        first = mid;
                    else
                        last = mid;
                }
                var point = piece.Curve.Evaluate(first + (last - first) / 2);
                distance = Math.Min(distance, point.OffsetFrom(reference).Length);
            }
            return distance;
        }
    }

    private static int CountComponents(TorusPlaneIntersectionCurve[] pieces)
    {
        var ends = Array.ConvertAll(pieces, piece => (piece.Curve.ControlPoints[0], piece.Curve.ControlPoints[^1]));
        var remaining = Enumerable.Range(0, pieces.Length).ToHashSet();
        var components = 0;
        while (remaining.Count > 0)
        {
            components++;
            var first = remaining.First();
            var queue = new Queue<int>();
            queue.Enqueue(first);
            remaining.Remove(first);
            while (queue.TryDequeue(out var i))
            {
                var (a, b) = ends[i];
                foreach (var j in remaining.ToArray())
                {
                    var (c, d) = ends[j];
                    if (Gap(a, c) && Gap(a, d) && Gap(b, c) && Gap(b, d))
                        continue;
                    remaining.Remove(j);
                    queue.Enqueue(j);
                }
            }
        }
        return components;

        static bool Gap(Point3d a, Point3d b) => a.OffsetFrom(b).Length > 3e-6;
    }

    private static async Task CheckVillarceauCircles(TorusPlaneIntersectionCurve piece)
    {
        var interval = new ParameterInterval(piece.Curve.DomainStart, piece.Curve.DomainEnd);
        for (var i = 0; i <= 64; i++)
        {
            var point = piece.PlaneParameters.Evaluate(interval.Evaluate(i / 64d));
            var first = double.Hypot(point.X, point.Y - 2);
            var second = double.Hypot(point.X, point.Y + 2);
            await Close(Math.Min(Math.Abs(first - 5), Math.Abs(second - 5)), 0, 2e-6);
        }
    }

    private static async Task CheckLifts(TorusPlaneIntersection result, TorusPlaneIntersectionCurve curve, TorusFaceLabel torus,
        PlanarSurface3d plane, Bounds2d rectangle, double requestedTolerance = Tolerance)
    {
        var range = new ParameterInterval(curve.Curve.DomainStart, curve.Curve.DomainEnd);
        await Assert.That(new ParameterInterval(curve.TorusParameters.DomainStart, curve.TorusParameters.DomainEnd)).IsEqualTo(range);
        await Assert.That(new ParameterInterval(curve.PlaneParameters.DomainStart, curve.PlaneParameters.DomainEnd)).IsEqualTo(range);
        await Assert.That(curve.PlaneLiftDeviationBound).IsLessThanOrEqualTo(requestedTolerance);
        await Assert.That(curve.TorusLiftDeviationBound).IsLessThanOrEqualTo(requestedTolerance);
        for (var i = 0; i <= 128; i++)
        {
            var t = range.Evaluate(i / 128d);
            var point = curve.Curve.Evaluate(t);
            var torusUv = curve.TorusParameters.Evaluate(t);
            var planeUv = curve.PlaneParameters.Evaluate(t);
            var local = torus.Frame.ToLocal(point);
            var radial = double.Hypot(local.X, local.Y);
            var positive = double.Hypot(radial - torus.MajorRadius, local.Z);
            var negative = double.Hypot(radial + torus.MajorRadius, local.Z);
            await Assert.That(Math.Min(Math.Abs(positive - torus.MinorRadius), Math.Abs(negative - torus.MinorRadius)))
                .IsLessThanOrEqualTo(1e-10);
            var p = result.Torus.ModeledDomain.Clamp(new Point2d(torusUv.X, torusUv.Y));
            var q = rectangle.Clamp(new Point2d(planeUv.X, planeUv.Y));
            await Close(double.Hypot(torusUv.X - p.X, torusUv.Y - p.Y), 0, 1e-10);
            await Close(double.Hypot(planeUv.X - q.X, planeUv.Y - q.Y), 0, 1e-10);
            await Close(result.Torus.Spline.Evaluate(p.X, p.Y).OffsetFrom(point).Length, 0, curve.TorusLiftDeviationBound + 1e-11);
            await Close(plane.Evaluate(q.X, q.Y).OffsetFrom(point).Length, 0, curve.PlaneLiftDeviationBound + 1e-11);
        }
    }

    private static async Task CheckContact(TorusPlaneIntersection result, SurfaceIntersectionSample sample, PlanarSurface3d plane, Point3d expected)
    {
        await Close(sample.Point.OffsetFrom(expected).Length, 0, 1e-10);
        await Close(result.Torus.Spline.Evaluate(sample.FirstParameters.X, sample.FirstParameters.Y).OffsetFrom(sample.Point).Length, 0, 1e-10);
        await Close(plane.Evaluate(sample.SecondParameters.X, sample.SecondParameters.Y).OffsetFrom(sample.Point).Length, 0, 1e-10);
    }

    private static double EndGap(BSplineCurve curve, Point3d start, Point3d end)
    {
        var a = curve.Evaluate(curve.DomainStart);
        var b = curve.Evaluate(curve.DomainEnd);
        return Math.Min(a.OffsetFrom(start).Length + b.OffsetFrom(end).Length,
            a.OffsetFrom(end).Length + b.OffsetFrom(start).Length);
    }

    private static Point3d ReadPoint(double[] values, int index) => new(values[index], values[index + 1], values[index + 2]);

    private static async Task Close(double actual, double expected, double tolerance) =>
        await Assert.That(Math.Abs(actual - expected)).IsLessThanOrEqualTo(tolerance);
}
