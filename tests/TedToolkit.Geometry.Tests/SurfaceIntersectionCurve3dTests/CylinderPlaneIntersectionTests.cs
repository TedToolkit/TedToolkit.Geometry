using TedToolkit.Geometry.Convert;

namespace TedToolkit.Geometry.Tests.SurfaceIntersectionCurve3dTests;

internal sealed class CylinderPlaneIntersectionTests
{
    private const double Tolerance = 1e-6;
    private static readonly CylinderSurface3d Cylinder = new(Frame3d.Identity, 3);
    private static readonly Bounds2d WholeCylinder = new(0, 0, Math.Tau, 12);
    private static readonly Bounds2d LargePlane = new(-20, -20, 20, 20);

    /// <summary>Matches the pinned conic after reparameterizing, reversing, or swapping the cylinder chart.</summary>
    [Test]
    [Arguments("transverse", "authored", true)]
    [Arguments("oblique", "authored", true)]
    [Arguments("oblique", "reversed", false)]
    [Arguments("oblique", "swapped", true)]
    public async Task Should_keep_the_native_conic_and_lift_both_uv_curves_in_the_authored_chart(
        string fixture, string chart, bool cylinderFirst)
    {
        var plane = new PlanarSurface3d(new(0, 0, 5), new(1, 0, fixture == "oblique" ? .5 : 0), new(0, 1, 0));
        var face = CreateCylinderSheet(chart).GetFace(new(0));
        var bounds = face.Surface.ActiveSurfaceBounds;
        var native = await SolidCoreReference.ReadObservations("imprint_end_continuation", "TEDTOOLKIT_IMPRINT_END_CONTINUATION_REFERENCE");
        var shape = native[fixture == "oblique" ? "cylinder-ellipse-discovery" : "cylinder-circle-discovery"];
        var samples = (await SolidCoreReference.ReadObservations("surface_sections", "TEDTOOLKIT_SURFACE_SECTIONS_SOLIDCORE_REFERENCE"))
            [$"cylinder-plane-{fixture}-0"];

        var hit = SurfaceIntersections.IntersectLabeledCylinderPlane(face, bounds, plane, LargePlane, Tolerance, cylinderFirst, default);

        await Assert.That(hit).IsNotNull();
        var section = hit!.Curves.ToArray().Single();
        if (shape[0] == 1)
            await Assert.That(hit.ConicSupport is Circle3d).IsTrue();
        else
            await Assert.That(hit.ConicSupport is Ellipse3d).IsTrue();
        var conic = ConicSectionForm.FromSpline(hit.ConicSupport!, section.Curve);
        await Assert.That(conic.HasValue).IsTrue();
        var authored = conic!.Value;
        await Close(authored.XRadius, shape[1], 1e-12);
        await Close(authored.YRadius, shape[2], 1e-12);
        await Close(authored.Frame.Origin.OffsetFrom(new(shape[3], shape[4], shape[5])).Length, 0, 1e-12);
        await Assert.That(authored.IsReversed).IsEqualTo(chart == "reversed");
        for (var i = 1; i < samples.Length; i += 3)
        {
            var point = ReadPoint(samples, i);
            await Close(section.Curve.SolvePoint(point, new(SingleResult: true)).Single().Distance, 0, 2e-9);
        }
        var cylinderUv = cylinderFirst ? section.FirstParameters : section.SecondParameters;
        var planeUv = cylinderFirst ? section.SecondParameters : section.FirstParameters;
        var cylinderBound = cylinderFirst ? section.FirstLiftDeviationBound : section.SecondLiftDeviationBound;
        for (var i = 0; i <= 16; i++)
        {
            var t = double.Lerp(section.Curve.DomainStart, section.Curve.DomainEnd, i / 16d);
            var point = section.Curve.Evaluate(t);
            var uv = cylinderUv.Evaluate(t);
            var p = planeUv.Evaluate(t);
            await Close(face.Surface.Evaluate(bounds.U.Clamp(uv.X), bounds.V.Clamp(uv.Y)).OffsetFrom(point).Length, 0, cylinderBound);
            await Close(plane.Evaluate(p.X, p.Y).OffsetFrom(point).Length, 0, 2e-11);
            await Close(chart == "swapped" ? uv.Y : uv.X, t, 2e-12);
        }
    }

    /// <summary>Discovers a clipped oblique ellipse and preserves its label and trim parameters through Record exchange.</summary>
    [Test]
    public async Task Should_imprint_a_discovered_cylinder_plane_ellipse_with_its_analytic_label()
    {
        var cylinder = CreateCylinderSheet("swapped");
        var support = new PlanarSurface3d(new(0, 0, 5), new(1, 0, .5), new(0, 1, 0));
        var plane = BrepPrimitives.CreatePlanarRectangle(support, new Bounds2d(-1, 1, 2, 5));
        var graph = new ProtoTopologyManager(.02, Tolerance);
        var face = new BrepFaceId(0);
        var found = graph.IntersectFacePair((cylinder, face), (plane, face), Tolerance);
        var id = found.Edges.ToArray().Single();
        await Assert.That(graph.GetEdge(id).Definition!.Value.Conic.HasValue).IsTrue();

        var (first, second) = graph.ImprintFaceSections(cylinder, plane, [id]);

        await Check(first, false);
        await Check(second, true);

        async Task Check(ProtoFaceSectionImprint imprint, bool other)
        {
            var edgeId = imprint.Edges[(id, other)];
            var record = BrepConverter.ToRecordWithRadialUses(imprint.Body);
            record.ValidateTopology(requireMatchingTrimParameters: true);
            var restored = BrepConverter.ToKernel(record).GetEdge(edgeId);
            await Assert.That(restored.CurveLabel is Ellipse3d).IsTrue();
            var ellipse = (Ellipse3d)restored.CurveLabel!;
            await Close(ellipse.XRadius, 3 * Math.Sqrt(1.25), 1e-12);
            await Close(ellipse.YRadius, 3, 1e-12);
            var ends = new[] { restored.Curve.Evaluate(restored.Interval.Min), restored.Curve.Evaluate(restored.Interval.Max) };
            await Close(ends.Min(p => p.X), -1, 1e-10);
            await Close(ends.Max(p => p.X), 2, 1e-10);
        }
    }

    /// <summary>Refuses a cylinder label when the authored ring departs from its claimed radius.</summary>
    [Test]
    public async Task Should_refuse_the_exact_section_for_a_displaced_cylinder_ring()
    {
        var label = new CylinderFaceLabel(Frame3d.Identity, 3);
        var spline = SurfaceSplineForm.Create(label, WholeCylinder).Spline;
        var controls = spline.ControlPoints.ToArray();
        controls[2] = controls[2].Along(new(0, .01, 0), 1);
        controls[3] = controls[3].Along(new(0, .01, 0), 1);
        var changed = new BSplineSurface(spline.DegreeU, spline.DegreeV, controls, spline.KnotsU, spline.KnotsV, spline.Weights);
        var sheet = BrepPrimitives.CreateSurfaceSheetCore(changed, null, label, Tolerance, false, null, out _);
        var plane = new PlanarSurface3d(new(0, 0, 5), new(1, 0, .5), new(0, 1, 0));

        var hit = SurfaceIntersections.IntersectLabeledCylinderPlane(sheet.GetFace(new(0)), changed.ActiveSurfaceBounds,
            plane, LargePlane, Tolerance, cylinderFirst: true, default);

        await Assert.That(hit).IsNull();
    }

    private static Brep CreateCylinderSheet(string chart)
    {
        var label = new CylinderFaceLabel(Frame3d.Identity, 3);
        var form = SurfaceSplineForm.Create(label, WholeCylinder);
        var geometry = chart switch
        {
            "swapped" => form.Spline.ReverseV().SwapUV().Reparameterize(new Bounds2d(-8, 2, 6, 11)),
            "reversed" => form.Spline.ReverseU().Reparameterize(new Bounds2d(4, -10, 14, 26)),
            _ => form.Spline,
        };
        return BrepPrimitives.CreateSurfaceSheetCore(geometry, null, label, Tolerance, false, null, out _);
    }

    [Test]
    [Arguments("transverse")]
    [Arguments("oblique")]
    [Arguments("height-clip")]
    [Arguments("parallel")]
    [Arguments("tangent")]
    [Arguments("disjoint")]
    public async Task Should_match_native_bounded_section_geometry(string fixture)
    {
        var plane = fixture switch
        {
            "transverse" => new PlanarSurface3d(new(0, 0, 5), new(1, 0, 0), new(0, 1, 0)),
            "oblique" => new PlanarSurface3d(new(0, 0, 5), new(1, 0, .5), new(0, 1, 0)),
            "height-clip" => new PlanarSurface3d(new(0, 0, .5), new(1, 0, .5), new(0, 1, 0)),
            "parallel" => ParallelPlane(1),
            "tangent" => ParallelPlane(3),
            _ => ParallelPlane(4),
        };
        var result = SurfaceIntersections.IntersectCylinderPlane(Cylinder, WholeCylinder, plane, LargePlane);
        var observations = await SolidCoreReference.ReadObservations("surface_sections", "TEDTOOLKIT_SURFACE_SECTIONS_SOLIDCORE_REFERENCE");
        var key = $"cylinder-plane-{fixture}";
        var count = observations[key];
        var curves = result.Curves.ToArray();
        await Assert.That(curves.Length).IsEqualTo((int)count[0]);
        await Assert.That(curves.Count(piece => piece.IsTangent)).IsEqualTo((int)count[1]);
        await Assert.That(result.Points.Length).IsEqualTo(0);
        var available = curves.ToList();
        for (var i = 0; i < curves.Length; i++)
        {
            var samples = observations[$"{key}-{i}"];
            var start = ReadPoint(samples, 1);
            var end = ReadPoint(samples, samples.Length - 3);
            var piece = available.MinBy(candidate => EndGap(candidate.Curve, start, end))!;
            available.Remove(piece);
            await Assert.That(piece.IsTangent).IsEqualTo(samples[0] == 1);
            await Close(EndGap(piece.Curve, start, end), 0, 2e-10);
            for (var j = 1; j < samples.Length; j += 3)
            {
                var nativePoint = ReadPoint(samples, j);
                var witness = piece.Curve.SolvePoint(nativePoint, new(SingleResult: true)).Single();
                await Close(witness.Distance, 0, 2e-9);
            }
            await CheckLifts(result, piece, Cylinder, plane, LargePlane);
        }
        if (fixture == "transverse")
            await Close(curves.Single().Curve.GetArcLength(relativeTolerance: 1e-10), 3 * Math.Tau, 2e-9);
        if (fixture is "parallel" or "tangent")
            await Close(curves.Sum(piece => piece.Curve.GetArcLength()), curves.Length * 12, 1e-10);
    }

    [Test]
    [Arguments(0d)]
    [Arguments(15d)]
    [Arguments(30d)]
    [Arguments(45d)]
    public async Task Should_lift_the_wr680_cylinder_plane_sections_at_roundoff(double tiltDegrees)
    {
        var (sine, cosine) = Math.SinCos(tiltDegrees * Math.PI / 180);
        await Assert.That(Frame3d.TryCreate(new(4, -5, 9), new(1, 0, 0), new(0, cosine, sine), out var frame)).IsTrue();
        var cylinder = new CylinderSurface3d(frame, 3);
        var plane = new PlanarSurface3d(frame.Origin, new(1.5, 0, 0), new(.25, 2, 0));
        var hit = SurfaceIntersections.IntersectCylinderPlane(cylinder, new(.27, -10, Math.Tau + .27, 15), plane, LargePlane);
        var section = hit.Curves.ToArray().Single();
        await Assert.That(section.Curve.Degree).IsEqualTo(2);
        await Assert.That(section.CylinderParameters.Degree).IsEqualTo(tiltDegrees == 0 ? 1 : 3);
        await Assert.That(section.IsTangent).IsFalse();
        await CheckLifts(hit, section, cylinder, plane, LargePlane);
        var crest = new Point3d(frame.Origin.X, frame.Origin.Y + 3 / cosine, frame.Origin.Z);
        var observed = section.Curve.SolvePoint(crest, new(SingleResult: true)).Single();
        await Close(observed.Distance, 0, 2e-10);
    }

    [Test]
    public async Task Should_clip_an_oblique_section_to_both_rectangles()
    {
        var plane = new PlanarSurface3d(new(0, 0, 5), new(1, 0, .5), new(0, 1, 0));
        var chart = new Bounds2d(.3, 0, 2.7, 12);
        var rectangle = new Bounds2d(-1, 0, 4, 4);
        var result = SurfaceIntersections.IntersectCylinderPlane(Cylinder, chart, plane, rectangle);
        var curve = result.Curves.ToArray().Single();
        await Close(curve.Curve.Evaluate(curve.Curve.DomainStart).OffsetFrom(Cylinder.Evaluate(.3, 5 + 1.5 * Math.Cos(.3))).Length, 0, 1e-10);
        await Close(curve.Curve.Evaluate(curve.Curve.DomainEnd).OffsetFrom(new(-1, Math.Sqrt(8), 4.5)).Length, 0, 1e-10);
        await CheckLifts(result, curve, Cylinder, plane, rectangle);
    }

    [Test]
    public async Task Should_clip_a_generator_to_the_plane_window_and_cylinder_sweep()
    {
        var plane = ParallelPlane(1);
        var chart = new Bounds2d(0, 0, Math.PI, 12);
        var rectangle = new Bounds2d(2, 2, 4, 7);
        var result = SurfaceIntersections.IntersectCylinderPlane(Cylinder, chart, plane, rectangle);
        var curve = result.Curves.ToArray().Single();
        await Close(curve.Curve.GetArcLength(), 5, 1e-11);
        await Close(curve.Curve.Evaluate(curve.Curve.DomainStart).OffsetFrom(new(1, Math.Sqrt(8), 2)).Length, 0, 1e-11);
        await Close(curve.Curve.Evaluate(curve.Curve.DomainEnd).OffsetFrom(new(1, Math.Sqrt(8), 7)).Length, 0, 1e-11);
        await CheckLifts(result, curve, Cylinder, plane, rectangle);
    }

    [Test]
    public async Task Should_return_an_isolated_point_at_a_tangent_plane_rectangle_edge()
    {
        var plane = new PlanarSurface3d(new(0, 0, 5), new(1, 0, 0), new(0, 1, 0));
        var result = SurfaceIntersections.IntersectCylinderPlane(Cylinder, WholeCylinder, plane, new(3, -1, 6, 1));
        await Assert.That(result.Curves.Length).IsEqualTo(0);
        var contact = result.Points.ToArray().Single();
        await Close(contact.Point.OffsetFrom(new(3, 0, 5)).Length, 0, 1e-12);
        await Close(result.Cylinder.Spline.Evaluate(contact.FirstParameters.X, contact.FirstParameters.Y).OffsetFrom(contact.Point).Length, 0, 1e-12);
        await Close(plane.Evaluate(contact.SecondParameters.X, contact.SecondParameters.Y).OffsetFrom(contact.Point).Length, 0, 1e-12);
    }

    [Test]
    public async Task Should_return_a_near_tangent_generator_and_bound_its_plane_lift()
    {
        const double gap = .4e-6;
        var plane = ParallelPlane(3 + gap);
        var hit = SurfaceIntersections.IntersectCylinderPlane(Cylinder, WholeCylinder, plane, LargePlane);
        var piece = hit.Curves.ToArray().Single();
        await Assert.That(piece.IsTangent).IsTrue();
        await Assert.That(piece.PlaneLiftDeviationBound).IsBetween(gap - 1e-12, gap + 1e-12);
        await CheckLifts(hit, piece, Cylinder, plane, LargePlane);
    }

    [Test]
    public async Task Should_bound_the_axial_drift_of_a_nearly_parallel_plane()
    {
        var plane = new PlanarSurface3d(new(1, 0, 6), new(0, 1, 0), new(2e-10, 0, 1));
        var result = SurfaceIntersections.IntersectCylinderPlane(Cylinder, WholeCylinder, plane, LargePlane);
        var curves = result.Curves.ToArray();
        await Assert.That(curves.Length).IsEqualTo(2);
        foreach (var piece in curves)
        {
            await Assert.That(piece.IsTangent).IsFalse();
            await Assert.That(piece.Curve.Degree).IsEqualTo(1);
            await Assert.That(piece.PlaneLiftDeviationBound).IsBetween(1.19e-9, 1.21e-9);
            await CheckLifts(result, piece, Cylinder, plane, LargePlane);
        }
    }

    private static PlanarSurface3d ParallelPlane(double distance) => new(new(distance, 0, 0), new(0, 1, 0), new(0, 0, 1));

    private static double EndGap(BSplineCurve curve, Point3d start, Point3d end)
    {
        var a = curve.Evaluate(curve.DomainStart);
        var b = curve.Evaluate(curve.DomainEnd);
        return Math.Min(a.OffsetFrom(start).Length + b.OffsetFrom(end).Length, a.OffsetFrom(end).Length + b.OffsetFrom(start).Length);
    }

    private static async Task CheckLifts(CylinderPlaneIntersection result, CylinderPlaneIntersectionCurve curve,
        CylinderSurface3d cylinder, PlanarSurface3d plane, Bounds2d rectangle)
    {
        var interval = new ParameterInterval(curve.Curve.DomainStart, curve.Curve.DomainEnd);
        await Assert.That(new ParameterInterval(curve.CylinderParameters.DomainStart, curve.CylinderParameters.DomainEnd)).IsEqualTo(interval);
        await Assert.That(new ParameterInterval(curve.PlaneParameters.DomainStart, curve.PlaneParameters.DomainEnd)).IsEqualTo(interval);
        await Assert.That(curve.PlaneLiftDeviationBound).IsLessThanOrEqualTo(Tolerance);
        for (var i = 0; i <= 128; i++)
        {
            var t = interval.Evaluate(i / 128d);
            var point = curve.Curve.Evaluate(t);
            var cylinderUv = curve.CylinderParameters.Evaluate(t);
            var planeUv = curve.PlaneParameters.Evaluate(t);
            var local = cylinder.Frame.ToLocal(point);
            await Close(double.Hypot(local.X, local.Y), cylinder.Radius, 1e-11);
            var bounded = result.Cylinder.ModeledDomain.Clamp(new Point2d(cylinderUv.X, cylinderUv.Y));
            await Close(double.Hypot(bounded.X - cylinderUv.X, bounded.Y - cylinderUv.Y), 0, 1e-11);
            await Close(result.Cylinder.Spline.Evaluate(bounded.X, bounded.Y).OffsetFrom(point).Length, 0, 1e-11);
            var planeBounded = rectangle.Clamp(new Point2d(planeUv.X, planeUv.Y));
            await Close(double.Hypot(planeBounded.X - planeUv.X, planeBounded.Y - planeUv.Y), 0, 1e-11);
            await Close(plane.Evaluate(planeUv.X, planeUv.Y).OffsetFrom(point).Length, 0, curve.PlaneLiftDeviationBound + 1e-11);
        }
    }

    private static Point3d ReadPoint(double[] values, int index) => new(values[index], values[index + 1], values[index + 2]);

    private static async Task Close(double actual, double expected, double tolerance) =>
        await Assert.That(Math.Abs(actual - expected)).IsLessThanOrEqualTo(tolerance);
}
