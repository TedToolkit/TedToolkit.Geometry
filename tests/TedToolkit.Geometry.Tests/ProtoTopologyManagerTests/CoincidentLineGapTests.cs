namespace TedToolkit.Geometry.Tests;

internal sealed class CoincidentLineGapTests
{
    private const double Tolerance = 1e-5;

    [Test]
    [Arguments("grazing-union", false)]
    [Arguments("grazing-union-swapped", true)]
    public async Task Should_join_the_arc_grazing_a_coplanar_box_face(string key, bool swapped)
    {
        const double degreesToRadians = Math.PI / 180;
        var arc = Arc(new(5.003150514408299, 10.001605029505038, 0), 4.996849743366094,
            -.018403879031201775 * degreesToRadians, 36.03289417970797 * degreesToRadians);
        var (first, second) = MakePrisms(arc, new(9.044, 12.941, 0), swapped);

        var expected = (await Reference())[key];
        var result = Brep.Boolean(first, second, BrepBooleanOperation.Union, Tolerance);

        await Assert.That(result.IsManifoldSolid).IsTrue();
        await Assert.That(result.CheckBrep(BrepValidationLevel.Full).IsValid).IsEqualTo(expected[1] == 1);
        await Assert.That(result.Regions.ToArray().Count(region => !region.IsVoid)).IsEqualTo(1);
        await Assert.That(result.GetVolume()).IsEqualTo(expected[0]).Within(expected[0] * 1e-9);
    }

    [Test]
    [Arguments("shallow", 1e-7)]
    [Arguments("medium", 4e-5)]
    [Arguments("deep", 1e-3)]
    public async Task Should_certify_only_arcs_whose_entire_gap_fits_the_edge_tolerance(string key, double dent)
    {
        const double radius = 5;
        var alpha = Math.Acos(1 - dent / radius);
        var center = new Point3d(10 - dent + radius, 10 + radius * Math.Sin(alpha), 0);
        var arc = Arc(center, radius, Math.PI - alpha, Math.PI + alpha);
        var chord = new LineSegment3d(new(10, 10 + 2 * radius * Math.Sin(alpha), 0), new(10, 10, 0));
        var range = new ParameterInterval(arc.DomainStart, arc.DomainEnd);
        var expected = (await Reference())[key];

        await Assert.That(CurveProximity.TryBoundLineGap(chord, new(0, 1), arc, range, false, default, out var gap)).IsTrue();
        await Assert.That(gap >= dent - 1e-13).IsTrue();
        await Assert.That(gap <= Tolerance).IsEqualTo(expected[0] <= Tolerance);
        await Assert.That(CurveProximity.TryBoundLineGap(arc, range, chord, new(0, 1), false, default, out var otherOrder)).IsTrue();
        await Assert.That(otherOrder).IsEqualTo(gap);
        await Assert.That(CurveProximity.TryBoundLineGap(arc, range, chord, new(0, 1), true, default, out var crossed)).IsTrue();
        await Assert.That(crossed <= Tolerance).IsEqualTo(expected[1] <= Tolerance);
        await Assert.That(CurveProximity.TryBoundLineGap(arc, range, arc, range, false, default, out _)).IsFalse();
    }

    [Test]
    [Arguments("medium-union", 4e-5, false)]
    [Arguments("medium-union-swapped", 4e-5, true)]
    [Arguments("deep-union", 1e-3, false)]
    [Arguments("deep-union-swapped", 1e-3, true)]
    public async Task Should_keep_the_segment_of_a_curve_crossing_past_the_box_tolerance(string key, double bulge, bool swapped)
    {
        const double radius = 5;
        const double height = 10;
        var alpha = Math.Acos(1 - bulge / radius);
        var center = new Point3d(10 - radius + bulge, 10 + radius * Math.Sin(alpha), 0);
        var arc = Arc(center, radius, -alpha, Math.PI / 5);
        var top = arc.Evaluate(arc.DomainEnd);
        var (first, second) = MakePrisms(arc, top, swapped);
        var expected = (await Reference())[key];
        var result = Brep.Boolean(first, second, BrepBooleanOperation.Union, Tolerance);

        await Assert.That(result.IsManifoldSolid).IsTrue();
        await Assert.That(result.CheckBrep(BrepValidationLevel.Geometry).IsValid).IsEqualTo(expected[1] == 1);
        var volume = result.GetVolume();
        await Assert.That(volume).IsEqualTo(expected[0]).Within(expected[0] * 1e-9);
        await Assert.That(volume).IsGreaterThan(height * (5 * top.Y + 125));
    }

    private static (Brep First, Brep Second) MakePrisms(ICurve3d arc, Point3d top, bool swapped)
    {
        const double height = 10;
        ICurve3d[] profile = [
            new LineSegment3d(default, new(10, 0, 0)),
            new LineSegment3d(new(10, 0, 0), new(10, 10, 0)),
            arc,
            new LineSegment3d(top, new(0, top.Y, 0)),
            new LineSegment3d(new(0, top.Y, 0), default),
        ];
        var prism = BrepPrimitives.CreateExtrusion(profile, new(0, 0, 1), height, modelTolerance: Tolerance);
        var box = BrepPrimitives.CreateBox(Frame3d.Identity.Translate(new(5, -5, 0)), 5, 25, height);
        return swapped ? (box, prism) : (prism, box);
    }

    private static ICurve3d Arc(Point3d center, double radius, double start, double end) =>
        new CircularArc3d(new Circle3d(Frame3d.Identity.Translate(center.OffsetFrom(default)), radius), start, end);

    private static Task<IReadOnlyDictionary<string, double[]>> Reference() =>
        SolidCoreReference.ReadObservations("coincident_line_gap", "TEDTOOLKIT_COINCIDENT_LINE_GAP_REFERENCE");
}
