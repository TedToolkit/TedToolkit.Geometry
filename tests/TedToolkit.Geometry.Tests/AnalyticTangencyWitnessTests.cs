namespace TedToolkit.Geometry.Tests;

internal sealed class AnalyticTangencyWitnessTests
{
    private const double Tolerance = 1e-6;
    private const double SineTolerance = 1.745329243133368e-4;
    private static readonly Point3d QuarterStart = new(2.85, 248, 7);
    private static readonly Point3d QuarterEnd = new(4, 249.15, 7);
    private static readonly double QuarterOffset = Math.Sqrt(.5) * 1.15;
    private static readonly Point3d QuarterMiddle = new(4 - QuarterOffset, 248 + QuarterOffset, 7);

    [Test]
    public async Task Should_find_the_native_floor_tangency_on_the_arc_at_one_vertex()
    {
        var edge = NativeRound();
        var line = Read(new Line3d(new(0, 249.15, 7), new(1, 0, 0)));
        var evidence = AnalyticTangencyWitness.FindStretchContacts(edge, [line], QuarterStart, QuarterMiddle, QuarterEnd,
            Tolerance, SineTolerance);

        await Assert.That(evidence).IsNotNull();
        await Assert.That(evidence!.Length).IsEqualTo(1);
        await Assert.That(evidence[0].OffsetFrom(QuarterEnd).Length).IsLessThan(1e-12);
    }

    [Test]
    public async Task Should_distinguish_two_circle_crossings_from_the_one_on_the_bounded_quarter()
    {
        var edge = NativeRound();
        var line = Read(new Line3d(new(0, 248.5, 7), new(1, 0, 0)));
        var contacts = AnalyticTangencyWitness.FindContacts(edge, line, QuarterStart, QuarterEnd, Tolerance, SineTolerance);
        var onArc = AnalyticTangencyWitness.FindStretchContacts(edge, [line], QuarterStart, QuarterMiddle, QuarterEnd,
            Tolerance, SineTolerance);

        await Assert.That(contacts.Kind).IsEqualTo(AnalyticCarrierMeeting.Points);
        await Assert.That(contacts.Points.Length).IsEqualTo(2);
        await Assert.That(onArc).IsNotNull();
        await Assert.That(onArc!.Length).IsEqualTo(1);
        await Assert.That(onArc[0].OffsetFrom(new(4 - Math.Sqrt(1.15 * 1.15 - .25), 248.5, 7)).Length).IsLessThan(1e-12);
    }

    [Test]
    [Arguments(1, 0, 1, 1e-4)]
    [Arguments(1.001, 0, -1, 2e-4)]
    public async Task Should_keep_a_shallow_line_crossing_undecided(double x, double z, double dx, double dz)
    {
        var circle = Read(new Circle3d(Frame3d.Identity, 1));
        var line = Read(new Line3d(new(x, 0, z), new(dx, 0, dz)));
        var contacts = AnalyticTangencyWitness.FindContacts(circle, line, new(0, -1, 0), new(0, 1, 0), Tolerance, SineTolerance);
        await Assert.That(contacts.Kind).IsEqualTo(AnalyticCarrierMeeting.Unresolved);
    }

    [Test]
    public async Task Should_distinguish_a_steep_piercing_from_a_nearby_line_off_the_circle()
    {
        var circle = Read(new Circle3d(Frame3d.Identity, 1));
        var through = Read(new Line3d(new(1, 0, 0), new(0, 0, 1)));
        var away = Read(new Line3d(new(1.001, 0, 0), new(0, 0, 1)));
        var piercing = AnalyticTangencyWitness.FindContacts(circle, through, new(0, -1, 0), new(0, 1, 0), Tolerance, SineTolerance);
        var apart = AnalyticTangencyWitness.FindContacts(circle, away, new(0, -1, 0), new(0, 1, 0), Tolerance, SineTolerance);

        await Assert.That(piercing.Points.Length).IsEqualTo(1);
        await Assert.That(piercing.Points.Span[0]).IsEqualTo(new Point3d(1, 0, 0));
        await Assert.That(apart.Kind).IsEqualTo(AnalyticCarrierMeeting.Points);
        await Assert.That(apart.Points.Length).IsEqualTo(0);
    }

    [Test]
    public async Task Should_preserve_a_shallow_contact_band_when_the_arc_is_shorter_than_its_sagitta_bound()
    {
        var circle = new Circle3d(Frame3d.Identity, 1);
        var evidence = AnalyticTangencyWitness.FindStretchContacts(Read(circle),
            [Read(new Line3d(new(1, 0, 0), new(0, 1, 0)))], circle.Evaluate(-.001), circle.Evaluate(0), circle.Evaluate(.001),
            Tolerance, SineTolerance);
        await Assert.That(evidence).IsNull();
    }

    [Test]
    public async Task Should_keep_changing_near_parallel_lines_unresolved_and_recognize_coincident_carriers()
    {
        var edge = Read(new Line3d(default, new(1, 0, 0)));
        var changing = Read(new Line3d(default, new(1, 1e-5, 0)));
        var unresolved = AnalyticTangencyWitness.FindContacts(edge, changing, new(-1, 0, 0), new(1, 0, 0), Tolerance, SineTolerance);
        var overlap = AnalyticTangencyWitness.FindContacts(edge, edge, new(-1, 0, 0), new(1, 0, 0), Tolerance, SineTolerance);
        await Assert.That(unresolved.Kind).IsEqualTo(AnalyticCarrierMeeting.Unresolved);
        await Assert.That(overlap.Kind).IsEqualTo(AnalyticCarrierMeeting.Coincident);
    }

    [Test]
    public async Task Should_keep_offset_circle_planes_unresolved_and_find_coplanar_intersections()
    {
        var edge = Read(new Circle3d(Frame3d.Identity, 1));
        var translated = Read(new Circle3d(Frame3d.Identity.Translate(new(1, 0, 0)), 1));
        var elevated = Read(new Circle3d(Frame3d.Identity.Translate(new(1, 0, .001)), 1));
        var flattened = AnalyticTangencyWitness.FindContacts(edge, translated, new(0, -1, 0), new(0, 1, 0), Tolerance, SineTolerance);
        var unresolved = AnalyticTangencyWitness.FindContacts(edge, elevated, new(0, -1, 0), new(0, 1, 0), Tolerance, SineTolerance);

        await Assert.That(flattened.Points.Length).IsEqualTo(2);
        foreach (var point in flattened.Points.ToArray())
        {
            await Assert.That(point.OffsetFrom(default).Length).IsEqualTo(1).Within(1e-12);
            await Assert.That(point.OffsetFrom(new(1, 0, 0)).Length).IsEqualTo(1).Within(1e-12);
        }
        await Assert.That(unresolved.Kind).IsEqualTo(AnalyticCarrierMeeting.Unresolved);
    }

    private static TangencyCarrier NativeRound() =>
        Read(new Circle3d(Frame3d.Identity.Translate(new(4, 248, 7)), 1.15));

    private static TangencyCarrier Read(ICurve3d geometry) => TangencyCarrier.Read(geometry) ??
        throw new ArgumentException("The test requires a supported analytic carrier.", nameof(geometry));
}
