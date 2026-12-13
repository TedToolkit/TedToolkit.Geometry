using TedToolkit.Geometry.Convert;

namespace TedToolkit.Geometry.Tests;

internal sealed class BodyContactTests
{
    /// <summary>Replays the proximity and material cases of the SolidCore contact corpus.</summary>
    [Test]
    [Arguments("face-touch", 1e-12)]
    [Arguments("small-gap-yes", 1e-8)]
    [Arguments("small-gap-no", 1e-10)]
    [Arguments("face-overlap", 1e-12)]
    [Arguments("edge-face", 1e-12)]
    [Arguments("interpenetrating", 1e-12)]
    [Arguments("far-boxes", .1)]
    [Arguments("containment", .001)]
    [Arguments("containment-swapped", .001)]
    [Arguments("spheres-separated", .5)]
    [Arguments("spheres-within-tolerance", 2)]
    [Arguments("spheres-crossing", 1e-9)]
    [Arguments("cylinder-piercing", 1e-9)]
    [Arguments("cylinder-tangent", 1e-9)]
    [Arguments("cylinder-gap-no", .24)]
    [Arguments("cylinder-gap-yes", .26)]
    [Arguments("peg-clearance", .1)]
    public async Task Should_match_the_pinned_contact_verdict(string name, double tolerance)
    {
        var (first, second) = ReadBodies(name);
        var native = (await ReadNative())[name];
        var actual = first.ClassifyContact(second, tolerance);
        var expected = native[0] == 1 ? BrepContactKind.Meets : BrepContactKind.Separated;
        await Assert.That(actual.Kind).IsEqualTo(expected);
        var distance = actual.BoundaryDistance;
        if (expected == BrepContactKind.Separated || name.StartsWith("containment", StringComparison.Ordinal))
            await Assert.That(distance.LowerBound).IsGreaterThan(tolerance);
        else
        {
            await Assert.That(distance.UpperBound).IsLessThanOrEqualTo(tolerance);
            await CheckWitness(distance, first, second);
        }
        if (name == "spheres-crossing")
        {
            var point = distance.Witness!.Value.First.Point;
            await Assert.That(Math.Abs(point.X - .75)).IsLessThanOrEqualTo(1e-8);
            await Assert.That(Math.Abs(point.OffsetFrom(default).Length - 1)).IsLessThanOrEqualTo(1e-8);
        }
    }

    /// <summary>Checks pinned distance brackets and independently known gaps.</summary>
    [Test]
    [Arguments("small-gap-distance", (1 + 1e-9) - 1, false)]
    [Arguments("far-boxes-distance", 4, false)]
    [Arguments("containment-distance", 1, false)]
    [Arguments("spheres-distance", 1, false)]
    [Arguments("cylinder-gap-distance", .25, false)]
    [Arguments("peg-distance", .25, false)]
    [Arguments("peg-distance", .25, true)]
    public async Task Should_enclose_the_boundary_distance(string name, double exact, bool swapped)
    {
        var (first, second) = ReadBodies(name);
        if (swapped)
            (first, second) = (second, first);
        var native = (await ReadNative())[name];
        var distance = first.GetBoundaryDistance(second);
        await Assert.That(distance.LowerBound).IsLessThanOrEqualTo(exact + 2e-13);
        await Assert.That(distance.UpperBound).IsGreaterThanOrEqualTo(exact - 2e-13);
        await CheckWitness(distance, first, second);
        if (name == "peg-distance")
        {
            await Assert.That(native[2]).IsEqualTo(0);
            await Assert.That(distance.LowerBound).IsGreaterThan(.245);
            await Assert.That(distance.UpperBound).IsLessThanOrEqualTo(.25001);
        }
        else if (name == "cylinder-gap-distance")
        {
            await Assert.That(native[0]).IsEqualTo(2);
            await Assert.That(distance.LowerBound).IsGreaterThanOrEqualTo(.2487);
            await Assert.That(distance.UpperBound).IsLessThanOrEqualTo(.250001);
        }
        else
        {
            await Assert.That(distance.IsAccurate(1e-6)).IsTrue();
            await Assert.That(native[1]).IsLessThanOrEqualTo(exact + 2e-13);
            await Assert.That(native[3]).IsGreaterThanOrEqualTo(exact - 2e-13);
        }
    }

    /// <summary>Reuses a prepared snapshot for comparisons with distinct bodies and checks the distance convergence guard.</summary>
    [Test]
    public async Task Should_support_repeated_queries_on_a_prepared_snapshot()
    {
        var first = Box(0, 0, 0);
        var prepared = first.PrepareContact();
        var near = Box(1, 0, 0);
        var far = Box(5, 0, 0);
        var contact = prepared.ClassifyContact(near, 1e-12);
        var separation = prepared.ClassifyContact(far, .1);
        await Assert.That(contact.Kind).IsEqualTo(BrepContactKind.Meets);
        await Assert.That(separation.Kind).IsEqualTo(BrepContactKind.Separated);
        await Assert.That(separation.BoundaryDistance.IsAccurate(1e-6)).IsFalse();
        var measured = prepared.GetBoundaryDistance(far);
        await Assert.That(measured.IsAccurate(1e-6)).IsTrue();
        await CheckWitness(measured, first, far);
        Action invalid = () => prepared.GetBoundaryDistance(far, double.PositiveInfinity);
        await Assert.That(invalid).Throws<ArgumentOutOfRangeException>();
    }

    /// <summary>Replays axis-aligned and oblique rim contacts in both operand orders.</summary>
    [Test]
    [Arguments(false, false)]
    [Arguments(false, true)]
    [Arguments(true, false)]
    public async Task Should_match_a_contact_on_an_analytic_circle_trim(bool oblique, bool swapped)
    {
        const double tolerance = 1e-7;
        var (x, y) = oblique ? (.6, .8) : (1d, 0d);
        var disk = BrepPrimitives.CreatePlanarCircle(Frame3d.Identity, 1);
        var rectangle = RimRectangle(x, y, 0);
        var (first, second) = swapped ? (rectangle, disk) : (disk, rectangle);
        var row = (await ReadNative())[oblique ? "disk-rim-oblique" : "disk-rim-touch"];
        var contact = first.ClassifyContact(second, tolerance);
        await Assert.That(row[0]).IsEqualTo(1);
        await Assert.That(contact.Kind).IsEqualTo(BrepContactKind.Meets);
        await Assert.That(contact.BoundaryDistance.UpperBound).IsLessThanOrEqualTo(tolerance);
        await CheckWitness(contact.BoundaryDistance, first, second);
        var witness = contact.BoundaryDistance.Witness!.Value;
        var point = swapped ? witness.Second.Point : witness.First.Point;
        await Assert.That(Math.Abs(point.OffsetFrom(default).Length - 1)).IsLessThanOrEqualTo(1e-12);
        await Assert.That(point.OffsetFrom(new(row[4], row[5], row[6])).Length).IsLessThanOrEqualTo(Math.Sqrt(2 * tolerance));
    }

    /// <summary>Compares unresolved disk contact before and after the native trim cache has been prepared.</summary>
    [Test]
    [Arguments(false, false)]
    [Arguments(false, true)]
    [Arguments(true, false)]
    [Arguments(true, true)]
    public async Task Should_match_an_undecided_gap_to_an_analytic_circle_trim(bool swapped, bool warmed)
    {
        const double gap = .125;
        const double roundoff = 1e-14;
        var disk = BrepPrimitives.CreatePlanarCircle(Frame3d.Identity, 1);
        var rectangle = RimRectangle(1, 0, gap);
        var (first, second) = swapped ? (rectangle, disk) : (disk, rectangle);
        var native = await ReadNative();
        if (warmed)
        {
            // The pinned body_contact.rs driver runs these two tangencies on the same disk first.
            await Assert.That(disk.ClassifyContact(RimRectangle(1, 0, 0), 1e-7).Kind).IsEqualTo(BrepContactKind.Meets);
            await Assert.That(disk.ClassifyContact(RimRectangle(.6, .8, 0), 1e-7).Kind).IsEqualTo(BrepContactKind.Meets);
        }
        var contact = first.ClassifyContact(second, .1);
        var contactRow = native["disk-rim-gap"];
        await Assert.That(contactRow[0]).IsEqualTo(2);
        await Assert.That(contactRow[1]).IsGreaterThan(.1);
        await Assert.That(contact.Kind).IsEqualTo(BrepContactKind.Undetermined);
        if (warmed)
            await Assert.That(contact.BoundaryDistance.LowerBound).IsEqualTo(contactRow[1]).Within(roundoff);
        else
            // A separate replay of the pinned calls begins with a fresh disk and exhausts its pair budget at zero.
            await Assert.That(contact.BoundaryDistance.LowerBound).IsEqualTo(0d);
        await Assert.That(contact.BoundaryDistance.UpperBound).IsEqualTo(contactRow[3]).Within(roundoff);
        await Assert.That(contact.BoundaryDistance.LowerBound).IsLessThanOrEqualTo(gap);
        await Assert.That(double.IsFinite(contact.BoundaryDistance.UpperBound)).IsTrue();
        await Assert.That(contact.BoundaryDistance.UpperBound).IsGreaterThanOrEqualTo(gap);
        await CheckWitness(contact.BoundaryDistance, first, second);

        var distance = first.GetBoundaryDistance(second);
        await Assert.That(distance.LowerBound).IsLessThanOrEqualTo(gap);
        await Assert.That(distance.UpperBound).IsGreaterThanOrEqualTo(gap);
        await Assert.That(distance.IsAccurate(1e-6)).IsFalse();
        await CheckWitness(distance, first, second);
        var row = native["disk-rim-distance"];
        await Assert.That(row[0]).IsEqualTo(2);
        await Assert.That(distance.LowerBound).IsEqualTo(row[1]).Within(roundoff);
        await Assert.That(distance.UpperBound).IsEqualTo(row[3]).Within(roundoff);
    }

    /// <summary>Checks a rim witness on an ellipse or on a positive-weight rational trim of the same disk.</summary>
    [Test]
    [Arguments(false)]
    [Arguments(true)]
    public async Task Should_find_a_witness_on_a_closed_nonrectangular_trim(bool rational)
    {
        ICurve3d trim = rational ? new Circle3d(Frame3d.Identity, 1).ToBSplineCurve() :
            new Ellipse3d(Frame3d.Identity, 2, .75);
        var sheet = TrimmedSheet([trim]);
        var rectangle = rational ? RimRectangle(.6, .8, 0) : RimRectangle(1, 0, 1);
        var contact = sheet.ClassifyContact(rectangle, 1e-7);
        await Assert.That(contact.Kind).IsEqualTo(BrepContactKind.Meets);
        await CheckWitness(contact.BoundaryDistance, sheet, rectangle);
        var point = contact.BoundaryDistance.Witness!.Value.First.Point;
        var x = point.X / (rational ? 1 : 2);
        var y = point.Y / (rational ? 1 : .75);
        await Assert.That(Math.Abs(x * x + y * y - 1)).IsLessThanOrEqualTo(1e-12);
    }

    /// <summary>The circular arc and its straight closure keep the other half of the supporting disk empty.</summary>
    [Test]
    public async Task Should_exclude_the_unused_half_of_a_bounded_circular_trim()
    {
        var arc = new CircularArc3d(new Circle3d(Frame3d.Identity, 1), 0, Math.PI);
        var semicircle = TrimmedSheet([arc, new LineSegment3d(new(-1, 0, 0), new(1, 0, 0))]);
        var rectangle = RimRectangle(0, -1, -.75);
        var distance = semicircle.GetBoundaryDistance(rectangle);
        await Assert.That(distance.LowerBound).IsLessThanOrEqualTo(.25);
        await Assert.That(distance.UpperBound).IsGreaterThanOrEqualTo(.25);
        await Assert.That(distance.IsAccurate(1e-6)).IsTrue();
        await CheckWitness(distance, semicircle, rectangle);
        await Assert.That(distance.Witness!.Value.First.Point.Y).IsEqualTo(0);
    }

    /// <summary>Uses the stored polar direction of a reversed ellipse arc and the true limits of its linear closure.</summary>
    [Test]
    [Arguments(false)]
    [Arguments(true)]
    public async Task Should_preserve_a_polar_ellipse_arc_and_its_trimmed_side(bool polyline)
    {
        var arc = EllipticalArc3d.FromPolarAngles(new(Frame3d.Identity, 2, 1), Math.PI / 2, -Math.PI);
        var low = arc.Evaluate(1);
        var high = arc.Evaluate(0);
        ICurve3d closure = polyline ? new Polyline3d([low, default, high]) :
            new BoundedUvCurve(new Line3d(low, high.OffsetFrom(low)), new(0, 1));
        var sheet = TrimmedSheet([arc, closure]);
        var touch = RimRectangle(1, 0, 1);
        var contact = sheet.ClassifyContact(touch, 1e-7);
        await Assert.That(contact.Kind).IsEqualTo(BrepContactKind.Meets);
        await CheckWitness(contact.BoundaryDistance, sheet, touch);
        var rim = contact.BoundaryDistance.Witness!.Value.First.Point;
        await Assert.That(Math.Abs(rim.X * rim.X / 4 + rim.Y * rim.Y - 1)).IsLessThanOrEqualTo(1e-12);

        var away = RimRectangle(-1, 0, -.75);
        var gap = sheet.GetBoundaryDistance(away);
        await Assert.That(gap.LowerBound).IsLessThanOrEqualTo(.25);
        await Assert.That(gap.UpperBound).IsGreaterThanOrEqualTo(.25);
        await Assert.That(gap.IsAccurate(1e-6)).IsTrue();
        await CheckWitness(gap, sheet, away);
    }

    /// <summary>Finds a witness on the original open conic and respects the chord closing its bounded interval.</summary>
    [Test]
    [Arguments(false)]
    [Arguments(true)]
    public async Task Should_certify_contact_on_a_bounded_open_conic(bool hyperbolic)
    {
        ICurve3d curve = hyperbolic ? new Hyperbola3d(Frame3d.Identity, 1, 1) :
            new Parabola3d(Frame3d.Identity, 1, new(-1, 1));
        var sheet = TrimmedSheet([curve, new LineSegment3d(curve.Evaluate(curve.DomainEnd), curve.Evaluate(curve.DomainStart))]);
        var vertexX = hyperbolic ? 1d : 0d;
        var tangent = RimRectangle(-1, 0, -1 - vertexX);
        var contact = sheet.ClassifyContact(tangent, 1e-7);
        await Assert.That(contact.Kind).IsEqualTo(BrepContactKind.Meets);
        await CheckWitness(contact.BoundaryDistance, sheet, tangent);
        var rim = contact.BoundaryDistance.Witness!.Value.First.Point;
        var expectedX = hyperbolic ? Math.Sqrt(1 + rim.Y * rim.Y) : rim.Y * rim.Y / 4;
        await Assert.That(Math.Abs(rim.X - expectedX)).IsLessThanOrEqualTo(1e-12);

        var away = RimRectangle(-1, 0, -.75 - vertexX);
        var gap = sheet.GetBoundaryDistance(away);
        await Assert.That(gap.LowerBound).IsLessThanOrEqualTo(.25);
        await Assert.That(gap.UpperBound).IsGreaterThanOrEqualTo(.25);
        await Assert.That(gap.IsAccurate(1e-6)).IsTrue();
        await CheckWitness(gap, sheet, away);
    }

    /// <summary>Certifies the trim locally when its source weights have mixed signs but its denominator stays positive.</summary>
    [Test]
    public async Task Should_find_a_witness_on_a_finite_trim_with_mixed_control_weights()
    {
        var curve = new HomogeneousBSplineCurve(2,
            [new(new(-1, 0, 0), 1), new(new(0, .25, 0), -.25), new(new(1, 0, 0), 1)], [0, 0, 0, 1, 1, 1]);
        var sheet = TrimmedSheet([curve, new LineSegment3d(new(1, 0, 0), new(-1, 0, 0))]);
        var height = 1d / 3;
        var tangent = RimRectangle(0, 1, height - 1);
        var contact = sheet.ClassifyContact(tangent, 1e-7);
        await Assert.That(contact.Kind).IsEqualTo(BrepContactKind.Meets);
        var witness = contact.BoundaryDistance.Witness!.Value;
        await Assert.That(witness.First.Point.OffsetFrom(curve.Evaluate(.5)).Length).IsLessThanOrEqualTo(1e-10);
        await Assert.That(witness.First.Point.OffsetFrom(witness.Second.Point).Length)
            .IsLessThanOrEqualTo(contact.BoundaryDistance.UpperBound);

        var away = RimRectangle(0, 1, height + .25 - 1);
        var gap = sheet.GetBoundaryDistance(away);
        await Assert.That(gap.LowerBound).IsLessThanOrEqualTo(.25);
        await Assert.That(gap.UpperBound).IsGreaterThanOrEqualTo(.25);
        await Assert.That(gap.IsAccurate(1e-6)).IsTrue();
    }

    /// <summary>A trim through projective infinity cannot supply a finite enclosure or witness.</summary>
    [Test]
    public async Task Should_refuse_a_trim_enclosure_when_the_weight_reaches_zero()
    {
        var curve = new HomogeneousBSplineCurve(2,
            [new(new(-1, 0, 0), 1), new(new(0, .25, 0), -1), new(new(1, 0, 0), 1)], [0, 0, 0, 1, 1, 1]);
        var sheet = TrimmedSheet([curve, new LineSegment3d(new(1, 0, 0), new(-1, 0, 0))]);
        await Assert.That(CertifiedFaceTrims.TryCreate(sheet, sheet.GetFace(new(0)))).IsNull();
    }

    /// <summary>Replays WR-34 across a join whose children use different source parameter domains.</summary>
    [Test]
    public async Task Should_match_the_pinned_composite_enclosure_across_a_join()
    {
        var line = new CompositeCurve3d([
            new(ParameterizedLine(new(0, 0, 0), new(2, 0, 0), 5, 7)),
            new(ParameterizedLine(new(2, 0, 0), new(2, 3, 0), 0, 3)),
        ]);
        var bounds = line.GetEnclosure(new ParameterInterval(6.5, 8.5)).AxisAligned;
        var row = (await ReadCompositeRanges())["wr34-crossed-join"];
        await Assert.That(bounds.Min.OffsetFrom(new(row[0], row[1], 0)).Length).IsLessThanOrEqualTo(1e-12);
        await Assert.That(bounds.Max.OffsetFrom(new(row[2], row[3], 0)).Length).IsLessThanOrEqualTo(1e-12);
    }

    /// <summary>Compares the retained range of a nested trim and independently measures the gap below it.</summary>
    [Test]
    public async Task Should_keep_only_the_clipped_nested_rectangle()
    {
        var nested = new CompositeCurve3d([
            new(ParameterizedLine(new(2, 3, 0), new(0, 3, 0), 20, 22), Reversed: true),
            new(ParameterizedLine(new(2, 0, 0), new(2, 3, 0), 10, 13), Reversed: true),
        ]);
        var chain = new CompositeCurve3d([
            new(ParameterizedLine(new(-2, 0, 0), new(2, 0, 0), 5, 9)),
            new(nested, Reversed: true),
            new(ParameterizedLine(new(0, 3, 0), new(0, -2, 0), 2, 7)),
        ]);
        var sheet = TrimmedSheet([new BoundedUvCurve(chain, new(7, 17))]);
        var prepared = CertifiedFaceTrims.TryCreate(sheet, sheet.GetFace(new(0)));
        await Assert.That(prepared).IsNotNull();
        var row = (await ReadCompositeRanges())["trimmed-rectangle"];
        var box = prepared!.OuterBounds;
        await Assert.That(double.Hypot(box.Min.X - row[0], box.Min.Y - row[1])).IsLessThanOrEqualTo(1e-12);
        await Assert.That(double.Hypot(box.Max.X - row[2], box.Max.Y - row[3])).IsLessThanOrEqualTo(1e-12);

        var rectangle = RimRectangle(0, -1, -.75);
        await CheckQuarterGap(sheet, rectangle);
    }

    /// <summary>Composes two reversals and ignores omitted pieces on each side of the retained range.</summary>
    [Test]
    [Arguments(false)]
    [Arguments(true)]
    public async Task Should_keep_the_authored_half_of_a_nested_circle_trim(bool reversed)
    {
        var full = new CircularArc3d(new Circle3d(Frame3d.Identity, 1), 0, Math.Tau);
        var local = new CompositeCurve3d([new(full, Reversed: true)]);
        var half = new BoundedUvCurve(local, new(Math.PI, Math.Tau));
        var chain = new CompositeCurve3d([
            new(new LineSegment3d(new(0, -.25, 0), new(1, -.25, 0))),
            new(half, Reversed: true),
            new(new LineSegment3d(new(-1, 0, 0), new(1, 0, 0))),
            new(new LineSegment3d(new(1, 0, 0), new(1, -.25, 0))),
        ]);
        var window = new BoundedUvCurve(chain, new(chain.GetSegmentDomain(1).Min, chain.GetSegmentDomain(2).Max));
        var sheet = TrimmedSheet([new CompositeCurve3d([new(window, reversed)], isClosed: true)]);
        var above = RimRectangle(0, 1, 0);
        var contact = sheet.ClassifyContact(above, 1e-7);
        await Assert.That(contact.Kind).IsEqualTo(BrepContactKind.Meets);
        var rim = contact.BoundaryDistance.Witness!.Value.First.Point;
        await Assert.That(Math.Abs(rim.OffsetFrom(default).Length - 1)).IsLessThanOrEqualTo(1e-12);
        await Assert.That(rim.Y).IsGreaterThanOrEqualTo(1 - 1e-7);
        await CheckQuarterGap(sheet, RimRectangle(0, -1, -.75));
    }

    /// <summary>Uses an authored Hermite leaf as the actual curved boundary of a composite trim.</summary>
    [Test]
    public async Task Should_find_the_cubic_witness_on_a_composite_trim()
    {
        var cubic = new HermiteCurve3d(new(-1, 0, 0), new(2, 4, 0), new(1, 0, 0), new(2, -4, 0));
        var loop = new CompositeCurve3d([new(cubic), new(new LineSegment3d(cubic.End, cubic.Start))], isClosed: true);
        var sheet = TrimmedSheet([loop]);
        var plane = RimRectangle(0, 1, 0);
        var result = sheet.ClassifyContact(plane, 1e-7);
        await Assert.That(result.Kind).IsEqualTo(BrepContactKind.Meets);
        await CheckWitness(result.BoundaryDistance, sheet, plane);
        var point = result.BoundaryDistance.Witness!.Value.First.Point;
        await Assert.That(point.OffsetFrom(new(0, 1, 0)).Length).IsLessThanOrEqualTo(1e-10);
    }

    /// <summary>A declared zero gap cannot certify a positional jump between two retained leaves.</summary>
    [Test]
    public async Task Should_refuse_to_bridge_a_disconnected_composite_trim()
    {
        var broken = new CompositeCurve3d([
            new(new LineSegment3d(new(0, 0, 0), new(1, 0, 0)), GapToNext: 0),
            new(new LineSegment3d(new(1, .25, 0), new(1, 1, 0))),
            new(new LineSegment3d(new(1, 1, 0), new(0, 0, 0))),
        ], isClosed: true);
        var sheet = TrimmedSheet([broken]);
        await Assert.That(CertifiedFaceTrims.TryCreate(sheet, sheet.GetFace(new(0)))).IsNull();
    }

    private static async Task CheckQuarterGap(Brep first, Brep second)
    {
        var distance = first.GetBoundaryDistance(second);
        await Assert.That(distance.LowerBound).IsLessThanOrEqualTo(.25);
        await Assert.That(distance.UpperBound).IsGreaterThanOrEqualTo(.25);
        await Assert.That(distance.IsAccurate(1e-6)).IsTrue();
        await Assert.That(distance.Witness.HasValue).IsTrue();
        var sample = distance.Witness!.Value.First;
        await Assert.That(Math.Abs(sample.Point.Y)).IsLessThanOrEqualTo(1e-12);
        var position = first.GetFace(sample.Face).Surface.Evaluate(sample.Parameters.X, sample.Parameters.Y);
        await Assert.That(position.OffsetFrom(sample.Point).Length).IsLessThanOrEqualTo(1e-12);
    }

    private static BSplineCurve ParameterizedLine(Point3d a, Point3d b, double lower, double upper) =>
        new(1, [a, b], [lower, lower, upper, upper]);

    private static Task<IReadOnlyDictionary<string, double[]>> ReadCompositeRanges() =>
        SolidCoreReference.ReadObservations("composite_trim_ranges", "TEDTOOLKIT_COMPOSITE_TRIM_RANGES_SOLIDCORE_REFERENCE");

    [Test]
    [Arguments(false)]
    [Arguments(true)]
    public async Task Should_match_the_pinned_coaxial_clearance_on_the_held_cylinder_charts(bool swapped)
    {
        const string fixture = "peg_contact_canonical";
        const string variable = "TEDTOOLKIT_PEG_CONTACT_CANONICAL_REFERENCE";
        var (plate, observations) = await SolidCoreReference.ReadRecord(fixture, variable, "plate");
        var (peg, _) = await SolidCoreReference.ReadRecord(fixture, variable, "peg");
        var first = BrepConverter.ToKernel(BrepConverter.FromSolidCoreRecord(plate), validateTopology: true);
        var second = BrepConverter.ToKernel(BrepConverter.FromSolidCoreRecord(peg), validateTopology: true);
        var order = swapped ? "reverse" : "forward";
        if (swapped)
            (first, second) = (second, first);

        await CheckUnbounded(first.GetBoundaryDistance(second), observations[$"{order}-distance-cold"]);

        var prepared = first.PrepareContact();
        var nativeContact = observations[$"{order}-contact"];
        var contact = prepared.ClassifyContact(second, .1);
        await Assert.That(nativeContact[0]).IsEqualTo(0d);
        await Assert.That(contact.Kind).IsEqualTo(BrepContactKind.Separated);
        await Assert.That(contact.BoundaryDistance.LowerBound).IsEqualTo(nativeContact[1]).Within(1e-12);
        await Assert.That(contact.BoundaryDistance.UpperBound).IsEqualTo(nativeContact[3]).Within(1e-12);
        await CheckWitness(contact.BoundaryDistance, first, second);

        await CheckUnbounded(prepared.GetBoundaryDistance(second), observations[$"{order}-distance-warm"]);

        static async Task CheckUnbounded(BrepBoundaryDistance actual, double[] native)
        {
            await Assert.That(native[0]).IsEqualTo(1d);
            await Assert.That(actual.LowerBound).IsEqualTo(native[1]);
            await Assert.That(native[2]).IsEqualTo(0d);
            await Assert.That(double.IsPositiveInfinity(actual.UpperBound)).IsTrue();
            await Assert.That(actual.Witness.HasValue).IsEqualTo(native[4] != 0);
        }
    }

    private static async Task CheckWitness(BrepBoundaryDistance bracket, Brep first, Brep second)
    {
        await Assert.That(bracket.LowerBound).IsGreaterThanOrEqualTo(0).And.IsLessThanOrEqualTo(bracket.UpperBound);
        await Assert.That(double.IsFinite(bracket.UpperBound)).IsTrue();
        await Assert.That(bracket.Witness.HasValue).IsTrue();
        var witness = bracket.Witness!.Value;
        await Assert.That(witness.First.Point.OffsetFrom(witness.Second.Point).Length).IsLessThanOrEqualTo(bracket.UpperBound);
        await CheckSide(first, witness.First);
        await CheckSide(second, witness.Second);

        static async Task CheckSide(Brep body, BrepBoundaryPoint point)
        {
            var face = body.GetFace(point.Face);
            var p = face.Surface.Evaluate(point.Parameters.X, point.Parameters.Y);
            await Assert.That(p.OffsetFrom(point.Point).Length).IsLessThanOrEqualTo(1e-12);
            var kind = body.ClassifyFaceUv(point.Face, point.Parameters).Location;
            await Assert.That(kind).IsNotEqualTo(BrepFacePointLocation.Outside);
        }
    }

    private static (Brep First, Brep Second) ReadBodies(string name) => name switch
    {
        "face-touch" => (Box(0, 0, 0), Box(1, 0, 0)),
        "face-overlap" => (Box(0, 0, 0), Box(1, .5, .5)),
        "small-gap-yes" or "small-gap-no" or "small-gap-distance" => (Box(0, 0, 0), Box(1 + 1e-9, 0, 0)),
        "edge-face" => (Box(0, 0, 0), Diamond()),
        "interpenetrating" => (Box(0, 0, 0), Box(.5, .5, .5)),
        "containment" or "containment-distance" => (Box(0, 0, 0, 3), Box(1, 1, 1)),
        "containment-swapped" => (Box(1, 1, 1), Box(0, 0, 0, 3)),
        "far-boxes" or "far-boxes-distance" => (Box(0, 0, 0), Box(5, 0, 0)),
        "spheres-separated" or "spheres-within-tolerance" or "spheres-distance" => (Sphere(0), Sphere(3)),
        "spheres-crossing" => (Sphere(0), Sphere(1.5)),
        "cylinder-piercing" => (Box(0, 0, 0), Cylinder(.5, .5, .5, .3, 1)),
        "cylinder-tangent" => (Box(0, 0, 0), Cylinder(1.5, .5, 0, .5, 1)),
        "cylinder-gap-no" or "cylinder-gap-yes" or "cylinder-gap-distance" => (Box(0, 0, 0), Cylinder(1.75, .5, 0, .5, 1)),
        "peg-clearance" or "peg-distance" => (BoredPlate(), Cylinder(2, 2, -2, .75, 5)),
        _ => throw new ArgumentOutOfRangeException(nameof(name))
    };

    private static Brep Box(double x, double y, double z, double length = 1) =>
        BrepPrimitives.CreateBox(Frame3d.Identity.Translate(new(x, y, z)), length, length, length);

    private static Brep Sphere(double x) => BrepPrimitives.CreateSphere(Frame3d.Identity.Translate(new(x, 0, 0)), 1);

    private static Brep Cylinder(double x, double y, double z, double radius, double height) =>
        BrepPrimitives.CreateCylinder(Frame3d.Identity.Translate(new(x, y, z)), radius, height);

    private static Brep RimRectangle(double x, double y, double offset) =>
        BrepPrimitives.CreatePlanarRectangle(new PlanarSurface3d(new((1 + offset) * x + y, (1 + offset) * y - x, -1),
            new(-y, x, 0), new(0, 0, 1)), new(0, 0, 2, 2));

    private static Brep TrimmedSheet(ICurve3d[] trims)
    {
        var vertices = new BrepVertex[trims.Length];
        var edges = new BrepEdge[trims.Length];
        var uses = new BrepEdgeUse[trims.Length];
        for (var i = 0; i < trims.Length; i++)
        {
            var trim = trims[i];
            vertices[i] = new(trim.Evaluate(trim.DomainStart));
            edges[i] = new(trim, new(trim.DomainStart, trim.DomainEnd), new BrepVertexId(i),
                new BrepVertexId((i + 1) % trims.Length));
            uses[i] = new(new(i), false, trim);
        }
        var face = new BrepFace(new PlanarSurface3d(default, new(1, 0, 0), new(0, 1, 0)), new(-3, -3, 3, 3), [new(0)]);
        return new(vertices, edges, [new(uses)], [face], [new(new(0), [new(new(0), false), new(new(0), true)])],
            [new(true, [new(0)])]);
    }

    private static Brep Diamond()
    {
        var (sine, cosine) = Math.SinCos(Math.PI / 4);
        return Box(0, -.5, -.5).Transform(new(new(0, .5, 1 + Math.Sqrt(.5)),
            new(1, 0, 0), new(0, cosine, sine), new(0, -sine, cosine)));
    }

    private static Brep BoredPlate()
    {
        Point3d[] corners = [new(0, 0, 0), new(4, 0, 0), new(4, 4, 0), new(0, 4, 0)];
        var profile = new BSplineCurve[5];
        for (var i = 0; i < corners.Length; i++)
            profile[i] = new LineSegment3d(corners[i], corners[(i + 1) % corners.Length]).ToBSplineCurve();
        profile[4] = new Circle3d(Frame3d.Identity.Translate(new(2, 2, 0)), 1).ToBSplineCurve().Reverse();
        return BrepPrimitives.CreateLinearSweep(profile, new(0, 0, 1), 1);
    }

    private static Task<IReadOnlyDictionary<string, double[]>> ReadNative() =>
        SolidCoreReference.ReadObservations("body_contact", "TEDTOOLKIT_BODY_CONTACT_SOLIDCORE_REFERENCE");
}
