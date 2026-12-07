namespace TedToolkit.Geometry.Tests.PlanarChannelFillTests;

internal sealed partial class TryCreateTests
{
    /// <summary>Verifies that the transitions meet both plates tangentially and reach the specified crest above the chord.</summary>
    [Test]
    [Arguments(0d)]
    [Arguments(2d)]
    public async Task Should_blend_near_toes_on_level_or_staggered_plates(double rightDrop)
    {
        const double height = 1.5;
        const double overlap = 2;
        var half = .5 + 8 * Math.Tan(Math.PI / 6);
        var left = new ProfileLine(new(-half, 0), new(-.5, -8));
        var right = new ProfileLine(new(half, -rightDrop), new(.5, -8 - rightDrop));
        var options = new PlanarChannelFillOptions(Near: PlanarChannelClosure.ConvexBlended(height, overlap));

        var success = PlanarChannelFill.TryCreate([left], [right], options, out var fill, out _, new Vector2d(0, 1));

        await Assert.That(success).IsTrue();
        var outline = fill!.Region.Outer;
        await Assert.That(outline.IsClosed(1e-9)).IsTrue();
        var parts = outline.Segments.Skip(outline.Segments.Length - 5).ToArray();
        await AssertBlend(parts, new(half + overlap, -rightDrop), new(-half - overlap, 0));
        var crest = (ProfileArc)parts[2];
        var chord = right.Start.OffsetFrom(left.Start);
        var normal = new Vector2d(-chord.Y, chord.X) * (1 / chord.Length);
        var supportAngle = Math.Atan2(normal.Y, normal.X);
        var travel = (supportAngle - crest.StartAngleRadians + Math.Tau) % Math.Tau;
        var fraction = travel / crest.SweepRadians;
        await Assert.That(fraction).IsGreaterThan(0);
        await Assert.That(fraction).IsLessThan(1);
        await Assert.That(crest.Evaluate(fraction).OffsetFrom(left.Start).Dot(normal)).IsEqualTo(height).Within(1e-9);
    }

    /// <summary>Verifies that the far closure runs along both undersides and has continuous tangents at its joins.</summary>
    [Test]
    public async Task Should_blend_the_far_toes_along_unequal_plate_undersides()
    {
        var slope = Math.Tan(Math.PI / 6);
        var left = new ProfileLine(new(-.5 - 10 * slope, 0), new(-.5, -10));
        var right = new ProfileLine(new(.5 + 8 * slope, 0), new(.5, -8));
        var options = new PlanarChannelFillOptions(Far: PlanarChannelClosure.ConvexBlended(1, 1));

        var success = PlanarChannelFill.TryCreate([left], [right], options, out var fill, out _, new Vector2d(0, 1));

        await Assert.That(success).IsTrue();
        var outline = fill!.Region.Outer;
        await Assert.That(outline.IsClosed(1e-9)).IsTrue();
        await AssertBlend(outline.Segments.Skip(1).Take(5).ToArray(), new(-1.5, -10), new(1.5, -8));
    }

    /// <summary>Verifies that a blend without a depth normal or viable plate circle yields a typed refusal.</summary>
    [Test]
    [Arguments(false)]
    [Arguments(true)]
    public async Task Should_refuse_a_blend_the_sides_cannot_take(bool hasNormal)
    {
        var half = .5 + 8 * Math.Tan(Math.PI / 6);
        var left = new ProfileLine(new(-half, 0), new(-.5, -8));
        var right = new ProfileLine(new(half, -4), new(.5, -12));
        var options = new PlanarChannelFillOptions(Near: PlanarChannelClosure.ConvexBlended(1.5, 2));
        Vector2d? normal = hasNormal ? new Vector2d(0, 1) : null;

        var success = PlanarChannelFill.TryCreate([left], [right], options, out _, out var refusal, normal);

        await Assert.That(success).IsFalse();
        await Assert.That(refusal.Failure).IsEqualTo(PlanarChannelFillFailure.BlendedToesOffChord);
        await Assert.That(refusal.Side).IsEqualTo((PlanarChannelFillSide?)PlanarChannelFillSide.Near);
        await Assert.That(refusal.SuggestedSize).IsNull();
    }

    /// <summary>Verifies that an overlap within tolerance uses the sharp-toe semicircle without requiring a depth normal.</summary>
    [Test]
    public async Task Should_cap_a_tiny_overlap_at_the_sharp_toe_height()
    {
        const double tolerance = 1e-5;
        const double overlap = 1e-6;
        const double height = 3 + .5e-6;
        var left = new ProfileLine(new(-3, 0), new(-3, -6));
        var right = new ProfileLine(new(3, 0), new(3, -6));
        var options = new PlanarChannelFillOptions(Near: PlanarChannelClosure.ConvexBlended(height, overlap));

        var success = PlanarChannelFill.TryCreate([left], [right], options, out var fill, out _, tolerance: tolerance);

        await Assert.That(success).IsTrue();
        await Assert.That(fill!.NearSharpToes).IsEqualTo((PlanarChannelSharpToes?)new PlanarChannelSharpToes(overlap, height, 3));
        await Assert.That(fill.Region.Outer.Segments.OfType<ProfileArc>().Count()).IsEqualTo(1);
        await Assert.That(fill.Region.Outer.GetSignedArea().Value).IsEqualTo(36 + 4.5 * Math.PI).Within(1e-12);
    }

    /// <summary>Verifies that the blend height limit incorporates its overlap and is accepted on retry.</summary>
    [Test]
    public async Task Should_retry_a_blend_at_the_half_chord_plus_overlap()
    {
        var left = new ProfileLine(new(-3, 0), new(-2, -6));
        var right = new ProfileLine(new(3, 0), new(2, -6));
        var options = new PlanarChannelFillOptions(Near: PlanarChannelClosure.ConvexBlended(5, 1));
        var normal = new Vector2d(0, 1);

        var success = PlanarChannelFill.TryCreate([left], [right], options, out _, out var refusal, normal);

        await Assert.That(success).IsFalse();
        await Assert.That(refusal.Failure).IsEqualTo(PlanarChannelFillFailure.ConvexFaceTooHigh);
        await Assert.That(refusal.SuggestedSize).IsEqualTo((double?)4);
        var retry = options with { Near = PlanarChannelClosure.ConvexBlended(refusal.SuggestedSize!.Value, 1) };
        await Assert.That(PlanarChannelFill.TryCreate([left], [right], retry, out _, out _, normal)).IsTrue();
    }

    /// <summary>Verifies the two transition radii of a shallow crest on a wide staggered chord.</summary>
    [Test]
    public async Task Should_keep_both_blend_radii_under_a_large_crest_arc()
    {
        var left = new ProfileLine(new(-1000, 0), new(-999, -6));
        var right = new ProfileLine(new(1000, -.001), new(999, -8));
        var options = new PlanarChannelFillOptions(Near: PlanarChannelClosure.ConvexBlended(.001, .1));

        var success = PlanarChannelFill.TryCreate([left], [right], options, out var fill, out _, new Vector2d(0, 1));

        await Assert.That(success).IsTrue();
        var arcs = fill!.Region.Outer.Segments.OfType<ProfileArc>().ToArray();
        await Assert.That(arcs.Length).IsEqualTo(3);
        await Assert.That(arcs[0].Radius).IsEqualTo(48_004.607_981_583_87).Within(4.9e-5);
        await Assert.That(arcs[2].Radius).IsEqualTo(44_448.395_017_954_43).Within(4.5e-5);
    }

    /// <summary>Verifies that a suggested minimum is suppressed when either staggered toe cannot transition at that height.</summary>
    [Test]
    public async Task Should_refuse_a_blend_whose_minimum_height_still_has_no_tangent_circle()
    {
        var left = new ProfileLine(new(-1000, 0), new(-999, -6));
        var right = new ProfileLine(new(1000, -2), new(999, -8));
        var options = new PlanarChannelFillOptions(Near: PlanarChannelClosure.ConvexBlended(1e-4, 1));

        var success = PlanarChannelFill.TryCreate([left], [right], options, out _, out var refusal, new Vector2d(0, 1));

        await Assert.That(success).IsFalse();
        await Assert.That(refusal.Failure).IsEqualTo(PlanarChannelFillFailure.BlendedToesOffChord);
        await Assert.That(refusal.SuggestedSize).IsNull();
    }

    private static async Task AssertBlend(PlanarProfileSegment[] parts, Point2d firstRunout, Point2d secondRunout)
    {
        await Assert.That(parts.Length).IsEqualTo(5);
        await Assert.That(parts.OfType<ProfileArc>().Count()).IsEqualTo(3);
        await Assert.That(parts[0].End.DistanceTo(firstRunout)).IsLessThanOrEqualTo(1e-9);
        await Assert.That(parts[^1].Start.DistanceTo(secondRunout)).IsLessThanOrEqualTo(1e-9);
        for (var i = 0; i < parts.Length - 1; i++)
        {
            await Assert.That(parts[i].End.DistanceTo(parts[i + 1].Start)).IsLessThanOrEqualTo(1e-9);
            var tangentDot = Tangent(parts[i], true).Dot(Tangent(parts[i + 1], false));
            // The boundary reverses at each plate tangency and keeps its direction between arcs.
            if (i == 0 || i == parts.Length - 2)
                await Assert.That(tangentDot).IsLessThanOrEqualTo(-1 + 1e-10);
            else
                await Assert.That(tangentDot).IsGreaterThanOrEqualTo(1 - 1e-10);
        }

        static Vector2d Tangent(PlanarProfileSegment segment, bool atEnd)
        {
            if (segment is ProfileArc arc)
            {
                var angle = arc.StartAngleRadians + (atEnd ? arc.SweepRadians : 0);
                var (sin, cos) = Math.SinCos(angle);
                return new Vector2d(-sin, cos) * Math.Sign(arc.SweepRadians);
            }
            var chord = segment.End.OffsetFrom(segment.Start);
            return chord * (1 / chord.Length);
        }
    }
}
