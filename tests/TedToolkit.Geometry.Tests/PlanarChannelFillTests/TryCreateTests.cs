namespace TedToolkit.Geometry.Tests.PlanarChannelFillTests;

internal sealed partial class TryCreateTests
{
    /// <summary>Verifies that the two convex closures independently add their circular segment areas.</summary>
    [Test]
    public async Task Should_add_distinct_round_closures_to_both_ends()
    {
        var left = new ProfileLine(new(-3, 0), new(-3, -4));
        var right = new ProfileLine(new(3, 0), new(3, -4));
        var options = new PlanarChannelFillOptions(PlanarChannelClosure.Convex(3), PlanarChannelClosure.Convex(1));

        var success = PlanarChannelFill.TryCreate([left], [right], options, out var fill, out var refusal);

        await Assert.That(success).IsTrue();
        await Assert.That(refusal.Failure).IsEqualTo(PlanarChannelFillFailure.None);
        await Assert.That(fill!.ChannelDepth).IsEqualTo(4).Within(1e-12);
        var outline = fill.Region.Outer;
        await Assert.That(outline.IsClosed(1e-12)).IsTrue();
        var near = (ProfileArc)outline.Segments[^1];
        var far = (ProfileArc)outline.Segments[1];
        await Assert.That(near.Center.Y + near.Radius).IsEqualTo(3).Within(1e-12);
        await Assert.That(far.Center.Y - far.Radius).IsEqualTo(-5).Within(1e-12);
        var farSweep = 2 * Math.Asin(3d / 5);
        var area = 24 + 4.5 * Math.PI + 12.5 * (farSweep - Math.Sin(farSweep));
        await Assert.That(outline.GetSignedArea().Value).IsEqualTo(area).Within(1e-12);
    }

    /// <summary>Verifies that a cut inside the walls uses a flat chord in place of the requested far closure.</summary>
    [Test]
    public async Task Should_use_a_flat_cut_when_the_fill_ends_inside_the_channel()
    {
        var left = new ProfileLine(new(-3, 0), new(-3, -4));
        var right = new ProfileLine(new(3, 0), new(3, -4));
        var options = new PlanarChannelFillOptions(Far: PlanarChannelClosure.Convex(4), Depth: 2);

        var success = PlanarChannelFill.TryCreate([left], [right], options, out var fill, out _);

        await Assert.That(success).IsTrue();
        await Assert.That(fill!.FilledDepth).IsEqualTo(2).Within(1e-12);
        await Assert.That(fill.FarBuiltFlat).IsFalse();
        await Assert.That(fill.Region.Outer.Segments.OfType<ProfileLine>().Count()).IsEqualTo(4);
        await Assert.That(fill.Region.Outer.GetSignedArea().Value).IsEqualTo(12).Within(1e-12);
    }

    /// <summary>Verifies that a height at the construction tolerance uses a flat chord and reports the fallback.</summary>
    [Test]
    public async Task Should_report_a_convex_closure_built_flat_at_the_tolerance()
    {
        const double tolerance = 1e-5;
        var left = new ProfileLine(new(-3, 0), new(-3, -4));
        var right = new ProfileLine(new(3, 0), new(3, -4));
        var options = new PlanarChannelFillOptions(Near: PlanarChannelClosure.Convex(tolerance));

        var success = PlanarChannelFill.TryCreate([left], [right], options, out var fill, out _, tolerance: tolerance);

        await Assert.That(success).IsTrue();
        await Assert.That(fill!.NearBuiltFlat).IsTrue();
        await Assert.That(fill.FarBuiltFlat).IsFalse();
        await Assert.That(fill.Region.Outer.GetSignedArea().Value).IsEqualTo(24).Within(1e-12);
    }

    /// <summary>Verifies that the refused side's half-chord height is accepted on retry.</summary>
    [Test]
    [Arguments(false)]
    [Arguments(true)]
    public async Task Should_suggest_the_half_chord_for_an_oversize_closure(bool useFar)
    {
        var left = new ProfileLine(new(-3, 0), new(-2, -4));
        var right = new ProfileLine(new(3, 0), new(2, -4));
        var high = PlanarChannelClosure.Convex(4);
        var options = useFar ? new PlanarChannelFillOptions(Far: high) : new PlanarChannelFillOptions(Near: high);

        var success = PlanarChannelFill.TryCreate([left], [right], options, out _, out var refusal);

        await Assert.That(success).IsFalse();
        await Assert.That(refusal.Failure).IsEqualTo(PlanarChannelFillFailure.ConvexFaceTooHigh);
        await Assert.That(refusal.Side).IsEqualTo((PlanarChannelFillSide?)(useFar ? PlanarChannelFillSide.Far : PlanarChannelFillSide.Near));
        await Assert.That(refusal.SuggestedSize ?? double.NaN).IsEqualTo(useFar ? 2 : 3).Within(1e-12);
        var fit = PlanarChannelClosure.Convex(refusal.SuggestedSize!.Value);
        var retry = useFar ? options with { Far = fit } : options with { Near = fit };
        await Assert.That(PlanarChannelFill.TryCreate([left], [right], retry, out _, out _)).IsTrue();
    }

    /// <summary>Verifies that a wide, shallow closure can be retried at the minimum admitted arc height.</summary>
    [Test]
    public async Task Should_suggest_a_buildable_height_when_the_arc_radius_would_be_too_large()
    {
        const double tolerance = 1e-5;
        var left = new ProfileLine(new(-1000, 0), new(-999, -6));
        var right = new ProfileLine(new(1000, 0), new(999, -6));
        var options = new PlanarChannelFillOptions(Near: PlanarChannelClosure.Convex(1e-4));

        var success = PlanarChannelFill.TryCreate([left], [right], options, out _, out var refusal, tolerance: tolerance);

        await Assert.That(success).IsFalse();
        await Assert.That(refusal.Failure).IsEqualTo(PlanarChannelFillFailure.FaceTooShallow);
        await Assert.That(refusal.SuggestedSize ?? double.NaN).IsEqualTo(5e-4).Within(1e-9);
        var retry = options with { Near = PlanarChannelClosure.Convex(refusal.SuggestedSize!.Value) };
        await Assert.That(PlanarChannelFill.TryCreate([left], [right], retry, out _, out _, tolerance: tolerance)).IsTrue();
    }
}
