namespace TedToolkit.Geometry.Tests.PlanarChannelFillTests;

internal sealed partial class TryCreateTests
{
    /// <summary>Verifies that the requested closure subtracts its circular segment and reports its dip.</summary>
    [Test]
    [Arguments(false)]
    [Arguments(true)]
    public async Task Should_subtract_a_concave_closure_from_either_side(bool useFar)
    {
        var left = new ProfileLine(new(-3, 0), new(-3, -6));
        var right = new ProfileLine(new(3, 0), new(3, -6));
        var concave = PlanarChannelClosure.Concave(1);
        var options = useFar ? new PlanarChannelFillOptions(Far: concave) : new PlanarChannelFillOptions(Near: concave);

        var success = PlanarChannelFill.TryCreate([left], [right], options, out var fill, out _);

        await Assert.That(success).IsTrue();
        var dip = useFar ? fill!.FarDip : fill!.NearDip;
        await Assert.That(dip).IsEqualTo((PlanarChannelDip?)new PlanarChannelDip(1, 1, 1, 1d / 6));
        var sweep = 4 * Math.Atan(1d / 3);
        await Assert.That(fill!.Region.Outer.GetSignedArea().Value).IsEqualTo(36 - 12.5 * (sweep - Math.Sin(sweep))).Within(1e-12);
    }

    /// <summary>Verifies that the same arc has separate projected depths below its left and right toes.</summary>
    [Test]
    public async Task Should_measure_concave_dips_along_the_depth_direction()
    {
        var left = new ProfileLine(new(-3, 0), new(-3, -6));
        var right = new ProfileLine(new(3, 0), new(3, -6));
        var options = new PlanarChannelFillOptions(Near: PlanarChannelClosure.Concave(1));

        var success = PlanarChannelFill.TryCreate([left], [right], options, out var fill, out _, new Vector2d(.25, 1));

        await Assert.That(success).IsTrue();
        var dip = fill!.NearDip!.Value;
        var normalLength = Math.Sqrt(1.0625);
        await Assert.That(dip.ChordDepth).IsEqualTo(1);
        await Assert.That(dip.BelowLeftToe).IsEqualTo(5 - 4.75 / normalLength).Within(1e-12);
        await Assert.That(dip.BelowRightToe).IsEqualTo(5 - 3.25 / normalLength).Within(1e-12);
        await Assert.That(dip.ChannelDepthRatio).IsEqualTo(normalLength / 6).Within(1e-12);
    }

    /// <summary>Verifies the conservative contact depth for a sloped wall, including the first rejected size after it.</summary>
    [Test]
    public async Task Should_suggest_a_depth_short_of_the_sloping_walls()
    {
        const double tolerance = 1e-5;
        var slope = Math.Tan(Math.PI / 6);
        var half = .5 + 6 * slope;
        var left = new ProfileLine(new(-half, 0), new(-.5, -6));
        var right = new ProfileLine(new(half, 0), new(.5, -6));
        var options = new PlanarChannelFillOptions(Near: PlanarChannelClosure.Concave(3));

        var success = PlanarChannelFill.TryCreate([left], [right], options, out _, out var refusal, tolerance: tolerance);

        await Assert.That(success).IsFalse();
        await Assert.That(refusal.Failure).IsEqualTo(PlanarChannelFillFailure.ConcaveFaceCrossesBoundary);
        await Assert.That(refusal.Side).IsEqualTo((PlanarChannelFillSide?)PlanarChannelFillSide.Near);
        var fit = refusal.SuggestedSize ?? double.NaN;
        await Assert.That(half * slope - fit).IsGreaterThan(tolerance);
        await Assert.That(half * slope - fit).IsLessThan(tolerance + 1e-6);
        var retry = options with { Near = PlanarChannelClosure.Concave(fit) };
        await Assert.That(PlanarChannelFill.TryCreate([left], [right], retry, out _, out _, tolerance: tolerance)).IsTrue();
        retry = options with { Near = PlanarChannelClosure.Concave(fit + 1e-9) };
        await Assert.That(PlanarChannelFill.TryCreate([left], [right], retry, out _, out _, tolerance: tolerance)).IsFalse();
    }

    /// <summary>Verifies that an opposing concave face further reduces the available dip.</summary>
    [Test]
    public async Task Should_size_a_concave_closure_against_the_opposite_face()
    {
        var left = new ProfileLine(new(-3, 0), new(-3, -1));
        var right = new ProfileLine(new(3, 0), new(3, -1));
        var near = PlanarChannelClosure.Concave(1.5);
        var far = PlanarChannelClosure.Concave(.4);

        var flatOptions = new PlanarChannelFillOptions(Near: near);
        var shapedOptions = flatOptions with { Far = far };
        var flatSuccess = PlanarChannelFill.TryCreate([left], [right], flatOptions, out _, out var flat);
        var shapedSuccess = PlanarChannelFill.TryCreate([left], [right], shapedOptions, out _, out var shaped);

        await Assert.That(flatSuccess).IsFalse();
        await Assert.That(shapedSuccess).IsFalse();
        await Assert.That(flat.Failure).IsEqualTo(PlanarChannelFillFailure.ConcaveFaceCrossesBoundary);
        await Assert.That(shaped.Failure).IsEqualTo(PlanarChannelFillFailure.ConcaveFaceCrossesBoundary);
        await Assert.That((flat.SuggestedSize ?? double.NaN) - (shaped.SuggestedSize ?? double.NaN)).IsEqualTo(.4).Within(1e-6);
        var retry = flatOptions with { Near = PlanarChannelClosure.Concave(flat.SuggestedSize!.Value) };
        await Assert.That(PlanarChannelFill.TryCreate([left], [right], retry, out _, out _)).IsTrue();
    }

    /// <summary>Verifies that an open concave closure reaches a semicircle where no limiting boundary touches it.</summary>
    [Test]
    public async Task Should_suggest_the_semicircle_where_the_walls_do_not_touch()
    {
        var left = new ProfileLine(new(-3, 0), new(-10, -6));
        var right = new ProfileLine(new(3, 0), new(10, -6));
        var options = new PlanarChannelFillOptions(Near: PlanarChannelClosure.Concave(4));

        var success = PlanarChannelFill.TryCreate([left], [right], options, out _, out var refusal);

        await Assert.That(success).IsFalse();
        await Assert.That(refusal.Failure).IsEqualTo(PlanarChannelFillFailure.ConcaveFaceTooDeep);
        await Assert.That(refusal.SuggestedSize).IsEqualTo((double?)3);
        var retry = options with { Near = PlanarChannelClosure.Concave(refusal.SuggestedSize!.Value) };
        await Assert.That(PlanarChannelFill.TryCreate([left], [right], retry, out var fill, out _)).IsTrue();
        await Assert.That(fill!.Region.Outer.GetSignedArea().Value).IsEqualTo(78 - 4.5 * Math.PI).Within(1e-12);
    }

    /// <summary>Verifies that the clipping chord bounds the dip when the fill stops inside a deeper channel.</summary>
    [Test]
    public async Task Should_limit_the_dip_at_the_retained_cut_chord()
    {
        const double tolerance = 1e-5;
        var left = new ProfileLine(new(-3, 0), new(-3, -6));
        var right = new ProfileLine(new(3, 0), new(3, -6));
        var options = new PlanarChannelFillOptions(Near: PlanarChannelClosure.Concave(2), Depth: 1.5);

        var success = PlanarChannelFill.TryCreate([left], [right], options, out _, out var refusal, tolerance: tolerance);

        await Assert.That(success).IsFalse();
        await Assert.That(refusal.Failure).IsEqualTo(PlanarChannelFillFailure.ConcaveFaceCrossesBoundary);
        var fit = refusal.SuggestedSize ?? double.NaN;
        await Assert.That(fit).IsEqualTo(1.5 - 2 * 100 * 6e-9 - tolerance).Within(1e-9);
        var retry = options with { Near = PlanarChannelClosure.Concave(fit) };
        await Assert.That(PlanarChannelFill.TryCreate([left], [right], retry, out var fill, out _, tolerance: tolerance)).IsTrue();
        await Assert.That(fill!.FilledDepth).IsEqualTo(1.5).Within(1e-12);
    }

    /// <summary>Verifies that the fit is flat when the first admitted arc would reach the opposite face.</summary>
    [Test]
    public async Task Should_suggest_a_flat_closure_when_the_arc_floor_exceeds_clearance()
    {
        const double tolerance = 1e-5;
        var left = new ProfileLine(new(-1000, 0), new(-1000, -.00035));
        var right = new ProfileLine(new(1000, 0), new(1000, -.00035));
        var options = new PlanarChannelFillOptions(Near: PlanarChannelClosure.Concave(1e-4));

        var success = PlanarChannelFill.TryCreate([left], [right], options, out _, out var refusal, tolerance: tolerance);

        await Assert.That(success).IsFalse();
        await Assert.That(refusal.Failure).IsEqualTo(PlanarChannelFillFailure.FaceTooShallow);
        await Assert.That(refusal.SuggestedSize).IsEqualTo((double?)tolerance);
        var retry = options with { Near = PlanarChannelClosure.Concave(refusal.SuggestedSize!.Value) };
        await Assert.That(PlanarChannelFill.TryCreate([left], [right], retry, out var fill, out _, tolerance: tolerance)).IsTrue();
        await Assert.That(fill!.NearBuiltFlat).IsTrue();
        await Assert.That(fill.NearDip).IsNull();
    }
}
