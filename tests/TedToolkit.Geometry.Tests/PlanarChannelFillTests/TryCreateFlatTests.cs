namespace TedToolkit.Geometry.Tests.PlanarChannelFillTests;

internal sealed class TryCreateFlatTests
{
    /// <summary>Verifies that tangent circular walls close as one region without a far chord.</summary>
    [Test]
    public async Task Should_close_tangent_rounds_as_a_single_region()
    {
        var left = new ProfileArc(new(-5, 0), 5, Math.PI / 2, -Math.PI / 2);
        var right = new ProfileArc(new(5, 0), 5, Math.PI / 2, Math.PI / 2);

        var success = PlanarChannelFill.TryCreateFlat([left], [right], out var fill);

        await Assert.That(success).IsTrue();
        await Assert.That(fill!.IsThrough).IsFalse();
        await Assert.That(fill.ChannelDepth).IsEqualTo(5).Within(1e-12);
        await Assert.That(fill.Region.Holes.Length).IsEqualTo(0);
        await Assert.That(fill.Region.Outer.Segments.Length).IsEqualTo(3);
        await Assert.That(fill.Region.Outer.IsClosed(1e-12)).IsTrue();
        await Assert.That(fill.Region.Outer.GetSignedArea().Value).IsEqualTo(50 - 12.5 * Math.PI).Within(1e-12);
    }

    /// <summary>Verifies that a through channel has two flat closures and measures from the deeper toe.</summary>
    [Test]
    [Arguments(false)]
    [Arguments(true)]
    public async Task Should_close_a_rectangular_channel_with_the_selected_depth_direction(bool tilted)
    {
        PlanarProfileSegment[] left = [new ProfileLine(new(0, 4), new(0, 2)), new ProfileLine(new(0, 2), new(0, 0))];
        PlanarProfileSegment[] right = [new ProfileLine(new(3, 4), new(3, 0))];
        Vector2d? normal = tilted ? new Vector2d(1, 1) : null;

        var success = PlanarChannelFill.TryCreateFlat(left, right, out var fill, normal);

        await Assert.That(success).IsTrue();
        await Assert.That(fill!.IsThrough).IsTrue();
        await Assert.That(fill.ChannelDepth).IsEqualTo(tilted ? 4 / Math.Sqrt(2) : 4).Within(1e-12);
        await Assert.That(fill.Region.Outer.Segments.Length).IsEqualTo(5);
        await Assert.That(fill.Region.Outer.IsClosed(1e-12)).IsTrue();
        await Assert.That(fill.Region.Outer.GetSignedArea().Value).IsEqualTo(12).Within(1e-12);
    }

    /// <summary>Verifies that exchanging the wall chains or crossing them returns no region.</summary>
    [Test]
    [Arguments(false)]
    [Arguments(true)]
    public async Task Should_refuse_clockwise_or_crossing_boundaries(bool crossing)
    {
        var left = new ProfileLine(new(0, 4), new(crossing ? 3 : 0, 0));
        var right = new ProfileLine(new(3, 4), new(crossing ? 0 : 3, 0));

        var success = PlanarChannelFill.TryCreateFlat([crossing ? left : right], [crossing ? right : left], out var fill);

        await Assert.That(success).IsFalse();
        await Assert.That(fill).IsNull();
    }

    /// <summary>Verifies the cut level from staggered toes and the full section at or beyond its shallower opening.</summary>
    [Test]
    [Arguments(4d, 4d, 4d, 15d, false)]
    [Arguments(8d, 10d, -2d, 30d, false)]
    [Arguments(9d, 10d, -2d, 30d, true)]
    public async Task Should_measure_depth_from_the_deeper_toe(double requested, double filledDepth, double bottom,
        double area, bool pastOpening)
    {
        var left = new ProfileLine(new(0, 10), new(0, 0));
        var right = new ProfileLine(new(3, 8), new(3, -2));

        var success = PlanarChannelFill.TryCreateFlat([left], [right], requested, out var fill, new Vector2d(0, 1));

        await Assert.That(success).IsTrue();
        await Assert.That(fill!.IsThrough).IsTrue();
        await Assert.That(fill.ChannelDepth).IsEqualTo(10).Within(1e-12);
        await Assert.That(fill.FilledDepth).IsEqualTo(filledDepth).Within(1e-12);
        await Assert.That(fill.ExceededDepthLimit).IsEqualTo(pastOpening ? (double?)8 : null);
        await Assert.That(fill.Region.Outer.Segments.Min(segment => segment.Start.Y)).IsEqualTo(bottom).Within(1e-12);
        await Assert.That(fill.Region.Outer.GetSignedArea().Value).IsEqualTo(area).Within(1e-12);
    }

    /// <summary>Verifies that both circular walls keep their authored carriers up to the clipping chord.</summary>
    [Test]
    public async Task Should_cut_the_circular_walls_at_the_first_intersection()
    {
        var left = new ProfileArc(new(-5, 0), 5, Math.PI / 2, -Math.PI / 2);
        var right = new ProfileArc(new(5, 0), 5, Math.PI / 2, Math.PI / 2);

        var success = PlanarChannelFill.TryCreateFlat([left], [right], 2, out var fill);

        await Assert.That(success).IsTrue();
        await Assert.That(fill!.IsThrough).IsFalse();
        await Assert.That(fill.ChannelDepth).IsEqualTo(5).Within(1e-12);
        await Assert.That(fill.FilledDepth).IsEqualTo(2).Within(1e-12);
        var outline = fill.Region.Outer;
        await Assert.That(outline.IsClosed(1e-12)).IsTrue();
        await Assert.That(outline.Segments.OfType<ProfileArc>().Count()).IsEqualTo(2);
        await Assert.That(outline.Segments[1].Start.DistanceTo(new(-1, 3))).IsLessThanOrEqualTo(1e-12);
        await Assert.That(outline.Segments[1].End.DistanceTo(new(1, 3))).IsLessThanOrEqualTo(1e-12);
        await Assert.That(outline.GetSignedArea().Value).IsEqualTo(32 - 25 * Math.Acos(0.6)).Within(1e-12);
    }

    /// <summary>Verifies that a wall that later recrosses the level stops at its first authored joint on the level.</summary>
    [Test]
    public async Task Should_end_the_cut_at_the_first_matching_joint()
    {
        PlanarProfileSegment[] left =
        [
            new ProfileLine(new(0, 4), new(0, 2)),
            new ProfileLine(new(0, 2), new(1, 2.5)),
            new ProfileLine(new(1, 2.5), new(1, 0)),
        ];
        var right = new ProfileLine(new(3, 4), new(3, 0));

        var success = PlanarChannelFill.TryCreateFlat(left, [right], 2, out var fill);

        await Assert.That(success).IsTrue();
        await Assert.That(fill!.Region.Outer.Segments.Length).IsEqualTo(4);
        await Assert.That(fill.Region.Outer.Segments[0]).IsEqualTo(left[0]);
        await Assert.That(fill.Region.Outer.GetSignedArea().Value).IsEqualTo(6).Within(1e-12);
    }

    /// <summary>Verifies that a request below a closed groove returns the complete groove and its limiting depth.</summary>
    [Test]
    public async Task Should_report_the_limit_when_the_requested_depth_passes_a_closed_groove()
    {
        var left = new ProfileLine(new(-3, 0), new(0, -4));
        var right = new ProfileLine(new(3, 0), new(0, -4));

        var success = PlanarChannelFill.TryCreateFlat([left], [right], 6, out var fill);

        await Assert.That(success).IsTrue();
        await Assert.That(fill!.IsThrough).IsFalse();
        await Assert.That(fill.ExceededDepthLimit).IsEqualTo((double?)4);
        await Assert.That(fill.FilledDepth).IsEqualTo(4).Within(1e-12);
        await Assert.That(fill.Region.Outer.Segments.Length).IsEqualTo(3);
        await Assert.That(fill.Region.Outer.GetSignedArea().Value).IsEqualTo(12).Within(1e-12);
    }

    /// <summary>Verifies that clipping requires a positive finite depth.</summary>
    [Test]
    [Arguments(0d)]
    [Arguments(-1d)]
    [Arguments(double.PositiveInfinity)]
    public async Task Should_reject_an_invalid_requested_depth(double depth)
    {
        var left = new ProfileLine(new(0, 4), new(0, 0));
        var right = new ProfileLine(new(3, 4), new(3, 0));

        await Assert.That(() => PlanarChannelFill.TryCreateFlat([left], [right], depth, out _))
            .Throws<ArgumentOutOfRangeException>();
    }
}
