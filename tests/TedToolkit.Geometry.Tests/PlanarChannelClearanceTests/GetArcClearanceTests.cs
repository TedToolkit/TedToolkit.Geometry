namespace TedToolkit.Geometry.Tests.PlanarChannelClearanceTests;

internal sealed class GetArcClearanceTests
{
    private const double Allowance = 1e-6;
    private static readonly Point2d First = new(-5, 0);
    private static readonly Point2d Second = new(5, 0);

    /// <summary>Verifies that an unobstructed chord allows a semicircle.</summary>
    [Test]
    public async Task Should_return_the_semicircle_limit_when_the_chord_is_clear()
    {
        var clearance = PlanarChannelClearance.GetArcClearance(First, Second, [], Allowance);

        await Assert.That(clearance).IsEqualTo((5d, false));
    }

    /// <summary>Verifies that a line clips the depth by the grown crossing tolerance, including at small allowances.</summary>
    [Test]
    [Arguments(1e-6, 2e-4)]
    [Arguments(1e-15, 2e-10)]
    [Arguments(0d, 2e-10)]
    public async Task Should_find_the_first_contact_with_a_grown_line(double allowance, double growth)
    {
        var line = new ProfileLine(new(-2, -2), new(2, -2));

        var (limit, contact) = PlanarChannelClearance.GetArcClearance(First, Second, [line], allowance);

        await Assert.That(contact).IsTrue();
        await Assert.That(limit).IsEqualTo(2 - growth).Within(1e-12);
    }

    /// <summary>Verifies contact with the interior of a semicircle or two-turn arc.</summary>
    [Test]
    [Arguments(Math.PI)]
    [Arguments(2 * Math.Tau)]
    public async Task Should_find_the_first_contact_with_a_grown_arc(double sweep)
    {
        var arc = new ProfileArc(new(0, -4), 1, 0, sweep);

        var (limit, contact) = PlanarChannelClearance.GetArcClearance(First, Second, [arc], Allowance);

        await Assert.That(contact).IsTrue();
        await Assert.That(limit).IsEqualTo(3 - 2e-4).Within(1e-12);
    }

    /// <summary>Verifies that reversing the chord moves the dip away from the line obstruction.</summary>
    [Test]
    public async Task Should_ignore_an_obstruction_on_the_left_of_the_directed_chord()
    {
        var line = new ProfileLine(new(-2, -2), new(2, -2));

        var clearance = PlanarChannelClearance.GetArcClearance(Second, First, [line], Allowance);

        await Assert.That(clearance).IsEqualTo((5d, false));
    }

    /// <summary>Verifies that a vertex inside the growth band leaves zero clearance.</summary>
    [Test]
    [Arguments(false)]
    [Arguments(true)]
    public async Task Should_report_zero_depth_when_an_obstruction_vertex_is_near_the_chord(bool pointOnly)
    {
        var vertex = new Point2d(0, -1e-4);
        var line = new ProfileLine(vertex, pointOnly ? vertex : new(1, -1));

        var clearance = PlanarChannelClearance.GetArcClearance(First, Second, [line], Allowance);

        await Assert.That(clearance).IsEqualTo((0d, true));
    }

    /// <summary>Verifies that short finite lines still contribute vertices when their computed length underflows.</summary>
    [Test]
    public async Task Should_keep_the_vertices_when_the_obstruction_length_underflows()
    {
        var line = new ProfileLine(new(-1e-200, -1e-4), new(1e-200, -1e-4));

        var clearance = PlanarChannelClearance.GetArcClearance(First, Second, [line], Allowance);

        await Assert.That(clearance).IsEqualTo((0d, true));
    }

    /// <summary>Verifies that a chord without a finite positive half-length returns zero with no contact.</summary>
    [Test]
    [Arguments(-5d)]
    [Arguments(double.NaN)]
    [Arguments(double.PositiveInfinity)]
    [Arguments(double.MaxValue)]
    public async Task Should_report_no_contact_when_the_chord_is_unusable(double secondX)
    {
        var clearance = PlanarChannelClearance.GetArcClearance(First, new(secondX, 0), [], Allowance);

        await Assert.That(clearance).IsEqualTo((0d, false));
    }

    /// <summary>Verifies that invalid allowances are refused before a query runs.</summary>
    [Test]
    [Arguments(-1d)]
    [Arguments(double.NaN)]
    [Arguments(double.PositiveInfinity)]
    [Arguments(double.MaxValue)]
    public async Task Should_refuse_an_allowance_with_invalid_growth(double allowance)
    {
        await Assert.That(() => PlanarChannelClearance.GetArcClearance(First, Second, [], allowance))
            .Throws<ArgumentOutOfRangeException>();
    }

    /// <summary>Verifies that a rational conic cannot silently enter the line and circle query.</summary>
    [Test]
    public async Task Should_refuse_an_unsupported_obstruction()
    {
        var conic = new ProfileConic(new(-1, -2), new(0, -3), new(1, -2), .5);

        await Assert.That(() => PlanarChannelClearance.GetArcClearance(First, Second, [conic], Allowance))
            .Throws<ArgumentException>();
    }

    /// <summary>Verifies that the query honors cancellation even when no obstruction needs checking.</summary>
    [Test]
    public async Task Should_observe_cancellation_before_an_unobstructed_query()
    {
        await Assert.That(() => PlanarChannelClearance.GetArcClearance(First, Second, [], Allowance, new(true)))
            .Throws<OperationCanceledException>();
    }
}
