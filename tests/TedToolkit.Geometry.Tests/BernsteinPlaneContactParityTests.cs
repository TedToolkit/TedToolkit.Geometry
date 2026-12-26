// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0

namespace TedToolkit.Geometry.Tests;

internal sealed class BernsteinPlaneContactParityTests
{
    private static readonly Vector3d Z = new(0, 0, 1);

    [Test]
    [Arguments(0)]
    [Arguments(1)]
    [Arguments(2)]
    [Arguments(3)]
    public async Task Should_report_each_native_split_point_root_once_in_order(int scenario)
    {
        // query/tangent_edge.rs::a_bernstein_root_on_a_split_point_is_given_once (#33570).
        double[] heights = scenario switch
        {
            0 => [.375, -.25, .125],
            1 => [0, 1d / 6, -1d / 6, 0],
            2 => [.1875, -.3125, .1875],
            _ => [.25, -.25, .25],
        };
        double[] expected = scenario switch
        {
            0 => [.5, .75],
            1 => [0, .5, 1],
            2 => [.25, .75],
            _ => [.5],
        };

        // The plane heights are the native Bernstein coefficients. X distinguishes the
        // contacts' locations even when the height has a multiple root.
        var curve = Rail(heights);
        var contacts = curve.IntersectPlane(new Plane3d(default, Z));
        await Assert.That(contacts.Length).IsEqualTo(expected.Length);
        for (var i = 0; i < contacts.Length; i++)
        {
            var contact = contacts[i];
            await Assert.That(contact.IsRange).IsFalse();
            if (expected[i] is 0 or 1)
                await Assert.That(contact.Parameters.Min).IsEqualTo(expected[i]);
            else
                await Assert.That(contact.Parameters.Min).IsEqualTo(expected[i]).Within(1e-12);
            await Assert.That(contact.Point.X).IsEqualTo(2 + expected[i]).Within(1e-12);
            await Assert.That(contact.Point.Z).IsEqualTo(0d).Within(1e-12);
        }
    }

    [Test]
    [Arguments(false)]
    [Arguments(true)]
    public async Task Should_place_the_guided_section_at_one_split_root(bool splitAtRoot)
    {
        // At the midpoint station the signed heights are (-5, 5, -5, 5), so the
        // triple root at 1/2 is a crossing and supplies one guide position.
        var rail = Rail([0, 10, 0, 10]);
        if (splitAtRoot)
            rail = rail.InsertKnot(.5);
        var path = new SweepStationPath([new(new LineSegment3d(default, new(0, 0, 10)))]);
        var stations = path.GetStations(Z, [SweepStationRequest.At(0), SweepStationRequest.At(.5), SweepStationRequest.At(1)],
            new SweepStationOptions(Rails: [rail]));

        var contacts = rail.IntersectPlane(new Plane3d(new(0, 0, 5), Z));
        await Assert.That(contacts.Length).IsEqualTo(1);
        await Assert.That(contacts[0].Parameters.Min).IsEqualTo(.5).Within(1e-12);
        var guide = rail.Evaluate(0);
        for (var i = 0; i < stations.Length; i++)
        {
            var expected = new Point3d(2 + i * .5, 0, 5 * i);
            var actual = stations[i].GetPlacement(path.Start).Transform(guide);
            await Assert.That(actual.OffsetFrom(expected).Length).IsLessThan(1e-12);
        }
    }

    [Test]
    [Arguments(false)]
    [Arguments(true)]
    public async Task Should_refuse_a_guide_with_distinct_crossings_or_an_isolated_touch(bool touches)
    {
        // Both curves reach the initial station uniquely. Their target station has
        // either the native two-root witness, or the even root of (1+t)(t-1/2)^2
        // read in reverse to keep the initial station unique.
        var rail = Rail(touches ? [.5, -.25, 0, .25] : [.375, -.25, .125]);
        var path = new SweepStationPath([new(new LineSegment3d(new(0, 0, rail.Evaluate(0).Z), default))]);
        var options = new SweepStationOptions(Rails: [rail]);
        var initial = path.GetStations(Z, [SweepStationRequest.At(0)], options);
        await Assert.That(initial.Length).IsEqualTo(1);

        var message = touches ? "*touches the station plane without crossing it*" : "*crosses the station plane more than once*";
        await Assert.That(() => path.GetStations(Z, [SweepStationRequest.At(1)], options))
            .Throws<ArgumentException>().WithMessageMatching(message);
    }

    private static BSplineCurve Rail(ReadOnlySpan<double> heights)
    {
        var degree = heights.Length - 1;
        var controls = new Point3d[heights.Length];
        var knots = new double[2 * heights.Length];
        knots.AsSpan(heights.Length).Fill(1);
        for (var i = 0; i < controls.Length; i++)
            controls[i] = new(2 + (double)i / degree, 0, heights[i]);
        return new(degree, controls, knots);
    }
}
