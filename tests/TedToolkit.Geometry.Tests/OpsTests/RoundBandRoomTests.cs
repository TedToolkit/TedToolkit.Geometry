using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;

namespace TedToolkit.Geometry.Tests.OpsTests;

internal sealed class RoundBandRoomTests
{
    /// <summary>Compares station and end bounds for planar strips, a notch, a tapered end, and a curved hole.</summary>
    [Test]
    [Arguments("box")]
    [Arguments("notch")]
    [Arguments("wedge-forward")]
    [Arguments("wedge-backward")]
    [Arguments("oblique")]
    [Arguments("curved-hole")]
    public async Task Should_enclose_the_native_station_and_end_room(string name)
    {
        var (body, midpoint, origin, stations, exact) = Input(name);
        var (edge, start) = FindGuide(body, midpoint, origin);
        var expected = (await Reference())[name];
        var room = BrepOperations.GetRoundBandRoom(BrepConverter.ToRecord(body), edge, start, stations);
        await Assert.That(room.Start).IsEqualTo(start);
        await Assert.That(body.GetVertex(room.End).Point.OffsetFrom(midpoint).Length).IsGreaterThan(0);
        await CheckEnd(room.AtStart, 0);
        await CheckEnd(room.AtEnd, 3);
        await Assert.That(room.Stations.Length).IsEqualTo(stations.Length);
        for (var i = 0; i < stations.Length; i++)
        {
            var offset = 6 + i * 2;
            var result = room.Stations[i];
            await Compare(result, offset);
            await Assert.That(result.Lower).IsLessThanOrEqualTo(exact[i]);
            await Assert.That(result.Upper).IsGreaterThanOrEqualTo(exact[i]);
        }

        async Task CheckEnd(RoundBandEnd end, int offset)
        {
            await Assert.That(end.Kind).IsEqualTo((RoundBandEndKind)expected[offset]);
            if (end.Room is { } interval)
                await Compare(interval, offset + 1);
        }

        async Task Compare(RoundBandRoom measured, int offset)
        {
            await Assert.That(measured.Lower).IsEqualTo(expected[offset]).Within(1e-10);
            await Assert.That(measured.Upper).IsEqualTo(expected[offset + 1]).Within(1e-10);
        }
    }

    /// <summary>Preserves the native distinction between the outward lean and two collapsing ends.</summary>
    [Test]
    public async Task Should_name_the_unsupported_end_and_refuse_a_strip_that_closes_at_both_ends()
    {
        var native = await Reference();
        var taper = Prism([(0, 0), (40, 0), (30, 20), (0, 20)]);
        var (edge, start) = FindGuide(taper, new(15, 20, 15), new(0, 20, 15));
        var lean = await Assert.That(() => taper.GetRoundBandRoom(edge, start, [.5])).Throws<RoundBandException>();
        await Assert.That(lean!.Refusal).IsEqualTo(RoundBandRefusal.UnsupportedEnd);
        await Assert.That(taper.GetVertex(lean.Vertex!.Value).Point.X).IsEqualTo(native["lean"][0]);
        await Assert.That(lean.Lean!.Value).IsEqualTo(native["lean"][1]).Within(1e-10);

        var wedge = Prism([(0, 0), (40, 0), (0, 20)]);
        (edge, start) = FindGuide(wedge, new(20, 10, 15), new(0, 20, 15));
        await Assert.That(native["both-ends"][0]).IsEqualTo(1);
        var refusal = await Assert.That(() => wedge.GetRoundBandRoom(edge, start, [.5])).Throws<RoundBandException>();
        await Assert.That(refusal!.Refusal).IsEqualTo(RoundBandRefusal.FacesCloseAtBothEnds);
        await Assert.That(() => wedge.GetRoundBandRoom(edge, start, [0, 1])).Throws<ArgumentOutOfRangeException>();
        await Assert.That(() => wedge.GetRoundBandRoom(edge, new(wedge.Vertices.Length), [.5])).Throws<ArgumentException>();
    }

    /// <summary>Reports the first radius proved too large and accepts both polynomial and rational laws that fit.</summary>
    [Test]
    public async Task Should_check_the_radius_law_in_station_order()
    {
        var wedge = Prism([(0, 0), (40, 0), (0, 20)]);
        var (edge, start) = FindGuide(wedge, new(20, 0, 15), new(0, 0, 15));
        var native = (await Reference())["law"];
        var constant = new SplineRadiusLaw(1, [12, 12], [0, 0, 1, 1]);
        double[] stations = [0, .25, .5, .75, 1];
        var failure = await Assert.That(() => wedge.ValidateRoundBandLaw(edge, start, stations, constant))
            .Throws<RoundBandException>();
        await Assert.That(failure!.Refusal).IsEqualTo(RoundBandRefusal.RadiusExceedsRoom);
        await Assert.That(failure.Fraction).IsEqualTo(native[0]);
        await Assert.That(failure.LargestProvedRadius!.Value).IsEqualTo(native[1]).Within(1e-10);
        await Assert.That(native[2]).IsEqualTo(1);
        wedge.ValidateRoundBandLaw(edge, start, stations, new(1, [15, 0], [0, 0, 1, 1]));
        wedge.ValidateRoundBandLaw(edge, start, stations, new(1, [5, 0], [0, 0, 1, 1], [1, .5]));
    }

    private static (Brep Body, Point3d Midpoint, Point3d Origin, double[] Stations, double[] Exact) Input(string name)
    {
        if (name is "wedge-forward" or "wedge-backward")
        {
            var wedge = Prism([(0, 0), (40, 0), (0, 20)]);
            return name == "wedge-forward"
                ? (wedge, new(20, 0, 15), new(0, 0, 15), [.125, .25, .5, .75, .875], [15, 15, 10, 5, 2.5])
                : (wedge, new(20, 0, 15), new(40, 0, 15), [.125, .25, .5, .75, .875], [2.5, 5, 10, 15, 15]);
        }
        if (name == "oblique")
        {
            var a = Sheet([default, new(40, 0, 0), new(40, 0, 15), new(0, 0, 15)]);
            var b = Sheet([default, new(0, 0, 15), new(20, 20, 15), new(20, 20, 0)]);
            var radius = Math.Sqrt(800) * Math.Tan(Math.PI / 8);
            return (Sew(a, b), new(0, 0, 7.5), default, [.2, .8], [radius, radius]);
        }
        if (name == "curved-hole")
        {
            var circle = new Circle3d(Frame3d.Identity.Translate(new(15, 6, 10)), 2);
            var a = Sheet([new(0, 0, 10), new(30, 0, 10), new(30, 20, 10), new(0, 20, 10)], circle);
            var b = Sheet([default, new(30, 0, 0), new(30, 0, 10), new(0, 0, 10)]);
            return (Sew(a, b), new(15, 0, 10), new(0, 0, 10), [.1, .5], [10, 4]);
        }

        var box = BrepPrimitives.CreateBox(Frame3d.Identity, 30, 20, 10);
        if (name == "notch")
        {
            var notch = BrepPrimitives.CreateBox(Frame3d.Identity.Translate(new(10, 5, 5)), 10, 20, 10);
            return (Brep.Boolean(box, notch, BrepBooleanOperation.Difference), new(15, 0, 10), new(0, 0, 10), [.1, .5], [10, 5]);
        }
        return (box, new(15, 0, 10), new(0, 0, 10), [.1, .5, .9], [10, 10, 10]);
    }

    private static Brep Sew(Brep first, Brep second) => BrepStitcher.StitchAtTolerance(BrepStitcher.Gather([first, second]), 1e-5).Body;

    private static Brep Sheet(Point3d[] polygon, ICurve3d? hole = null) => BrepPrimitives.CreatePlanarFaces(
        hole is null ? Segments(polygon) : [.. Segments(polygon), hole]);

    private static Brep Prism((double X, double Y)[] polygon) => BrepPrimitives.CreateExtrusion(
        Segments(polygon.Select(p => new Point3d(p.X, p.Y, 0)).ToArray()), new(0, 0, 1), 15);

    private static ICurve3d[] Segments(Point3d[] polygon) => Enumerable.Range(0, polygon.Length)
        .Select(i => (ICurve3d)new LineSegment3d(polygon[i], polygon[(i + 1) % polygon.Length])).ToArray();

    private static (BrepEdgeId Edge, BrepVertexId Start) FindGuide(Brep body, Point3d midpoint, Point3d origin)
    {
        var edges = body.Edges;
        for (var i = 0; i < edges.Length; i++)
        {
            var edge = edges[i];
            if (edge.Curve.Evaluate(edge.Interval.Evaluate(.5)).OffsetFrom(midpoint).Length > 1e-8)
                continue;
            foreach (var endpoint in new[] { edge.StartVertex, edge.EndVertex })
                if (endpoint is { } start && body.GetVertex(start).Point.OffsetFrom(origin).Length < 1e-8)
                    return (new(i), start);
        }
        throw new InvalidOperationException("The guiding edge was not found.");
    }

    internal static Task<IReadOnlyDictionary<string, double[]>> Reference() => SolidCoreReference.ReadObservations(
        "round_band_room_and_smooth_offset", "TEDTOOLKIT_ROUND_BAND_AND_SMOOTH_OFFSET_REFERENCE");
}
