// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Exercises the directional sector selection in topology/face/p4.rs::find_vertex_sector.

namespace TedToolkit.Geometry.Tests.BrepTests;

internal sealed class DirectedFaceSectionSectorTests
{
    private const double Tolerance = 1e-7;
    private static readonly BrepVertexId Anchor = new(1);
    private static readonly BrepEdgeId Slit = new(8);

    /// <summary>Selects the inward wedge at the shared vertex, including for a section traversed backwards.</summary>
    [Test]
    [Arguments(false, false, false)]
    [Arguments(true, true, false)]
    [Arguments(false, false, true)]
    [Arguments(true, true, true)]
    public async Task Should_choose_the_sector_entered_by_the_section(bool left, bool reverse, bool splitBoundaryClock)
    {
        var sheet = CreateSlitSheet(splitBoundaryClock: splitBoundaryClock);
        BrepVertexId opposite = new(left ? 6 : 4);
        var from = reverse ? opposite : Anchor;
        var to = reverse ? Anchor : opposite;
        var guide = new LineSegment3d(sheet.GetVertex(from).Point, sheet.GetVertex(to).Point);

        var split = sheet.InsertFaceSection(new(0), new(guide, new(0, 1), from, to), guide, Tolerance, CancellationToken.None);

        await Assert.That(split.NewFace.HasValue).IsTrue();
        await Assert.That(split.Body.GetRadialEdgeUses(split.Edge).Length).IsEqualTo(2);
        var outerPoint = new Point2d(left ? -1.5 : 1.5, -1);
        var outer = Enumerable.Range(0, split.Body.Faces.Length).Select(i => new BrepFaceId(i))
            .Single(id => split.Body.ClassifyFaceUv(id, outerPoint, Tolerance).Location == BrepFacePointLocation.Interior);
        await Assert.That(split.Body.GetFaceEdgeIds(outer).Contains(Slit)).IsFalse();
        await Assert.That(split.Body.GetRadialEdgeUses(Slit).ToArray().All(use => use.Face != outer)).IsTrue();
    }

    /// <summary>Refuses a section whose approach lies tangent to the arm shared by both sectors.</summary>
    [Test]
    public async Task Should_refuse_a_direction_on_the_common_arm()
    {
        var sheet = CreateSlitSheet();
        BrepVertexId opposite = new(5);
        var guide = new LineSegment3d(sheet.GetVertex(Anchor).Point, sheet.GetVertex(opposite).Point);
        Action insert = () => sheet.InsertFaceSection(new(0), new(guide, new(0, 1), Anchor, opposite), guide,
            Tolerance, CancellationToken.None);

        await Assert.That(insert).Throws<NotSupportedException>();
    }

    /// <summary>Refuses near UV hits and coincident positions where the arms do not share the same directed endpoint.</summary>
    [Test]
    [Arguments(false)]
    [Arguments(true)]
    public async Task Should_refuse_arms_without_a_common_endpoint(bool disconnectedVertex)
    {
        var sheet = CreateSlitSheet(shiftedTip: !disconnectedVertex, disconnectedVertex: disconnectedVertex);
        BrepVertexId opposite = new(4);
        var guide = new LineSegment3d(sheet.GetVertex(Anchor).Point, sheet.GetVertex(opposite).Point);
        Action insert = () => sheet.InsertFaceSection(new(0), new(guide, new(0, 1), Anchor, opposite), guide,
            Tolerance, CancellationToken.None);

        await Assert.That(insert).Throws<NotSupportedException>();
    }

    /// <summary>Uses the other boundary arm to classify an antipodal section only when that side resolves.</summary>
    [Test]
    [Arguments(1d, true)]
    [Arguments(-1d, false)]
    public async Task Should_classify_an_antipodal_direction_using_the_other_arm(double incomingX, bool expected)
    {
        var outgoing = new RoundedVector3d(new Vector3d(0, 1, 0));
        var incoming = new RoundedVector3d(new Vector3d(incomingX, 0, 0));
        var into = new RoundedVector3d(new Vector3d(1e-5, -1, 0));
        var normal = new RoundedVector3d(new Vector3d(0, 0, 1));

        await Assert.That(Brep.ReadModelSectorSide(outgoing, into, incoming, normal)).IsEqualTo((bool?)expected);
    }

    /// <summary>Refuses an almost matching boundary ray and an unresolved second arm.</summary>
    [Test]
    public async Task Should_refuse_a_tangent_or_an_unresolved_antipodal_sector()
    {
        var outgoing = new RoundedVector3d(new Vector3d(0, 1, 0));
        var incoming = new RoundedVector3d(new Vector3d(1, 0, 0));
        var normal = new RoundedVector3d(new Vector3d(0, 0, 1));
        var tangent = new RoundedVector3d(new Vector3d(1e-5, 1, 0));
        var opposite = new RoundedVector3d(new Vector3d(1e-5, -1, 0));
        var unresolved = new RoundedVector3d(new Vector3d(-1e-5, -1, 0));

        await Assert.That(Brep.ReadModelSectorSide(outgoing, tangent, incoming, normal)).IsNull();
        await Assert.That(Brep.ReadModelSectorSide(outgoing, opposite, unresolved, normal)).IsNull();
    }

    /// <summary>Refuses spaced secants when the authored UV lift enters the opposite side of the slit.</summary>
    [Test]
    public async Task Should_refuse_when_the_spatial_and_authored_lift_sectors_disagree()
    {
        var outgoing = new RoundedVector3d(new Vector3d(0, 64, 0));
        var incoming = new RoundedVector3d(new Vector3d(64, 0, 0));
        var spatial = new RoundedVector3d(new Vector3d(-.256, 128, 0));
        var lift = new RoundedVector3d(new Vector3d(.256, 128, 0));
        var normal = new RoundedVector3d(new Vector3d(0, 0, 1));

        await Assert.That((spatial - outgoing).ScaledLength().Low).IsGreaterThan(20);
        await Assert.That((lift - outgoing).ScaledLength().Low).IsGreaterThan(20);
        await Assert.That(Brep.ReadModelSectorSide(outgoing, spatial, incoming, normal) is true).IsTrue();
        await Assert.That(Brep.ReadModelSectorSide(outgoing, lift, incoming, normal) is false).IsTrue();
        await Assert.That(Brep.ReadPairedModelSectorSide((outgoing, spatial, incoming), (outgoing, lift, incoming), normal)).IsNull();
    }

    /// <summary>Requires a common oriented chart even when separate parameter branches lift to the same positions.</summary>
    [Test]
    public async Task Should_refuse_a_fold_between_two_individually_regular_chart_prefixes()
    {
        var folded = new BSplineSurface(1, 1,
            [default, new(0, 1, 0), new(1, 0, 0), new(1, 1, 0), default, new(0, 1, 0)],
            [0, 0, 1, 2, 2], [0, 0, 1, 1]);
        var left = new Bounds2d(.75, .25, .875, .75);
        var right = new Bounds2d(1.125, .25, 1.25, .75);
        var together = new Bounds2d(left.Min.X, left.Min.Y, right.Max.X, right.Max.Y);
        var rightward = new RoundedVector3d(new Vector3d(1, 0, 0));
        var leftward = new RoundedVector3d(new Vector3d(-1, 0, 0));
        var across = new RoundedVector3d(new Vector3d(0, 1, 0));

        await Assert.That(folded.Evaluate(.875, .5)).IsEqualTo(folded.Evaluate(1.125, .5));
        await Assert.That(Brep.HasConsistentModelSectorChart(folded, left, rightward, across)).IsTrue();
        await Assert.That(Brep.HasConsistentModelSectorChart(folded, right, leftward, across)).IsTrue();
        await Assert.That(Brep.HasConsistentModelSectorChart(folded, together, rightward, across)).IsFalse();
    }

    private static Brep CreateSlitSheet(bool shiftedTip = false, bool disconnectedVertex = false, bool splitBoundaryClock = false)
    {
        var plane = new PlanarSurface3d(default, new(1, 0, 0), new(0, 1, 0));
        var sheet = BrepPrimitives.CreatePlanarRectangle(plane, new(-2, -2, 2, 2));
        Point3d[] points = [new(-2, -2, 0), new(0, -2, 0), new(2, -2, 0), new(2, 2, 0), new(1, 2, 0),
            new(0, 2, 0), new(-1, 2, 0), new(-2, 2, 0), default];
        if (disconnectedVertex)
            points = [.. points, points[Anchor.Index]];
        var edges = new BrepEdge[9];
        for (var i = 0; i < 8; i++)
            edges[i] = ReadEdge(i, (i + 1) % 8);
        if (disconnectedVertex)
            edges[0] = ReadEdge(0, 9);
        edges[Slit.Index] = ReadEdge(Anchor.Index, 8);
        BrepEdgeUse[] uses = [Use(0), Use(Slit.Index), Use(Slit.Index, reversed: true), Use(1), Use(2), Use(3), Use(4),
            Use(5), Use(6), Use(7)];
        if (splitBoundaryClock)
        {
            var boundary = new LineSegment3d(points[0], points[2]);
            uses[0] = uses[0] with { ParameterCurve = new BoundedUvCurve(boundary, new(0, .5)) };
            uses[3] = uses[3] with { ParameterCurve = new BoundedUvCurve(boundary, new(.5, 1)) };
        }
        if (shiftedTip)
            uses[3] = uses[3] with { ParameterCurve = new LineSegment3d(new(4e-12, -2, 0), points[2]) };
        return new(Array.ConvertAll(points, point => new BrepVertex(point)), edges, [new BrepLoop(uses)],
            sheet.Faces.ToArray(), sheet.Shells.ToArray(), sheet.Regions.ToArray(), Tolerance);

        BrepEdge ReadEdge(int from, int to) => new(new LineSegment3d(points[from], points[to]), new(0, 1), new(from), new(to));
        BrepEdgeUse Use(int edge, bool reversed = false) => new(new(edge), reversed, edges[edge].Curve);
    }
}
