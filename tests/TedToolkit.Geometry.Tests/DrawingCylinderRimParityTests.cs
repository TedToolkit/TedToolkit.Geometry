// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Replays engine/src/cmd/drawing_view_tests.rs::a_cylinders_sides_meet_its_rims_from_every_corner.
// Additional close-seam and ownership witnesses exercise solidcore-hlr/src/hlr.rs::contact_splits.

using System.Collections.Immutable;

namespace TedToolkit.Geometry.Tests;

internal sealed class DrawingCylinderRimParityTests
{
    private static readonly Frame3d Base = Frame3d.Identity.Translate(new(80, 20, 0));
    private const double Radius = 15;
    private const double Height = 50;

    [Test]
    [Arguments(-1, 1)]
    [Arguments(1, 1)]
    [Arguments(1, -1)]
    [Arguments(-1, -1)]
    public async Task Should_meet_the_two_side_lines_on_both_rims_from_each_corner(int x, int y)
    {
        var body = BrepPrimitives.CreateCylinder(Base, Radius, Height);
        var view = View(new(-x, -y, 1));
        var scene = OrthographicScene.Project([body], [new(0)], view);
        var generators = scene.Lines.Where(line => line.Source is OrthographicSceneSource.Silhouette).ToArray();
        await Assert.That(generators.Length).IsEqualTo(2);

        var rims = scene.Lines.Where(line => line.Source is OrthographicSceneSource.Edge).ToArray();
        await Assert.That(rims.Length).IsEqualTo(2);
        foreach (var line in rims)
        {
            var edge = body.GetEdge(((OrthographicSceneSource.Edge)line.Source).Id);
            var centre = Base.Origin;
            var lower = Math.Abs(edge.Curve.Evaluate(edge.Interval.Min).Z) < 1e-6;
            var visible = line.Pieces.Where(p => p.Visibility == OrthographicVisibility.Visible).ToArray();
            var hidden = line.Pieces.Where(p => p.Visibility == OrthographicVisibility.Hidden).ToArray();
            await Assert.That(visible.Length).IsGreaterThan(0);
            await Assert.That(hidden.Length > 0).IsEqualTo(lower);
            foreach (var sign in new[] { -1d, 1d })
            {
                var station = new Point3d(centre.X + sign * Radius * y / Math.Sqrt(2),
                    centre.Y - sign * Radius * x / Math.Sqrt(2), lower ? 0 : Height);
                var end = view.DropToPlane(station);
                var tips = generators.SelectMany(track => track.Pieces).SelectMany(piece => piece.Geometry)
                    .OfType<PlanarCurvePiece.Segment>().SelectMany(segment => new[] { segment.Geometry.Start, segment.Geometry.End });
                await Assert.That(tips.Min(tip => tip.DistanceTo(end))).IsLessThan(1e-6);
                if (!lower)
                    continue;
                await Assert.That(Gap(visible)).IsLessThan(1e-6);
                await Assert.That(Gap(hidden)).IsLessThan(1e-6);

                double Gap(OrthographicScenePiece[] pieces) => pieces.SelectMany(piece =>
                    new[] { piece.Interval.Min, piece.Interval.Max }).Min(t =>
                        view.DropToPlane(edge.Curve.Evaluate(t)).DistanceTo(end));
            }
        }
    }

    [Test]
    [Arguments(.000002, 1d)]
    [Arguments(.00002, .1)]
    public async Task Should_cut_a_narrow_facing_change_at_the_true_contact_in_intrinsic_parameters(double angle, double elevation)
    {
        // The side passes within the first tenth of the region between an old knot cut
        // and the next crossing. On the uncut path the own-face ray margin moved this end.
        var cylinder = BrepPrimitives.CreateCylinder(Base, Radius, Height);
        var view = View(new(Math.Sin(angle), -Math.Cos(angle), elevation));
        var rim = cylinder.GetEdge(new(0));
        var faces = cylinder.GetRadialEdgeUses(new(0)).ToArray().Select(use => use.Face).ToImmutableArray();
        var track = new OrthographicOcclusionTrack(new(rim.Curve, rim.Interval), 0, faces);
        var spans = OrthographicOcclusion.Classify([track], [cylinder], view).Single();
        var drawing = OrthographicScene.Project([cylinder], [new(0)], view);
        var placed = drawing.Lines.Single(line => line.Source is OrthographicSceneSource.Edge edge && edge.Id.Index == 0);
        foreach (var sign in new[] { -1d, 1d })
        {
            var target = new Point3d(80 + sign * Radius * Math.Cos(angle), 20 + sign * Radius * Math.Sin(angle), 0);
            var gap = spans.SelectMany(span => new[] { span.Interval.Min, span.Interval.Max })
                .Min(t => rim.Curve.Evaluate(t).OffsetFrom(target).Length);
            await Assert.That(gap).IsLessThan(1e-6);
            var placedGap = placed.Pieces.SelectMany(piece => new[] { piece.Interval.Min, piece.Interval.Max })
                .Min(t => rim.Curve.Evaluate(t).OffsetFrom(target).Length);
            await Assert.That(placedGap).IsLessThan(1e-6);
        }
    }

    [Test]
    public async Task Should_follow_the_retained_generator_of_a_sector_on_a_moved_body()
    {
        // One side line lies inside 20°..140° and the diametrically opposite one is outside.
        var segment = BrepPrimitives.CreateCylinder(Frame3d.Identity, Radius, Height, 20, 140);
        var view = View(new(1, -1, 1));
        var placement = Frame3d.Identity.Translate(new(80, 20, 0));
        var scene = OrthographicScene.Project([segment], [new(0, placement)], view);
        var silhouette = scene.Lines.Single(track => track.Source is OrthographicSceneSource.Silhouette);
        var first = (PlanarCurvePiece.Segment)silhouette.Pieces[0].Geometry[0];
        var last = (PlanarCurvePiece.Segment)silhouette.Pieces[^1].Geometry[^1];
        var target = view.DropToPlane(placement.ToWorld(new Point3d(Radius / Math.Sqrt(2), Radius / Math.Sqrt(2), 0)));
        await Assert.That(Math.Min(first.Geometry.Start.DistanceTo(target), last.Geometry.End.DistanceTo(target))).IsLessThan(1e-6);
        var rim = scene.Lines.Single(line => line.Source is OrthographicSceneSource.Edge edge &&
            segment.GetEdge(edge.Id).Curve is BSplineCurve spline && spline.Degree == 2 &&
            Math.Abs(spline.Evaluate(spline.DomainStart).Z) < 1e-6);
        await Assert.That(rim.Pieces.Any(piece => piece.Visibility == OrthographicVisibility.Hidden)).IsTrue();
        await Assert.That(rim.Pieces.Any(piece => piece.Visibility == OrthographicVisibility.Visible)).IsTrue();
        var id = ((OrthographicSceneSource.Edge)rim.Source).Id;
        var curve = segment.GetEdge(id).Curve;
        var ends = rim.Pieces.SelectMany(piece => new[] { piece.Interval.Min, piece.Interval.Max });
        await Assert.That(ends.Min(t => view.DropToPlane(placement.ToWorld(curve.Evaluate(t))).DistanceTo(target)))
            .IsLessThan(1e-6);
    }

    [Test]
    public async Task Should_accept_only_three_dimensional_interior_contacts_owned_by_the_edge()
    {
        var contacts = new OrthographicSilhouetteContacts();
        var range = new ParameterInterval(.1, .9);
        var track = new OrthographicOcclusionTrack(new(new LineSegment3d(default, new(10, 0, 0)), range), 0, [new(1)]);
        // Both ends of the silhouette are interior to the authored trim.
        contacts.Add(0, new(new LineSegment3d(new(0, 0, 0), new(10, 0, 0)), new(.15, .73)), [new(1)]);
        // Cross-placement, disjoint face, same screen XY at another depth and existing edge end.
        contacts.Add(1, Segment(new(3, 0, 0)), [new(1)]);
        contacts.Add(0, Segment(new(4, 0, 0)), [new(2)]);
        contacts.Add(0, Segment(new(5, 0, 1)), [new(1)]);
        contacts.Add(0, Segment(new(1, 0, 0)), [new(1)]);
        contacts.Add(0, Segment(new(7.3, 0, 0)), [new(1)]);
        var splits = contacts.Split(track, [.1, .4, .9], 10, default);
        await Assert.That(splits.Length).IsEqualTo(5);
        await Assert.That(splits[1]).IsEqualTo(.15).Within(1e-12);
        await Assert.That(splits[2]).IsEqualTo(.4);
        await Assert.That(splits[3]).IsEqualTo(.73).Within(1e-12);
        await Assert.That(contacts.Split(track with { IsSilhouette = true }, [.1, .9], 10, default).Length).IsEqualTo(2);
        await Assert.That(contacts.Split(new(track.Source), [.1, .9], 10, default).Length).IsEqualTo(2);
        await Assert.That(() => contacts.Split(track, [.1, .9], 10, new(true))).Throws<OperationCanceledException>();

        static ProjectedCurveTrack Segment(Point3d p) => new(new LineSegment3d(p, p.Along(new(0, 0, 1), 1)), new(0, 1));
    }

    private static Frame3d View(Vector3d toward) =>
        Frame3d.TryCreateFromStep(default, toward, new(0, 0, 1), out var view) ? view : throw new InvalidOperationException();
}
